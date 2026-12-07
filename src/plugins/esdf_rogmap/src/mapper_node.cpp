// SPDX-License-Identifier: LGPL-3.0-or-later
#include "mapping_core.hpp"
#include "direct_stamped.hpp"
#include "point_cloud_input.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <deque>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace esdf_work {
namespace {
using namespace std::chrono_literals;
using Steady = std::chrono::steady_clock;
using Cloud = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;
using Grid = nav_msgs::msg::OccupancyGrid;
using Odom = nav_msgs::msg::Odometry;

template<class T>
int64_t ns(T time) { return std::chrono::duration_cast<std::chrono::nanoseconds>(time).count(); }

int64_t stamp_ns(const builtin_interfaces::msg::Time &stamp) {
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000u) return 0;
  return int64_t{stamp.sec} * 1000000000 + stamp.nanosec;
}

Eigen::Isometry3d pose(double x, double y, double z, const geometry_msgs::msg::Quaternion &q) {
  Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
  if (!rotation.coeffs().allFinite() || rotation.squaredNorm() < 1e-6 ||
      !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
    throw std::invalid_argument("invalid odometry/TF pose");
  }
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.linear() = rotation.normalized().toRotationMatrix();
  result.translation() = Eigen::Vector3d(x, y, z);
  return result;
}

Eigen::Isometry3d pose(const geometry_msgs::msg::Transform &p) {
  return pose(p.translation.x, p.translation.y, p.translation.z, p.rotation);
}

Eigen::Isometry3d pose(const geometry_msgs::msg::Pose &p) {
  return pose(p.position.x, p.position.y, p.position.z, p.orientation);
}

Cloud cloud_layout(bool distance) {
  Cloud cloud;
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.is_bigendian = native_big_endian();
  const std::array<std::string, 4> names{{"x", "y", "z", "distance_m"}};
  cloud.fields.resize(distance ? 4 : 3);
  for (size_t i = 0; i < cloud.fields.size(); ++i) {
    cloud.fields[i].name = names[i];
    cloud.fields[i].offset = i * sizeof(float);
    cloud.fields[i].datatype = Field::FLOAT32;
    cloud.fields[i].count = 1;
  }
  cloud.point_step = cloud.fields.size() * sizeof(float);
  return cloud;
}

void push_point(Cloud &cloud, const float *data) {
  const auto *bytes = reinterpret_cast<const uint8_t *>(data);
  cloud.data.insert(cloud.data.end(), bytes, bytes + cloud.point_step);
  ++cloud.width;
}

bool has_listeners(const rclcpp::Publisher<Cloud> &publisher) {
  return publisher.get_subscription_count() || publisher.get_intra_process_subscription_count();
}

struct Pair {
  int64_t acquisition_ns;
  Steady::time_point arrival;
  std::vector<PointKey> points;
};
}  // namespace

class MapperNode final : public rclcpp::Node {
 public:
  MapperNode() : Node("esdf_mapper"), buffer_(get_clock()), listener_(buffer_) {
    fixed_frame_ = declare_parameter<std::string>("fixed_frame", "camera_init");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    cloud_frame_ = declare_parameter<std::string>("cloud_frame", "body");
    laser_frame_ = declare_parameter<std::string>("laser_frame", "");
    const auto origin = declare_parameter<std::vector<double>>(
      "laser_origin_in_cloud", {-0.011, -0.02329, 0.04412});
    auto seconds = [&](const std::string &name, double value, double upper) {
      const double parameter = declare_parameter(name, value);
      if (!std::isfinite(parameter) || parameter <= 0.0 || parameter > upper) {
        throw std::invalid_argument("invalid time limit: " + name);
      }
      return static_cast<int64_t>(std::llround(parameter * 1e9));
    };
    const auto mode = declare_parameter<std::string>("input_mode", "direct_stamped");
    if (mode != "direct_stamped") {
      throw std::invalid_argument("input_mode must be direct_stamped");
    }
    max_age_ns_ = seconds("cloud_max_age", 0.50, 2.0);
    odom_gap_ns_ = seconds("odom_max_gap", 0.12, 0.25);
    if (fixed_frame_.empty() || base_frame_.empty() || cloud_frame_.empty() ||
        origin.size() != 3) {
      throw std::invalid_argument("invalid frame, laser origin or observation timing");
    }
    laser_origin_ = Eigen::Vector3d(origin[0], origin[1], origin[2]);
    if (!laser_origin_.allFinite() || laser_origin_.norm() > 1.0) {
      throw std::invalid_argument("invalid laser origin in the cloud frame");
    }

    MappingConfig config;
    config.grid_size = declare_parameter("grid_size", config.grid_size);
    config.resolution = declare_parameter("resolution", config.resolution);
    config.visibility_ttl = declare_parameter("visibility_ttl", config.visibility_ttl);
    config.min_range = declare_parameter("min_range", config.min_range);
    config.max_range = declare_parameter("max_range", config.max_range);
    config.min_obstacle_height = declare_parameter("min_obstacle_height", config.min_obstacle_height);
    config.max_obstacle_height = declare_parameter("max_obstacle_height", config.max_obstacle_height);
    config.decay_enable = declare_parameter("decay_enable", config.decay_enable);
    config.decay_keep_time = declare_parameter("decay_keep_time", config.decay_keep_time);
    config.decay_clear_time = declare_parameter("decay_clear_time", config.decay_clear_time);
    core_ = std::make_unique<MappingCore>(config);

    const double viz_rate = declare_parameter("visualization_rate", 5.0);
    if (!std::isfinite(viz_rate) || viz_rate <= 0.0 || viz_rate > 50.0) {
      throw std::invalid_argument("visualization_rate must be in (0, 50] Hz");
    }
    viz_period_ = std::chrono::duration_cast<Steady::duration>(std::chrono::duration<double>(1.0 / viz_rate));
    const auto cloud = declare_parameter<std::string>("cloud_topic", "/cloud_self_filtered");
    const auto odom = declare_parameter<std::string>("odom_topic", "/nav2_odom");
    const auto output_qos = rclcpp::QoS(1).reliable().durability_volatile();
    field_ = create_publisher<Grid>("/esdf_work/field", output_qos);
    visibility_ = create_publisher<Grid>("/esdf_work/visibility", output_qos);
    voxels_ = create_publisher<Cloud>("/esdf_work/viz/occupied_voxels", output_qos);
    distance_ = create_publisher<Cloud>("/esdf_work/viz/esdf", output_qos);
    // A best-effort reader matches both reliable and best-effort filters.
    live_ = create_subscription<Cloud>(cloud, rclcpp::SensorDataQoS().keep_last(2),
      [this](Cloud::ConstSharedPtr msg) { receive_direct(*msg); });
    odom_ = create_subscription<Odom>(odom, rclcpp::SensorDataQoS().keep_last(30),
      [this](Odom::ConstSharedPtr msg) {
        if (msg->header.frame_id != fixed_frame_ || msg->child_frame_id != base_frame_ ||
            stamp_ns(msg->header.stamp) <= 0) return;
        // Keep receipt order too, so a rewind invalidates the old odometry epoch.
        if (!odometry_.empty() && stamp_ns(msg->header.stamp) < stamp_ns(odometry_.back()->header.stamp)) {
          clear_map();
          buffer_.clear();
          odometry_.clear();
        }
        if (odometry_.empty() || stamp_ns(msg->header.stamp) != stamp_ns(odometry_.back()->header.stamp)) {
          odometry_.push_back(std::move(msg));
          if (odometry_.size() > 64) odometry_.pop_front();
        }
      });
    timer_ = create_wall_timer(20ms, [this] { tick(); });
    RCLCPP_INFO(get_logger(), "Using direct acquisition-stamped %s in %s",
      live_->get_topic_name(), fixed_frame_.c_str());
  }

 private:
  void receive_direct(const Cloud &cloud) {
    const int64_t stamp = stamp_ns(cloud.header.stamp);
    if (cloud.header.frame_id != cloud_frame_ || stamp <= 0) return;
    std::vector<PointKey> keys;
    try {
      keys = point_keys(cloud);
    } catch (const std::invalid_argument &error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2500,
        "Malformed filtered cloud: %s", error.what());
      return;
    }
    if (keys.empty() || stamp == last_paired_stamp_) return;
    if (stamp < last_paired_stamp_) {
      // Flush old sensor epoch; wait for new stamped poses, not latest TF.
      clear_map();
      buffer_.clear();
      odometry_.clear();
      RCLCPP_WARN(get_logger(), "Filtered acquisition clock rewound; cleared map and pose history");
    }
    const auto arrival = Steady::now();
    if (!direct_source_fresh(0, stamp, latest_odom_stamp(), max_age_ns_)) return;
    last_paired_stamp_ = stamp;
    pending_ = Pair{stamp, arrival, std::move(keys)};
  }

  int64_t latest_odom_stamp() const {
    return odometry_.empty() ? 0 : stamp_ns(odometry_.back()->header.stamp);
  }

  bool source_fresh(Steady::time_point steady, Steady::time_point arrival, int64_t source) const {
    return direct_source_fresh(ns(steady - arrival), source, latest_odom_stamp(), max_age_ns_);
  }

  void clear_map() {
    pending_.reset();
    grid_source_.reset();
    acquisition_ns_ = last_paired_stamp_ = 0;
    core_->clear();
  }

  Eigen::Isometry3d base_at(const rclcpp::Time &stamp) const {
    try {
      return pose(buffer_.lookupTransform(fixed_frame_, base_frame_, stamp).transform);
    } catch (const tf2::TransformException &) {
      for (size_t i = 0; i < odometry_.size(); ++i) {
        const auto right = stamp_ns(odometry_[i]->header.stamp);
        if (right == stamp.nanoseconds()) return pose(odometry_[i]->pose.pose);
        if (i == 0 || right < stamp.nanoseconds()) continue;
        const auto left = stamp_ns(odometry_[i - 1]->header.stamp);
        if (left > stamp.nanoseconds() || right - left > odom_gap_ns_) break;
        const double f = double(stamp.nanoseconds() - left) / double(right - left);
        const auto a = pose(odometry_[i - 1]->pose.pose), b = pose(odometry_[i]->pose.pose);
        Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
        transform.linear() = Eigen::Quaterniond(a.linear()).slerp(f, Eigen::Quaterniond(b.linear())).toRotationMatrix();
        transform.translation() = a.translation() + f * (b.translation() - a.translation());
        return transform;
      }
      throw;
    }
  }

  bool integrate(Steady::time_point steady, GridPair &map) {
    if (!pending_) return false;
    if (!source_fresh(steady, pending_->arrival, pending_->acquisition_ns)) {
      pending_.reset();
      return false;
    }
    try {
      const rclcpp::Time stamp(pending_->acquisition_ns, RCL_ROS_TIME);
      const auto base = base_at(stamp);
      Eigen::Isometry3d cloud;
      try {
        cloud = pose(buffer_.lookupTransform(fixed_frame_, cloud_frame_, stamp).transform);
      } catch (const tf2::TransformException &) {
        // If FAST-LIO's dynamic TF is unavailable, base_at() only supplies a
        // correctly stamped TF or odometry interpolation; body extrinsics must
        // independently resolve at that same stamp.
        cloud = base * pose(buffer_.lookupTransform(base_frame_, cloud_frame_, stamp).transform);
      }
      Eigen::Vector3d laser = laser_origin_;
      if (!laser_frame_.empty()) {
        laser = pose(buffer_.lookupTransform(cloud_frame_, laser_frame_, stamp).transform).translation();
      }
      // Direct observations and decay share a monotonic local clock. Acquisition
      // time is used only for TF/source metadata, never host epoch arithmetic.
      const double receipt_seconds =
        std::chrono::duration<double>(pending_->arrival.time_since_epoch()).count();
      const bool updated = core_->integrate(endpoints(pending_->points), cloud, laser, base.translation(), receipt_seconds, map);
      if (updated) {
        acquisition_ns_ = pending_->acquisition_ns;
        grid_source_ = pending_->arrival;
      }
      pending_.reset();
      return updated;
    } catch (const tf2::TransformException &error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2500,
        "Waiting for transforms at LiDAR acquisition stamp: %s", error.what());
    } catch (const std::invalid_argument &error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2500, "Rejected obstacle geometry: %s", error.what());
      pending_.reset();
    }
    return false;
  }

  void tick() {
    const auto steady = Steady::now();
    const auto clock = now();
    if (clock.nanoseconds() <= 0) return;
    if (last_clock_ && clock < *last_clock_) {
      clear_map();
      odometry_.clear();
      buffer_.clear();
    }
    last_clock_ = clock;
    GridPair map;
    const bool updated = integrate(steady, map);
    const double evaluation = std::chrono::duration<double>(steady.time_since_epoch()).count();
    const bool aged = core_->advance_time(evaluation, map);
    if (updated || aged) publish_map(std::move(map), clock, steady);
  }

  void publish_map(GridPair map, const rclcpp::Time &evaluation, Steady::time_point steady) {
    Grid field;
    field.header.stamp = evaluation;
    field.header.frame_id = fixed_frame_;
    field.info.map_load_time = rclcpp::Time(acquisition_ns_, RCL_ROS_TIME);
    field.info.width = field.info.height = map.width;
    field.info.resolution = static_cast<float>(map.resolution);
    field.info.origin.position.x = map.origin_x;
    field.info.origin.position.y = map.origin_y;
    field.info.origin.position.z = map.plane_z;
    field.info.origin.orientation.w = 1.0;
    if (grid_source_ && source_fresh(steady, *grid_source_, acquisition_ns_)) {
      Grid visibility = field;
      field.data = std::move(map.field);
      visibility.data = map.visibility;
      field_->publish(field);
      visibility_->publish(visibility);
    }
    // Throttle display-only point clouds after publishing the untouched planning
    // grids. Do not queue old visualization frames behind a slow remote viewer.
    if (last_viz_ && steady - *last_viz_ < viz_period_) return;
    if (!has_listeners(*voxels_) && !has_listeners(*distance_)) return;
    last_viz_ = steady;
    // Points are expressed directly in camera_init; the acquisition stamp also
    // allows TF-aware viewers to position them on the sensor-clock TF tree.
    auto publish_cloud = [&](Cloud cloud, rclcpp::Publisher<Cloud> &publisher) {
      cloud.header = field.header;
      cloud.header.stamp = field.info.map_load_time;
      cloud.row_step = cloud.width * cloud.point_step;
      publisher.publish(cloud);
    };
    if (has_listeners(*voxels_)) {
      auto cloud = cloud_layout(false);
      const auto occupied = core_->occupied_voxel_centers();
      cloud.data.reserve(occupied.size() * cloud.point_step);
      for (const auto &p : occupied) push_point(cloud, p.data());
      publish_cloud(std::move(cloud), *voxels_);
    }
    if (has_listeners(*distance_)) {
      auto cloud = cloud_layout(true);
      cloud.data.reserve(map.visibility.size() * cloud.point_step);
      for (int y = 0; y < map.width; ++y) {
        for (int x = 0; x < map.width; ++x) {
          const size_t i = size_t{static_cast<size_t>(y)} * map.width + x;
          if (map.visibility[i] == -1) continue;
          const std::array<float, 4> p{
            static_cast<float>(map.origin_x + (x + 0.5) * map.resolution),
            static_cast<float>(map.origin_y + (y + 0.5) * map.resolution),
            static_cast<float>(map.plane_z), map.distance_m[i]};
          push_point(cloud, p.data());
        }
      }
      publish_cloud(std::move(cloud), *distance_);
    }
  }

  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  std::unique_ptr<MappingCore> core_;
  std::string fixed_frame_, base_frame_, cloud_frame_, laser_frame_;
  Eigen::Vector3d laser_origin_;
  int64_t max_age_ns_{}, odom_gap_ns_{};
  int64_t last_paired_stamp_{}, acquisition_ns_{};
  std::optional<rclcpp::Time> last_clock_;
  std::optional<Steady::time_point> grid_source_, last_viz_;
  Steady::duration viz_period_{};
  std::optional<Pair> pending_;
  std::deque<Odom::ConstSharedPtr> odometry_;
  rclcpp::Publisher<Grid>::SharedPtr field_, visibility_;
  rclcpp::Publisher<Cloud>::SharedPtr voxels_, distance_;
  rclcpp::Subscription<Cloud>::SharedPtr live_;
  rclcpp::Subscription<Odom>::SharedPtr odom_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace esdf_work

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<esdf_work::MapperNode>());
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("esdf_mapper"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
