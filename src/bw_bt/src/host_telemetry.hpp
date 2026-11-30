#pragma once

#include "patrol_protocol.hpp"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <array>
#include <chrono>
#include <cmath>
#include <map>
#include <string>
#include <utility>

namespace bw_bt {
class HostTelemetry {
public:
  using Pose = std::array<double, 3>;

  HostTelemetry(rclcpp::Node::SharedPtr node, std::string base, double timeout,
    const std::string & map_topic, const std::string & diagnostics)
  : node_(std::move(node)), base_(std::move(base)), timeout_(timeout),
    buffer_(node_->get_clock()), listener_(buffer_, node_, false)
  {
    map_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(map_topic,
      rclcpp::QoS(1).reliable().transient_local(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {set_map(std::move(msg));});
    diag_sub_ = node_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(diagnostics, 10,
      [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) {diagnostic(*msg);});
  }

  void update()
  {
    pose_valid_ = false;
    try {
      const auto t = buffer_.lookupTransform("map", base_, tf2::TimePointZero);
      const auto & p = t.transform.translation;
      const auto & q = t.transform.rotation;
      const double sample_age = age(t.header.stamp);
      const double norm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
      if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(norm) && norm >= 1e-8 &&
        sample_age >= -.1 && sample_age <= timeout_ &&
        (t.header.stamp.sec != 0 || t.header.stamp.nanosec != 0))
      {
        x_ = p.x;
        y_ = p.y;
        orientation_ = {q.x/norm, q.y/norm, q.z/norm, q.w/norm};
        pose_valid_ = true;
      }
    } catch (const tf2::TransformException &) {}
  }

  bool localization_valid() const
  {
    const auto sample_age = alignment_age_ + steady_now() - alignment_seen_;
    return pose_valid_ && alignment_ok_ && sample_age >= -.1 && sample_age <= timeout_;
  }

  std::string start_error(const std::array<Pose, 2> & points) const
  {
    if (points[0][0] == points[1][0] && points[0][1] == points[1][1]) return "两个巡检点不能相同";
    for (const auto & point : points) {
      const auto error = target_error(point, "巡检点");
      if (!error.empty()) return error;
    }
    return {};
  }

  std::string target_error(const Pose & p, const std::string & label) const
  {
    if (!localization_valid()) return "定位诊断或TF无效";
    if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2])) {
      return label + "坐标未配置";
    }
    if (!map_) return "等待最新有效的本地栅格地图";
    const auto & info = map_->info;
    const auto x = std::floor((p[0] - info.origin.position.x) / info.resolution);
    const auto y = std::floor((p[1] - info.origin.position.y) / info.resolution);
    if (x < 0 || y < 0 || x >= info.width || y >= info.height ||
      map_->data[static_cast<size_t>(y) * info.width + static_cast<size_t>(x)] != 0)
    {
      return label + "越界或不在已知可通行区域";
    }
    return {};
  }

  bool at(const Pose & target, double xy_tolerance, double yaw_tolerance) const
  {
    if (!localization_valid() || !std::isfinite(target[2])) return false;
    const auto & q = orientation_;
    const auto yaw = std::atan2(2 * (q[3]*q[2] + q[0]*q[1]), 1 - 2 * (q[1]*q[1] + q[2]*q[2]));
    constexpr double two_pi = 6.283185307179586;
    return std::hypot(x_ - target[0], y_ - target[1]) <= xy_tolerance &&
      std::abs(std::remainder(yaw - target[2], two_pi)) <= yaw_tolerance;
  }

  Json report(const char * status) const
  {
    const bool valid = localization_valid();
    return {{"x", valid ? Json(x_) : Json(nullptr)},
      {"y", valid ? Json(y_) : Json(nullptr)},
      {"orientation", valid ? Json(orientation_) : Json(nullptr)}, {"status", status}};
  }

private:
  static double steady_now()
  {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
  }

  double age(const builtin_interfaces::msg::Time & stamp) const
  {
    return (node_->now() - rclcpp::Time(stamp, node_->get_clock()->get_clock_type())).seconds();
  }

  void set_map(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
  {
    map_.reset();
    const auto & info = msg->info;
    const auto & o = info.origin;
    // The deployed trinary map has an axis-aligned origin.
    if (msg->header.frame_id != "map" || !info.width || !info.height ||
      msg->data.size() != static_cast<uint64_t>(info.width) * info.height ||
      msg->data.size() > 16000000 || !std::isfinite(info.resolution) || info.resolution <= 0 ||
      !std::isfinite(o.position.x) || !std::isfinite(o.position.y) ||
      !(std::abs(o.orientation.x) <= 1e-6 && std::abs(o.orientation.y) <= 1e-6 &&
      std::abs(o.orientation.z) <= 1e-6 && std::abs(std::abs(o.orientation.w) - 1) <= 1e-6))
    {
      return;
    }
    map_ = std::move(msg);
  }

  void diagnostic(const diagnostic_msgs::msg::DiagnosticArray & msg)
  {
    for (const auto & item : msg.status) {
      if (item.name != "lidar_localization_ros2/alignment") continue;
      alignment_ok_ = false;
      alignment_seen_ = steady_now();
      alignment_age_ = age(msg.header.stamp);
      try {
        std::map<std::string, std::string> fields;
        for (const auto & f : item.values) fields[f.key] = f.value;
        const auto fitness = std::stod(fields.at("fitness_score"));
        const auto gap = fields.count("accepted_gap_sec") ? std::stod(fields.at("accepted_gap_sec")) : 0.;
        alignment_ok_ = item.level == 0 && fields.at("has_converged") == "true" &&
          fields.at("failure_category") == "healthy" && fields["reinitialization_requested"] != "true" &&
          std::isfinite(fitness) && std::isfinite(gap) && gap >= 0 && gap <= timeout_ &&
          alignment_age_ >= -.1 && (msg.header.stamp.sec != 0 || msg.header.stamp.nanosec != 0);
      } catch (const std::exception &) {}
    }
  }

  rclcpp::Node::SharedPtr node_;
  std::string base_;
  double timeout_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_sub_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
  bool pose_valid_{false}, alignment_ok_{false};
  double x_{0}, y_{0}, alignment_age_{0}, alignment_seen_{-1e9};
  std::array<double, 4> orientation_{};
};
}  // namespace bw_bt
