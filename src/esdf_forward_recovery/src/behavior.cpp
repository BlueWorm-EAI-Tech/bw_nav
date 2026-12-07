#include "esdf_forward_recovery/planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/behavior.hpp"
#include "nav2_msgs/action/drive_on_heading.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"

namespace esdf_forward_recovery
{
namespace
{
using Action = nav2_msgs::action::DriveOnHeading;
using Handle = rclcpp_action::ServerGoalHandle<Action>;
using GridMsg = nav_msgs::msg::OccupancyGrid;
using Odom = nav_msgs::msg::Odometry;
using Twist = geometry_msgs::msg::Twist;
using Steady = std::chrono::steady_clock;
constexpr double pi = 3.141592653589793;
constexpr std::size_t pair_queue_depth = 4;
constexpr std::size_t odom_queue_depth = 32;

bool inRange(double value, double low, double high)
{
  return std::isfinite(value) && value >= low && value <= high;
}

bool sameGeometry(const GridMsg & a, const GridMsg & b)
{
  return a.header == b.header && a.info.map_load_time == b.info.map_load_time &&
         a.info.width == b.info.width &&
         a.info.height == b.info.height && a.info.resolution == b.info.resolution &&
         a.info.origin == b.info.origin;
}

bool matrix(const geometry_msgs::msg::Quaternion & q, tf2::Matrix3x3 & result)
{
  const tf2::Quaternion rotation(q.x, q.y, q.z, q.w);
  if (!inRange(rotation.length2(), 0.999, 1.001)) {return false;}
  result = tf2::Matrix3x3(rotation);
  return true;
}
}  // namespace

class ForwardRecovery : public nav2_core::Behavior
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, const std::string & name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::CostmapTopicCollisionChecker>) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto node = parent.lock();
    if (!node || !tf) {throw std::runtime_error("missing Behavior Server node or TF buffer");}
    logger_ = node->get_logger();
    clock_ = node->get_clock();
    tf_ = std::move(tf);
    auto parameter = [&node](const std::string & key, auto default_value) {
        nav2_util::declare_parameter_if_not_declared(
          node, key, rclcpp::ParameterValue(default_value));
        node->get_parameter(key, default_value);
        return default_value;
      };
    const auto key = [&name](const std::string & suffix) {return name + "." + suffix;};
    base_frame_ = parameter("robot_base_frame", std::string("base_link"));
    local_frame_ = parameter("local_frame", std::string("odom"));
    sensor_frame_ = parameter(key("sensor_frame"), std::string("esdf_lidar"));
    const auto field = parameter(key("field_topic"), std::string("/esdf_work/field"));
    const auto visibility = parameter(key("visibility_topic"), std::string("/esdf_work/visibility"));
    const auto odom = parameter(key("odom_topic"), std::string("/odom"));
    const auto lease_topic = parameter(key("lease_topic"), std::string(""));
    split_sensor_clock_ = parameter(key("split_sensor_clock"), false);
    frequency_ = parameter("cycle_frequency", 20.0);
    const double margin = parameter(key("fov_margin_deg"), 5.0);
    half_angle_ = (90.0 - margin) * pi / 180.0;
    grid_timeout_ = parameter(key("grid_timeout"), 0.5);
    odom_timeout_ = parameter(key("odom_timeout"), 0.25);
    max_goal_distance_ = parameter(key("max_goal_distance"), 1.20);
    max_goal_speed_ = parameter(key("max_goal_speed"), 0.30);
    max_goal_time_ = parameter(key("max_goal_time"), 20.0);
    deceleration_ = parameter(key("braking_deceleration"), 0.45);
    reaction_ = parameter(key("command_latency"), 0.15);
    min_clearance_ = parameter(key("min_clearance"), 0.02);
    goal_tolerance_ = parameter(key("goal_tolerance"), 0.035);
    heading_tolerance_ = parameter(key("heading_tolerance_deg"), 4.0) * pi / 180.0;
    cross_track_tolerance_ = parameter(key("cross_track_tolerance"), 0.045);
    angle_samples_ = parameter(key("angle_samples"), 25);
    const int cell_limit = parameter(key("sweep_cell_limit"), 8000);
    const double search_budget_ms = parameter(key("search_budget_ms"), 30.0);
    const auto xy = parameter(key("footprint"), std::vector<double>{});

    if (!inRange(frequency_, 5.0, 100.0) || !inRange(margin, 0.0, 89.0) ||
      !inRange(grid_timeout_, 0.02, 2.0) || !inRange(odom_timeout_, 0.02, 1.0) ||
      !inRange(max_goal_distance_, 0.10, 2.0) || !inRange(max_goal_speed_, 0.02, 0.5) ||
      !inRange(max_goal_time_, 0.1, 60.0) || !inRange(deceleration_, 0.05, 5.0) ||
      !inRange(reaction_, 0.0, 1.0) || !inRange(min_clearance_, 0.0, 0.5) ||
      !inRange(goal_tolerance_, 0.01, 0.08) || !inRange(heading_tolerance_, 0.01, 0.2) ||
      !inRange(cross_track_tolerance_, 0.01, 0.2) ||
      !inRange(search_budget_ms, 1.0, 100.0) ||
      angle_samples_ < 3 || angle_samples_ > 73 || angle_samples_ % 2 == 0 ||
      cell_limit < 100 || cell_limit > 40000 || xy.size() < 6 || xy.size() > 128 ||
      xy.size() % 2 || base_frame_.empty() || local_frame_.empty() || sensor_frame_.empty())
    {
      throw std::runtime_error("invalid recovery parameters; a measured XY footprint is required");
    }
    cell_limit_ = static_cast<std::size_t>(cell_limit);
    search_budget_ = std::chrono::duration_cast<Steady::duration>(
      std::chrono::duration<double, std::milli>(search_budget_ms));
    Polygon shape;
    for (std::size_t i = 0; i < xy.size(); i += 2) {
      if (!inRange(xy[i], -2.0, 2.0) || !inRange(xy[i + 1], -2.0, 2.0)) {
        throw std::runtime_error("invalid recovery footprint coordinates");
      }
      shape.push_back({xy[i], xy[i + 1]});
    }
    footprint_ = hull(std::move(shape));
    if (footprint_.size() < 3) {throw std::runtime_error("degenerate recovery footprint");}

    if (lease_topic.empty()) {
      pub_ = node->create_publisher<Twist>("cmd_vel", rclcpp::QoS(1));
    } else {
      lease_pub_ = node->create_publisher<geometry_msgs::msg::TwistStamped>(lease_topic, rclcpp::QoS(10).reliable());
    }
    route_pub_ = node->create_publisher<nav_msgs::msg::Path>(
      "/esdf_work/recovery_path", rclcpp::QoS(1).transient_local());
    footprint_pub_ = node->create_publisher<geometry_msgs::msg::PolygonStamped>(
      "/esdf_work/recovery_footprint", rclcpp::QoS(1).transient_local());
    auto grid_qos = rclcpp::QoS(pair_queue_depth).reliable().durability_volatile();
    field_sub_ = node->create_subscription<GridMsg>(field, grid_qos,
      [this](GridMsg::ConstSharedPtr msg) {receive(std::move(msg), true);});
    visibility_sub_ = node->create_subscription<GridMsg>(visibility, grid_qos,
      [this](GridMsg::ConstSharedPtr msg) {receive(std::move(msg), false);});
    odom_sub_ = node->create_subscription<Odom>(odom, rclcpp::SensorDataQoS().keep_last(1),
      [this](Odom::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> guard(mutex_);
        if (!odometry_.empty() && rclcpp::Time(msg->header.stamp) <=
          rclcpp::Time(odometry_.front().first->header.stamp))
        {
          return;  // Duplicate or reordered samples never renew the steady watchdog.
        }
        odometry_.emplace_front(std::move(msg), Steady::now());
        if (odometry_.size() > odom_queue_depth) {odometry_.pop_back();}
      });
    server_ = rclcpp_action::create_server<Action>(node, name,
      [this](const rclcpp_action::GoalUUID &, Action::Goal::ConstSharedPtr goal) {
        std::lock_guard<std::mutex> guard(mutex_);
        const double time = rclcpp::Duration(goal->time_allowance).seconds();
        if (!active_ || handle_ || goal->time_allowance.nanosec >= 1000000000u || !inRange(goal->target.x, 2.0 * goal_tolerance_, max_goal_distance_) ||
          goal->target.y != 0.0 || goal->target.z != 0.0 ||
          !inRange(goal->speed, 0.02, max_goal_speed_) || !inRange(time, 0.05, max_goal_time_))
        {
          return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const std::shared_ptr<Handle> & handle) {
        std::lock_guard<std::mutex> guard(mutex_);
        if (handle_ != handle) {return rclcpp_action::CancelResponse::REJECT;}
        cancel_requested_ = true;
        stop();
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<Handle> & handle) {
        std::lock_guard<std::mutex> guard(mutex_);
        handle_ = handle;
        start_ = Steady::now();
        deadline_ = start_ + std::chrono::duration_cast<Steady::duration>(
          std::chrono::duration<double>(rclcpp::Duration(handle->get_goal()->time_allowance).seconds()));
        planned_ = false;
        second_leg_ = false;
        stopped_since_.reset();
        last_state_stamp_.reset();
        last_grid_stamp_.reset();
        completed_distance_ = 0.0;
        cancel_requested_ = false;
        publish_command(Twist{});
      });
    timer_ = node->create_wall_timer(std::chrono::duration<double>(1.0 / frequency_),
      [this]() {tick();});
    timer_->cancel();
  }

  void activate() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (pub_) {pub_->on_activate();}
    if (lease_pub_) {lease_pub_->on_activate();}
    route_pub_->on_activate();
    footprint_pub_->on_activate();
    publishFootprint(true);
    active_ = true;
    timer_->reset();
  }

  void deactivate() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!active_) {return;}
    active_ = false;
    timer_->cancel();
    if (handle_) {finish(false, "behavior deactivated");}
    route_pub_->on_deactivate();
    publishFootprint(false);
    footprint_pub_->on_deactivate();
    if (pub_) {pub_->on_deactivate();}
    if (lease_pub_) {lease_pub_->on_deactivate();}
  }

  void cleanup() override
  {
    deactivate();
    std::lock_guard<std::mutex> lock(mutex_);
    timer_.reset();
    server_.reset();
    field_sub_.reset();
    visibility_sub_.reset();
    odom_sub_.reset();
    pub_.reset();
    lease_pub_.reset();
    route_pub_.reset();
    footprint_pub_.reset();
    tf_.reset();
    fields_.clear();
    visibility_.clear();
    grid_pairs_.clear();
    odometry_.clear();
  }

private:
  void publishFootprint(bool visible)
  {
    geometry_msgs::msg::PolygonStamped polygon;
    polygon.header.frame_id = base_frame_;
    // This polygon is fixed in the base frame, so it has no acquisition time.
    if (visible) {
      for (const auto & vertex : footprint_) {
        geometry_msgs::msg::Point32 point;
        point.x = static_cast<float>(vertex.x);
        point.y = static_cast<float>(vertex.y);
        polygon.polygon.points.push_back(point);
      }
    }
    footprint_pub_->publish(polygon);
  }

  void receive(GridMsg::ConstSharedPtr msg, bool is_field)
  {
    if (msg->header.frame_id != local_frame_ ||
      msg->header.stamp.sec < 0 || msg->header.stamp.nanosec >= 1000000000u ||
      (msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0) ||
      msg->info.width == 0 || msg->info.height == 0 ||
      msg->info.width > 2048 || msg->info.height > 2048 ||
      !inRange(msg->info.resolution, 0.01, 0.25) ||
      msg->data.size() != static_cast<std::size_t>(msg->info.width) * msg->info.height)
    {
      return;
    }
    std::lock_guard<std::mutex> guard(mutex_);
    auto & own = is_field ? fields_ : visibility_;
    auto & other = is_field ? visibility_ : fields_;
    for (const auto & partner : other) {
      if (!sameGeometry(*msg, *partner)) {continue;}
      const auto duplicate = std::any_of(grid_pairs_.begin(), grid_pairs_.end(),
        [&msg](const GridPair & pair) {return pair.field->header.stamp == msg->header.stamp;});
      if (!duplicate) {
        const GridPair pair{is_field ? msg : partner, is_field ? partner : msg, Steady::now()};
        const auto stamp = rclcpp::Time(msg->header.stamp);
        const auto where = std::find_if(grid_pairs_.begin(), grid_pairs_.end(),
          [&stamp](const GridPair & old) {return stamp > rclcpp::Time(old.field->header.stamp);});
        grid_pairs_.insert(where, pair);
        if (grid_pairs_.size() > 2 * pair_queue_depth) {grid_pairs_.pop_back();}
      }
      break;
    }
    own.push_front(std::move(msg));
    if (own.size() > pair_queue_depth) {own.pop_back();}
  }

  bool fresh(const builtin_interfaces::msg::Time & stamp, double age) const
  {
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000u ||
      (stamp.sec == 0 && stamp.nanosec == 0)) {return false;}
    const double delta = (clock_->now() - rclcpp::Time(stamp, clock_->get_clock_type())).seconds();
    return inRange(delta, -0.03, age);
  }

  void publish_command(const Twist & cmd, bool owned = true)
  {
    if (pub_ && pub_->is_activated() && owned) {pub_->publish(cmd);}
    if (lease_pub_ && lease_pub_->is_activated()) {
      geometry_msgs::msg::TwistStamped lease;
      auto stamp = clock_->now();
      if (last_lease_stamp_ && stamp <= *last_lease_stamp_) {
        stamp = *last_lease_stamp_ + rclcpp::Duration(0, 1);
      }
      last_lease_stamp_ = stamp;
      lease.header.stamp = stamp;
      lease.header.frame_id = owned ? base_frame_ : "";
      lease.twist = cmd;
      lease_pub_->publish(lease);
    }
  }

  void stop() {publish_command(Twist{});}

  void finish(bool success, const std::string & reason)
  {
    stop();
    publish_command(Twist{}, false);
    auto result = std::make_shared<Action::Result>();
    result->total_elapsed_time = rclcpp::Duration::from_seconds(
      std::chrono::duration<double>(Steady::now() - start_).count());
    if (handle_->is_canceling()) {
      handle_->canceled(result);
    } else if (success) {
      handle_->succeed(result);
    } else {
      handle_->abort(result);
    }
    if (success) {RCLCPP_INFO(logger_, "ESDF recovery succeeded: %s", reason.c_str());}
    else {RCLCPP_WARN(logger_, "ESDF recovery stopped: %s", reason.c_str());}
    handle_.reset();
  }

  struct State
  {
    rclcpp::Time stamp;
    Steady::time_point received;
    Vec pos;
    double yaw;
    View view;
    Vec measured;
    double angular_rate;
  };

  const char * currentState(State & state)
  {
    if (odometry_.empty()) {return "no odometry received";}
    const auto & newest = *odometry_.front().first;
    if (newest.header.frame_id != local_frame_ || newest.child_frame_id != base_frame_) {
      return "odometry frame or child frame mismatch";
    }
    const char * unavailable = "no fresh odometry sample at the current ROS clock";
    for (const auto & [odom, received] : odometry_) {
      if (odom->header.frame_id != local_frame_ || odom->child_frame_id != base_frame_ ||
        (!split_sensor_clock_ && !fresh(odom->header.stamp, odom_timeout_)) ||
        (odom->header.stamp.sec < 0 || odom->header.stamp.nanosec >= 1000000000u ||
          (odom->header.stamp.sec == 0 && odom->header.stamp.nanosec == 0)) ||
        std::chrono::duration<double>(Steady::now() - received).count() > odom_timeout_)
      {
        continue;
      }
      const rclcpp::Time stamp(odom->header.stamp, clock_->get_clock_type());
      if (last_state_stamp_ && stamp < *last_state_stamp_) {continue;}
      // /clock, /odom and /tf can arrive in any order. Search a short history for
      // the newest sample with TF at the same timestamp; never extrapolate.
      try {
        const auto pose = tf_->lookupTransform(local_frame_, base_frame_, stamp);
        const auto sensor = tf_->lookupTransform(local_frame_, sensor_frame_, stamp);
        tf2::Matrix3x3 base_matrix, sensor_matrix;
        if (!matrix(pose.transform.rotation, base_matrix) ||
          !matrix(sensor.transform.rotation, sensor_matrix)) {return "invalid base/sensor TF rotation";}
        if (!inRange(base_matrix[2][2], std::cos(0.12), 1.0 + 1.e-10)) {
          return "base TF is not planar";
        }
        const auto & v = odom->twist.twist;
        state = {stamp, received, {pose.transform.translation.x, pose.transform.translation.y},
          std::atan2(base_matrix[1][0], base_matrix[0][0]),
          {{sensor_matrix[0][0], sensor_matrix[1][0]}, {sensor_matrix[0][1], sensor_matrix[1][1]},
            half_angle_}, {v.linear.x, v.linear.y}, v.angular.z};
        if (!inRange(state.pos.x, -1.e6, 1.e6) || !inRange(state.pos.y, -1.e6, 1.e6)) {
          return "invalid base TF position";
        }
        if (norm(state.view.forward) < 0.2 || norm(state.view.left) < 0.2) {
          return "sensor axes do not define a horizontal FoV";
        }
        if (!inRange(norm(state.measured), 0.0, 1.0) || !inRange(state.angular_rate, -1.0, 1.0)) {
          return "invalid or excessive odometry twist";
        }
        last_state_stamp_ = stamp;
        return nullptr;
      } catch (const tf2::TransformException &) {
        unavailable = "base/sensor TF unavailable at any fresh odometry stamp";
      }
    }
    return unavailable;
  }

  void tick()
  {
    std::lock_guard<std::mutex> guard(mutex_);
    if (!active_ || !handle_) {return;}
    try {
      if (cancel_requested_ || handle_->is_canceling()) {
        if (handle_->is_canceling()) {finish(false, "canceled");} else {stop();}
        return;
      }
      if (Steady::now() >= deadline_) {finish(false, "deadline"); return;}
      cycle();
    } catch (const tf2::TransformException & e) {
      noInput(std::string("TF unavailable: ") + e.what());
    } catch (const std::exception & e) {
      finish(false, e.what());
    }
  }

  void noInput(const std::string & why)
  {
    // Before the first movement, wait up to the goal deadline for coherent startup data.
    // Once moving, loss of any necessary input is terminal and sends zero immediately.
    if (planned_) {finish(false, why);}
    else {
      stop();
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000, "ESDF recovery waiting: %s", why.c_str());
    }
  }

  bool acquisition_fresh(const builtin_interfaces::msg::Time & source,
    const rclcpp::Time & odom_stamp) const
  {
    if (source.sec < 0 || source.nanosec >= 1000000000u) {return false;}
    if (source.sec == 0 && source.nanosec == 0) {return !split_sensor_clock_;}
    if (!split_sensor_clock_) {return fresh(source, grid_timeout_);}
    // Both acquisition and odometry are in the FAST-LIO domain, not host time.
    return inRange((odom_stamp - rclcpp::Time(source, clock_->get_clock_type())).seconds(),
      -0.03, grid_timeout_);
  }

  void cycle()
  {
    State state;
    if (const char * why = currentState(state)) {noInput(why); return;}
    const GridPair * pair = nullptr;
    for (const auto & candidate : grid_pairs_) {
      const rclcpp::Time stamp(candidate.field->header.stamp, clock_->get_clock_type());
      if ((!last_grid_stamp_ || stamp >= *last_grid_stamp_) &&
        fresh(stamp, grid_timeout_) &&
        acquisition_fresh(candidate.field->info.map_load_time, state.stamp) &&
        std::chrono::duration<double>(Steady::now() - candidate.received).count() <= grid_timeout_)
      {
        pair = &candidate;
        last_grid_stamp_ = stamp;
        break;
      }
    }
    if (!pair) {noInput("missing, mismatched or stale ESDF/visibility pair"); return;}
    const auto & origin = pair->field->info.origin;
    tf2::Matrix3x3 axes;
    if (!matrix(origin.orientation, axes) || !inRange(axes[2][2], 1.0 - 1.e-8, 1.0 + 1.e-8) ||
      !inRange(origin.position.x, -1.e6, 1.e6) || !inRange(origin.position.y, -1.e6, 1.e6))
    {
      finish(false, "nonplanar or invalid ESDF origin");
      return;
    }
    const Grid grid{pair->field->info.width, pair->field->info.height,
      pair->field->info.resolution, {origin.position.x, origin.position.y},
      std::atan2(axes[1][0], axes[0][0]), pair->field->data, pair->visibility->data};
    const auto goal = handle_->get_goal();
    const Polygon actual = footprintAt(footprint_, state.pos, state.yaw);
    const double measured_speed = norm(state.measured);
    if (!planned_) {
      // Do not assume prior command ownership or accept an initial reverse/rotation in flight.
      if (measured_speed > 0.025 || std::abs(state.angular_rate) > 0.035) {
        noInput("waiting for stationary ownership handoff");
        return;
      }
      continuously_covered_ = actual;
      const auto limit = std::min(deadline_, Steady::now() + search_budget_);
      route_ = search(grid, actual, continuously_covered_, state.view, state.yaw,
        goal->target.x, angle_samples_, min_clearance_, cell_limit_,
        [limit]() {return Steady::now() >= limit;});
      if (!route_) {finish(false, std::string("no route: ") + blockName(route_.block)); return;}
      origin_ = state.pos;
      heading_ = state.yaw;
      planned_ = true;
      nav_msgs::msg::Path path;
      path.header.frame_id = local_frame_;
      path.header.stamp = state.stamp;
      const auto add_point = [&](Vec point) {
          geometry_msgs::msg::PoseStamped pose;
          pose.header = path.header;
          pose.pose.position.x = point.x;
          pose.pose.position.y = point.y;
          pose.pose.position.z = 0.10;
          pose.pose.orientation.z = std::sin(heading_ / 2.0);
          pose.pose.orientation.w = std::cos(heading_ / 2.0);
          path.poses.push_back(pose);
        };
      const Vec corner = origin_ + route_.direction * route_.distance;
      add_point(origin_);
      add_point(corner);
      if (route_.second_distance > 0.0) {
        add_point(corner + route_.second_direction * route_.second_distance);
      }
      route_pub_->publish(path);
      if (route_.second_distance > 0.0) {
        RCLCPP_INFO(logger_,
          "ESDF recovery route accepted: two segments %.1f deg/%.2f m and %.1f deg/%.2f m, score %.3f",
          route_.angle * 180.0 / pi, route_.distance, route_.second_angle * 180.0 / pi,
          route_.second_distance, route_.score);
      } else {
        RCLCPP_INFO(logger_, "ESDF recovery route accepted: %.1f deg, %.2f m, score %.3f",
          route_.angle * 180.0 / pi, route_.distance, route_.score);
      }
    } else {
      continuously_covered_ = intersection(std::move(continuously_covered_), actual);
    }

    const Vec direction = second_leg_ ? route_.second_direction : route_.direction;
    const double segment_length = second_leg_ ? route_.second_distance : route_.distance;
    const Vec displacement = state.pos - origin_;
    const double traveled = dot(displacement, direction);
    const double cross_track = dot(displacement, {-direction.y, direction.x});
    if (std::abs(std::remainder(state.yaw - heading_, 2.0 * pi)) > heading_tolerance_ ||
      std::abs(cross_track) > cross_track_tolerance_)
    {
      finish(false, "fixed heading or route tracking tolerance exceeded");
      return;
    }
    auto feedback = std::make_shared<Action::Feedback>();
    feedback->distance_traveled = static_cast<float>(completed_distance_ + std::max(0.0, traveled));
    handle_->publish_feedback(feedback);

    const bool at_corner = !second_leg_ && route_.second_distance > 0.0;
    const double remaining = segment_length - traveled;
    const bool at_goal = remaining <= (at_corner ? std::min(goal_tolerance_, 0.015) : goal_tolerance_);
    const Vec local_dir = rotate(direction, -state.yaw);
    if (!at_goal && (local_dir.x < -1.e-10 || !state.view.allows(direction))) {
      finish(false, "current route direction violates reverse/FoV gate");
      return;
    }
    const double pose_age = split_sensor_clock_ ?
      std::chrono::duration<double>(Steady::now() - state.received).count() :
      std::max(0.0, (clock_->now() - state.stamp).seconds());
    const double reaction = reaction_ + 1.0 / frequency_ + pose_age;
    // Solve v*reaction + v²/(2*decel) ≤ remaining, then apply action speed cap.
    const double speed = at_goal ? 0.0 : std::min<double>(goal->speed,
      std::sqrt(std::pow(deceleration_ * reaction, 2) + 2.0 * deceleration_ * remaining) -
      deceleration_ * reaction);
    if (Steady::now() >= deadline_) {finish(false, "deadline"); return;}
    if (!fresh(pair->field->header.stamp, grid_timeout_) ||
      std::chrono::duration<double>(Steady::now() - state.received).count() > odom_timeout_ ||
      (!split_sensor_clock_ && !fresh(state.stamp, odom_timeout_)))
    {
      finish(false, "input expired during computation");
      return;
    }
    if (at_goal && measured_speed <= 0.025 && std::abs(state.angular_rate) <= 0.035) {
      if (!at_corner) {finish(true, "requested displacement reached and robot stopped"); return;}
      // Require an actual coast-to-stop and revalidate the nominal second leg from the
      // reached corner. No diagonal blending and no angular motion at the join.
      const auto odom_stamp = state.stamp;
      if (!stopped_since_) {stopped_since_ = odom_stamp;}
      if ((odom_stamp - *stopped_since_).seconds() >= 1.0 / frequency_) {
        const Vec next_local = rotate(route_.second_direction, -state.yaw);
        const auto next = sweep(grid, actual, continuously_covered_,
          {{}, route_.second_direction * route_.second_distance}, 0.0, min_clearance_, cell_limit_);
        if (!next || next_local.x < -1.e-10 || !state.view.allows(route_.second_direction)) {
          finish(false, std::string("corner recheck: ") + blockName(next ? Block::NoDirection : next.block));
          return;
        }
        if (Steady::now() >= deadline_) {finish(false, "deadline"); return;}
        second_leg_ = true;
        completed_distance_ = traveled;
        origin_ = state.pos;
        RCLCPP_INFO(logger_, "ESDF recovery corner reached and stopped; second segment admitted");
      }
    } else {
      stopped_since_.reset();
    }
    Twist cmd;
    cmd.linear.x = std::max(0.0, local_dir.x * speed);
    cmd.linear.y = local_dir.y * speed;
    publish_command(cmd);
  }

  std::mutex mutex_;
  bool active_{false}, cancel_requested_{false}, planned_{false}, second_leg_{false};
  bool split_sensor_clock_{false};
  std::optional<rclcpp::Time> stopped_since_, last_state_stamp_, last_grid_stamp_, last_lease_stamp_;
  double completed_distance_{0.0};
  rclcpp::Logger logger_{rclcpp::get_logger("esdf_forward_recovery")};
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp_lifecycle::LifecyclePublisher<Twist>::SharedPtr pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::TwistStamped>::SharedPtr lease_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr route_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PolygonStamped>::SharedPtr footprint_pub_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<GridMsg>::SharedPtr field_sub_, visibility_sub_;
  rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
  std::deque<GridMsg::ConstSharedPtr> fields_, visibility_;
  struct GridPair
  {
    GridMsg::ConstSharedPtr field, visibility;
    Steady::time_point received;
  };
  std::deque<GridPair> grid_pairs_;
  std::deque<std::pair<Odom::ConstSharedPtr, Steady::time_point>> odometry_;
  std::shared_ptr<Handle> handle_;
  std::string base_frame_, local_frame_, sensor_frame_;
  Polygon footprint_, continuously_covered_;
  Vec origin_;
  Route route_;
  Steady::time_point start_, deadline_;
  Steady::duration search_budget_;
  double frequency_, half_angle_, grid_timeout_, odom_timeout_, max_goal_distance_, max_goal_speed_,
    max_goal_time_, deceleration_, reaction_, min_clearance_, goal_tolerance_, heading_tolerance_,
    cross_track_tolerance_, heading_;
  int angle_samples_;
  std::size_t cell_limit_;
};
}  // namespace esdf_forward_recovery

PLUGINLIB_EXPORT_CLASS(esdf_forward_recovery::ForwardRecovery, nav2_core::Behavior)
