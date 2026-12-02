// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "bw_interface/msg/timed_trajectory.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_filters/filter_values.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"

namespace bw_minco_navigation
{
namespace
{
using Node = rclcpp_lifecycle::LifecycleNode;
using SteadyClock = std::chrono::steady_clock;
using Seconds = std::chrono::duration<double>;
using Path = nav_msgs::msg::Path;
using Pose = geometry_msgs::msg::PoseStamped;
using Twist = geometry_msgs::msg::Twist;
using Command = geometry_msgs::msg::TwistStamped;
using Trajectory = bw_interface::msg::TimedTrajectory;
using Stamp = builtin_interfaces::msg::Time;
using Footprint = nav2_costmap_2d::Footprint;
using Costmap = nav2_costmap_2d::Costmap2D;
using nav2_core::PlannerException;  // Humble uses this for controller failures too.

constexpr std::int64_t ns_per_sec = 1000000000;
constexpr double geometry_epsilon = 1e-6;
constexpr double twist_epsilon = 1e-9;

// Read only during configure; definitions survive lifecycle cleanup/reconfigure.
template<typename T>
T parameter(const Node::SharedPtr & node, const std::string & key, T default_value)
{
  if (!node->has_parameter(key)) {
    node->declare_parameter(key, default_value);
  }
  return node->get_parameter(key).get_value<T>();
}

template<typename TimeOrDuration>
std::int64_t nanoseconds(const TimeOrDuration & t)
{
  return static_cast<std::int64_t>(t.sec) * ns_per_sec + t.nanosec;
}

bool validStamp(const Stamp & stamp)
{
  return stamp.sec >= 0 && stamp.nanosec < ns_per_sec && nanoseconds(stamp) > 0;
}

template<typename T>
bool finiteXYZ(const T & v)
{
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool positive(double value)
{
  return std::isfinite(value) && value > 0.0;
}

std::optional<tf2::Quaternion> normalized(const geometry_msgs::msg::Quaternion & q)
{
  const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
  if (!std::isfinite(norm) || norm < 1e-9) {
    return std::nullopt;
  }
  return tf2::Quaternion(q.x / norm, q.y / norm, q.z / norm, q.w / norm);
}

void setYaw(Pose & pose, double yaw)
{
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  pose.pose.orientation = tf2::toMsg(q);
}

Path normalizeSource(const Path & path)
{
  if (path.header.frame_id.empty() || path.poses.empty()) {
    throw PlannerException("MINCO requires a nonempty Path with a source frame");
  }
  Path source;
  source.header.frame_id = path.header.frame_id;
  source.poses.reserve(path.poses.size());
  for (const auto & pose : path.poses) {
    if ((!pose.header.frame_id.empty() && pose.header.frame_id != path.header.frame_id) ||
      !finiteXYZ(pose.pose.position))
    {
      throw PlannerException("MINCO Path has mixed frames or invalid positions");
    }
    source.poses.emplace_back();
    source.poses.back().pose.position = pose.pose.position;
  }
  // Guide intermediates use the outgoing planar tangent. The original goal orientation,
  // not the final segment tangent, is the endpoint contract with Nav2 and the worker.
  for (std::size_t j = source.poses.size() - 1; j > 0; --j) {
    const auto & a = source.poses[j - 1].pose.position;
    const auto & b = source.poses[j].pose.position;
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    if (std::hypot(dx, dy) > geometry_epsilon) {
      setYaw(source.poses[j - 1], std::atan2(dy, dx));
    } else if (j + 1 < source.poses.size()) {
      source.poses[j - 1].pose.orientation = source.poses[j].pose.orientation;
    } else {
      source.poses[j - 1].pose.orientation = path.poses.back().pose.orientation;
    }
  }
  const auto goal = normalized(path.poses.back().pose.orientation);
  if (!goal) {
    throw PlannerException("MINCO Path endpoint has an invalid goal quaternion");
  }
  source.poses.back().pose.orientation = tf2::toMsg(*goal);
  return source;
}

bool sameGeometry(const Path & a, const Path & b)
{
  if (a.header.frame_id != b.header.frame_id || a.poses.size() != b.poses.size() ||
    a.poses.empty())
  {
    return false;
  }
  const auto & q = a.poses.back().pose.orientation;
  const auto & r = b.poses.back().pose.orientation;
  return std::abs(q.x * r.x + q.y * r.y + q.z * r.z + q.w * r.w) >= 1.0 - 1e-12 &&
         std::equal(a.poses.begin(), a.poses.end(), b.poses.begin(), [](const auto & x, const auto & y) {
           const auto & a = x.pose.position;
           const auto & b = y.pose.position;
           return std::hypot(std::hypot(a.x - b.x, a.y - b.y), a.z - b.z) <= geometry_epsilon;
         });
}

bool validReference(const Trajectory & ref, const std::string & frame)
{
  if (!validStamp(ref.header.stamp) || ref.header.frame_id != frame || ref.points.size() < 2) {
    return false;
  }
  std::int64_t last = -1;
  for (const auto & p : ref.points) {
    const auto t = nanoseconds(p.time_from_start);
    if (p.time_from_start.sec < 0 || p.time_from_start.nanosec >= ns_per_sec || t <= last ||
      (last < 0 && t != 0) || !finiteXYZ(p.position) || !finiteXYZ(p.velocity) ||
      !finiteXYZ(p.acceleration) || !finiteXYZ(p.jerk))
    {
      return false;
    }
    last = t;
  }
  return true;
}

bool validCommand(const Twist & cmd, bool allow_reverse)
{
  return finiteXYZ(cmd.linear) && finiteXYZ(cmd.angular) &&
         (allow_reverse || cmd.linear.x >= 0.0) && std::abs(cmd.linear.y) <= twist_epsilon &&
         std::abs(cmd.linear.z) <= twist_epsilon && std::abs(cmd.angular.x) <= twist_epsilon &&
         std::abs(cmd.angular.y) <= twist_epsilon;
}

// A geometric (not schedule-time) check allows prealignment and terminal tracking.
bool nearReference(const Pose & pose, const Trajectory & ref, double max_distance)
{
  const auto & robot = pose.pose.position;
  for (std::size_t i = 1; i < ref.points.size(); ++i) {
    const auto & a = ref.points[i - 1].position;
    const auto & b = ref.points[i].position;
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double length = std::hypot(dx, dy);
    const double along = length > geometry_epsilon ? std::clamp(
      (robot.x - a.x) * (dx / length) + (robot.y - a.y) * (dy / length), 0.0, length) : 0.0;
    const double fraction = along > 0.0 ? along / length : 0.0;
    if (std::hypot(robot.x - a.x - fraction * dx, robot.y - a.y - fraction * dy) <= max_distance) {
      return true;
    }
  }
  return false;
}

bool footprintClear(
  Costmap & map, nav2_costmap_2d::FootprintCollisionChecker<Costmap *> & checker,
  const Footprint & footprint, double x, double y, double yaw)
{
  using namespace nav2_costmap_2d;  // Cost cell constants.
  unsigned int mx, my;
  if (!map.worldToMap(x, y, mx, my) || map.getCost(mx, my) >= INSCRIBED_INFLATED_OBSTACLE) {
    return false;
  }
  // Reject lethal/unknown on the shell, but not the inscribed buffer there: the oriented,
  // padded footprint already gives the physical boundary used in a narrow corridor.
  const auto shell_cost = checker.footprintCostAtPose(x, y, yaw, footprint);
  if (!(shell_cost >= FREE_SPACE && shell_cost < LETHAL_OBSTACLE)) {
    return false;
  }
  // The Humble footprint checker walks only the edges. Check lethal/unknown cells that
  // are fully inside too (an isolated obstacle may not intersect the shell).
  Footprint oriented;
  transformFootprint(x, y, yaw, footprint, oriented);
  unsigned int min_x = mx, max_x = mx, min_y = my, max_y = my;
  for (const auto & point : oriented) {
    if (!map.worldToMap(point.x, point.y, mx, my)) {
      return false;
    }
    min_x = std::min(min_x, mx);
    min_y = std::min(min_y, my);
    max_x = std::max(max_x, mx);
    max_y = std::max(max_y, my);
  }
  for (auto i = min_x; i <= max_x; ++i) {
    for (auto j = min_y; j <= max_y; ++j) {
      if (map.getCost(i, j) < LETHAL_OBSTACLE) {
        continue;
      }
      double cx, cy;
      map.mapToWorld(i, j, cx, cy);
      bool inside = false;
      for (std::size_t n = 0, m = oriented.size() - 1; n < oriented.size(); m = n++) {
        const auto & a = oriented[n];
        const auto & b = oriented[m];
        if ((a.y > cy) != (b.y > cy) && cx < (b.x - a.x) * (cy - a.y) / (b.y - a.y) + a.x) {
          inside = !inside;
        }
      }
      if (inside) {
        return false;
      }
    }
  }
  return true;
}

bool arcClear(
  Costmap & map, nav2_costmap_2d::FootprintCollisionChecker<Costmap *> & checker,
  const Footprint & footprint, const Pose & pose, double yaw, double radius,
  double vx, double wz, double horizon)
{
  // Limit travel of any body vertex between samples to half a map cell, including pure turns.
  const double intervals = std::ceil((std::abs(vx) + radius * std::abs(wz)) *
    horizon / (0.5 * map.getResolution()));
  if (!std::isfinite(intervals) || intervals > 1000.0) {
    return false;
  }
  const int steps = std::max(1, static_cast<int>(intervals));
  for (int i = 1; i <= steps; ++i) {
    const double t = horizon * i / steps;
    const double half_turn = 0.5 * wz * t;
    const double distance = vx * t *
      (std::abs(half_turn) < 1e-8 ? 1.0 : std::sin(half_turn) / half_turn);
    const double x = pose.pose.position.x + distance * std::cos(yaw + half_turn);
    const double y = pose.pose.position.y + distance * std::sin(yaw + half_turn);
    if (!footprintClear(map, checker, footprint, x, y, yaw + 2.0 * half_turn)) {
      return false;
    }
  }
  return true;
}

struct Inbox
{
  std::mutex mutex;
  bool active{false};
  Stamp token{};
  SteadyClock::time_point armed_at{};
  std::int64_t armed_ros_ns{0};
  SteadyClock::time_point command_received_at{};
  Trajectory::ConstSharedPtr reference;
  std::optional<Twist> command;
  const char * failure{nullptr};
  double speed_limit{nav2_costmap_2d::NO_SPEED_LIMIT};
  bool percentage{false};
};

void resetReplies(Inbox & inbox)
{
  inbox.token = Stamp{};
  inbox.reference.reset();
  inbox.command.reset();
  inbox.failure = nullptr;
}
}  // namespace

class MincoController : public nav2_core::Controller
{
public:
  void configure(
    const Node::WeakPtr & parent, std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    const auto node = parent.lock();
    if (!node || !tf || !costmap_ros || !costmap_ros->getCostmap()) {
      throw PlannerException("MINCO controller requires a parent node, TF and local costmap");
    }
    const auto prefix = name + ".";
    pending_timeout_ = Seconds(parameter(node, prefix + "pending_timeout", 3.0));
    command_timeout_ = Seconds(parameter(node, prefix + "command_timeout", 0.30));
    rearm_timeout_ = Seconds(parameter(node, prefix + "rearm_timeout", 0.40));
    transform_timeout_ = parameter(node, prefix + "transform_timeout", 0.10);
    pose_timeout_ = Seconds(parameter(node, prefix + "pose_timeout", 0.30));
    collision_horizon_ = parameter(node, prefix + "collision_horizon", 0.60);
    max_tracking_error_ = parameter(node, prefix + "max_tracking_error", 0.35);
    max_linear_speed_ = parameter(node, prefix + "max_linear_speed", 0.20);
    max_angular_speed_ = parameter(node, prefix + "max_angular_speed", 0.55);
    const bool allow_reverse = parameter(node, prefix + "allow_reverse", false);
    if (!positive(pending_timeout_.count()) || !positive(command_timeout_.count()) ||
      !positive(rearm_timeout_.count()) || !positive(transform_timeout_) ||
      !positive(pose_timeout_.count()) || !positive(collision_horizon_) ||
      !positive(max_tracking_error_) || !positive(max_linear_speed_) || !positive(max_angular_speed_))
    {
      throw PlannerException("MINCO controller timeouts, horizon, tracking error and speed caps must be finite and positive");
    }
    costmap_ros_ = std::move(costmap_ros);
    tf_ = std::move(tf);
    frame_ = costmap_ros_->getGlobalFrameID();
    base_frame_ = costmap_ros_->getBaseFrameID();
    clock_ = node->get_clock();
    if (frame_.empty() || base_frame_.empty()) {
      throw PlannerException("MINCO controller requires valid local costmap frames");
    }
    const auto inbox = std::make_shared<Inbox>();
    inbox_ = inbox;
    guide_pub_ = node->create_publisher<Path>("minco_guide", rclcpp::QoS(1).reliable().transient_local());
    // Use a volatile reader: accept transient-local writers without replaying old references.
    reference_sub_ = node->create_subscription<Trajectory>(
      "minco_reference", rclcpp::QoS(1).reliable().durability_volatile(),
      [inbox, frame = frame_, pending_timeout = pending_timeout_](Trajectory::ConstSharedPtr ref) {
        const auto received_at = SteadyClock::now();
        std::lock_guard<std::mutex> lock(inbox->mutex);
        if (!inbox->active || !validStamp(inbox->token) || inbox->failure ||
          ref->trajectory_id != static_cast<std::uint32_t>(nanoseconds(inbox->token)) ||
          received_at < inbox->armed_at)
        {
          return;
        }
        if (ref->stop || !validReference(*ref, frame)) {
          inbox->reference.reset();
          inbox->command.reset();
          inbox->failure = ref->stop ? "MINCO worker requested stop" : "MINCO reference invalid";
          return;
        }
        if (!inbox->reference) {
          if (received_at - inbox->armed_at >= pending_timeout) {
            inbox->failure = "MINCO reference arrived after the pending deadline";
            return;
          }
          // Start epoch is actual ROS time, distinct from the guide token. A scheduled
          // start predating this arm cannot introduce a new reference for it.
          if (nanoseconds(ref->header.stamp) < inbox->armed_ros_ns) {
            return;
          }
          inbox->reference = std::move(ref);
        }
      });
    command_sub_ = node->create_subscription<Command>(
      "minco_command", rclcpp::QoS(1).best_effort().durability_volatile(),
      [inbox, frame = base_frame_, allow_reverse, pending_timeout = pending_timeout_,
        command_timeout = command_timeout_](const Command::ConstSharedPtr msg) {
        const auto received_at = SteadyClock::now();
        std::lock_guard<std::mutex> lock(inbox->mutex);
        if (!inbox->active || !inbox->reference || inbox->failure ||
          msg->header.stamp != inbox->token || received_at < inbox->armed_at)
        {
          return;
        }
        if (msg->header.frame_id != frame || !validCommand(msg->twist, allow_reverse)) {
          inbox->failure = "MINCO worker command has an invalid frame, velocity or direction";
          inbox->command.reset();
          return;
        }
        if (!inbox->command && received_at - inbox->armed_at >= pending_timeout) {
          inbox->failure = "MINCO command arrived after the pending deadline";
          return;
        }
        if (inbox->command && received_at - inbox->command_received_at > command_timeout) {
          inbox->failure = "MINCO worker command stream went stale";
          inbox->command.reset();
          return;
        }
        inbox->command = msg->twist;
        inbox->command_received_at = received_at;
      });
  }

  void activate() override
  {
    std::lock_guard<std::mutex> lock(inbox_->mutex);
    resetPlan();
    guide_pub_->on_activate();
    inbox_->active = true;
  }

  void deactivate() override
  {
    std::lock_guard<std::mutex> lock(inbox_->mutex);
    inbox_->active = false;
    resetPlan();
    guide_pub_->on_deactivate();
  }

  void cleanup() override
  {
    if (inbox_ && guide_pub_) {
      deactivate();
    }
    reference_sub_.reset();
    command_sub_.reset();
    guide_pub_.reset();
    inbox_.reset();
    tf_.reset();
    costmap_ros_.reset();
    clock_.reset();
  }

  void setPlan(const Path & path) override
  {
    std::lock_guard<std::mutex> lock(inbox_->mutex);
    if (!inbox_->active) {
      throw PlannerException("MINCO controller is inactive");
    }
    try {
      auto source = normalizeSource(path);
      const auto now = SteadyClock::now();
      if (!sameGeometry(source, source_) || needsRearm(now)) {
        armPlan(std::move(source));
        last_compute_.reset();
      }
    } catch (...) {
      resetPlan();
      throw;
    }
  }

  Command computeVelocityCommands(const Pose & pose, const Twist &, nav2_core::GoalChecker *) override
  {
    const auto now = SteadyClock::now();
    const auto ros_now = clock_->now();
    Command output;
    output.header.frame_id = base_frame_;
    output.header.stamp = ros_now;
    std::unique_lock<std::mutex> lock(inbox_->mutex);
    if (!inbox_->active || source_.poses.empty()) {
      throw PlannerException("MINCO controller has no active guide plan");
    }
    // Humble Controller has no cancellation hook. A compute gap covers cancellation or
    // switching to another controller, even when the new action supplies identical geometry.
    if (needsRearm(now)) {
      armPlan(source_);
    }
    last_compute_ = now;
    if (inbox_->failure) {
      throw PlannerException(inbox_->failure);
    }
    const auto pose_stamp = nanoseconds(pose.header.stamp);
    const auto q = normalized(pose.pose.orientation);
    if (pose.header.frame_id != frame_ || !validStamp(pose.header.stamp) || !q ||
      !finiteXYZ(pose.pose.position) || (last_pose_stamp_ && pose_stamp < *last_pose_stamp_))
    {
      throw PlannerException("MINCO robot pose has invalid or regressing local-frame TF");
    }
    // FAST-LIO may stamp TF in the LiDAR clock epoch. Require a fresh advancement
    // after each arm and measure the time since advancement with the steady clock.
    if (!last_pose_stamp_ || pose_stamp > *last_pose_stamp_) {
      pose_ready_ = last_pose_stamp_.has_value();
      last_pose_stamp_ = pose_stamp;
      pose_advanced_at_ = now;
    }
    if (now - pose_advanced_at_ > pose_timeout_) {
      throw PlannerException("MINCO local-frame robot TF stopped advancing");
    }
    if (!pose_ready_ || !inbox_->reference || !inbox_->command ||
      ros_now.nanoseconds() < nanoseconds(inbox_->reference->header.stamp))
    {
      if (now - inbox_->armed_at >= pending_timeout_) {
        inbox_->failure = "Timed out waiting for a matching MINCO reference and command";
        throw PlannerException(inbox_->failure);
      }
      return output;
    }
    if (now - inbox_->command_received_at > command_timeout_) {
      inbox_->failure = "MINCO worker command stream went stale";
      throw PlannerException(inbox_->failure);
    }
    if (!nearReference(pose, *inbox_->reference, max_tracking_error_)) {
      throw PlannerException("MINCO robot is too far from the accepted reference geometry");
    }
    const double vx = inbox_->command->linear.x;
    const double wz = inbox_->command->angular.z;
    double linear_cap = max_linear_speed_;
    double angular_cap = max_angular_speed_;
    if (inbox_->speed_limit != nav2_costmap_2d::NO_SPEED_LIMIT) {
      if (inbox_->percentage) {
        const double ratio = inbox_->speed_limit / 100.0;
        linear_cap *= ratio;
        angular_cap *= ratio;
      } else {
        linear_cap = std::min(linear_cap, inbox_->speed_limit);
      }
    }
    // Scale both axes together to preserve commanded curvature while enforcing both caps.
    double scale = 1.0;
    if (std::abs(vx) > linear_cap) {
      scale = std::min(scale, linear_cap / std::abs(vx));
    }
    if (std::abs(wz) > angular_cap) {
      scale = std::min(scale, angular_cap / std::abs(wz));
    }
    output.twist.linear.x = vx * scale;
    output.twist.angular.z = wz * scale;
    checkCollision(pose, tf2::getYaw(*q), output.twist);
    return output;  // Velocity reaches the robot only through ControllerServer.
  }

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override
  {
    std::lock_guard<std::mutex> lock(inbox_->mutex);
    if (!std::isfinite(speed_limit) || speed_limit < 0.0) {
      return;
    }
    inbox_->speed_limit = percentage ? std::min(speed_limit, 100.0) : speed_limit;
    inbox_->percentage = percentage;
  }

private:
  // All plan state is accessed with inbox_->mutex held.
  bool needsRearm(SteadyClock::time_point now) const
  {
    return last_compute_ && now - *last_compute_ > rearm_timeout_;
  }

  void resetPlan()
  {
    resetReplies(*inbox_);
    source_ = Path{};
    last_compute_.reset();
  }

  void armPlan(Path source)
  {
    resetReplies(*inbox_);
    last_pose_stamp_.reset();
    pose_ready_ = false;
    Path guide = source;
    if (source.header.frame_id != frame_) {
      try {
        // TimePointZero resolves one latest common TF snapshot for the whole path.
        const auto transform = tf_->lookupTransform(
          frame_, source.header.frame_id, tf2::TimePointZero, tf2::durationFromSec(transform_timeout_));
        for (auto & pose : guide.poses) {
          Pose transformed;
          tf2::doTransform(pose, transformed, transform);
          pose = std::move(transformed);
        }
      } catch (const tf2::TransformException & error) {
        throw PlannerException(std::string("MINCO guide TF unavailable: ") + error.what());
      }
    }
    for (auto & pose : guide.poses) {
      const auto q = normalized(pose.pose.orientation);
      if (!q || !finiteXYZ(pose.pose.position)) {
        throw PlannerException("MINCO guide transform produced an invalid pose");
      }
      pose.pose.position.z = 0.0;
      setYaw(pose, tf2::getYaw(*q));
    }
    constexpr auto max_stamp = (static_cast<std::int64_t>(
      std::numeric_limits<std::int32_t>::max()) + 1) * ns_per_sec - 1;
    const auto ros_now = clock_->now().nanoseconds();
    auto token = std::max(ros_now, last_token_ + 1);
    // Also avoid a zero reference ID when the low word wraps.
    if (static_cast<std::uint32_t>(token) == 0) {
      ++token;
    }
    if (token > max_stamp) {
      throw PlannerException("MINCO guide token exceeds the ROS time message range");
    }
    last_token_ = token;
    guide.header.frame_id = frame_;
    guide.header.stamp.sec = static_cast<std::int32_t>(token / ns_per_sec);
    guide.header.stamp.nanosec = static_cast<std::uint32_t>(token % ns_per_sec);
    for (auto & pose : guide.poses) {
      pose.header = guide.header;
    }
    source_ = std::move(source);
    inbox_->token = guide.header.stamp;
    inbox_->armed_ros_ns = ros_now;
    inbox_->armed_at = SteadyClock::now();
    guide_pub_->publish(guide);
  }

  void checkCollision(const Pose & pose, double yaw, const Twist & command) const
  {
    auto * costmap = costmap_ros_->getCostmap();
    std::unique_lock<Costmap::mutex_t> lock(*costmap->getMutex(), std::try_to_lock);
    if (!lock.owns_lock() || !costmap_ros_->isCurrent()) {
      throw PlannerException("MINCO local costmap is unavailable or stale");
    }
    const auto footprint = costmap_ros_->getRobotFootprint();
    double radius = 0.0;
    for (const auto & point : footprint) {
      if (!finiteXYZ(point)) {
        throw PlannerException("MINCO local costmap footprint has an invalid point");
      }
      radius = std::max(radius, std::hypot(point.x, point.y));
    }
    if (footprint.size() < 3 || !positive(radius) || !positive(costmap->getResolution())) {
      throw PlannerException("MINCO local costmap footprint or resolution is invalid");
    }
    nav2_costmap_2d::FootprintCollisionChecker<Costmap *> checker(costmap);
    const auto & p = pose.pose.position;
    if (!footprintClear(*costmap, checker, footprint, p.x, p.y, yaw) ||
      ((command.linear.x != 0.0 || command.angular.z != 0.0) &&
      !arcClear(*costmap, checker, footprint, pose, yaw, radius, command.linear.x,
      command.angular.z, collision_horizon_)))
    {
      throw PlannerException("MINCO footprint collision or local costmap boundary on command arc");
    }
  }

  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::shared_ptr<Inbox> inbox_;
  rclcpp_lifecycle::LifecyclePublisher<Path>::SharedPtr guide_pub_;
  rclcpp::Subscription<Trajectory>::SharedPtr reference_sub_;
  rclcpp::Subscription<Command>::SharedPtr command_sub_;
  std::string frame_;
  std::string base_frame_;
  Path source_;
  std::optional<SteadyClock::time_point> last_compute_;
  std::optional<std::int64_t> last_pose_stamp_;
  SteadyClock::time_point pose_advanced_at_{};
  bool pose_ready_{false};
  std::int64_t last_token_{0};  // Preserve monotonicity across deactivate/configure.
  Seconds pending_timeout_;
  Seconds command_timeout_;
  Seconds rearm_timeout_;
  Seconds pose_timeout_;
  double transform_timeout_{};
  double collision_horizon_{};
  double max_tracking_error_{};
  double max_linear_speed_{};
  double max_angular_speed_{};
};
}  // namespace bw_minco_navigation

PLUGINLIB_EXPORT_CLASS(bw_minco_navigation::MincoController, nav2_core::Controller)
