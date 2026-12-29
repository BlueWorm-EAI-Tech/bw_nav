// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <future>
#include <thread>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "differential_mpc.hpp"
#include "esdf_grid.hpp"
#include "minco_trajectory.hpp"
#include "pose_smoother.hpp"
#include "terminal_control.hpp"
#include "builtin_interfaces/msg/time.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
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
constexpr double pi = 3.14159265358979323846;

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
  if (path.header.frame_id.empty() || path.poses.empty() || path.poses.size() > 12000) {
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
  source.poses.back().header = path.poses.back().header;
  source.poses.back().header.frame_id = path.header.frame_id;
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
  double vx, double vy, double wz, double horizon)
{
  // Limit travel of any body vertex between samples to half a map cell, including pure turns.
  const double intervals = std::ceil((std::hypot(vx, vy) + radius * std::abs(wz)) *
    horizon / (0.5 * map.getResolution()));
  if (!std::isfinite(intervals) || intervals > 1000.0) {
    return false;
  }
  const int steps = std::max(1, static_cast<int>(intervals));
  const Pose2 initial(pose.pose.position.x, pose.pose.position.y, yaw);
  const Eigen::Vector3d twist(vx, vy, wz);
  for (int i = 1; i <= steps; ++i) {
    const auto next = integrateBodyTwist(initial, twist, horizon * i / steps);
    if (!footprintClear(map, checker, footprint, next.x(), next.y(), next.z())) {
      return false;
    }
  }
  return true;
}

double wrap(double angle)
{
  return std::remainder(angle, 2.0 * pi);
}

void fillXYZ(geometry_msgs::msg::Vector3 & out, const Eigen::Vector2d & v)
{
  out.x = v.x();
  out.y = v.y();
}

struct PlanResult
{
  std::optional<MincoTrajectory> trajectory;
  double fit_ms{};
  std::size_t next_waypoint{};
  std::int64_t field_evaluation{};
  std::string failure;
  bool partial{};
};

struct HandoffResult
{
  std::optional<MincoTrajectory> trajectory;
  // Time on the pre-fitted lead-in that corresponds to the handoff pose.
  double start_time{};
  double fit_ms{};
  std::size_t next_waypoint{};
  std::int64_t field_evaluation{};
  bool partial{};
  std::string failure;
};

// Return the first guide vertex after the projection of p on the already
// traversed part of the guide.  The prefix fit only covered guide vertices up
// to index next_waypoint_-1; the projected handoff point lies on one of those
// segments, so the continuation must start with the following vertex.
std::pair<std::size_t, double> nearestGuideSuffix(
  const Path & guide, const Eigen::Vector2d & p, std::size_t max_segment)
{
  const std::size_t count = guide.poses.size();
  if (count < 2) {
    return {count, std::numeric_limits<double>::infinity()};
  }
  max_segment = std::min(max_segment, count - 2);
  std::size_t best = 0;
  double best_distance = std::numeric_limits<double>::infinity();
  for (std::size_t j = 0; j <= max_segment; ++j) {
    const auto & a = guide.poses[j].pose.position;
    const auto & b = guide.poses[j + 1].pose.position;
    const Eigen::Vector2d a2(a.x, a.y);
    const Eigen::Vector2d b2(b.x, b.y);
    const Eigen::Vector2d chord = b2 - a2;
    const double squared = chord.squaredNorm();
    const double u = squared > 1e-12 ?
      std::clamp((p - a2).dot(chord) / squared, 0.0, 1.0) : 0.0;
    const double distance = (p - (a2 + u * chord)).norm();
    if (distance < best_distance) {
      best_distance = distance;
      best = j;
    }
  }
  return {best + 1, best_distance};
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
      throw PlannerException("MINCO requires Nav2 TF and local costmap");
    }
    const auto prefix = name + ".";
    pending_timeout_ = parameter(node, prefix + "pending_timeout", 3.0);
    rearm_timeout_ = parameter(node, prefix + "rearm_timeout", 0.40);
    pose_timeout_ = parameter(node, prefix + "pose_timeout", 0.30);
    smooth_pose_ = parameter(node, prefix + "smooth_pose", false);
    pose_smoother_.reset();
    transform_timeout_ = parameter(node, prefix + "transform_timeout", 0.10);
    collision_horizon_ = parameter(node, prefix + "collision_horizon", 0.60);
    tracking_limit_ = parameter(node, prefix + "max_tracking_error", 0.35);
    vmax_ = parameter(node, prefix + "max_linear_speed", 0.20);
    wmax_ = parameter(node, prefix + "max_angular_speed", 0.55);
    amax_ = parameter(node, prefix + "max_linear_accel", 0.45);
    awmax_ = parameter(node, prefix + "max_angular_accel", 1.0);
    dock_speed_ = parameter(node, prefix + "terminal_speed", 0.10);
    dock_timeout_ = parameter(node, prefix + "terminal_timeout", 15.0);
    dock_radius_ = parameter(node, prefix + "terminal_radius", TerminalControl::radius_m);
    // Legacy configurations can specify a single radius smaller than 0.20 m.
    dock_enter_radius_ = parameter(
      node, prefix + "terminal_enter_radius", std::min(0.20, dock_radius_));
    if (dock_radius_ > TerminalControl::radius_m) {
      throw PlannerException("MINCO terminal_radius cannot exceed 0.40 m");
    }
    if (dock_enter_radius_ > dock_radius_) {
      throw PlannerException("MINCO terminal_enter_radius cannot exceed terminal_radius");
    }
    frequency_ = parameter(node, "controller_frequency", 10.0);
    for (const auto x : {pending_timeout_, rearm_timeout_, pose_timeout_, transform_timeout_,
      collision_horizon_, tracking_limit_, vmax_, wmax_, amax_, awmax_, dock_speed_,
      dock_timeout_, dock_radius_, dock_enter_radius_, frequency_})
    {
      if (!positive(x)) {
        throw PlannerException("MINCO limits and timeouts must be positive finite numbers");
      }
    }
    dt_ = 1.0 / frequency_;
    mpc_ = std::make_unique<DifferentialMpc>(dt_, horizon_, vmax_, wmax_, amax_, awmax_);
    node_ = parent;
    clock_ = node->get_clock();
    logger_ = node->get_logger();
    tf_ = std::move(tf);
    costmap_ros_ = std::move(costmap_ros);
    frame_ = costmap_ros_->getGlobalFrameID();
    base_ = costmap_ros_->getBaseFrameID();
    if (frame_.empty() || base_.empty()) {
      throw PlannerException("MINCO requires local costmap frames");
    }
    if (parameter(node, prefix + "esdf_enabled", false)) {
      const auto timeout = parameter(node, prefix + "esdf_timeout", 0.50);
      esdf_penalty_.margin = parameter(node, prefix + "esdf_margin", 0.30);
      esdf_penalty_.weight = parameter(node, prefix + "esdf_weight", 20.0);
      esdf_penalty_.min_clearance = parameter(node, prefix + "esdf_min_clearance", 0.20);
      if (frame_ != "camera_init" || !(timeout >= 0.05 && timeout <= 5.0) ||
        !(esdf_penalty_.margin > 0.0 && esdf_penalty_.margin <= 1.0) ||
        !(esdf_penalty_.weight > 0.0 && esdf_penalty_.weight <= 1000.0) ||
        !(esdf_penalty_.min_clearance >= 0.0 && esdf_penalty_.min_clearance < 1.0))
      {
        throw PlannerException("MINCO ESDF requires camera_init and valid timeout, margin, weight and clearance");
      }
      esdf_timeout_ns_ = static_cast<std::int64_t>(timeout * ns_per_sec);
      esdf_ = std::make_shared<EsdfInput>();
      field_sub_ = node->create_subscription<EsdfGrid::Grid>(
        "/esdf_work/field", rclcpp::QoS(5).reliable(),
        [input = esdf_, clock = clock_](EsdfGrid::Grid::ConstSharedPtr msg) {
          const auto now = clock->now().nanoseconds();
          input->pushGrid(std::move(msg), SteadyClock::now(), now);
        });
    }
    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    guide_pub_ = node->create_publisher<Path>("minco_guide", latched);
    reference_pub_ = node->create_publisher<Trajectory>("minco_reference", latched);
    command_pub_ = node->create_publisher<Command>("minco_command", rclcpp::QoS(5));
    diagnostics_pub_ = node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "minco_controller_diagnostics", rclcpp::QoS(10));
  }

  void activate() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    guide_pub_->on_activate();
    reference_pub_->on_activate();
    command_pub_->on_activate();
    diagnostics_pub_->on_activate();
    active_ = true;
  }

  void deactivate() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    active_ = false;
    source_ = Path{};
    ++generation_;
    trajectory_.reset();
    debug_reference_.reset();
    previous_.setZero();
    last_compute_.reset();
    guide_pub_->on_deactivate();
    reference_pub_->on_deactivate();
    command_pub_->on_deactivate();
    diagnostics_pub_->on_deactivate();
  }

  void cleanup() override
  {
    if (active_) {
      deactivate();
    }
    if (future_.valid()) {
      future_.wait();
      future_ = {};
    }
    if (handoff_future_.valid()) {
      handoff_future_.wait();
      handoff_future_ = {};
    }
    field_sub_.reset();
    esdf_.reset();
    guide_pub_.reset();
    reference_pub_.reset();
    command_pub_.reset();
    diagnostics_pub_.reset();
    mpc_.reset();
    tf_.reset();
    costmap_ros_.reset();
    clock_.reset();
  }

  void setPlan(const Path & path) override
  {
    auto normalized_plan = normalizeSource(path);
    std::lock_guard<std::mutex> lock(mutex_);
    if (!active_) {
      throw PlannerException("MINCO controller inactive");
    }
    if (!sameGeometry(normalized_plan, source_) || phase_ == Phase::failed ||
      needsRearm(SteadyClock::now()) || finished_)
    {
      arm(std::move(normalized_plan));
      last_compute_.reset();
    } else {
      // Nav2 updates its endpoint even if the path geometry did not change.
      // Refresh the stamp without resetting the fitted trajectory.
      source_.poses.back().header = normalized_plan.poses.back().header;
    }
  }

  Command computeVelocityCommands(
    const Pose & pose, const Twist & velocity, nav2_core::GoalChecker * goal_checker) override
  {
    const auto tick_start = SteadyClock::now();
    const auto ros_now = clock_->now();
    std::lock_guard<std::mutex> lock(mutex_);
    if (!active_ || source_.poses.empty()) {
      throw PlannerException("MINCO has no active Nav2 path");
    }
    if (needsRearm(tick_start)) {
      arm(source_);
    }
    const double tick = last_compute_ ? Seconds(tick_start - *last_compute_).count() : dt_;
    last_compute_ = tick_start;
    Command output;
    output.header.frame_id = base_;
    output.header.stamp = ros_now;
    if (phase_ == Phase::failed) {
      throw PlannerException(failure_);
    }
    const auto stamp = nanoseconds(pose.header.stamp);
    const auto q = normalized(pose.pose.orientation);
    if (pose.header.frame_id != frame_ || !validStamp(pose.header.stamp) || !q ||
      !finiteXYZ(pose.pose.position) || (pose_stamp_ && stamp < *pose_stamp_))
    {
      reject("invalid or regressing local-frame robot TF");
    }
    if (!pose_stamp_ || stamp > *pose_stamp_) {
      pose_ready_ = pose_stamp_.has_value();
      pose_stamp_ = stamp;
      pose_advanced_ = tick_start;
    }
    if (Seconds(tick_start - pose_advanced_).count() > pose_timeout_) {
      reject("local-frame robot TF stopped advancing");
    }
    const Pose2 raw_state(pose.pose.position.x, pose.pose.position.y, tf2::getYaw(*q));
    const Pose2 state = smooth_pose_ ? pose_smoother_.update(raw_state, stamp) : raw_state;
    pose_filter_xy_m_ = (state.head<2>() - raw_state.head<2>()).norm();
    pose_filter_yaw_rad_ = wrap(state.z() - raw_state.z());
    if (phase_ == Phase::wait) {
      const auto field = freshEsdf();
      if (pose_ready_ && (!esdf_ || field)) {
        pollFit(raw_state, field);
      }
      if (phase_ == Phase::wait) {
        const char * reason = !pose_ready_ ? "waiting_for_advancing_tf" :
          esdf_ && !field ? "esdf_missing_or_stale" :
          fit_failure_.empty() ? "planning" : fit_failure_.c_str();
        if (Seconds(tick_start - armed_).count() > pending_timeout_) {
          reject(std::string("planning deadline exceeded: ") + reason);
        }
        diagnose(ros_now, tick_start, reason, 0., 0., 0., velocity, output.twist);
        return output;
      }
    }
    if (phase_ == Phase::track) {
      pollHandoff(tick_start);
    }
    const double xy_tol = positionTolerance(goal_checker);
    // Track the original coherent local-frame trajectory. Use Nav2's stamped
    // path endpoint for entry and terminal feedback, not the fit-time snapshot.
    const Pose2 goal = goalForChecker();
    const Eigen::Vector2d error = goal.head<2>() - raw_state.head<2>();
    const double distance = error.norm();
    const double yaw_error = wrap(goal.z() - raw_state.z());
    const double yaw_tol = yawTolerance();
    const double c = std::cos(raw_state.z()), sn = std::sin(raw_state.z());
    error_body_ = Eigen::Vector2d(c * error.x() + sn * error.y(), -sn * error.x() + c * error.y());
    if (phase_ != Phase::dock && !partial_ && distance <= dock_enter_radius_) {
      beginDock();
    }
    if (phase_ != Phase::dock && debug_reference_ &&
      !nearReference(pose, *debug_reference_, tracking_limit_))
    {
      reject("robot off reference geometry");
    }
    double linear_cap = phase_ == Phase::dock ? std::min({dock_speed_, vmax_, 0.10}) : vmax_;
    double angular_cap = phase_ == Phase::dock ? std::min(wmax_, 0.30) : wmax_;
    if (speed_limit_ != nav2_costmap_2d::NO_SPEED_LIMIT) {
      if (percentage_) {
        linear_cap *= speed_limit_ / 100.0;
        angular_cap *= speed_limit_ / 100.0;
      } else {
        linear_cap = std::min(linear_cap, speed_limit_);
      }
    }
    const bool reached = phase_ == Phase::dock && distance <= xy_tol &&
      std::abs(yaw_error) <= yaw_tol;
    double next_progress = progress_;
    bool prefix_end = false;
    Eigen::Vector3d candidate = Eigen::Vector3d::Zero();
    bool braking = false;
    try {
      if (phase_ == Phase::align) {
        const double e = wrap(trajectory_->heading(0., state.z()) - state.z());
        if (std::abs(e) <= 0.20) {
          phase_ = Phase::track;
        } else {
          candidate.z() = std::clamp(1.5 * e, -wmax_, wmax_);
        }
      }
      if (phase_ == Phase::track) {
        if (!handoff_future_.valid() && partial_) {
          const auto handoff_field = freshEsdf();
          if (handoff_field) {
            scheduleHandoff(handoff_field);
          }
        }
        const auto s = trajectory_->sample(progress_);
        const double theta = trajectory_->heading(progress_, state.z());
        const Eigen::Vector2d direction(std::cos(theta), std::sin(theta));
        const Eigen::Vector2d e = state.head<2>() - s.position;
        if ((raw_state.head<2>() - s.position).norm() > tracking_limit_) {
          reject("time-reference error exceeds tracking limit");
        }
        // Pace the reference to measured progress. This avoids running the time
        // reference ahead after a guarded pause or when the physical base lags.
        const double pace = std::clamp(1.0 + 3.0 * e.dot(direction), 0.55, 1.25);
        next_progress = std::min(trajectory_->duration(), progress_ + dt_ * pace);
        MpcReference reference(horizon_ + 1, 5);
        double heading = state.z();
        for (int i = 0; i <= horizon_; ++i) {
          const double t = progress_ + i * dt_ * pace;
          const auto s = trajectory_->sample(t);
          heading += wrap(trajectory_->heading(t, heading) - heading);
          const double v = t < trajectory_->duration() ? s.velocity.norm() : 0.;
          const double w = v > 0.002 ?
            (s.velocity.x() * s.acceleration.y() - s.velocity.y() * s.acceleration.x()) / (v * v) : 0.;
          reference.row(i) << s.position.x(), s.position.y(), heading,
            std::min(v * pace, vmax_), std::clamp(w * pace, -wmax_, wmax_);
        }
        if (progress_ >= trajectory_->duration() && partial_) {
          prefix_end = true;
          braking = true;
        } else {
          // Until dock entry, an exhausted trajectory must still trigger a replan.
          if (progress_ >= trajectory_->duration() && distance > dock_enter_radius_) {
            reject("trajectory ended outside terminal entry radius; replan required");
          }
          const Control2 u = mpc_->solve(state, reference, Control2(previous_.x(), previous_.z()));
          candidate.x() = u.x();
          candidate.z() = u.y();
        }
      } else if (phase_ == Phase::dock) {
        if (distance > dock_radius_) {
          reject("robot outside terminal radius; differential replan required");
        }
        if (dock_elapsed_ > dock_timeout_) {
          reject("terminal correction timed out");
        }
        // Stop the approach before changing the steering objective. An invalid
        // velocity estimate is not proof that the approach has stopped.
        if (dock_entry_braking_) {
          braking = !std::isfinite(velocity.linear.x) || !std::isfinite(velocity.linear.y) ||
            std::hypot(velocity.linear.x, velocity.linear.y) > 0.04 ||
            previous_.head<2>().norm() > 0.01;
          dock_entry_braking_ = braking;
        }
        if (!braking) {
          // In addition to the heading error gate, wait for the measured turn
          // to settle before releasing translation at a mode transition.
          const bool yaw_moving = !std::isfinite(velocity.angular.z) ||
            std::abs(velocity.angular.z) > 0.08;
          candidate = terminal_control_.step(raw_state, state, goal, xy_tol, yaw_tol, dt_,
            linear_cap, angular_cap, !yaw_moving);
        }
      }
    } catch (const PlannerException &) {
      throw;
    } catch (const std::exception & e) {
      reject(std::string("numerical controller failed: ") + e.what());
    }
    if (!candidate.allFinite()) {
      reject("nonfinite command");
    }
    const Eigen::Vector3d delta(amax_ * dt_, amax_ * dt_, awmax_ * dt_);
    candidate = candidate.cwiseMax(previous_ - delta).cwiseMin(previous_ + delta);
    if (braking) {
      candidate.setZero();
    } else if (phase_ == Phase::dock && terminal_control_.aligning()) {
      // Never carry a lateral or forward command into a heading-only phase.
      candidate.head<2>().setZero();
    }
    if (reached) {
      candidate.setZero();
    }
    const double planar_speed = candidate.head<2>().norm();
    const double scale = std::min({1.0,
      planar_speed > linear_cap ? linear_cap / planar_speed : 1.0,
      std::abs(candidate.z()) > angular_cap ? angular_cap / std::abs(candidate.z()) : 1.0});
    candidate *= scale;
    output.twist.linear.x = candidate.x();
    output.twist.linear.y = candidate.y();
    output.twist.angular.z = candidate.z();
    const auto guard_start = SteadyClock::now();
    const char * guard = checkCollision(pose, raw_state.z(), output.twist);
    // Revalidate the remaining reference periodically, not the issued velocity's
    // projected center arc. The original Costmap footprint guard runs every tick.
    if (esdf_ && trajectory_ && phase_ != Phase::dock) {
      if (tick_start >= esdf_recheck_at_) {
        const auto latest = freshEsdf();
        esdf_reference_issue_ = !latest ? "esdf_missing_or_stale" :
          !trajectory_->esdfClear(*latest, progress_, trajectory_->duration(),
          esdf_penalty_.min_clearance) ? "esdf_reference_outside_field_or_below_clearance" : nullptr;
        esdf_recheck_at_ = tick_start + std::chrono::milliseconds(200);
      }
      if (!guard) {
        guard = esdf_reference_issue_;
      }
    }
    const double guard_ms = Seconds(SteadyClock::now() - guard_start).count() * 1000.0;
    if (guard) {
      const auto now = SteadyClock::now();
      if (!blocked_since_) {
        blocked_since_ = now;
      }
      output.twist = Twist{};
      previous_.setZero();
      mpc_->reset();
      diagnose(ros_now, tick_start, guard, distance, yaw_error, guard_ms, velocity, output.twist);
      command_pub_->publish(output);
      if (Seconds(now - *blocked_since_).count() > 0.50) {
        reject(guard);
      }
      return output;  // Never reuse a command that could not be checked.
    }
    blocked_since_.reset();
    previous_ = candidate;
    progress_ = next_progress;
    if (prefix_end) {
      const bool stopped = std::isfinite(velocity.linear.x) && std::isfinite(velocity.linear.y) &&
        std::isfinite(velocity.angular.z) && std::hypot(velocity.linear.x, velocity.linear.y) < 0.03 &&
        std::abs(velocity.angular.z) < 0.08;
      if (stopped) {
        // The continuation is fit from the measured stopped state, never from an
        // assumed waypoint or an unknown stretch. Nav2 still owns the same goal.
        if ((raw_state.head<2>() - trajectory_->sample(trajectory_->duration()).position).norm() > 0.10) {
          reject("robot stopped too far from the certified prefix endpoint");
        }
        ++generation_;
        phase_ = Phase::wait;
        armed_ = tick_start;
        trajectory_.reset();
        debug_reference_.reset();
        progress_ = 0.;
        mpc_->reset();
      }
    }
    if (phase_ == Phase::dock) {
      dock_elapsed_ += dt_;
    }
    finished_ = !partial_ && distance <= xy_tol && std::abs(yaw_error) <= yaw_tol;
    command_pub_->publish(output);  // Observation only; Nav2 still owns cmd_vel.
    diagnose(ros_now, tick_start, "clear", distance, yaw_error, guard_ms, velocity, output.twist, tick);
    return output;
  }

  void setSpeedLimit(const double & value, const bool & percentage) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (std::isfinite(value) && value >= 0.) {
      speed_limit_ = percentage ? std::min(value, 100.) : value;
      percentage_ = percentage;
    }
  }

private:
  enum class Phase {wait, align, track, dock, failed};

  void beginDock()
  {
    phase_ = Phase::dock;
    dock_elapsed_ = 0.0;
    terminal_control_.reset();
    dock_entry_braking_ = true;
  }

  bool needsRearm(SteadyClock::time_point now) const
  {
    return last_compute_ && Seconds(now - *last_compute_).count() > rearm_timeout_;
  }

  void arm(Path source)
  {
    clearHandoff();
    // Invalidate before any operation that can throw, so an old path cannot resume.
    source_ = Path{};
    ++generation_;
    phase_ = Phase::failed;
    failure_ = "plan transform failed";
    auto guide = source;
    if (source.header.frame_id != frame_) {
      try {
        const auto trans = tf_->lookupTransform(
          frame_, source.header.frame_id, tf2::TimePointZero, tf2::durationFromSec(transform_timeout_));
        for (auto & pose : guide.poses) {
          Pose transformed;
          tf2::doTransform(pose, transformed, trans);
          pose = std::move(transformed);
        }
      } catch (const tf2::TransformException & e) {
        reject(std::string("plan TF unavailable: ") + e.what());
      }
    }
    const auto q = normalized(guide.poses.back().pose.orientation);
    if (!q || !finiteXYZ(guide.poses.back().pose.position)) {
      reject("plan endpoint invalid");
    }
    goal_ = Pose2(guide.poses.back().pose.position.x, guide.poses.back().pose.position.y, tf2::getYaw(*q));
    guide.header.frame_id = frame_;
    guide.header.stamp = clock_->now();
    for (auto & pose : guide.poses) {
      pose.header = guide.header;
    }
    source_ = std::move(source);
    guide_ = std::move(guide);
    guide_pub_->publish(guide_);
    trajectory_.reset();
    debug_reference_.reset();
    phase_ = Phase::wait;
    armed_ = SteadyClock::now();
    pose_stamp_.reset();
    pose_smoother_.reset();
    pose_ready_ = false;
    partial_ = false;
    next_waypoint_ = 1;
    last_fit_evaluation_ = 0;
    esdf_recheck_at_ = {};
    esdf_reference_issue_ = nullptr;
    fit_failure_.clear();
    blocked_since_.reset();
    progress_ = 0.;
    previous_.setZero();
    error_body_.setZero();
    finished_ = false;
    fit_ms_ = 0.;
    mpc_->reset();
  }

  EsdfGrid::Ptr freshEsdf()
  {
    return esdf_ ? esdf_->fresh(clock_->now().nanoseconds(), SteadyClock::now(), esdf_timeout_ns_) : nullptr;
  }

  void clearHandoff()
  {
    if (handoff_future_.valid()) {
      handoff_future_.wait();
      handoff_future_ = {};
    }
    handoff_generation_ = 0;
    handoff_switch_progress_ = 0.0;
  }

  // Pre-fit the next ESDF prefix while the current prefix still has about one
  // second left.  The new trajectory starts from a lead-in point behind the
  // current motion, so we can enter it at the handoff pose with the current
  // speed instead of braking to rest.  Every candidate is a normal, fully
  // certified MINCO fit against the freshest ESDF; no field enlargement.
  void scheduleHandoff(const EsdfGrid::Ptr & field)
  {
    if (!field || !trajectory_ || !partial_ || handoff_future_.valid() ||
      guide_.poses.size() < 2 || next_waypoint_ == 0)
    {
      return;
    }
    const double remaining = trajectory_->duration() - progress_;
    if (remaining > 2.2 || remaining < 0.20) {
      return;
    }
    const double lead = std::clamp(remaining - 1.10, 0.10, 0.50);
    const double switch_at = progress_ + lead;
    if (switch_at >= trajectory_->duration() - 0.02) {
      return;
    }
    const auto handoff = trajectory_->sample(switch_at);
    const double desired_speed = handoff.velocity.norm();
    if (!(desired_speed > 0.08)) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
        "handoff skipped: speed %.3f at remaining %.2f", desired_speed, remaining);
      return;
    }
    const Eigen::Vector2d point = handoff.position;
    const Eigen::Vector2d direction = handoff.velocity / desired_speed;
    const std::size_t count = guide_.poses.size();
    const std::size_t limit = std::min(next_waypoint_ - 1, count - 2);
    const auto [base, path_distance] = nearestGuideSuffix(guide_, point, limit);
    if (base >= count || !(path_distance < 0.35)) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
        "handoff skipped: projection base=%zu distance=%.3f limit=%zu next=%zu",
        base, path_distance, limit, next_waypoint_);
      return;
    }
    std::vector<Eigen::Vector2d> suffix;
    suffix.reserve(count - base);
    for (std::size_t i = base; i < count; ++i) {
      suffix.emplace_back(guide_.poses[i].pose.position.x, guide_.poses[i].pose.position.y);
    }
    if (suffix.empty()) {
      return;
    }
    handoff_generation_ = generation_;
    handoff_switch_progress_ = switch_at;
    RCLCPP_INFO(logger_,
      "handoff scheduled: remaining=%.2f switch_at=%.2f desired=%.2f base=%zu",
      remaining, switch_at, desired_speed, base);
    handoff_future_ = std::async(std::launch::async,
      [point, direction, desired_speed, suffix = std::move(suffix), base, field,
        penalty = esdf_penalty_, vmax = vmax_, amax = amax_, wmax = wmax_]() mutable {
        const auto start = SteadyClock::now();
        HandoffResult result;
        result.field_evaluation = field->evaluation();
        int fitted = 0;
        int position_ok = 0;
        int angle_ok = 0;
        static constexpr double offsets[] = {0.15, 0.30, 0.50, 0.75, 1.00, 1.30, 1.60};
        double best_score = std::numeric_limits<double>::infinity();
        for (const double offset : offsets) {
          std::vector<Eigen::Vector2d> points;
          points.reserve(suffix.size() + 2);
          points.push_back(point - offset * direction);
          points.push_back(point);
          points.insert(points.end(), suffix.begin(), suffix.end());
          const auto prefix = esdfGuidePrefix(*field, points);
          if (prefix.points.empty() || prefix.next < 2) {
            continue;
          }
          std::optional<MincoTrajectory> candidate;
          try {
            candidate = MincoTrajectory::fit(prefix.points, vmax, vmax, amax, wmax,
              field.get(), penalty);
          } catch (const std::exception &) {
            continue;
          }
          ++fitted;
          const double duration = candidate->duration();
          double when = 0.0;
          double closest = std::numeric_limits<double>::infinity();
          for (double t = 0.0; t <= duration + 1e-9; t += 0.02) {
            const double t_clamped = std::min(t, duration);
            const double distance =
              (candidate->sample(t_clamped).position - point).norm();
            if (distance < closest) {
              closest = distance;
              when = t_clamped;
            }
          }
          const double begin = std::max(0.0, when - 0.02);
          for (int k = 0; k <= 20; ++k) {
            const double t = std::min(duration, begin + 0.002 * k);
            const double distance = (candidate->sample(t).position - point).norm();
            if (distance < closest) {
              closest = distance;
              when = t;
            }
          }
          if (!(closest < 0.12) || when >= duration - 0.03) {
            continue;
          }
          ++position_ok;
          const auto sample = candidate->sample(when);
          const double speed = sample.velocity.norm();
          if (!(speed > 0.03)) {
            continue;
          }
          const double angle = std::acos(std::clamp(
            sample.velocity.dot(direction) / speed, -1.0, 1.0));
          if (!(angle < 0.45)) {
            continue;
          }
          ++angle_ok;
          const double score = std::abs(speed - desired_speed) +
            0.40 * angle + 0.50 * closest;
          if (score < best_score) {
            best_score = score;
            result.start_time = when;
            result.next_waypoint = base + prefix.next - 2;
            result.partial = prefix.next < points.size();
            result.trajectory = std::move(candidate);
          }
        }
        if (!result.trajectory) {
          result.failure = "no_velocity_matched_continuation (fitted=" +
            std::to_string(fitted) + " position=" + std::to_string(position_ok) +
            " angle=" + std::to_string(angle_ok) + ")";
        }
        result.fit_ms = Seconds(SteadyClock::now() - start).count() * 1000.0;
        return result;
      });
  }

  void pollHandoff(SteadyClock::time_point tick_start)
  {
    if (!handoff_future_.valid() || phase_ != Phase::track) {
      return;
    }
    if (handoff_generation_ != generation_) {
      if (handoff_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        handoff_future_ = {};
      }
      return;
    }
    if (handoff_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready ||
      progress_ < handoff_switch_progress_)
    {
      return;
    }
    auto result = handoff_future_.get();
    handoff_future_ = {};
    if (!result.trajectory) {
      RCLCPP_WARN(logger_, "handoff fit failed: %s", result.failure.c_str());
      return;
    }
    const double overrun = std::max(0.0, progress_ - handoff_switch_progress_);
    const double next_progress = std::min(result.trajectory->duration(),
      result.start_time + overrun);
    if (esdf_) {
      const auto latest = freshEsdf();
      if (latest && !result.trajectory->esdfClear(*latest, next_progress,
        result.trajectory->duration(), esdf_penalty_.min_clearance))
      {
        RCLCPP_WARN(logger_, "handoff result rejected by fresh ESDF");
        return;
      }
    }
    trajectory_ = std::move(result.trajectory);
    partial_ = result.partial;
    next_waypoint_ = result.next_waypoint;
    progress_ = next_progress;
    fit_ms_ = result.fit_ms;
    esdf_reference_issue_ = nullptr;
    esdf_recheck_at_ = tick_start + std::chrono::milliseconds(200);
    phase_ = Phase::track;
    RCLCPP_INFO(logger_,
      "handoff switched: start_time=%.2f progress=%.2f duration=%.2f partial=%s",
      result.start_time, progress_, trajectory_->duration(), partial_ ? "true" : "false");
    publishReference();
  }

  void pollFit(const Pose2 & state, const EsdfGrid::Ptr & field)
  {
    if (future_.valid() && future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      if (fit_generation_ != generation_) {
        future_ = {};
      } else {
        try {
          auto result = future_.get();
          if (field) {
            last_fit_evaluation_ = result.field_evaluation;
            if (!result.failure.empty()) {
              fit_failure_ = std::move(result.failure);
              return;
            }
            if (result.trajectory && !result.trajectory->esdfClear(*field, 0.0,
              result.trajectory->duration(), esdf_penalty_.min_clearance))
            {
              fit_failure_ = "esdf_reference_outside_field_or_below_clearance";
              return;
            }
            esdf_reference_issue_ = nullptr;
            esdf_recheck_at_ = SteadyClock::now() + std::chrono::milliseconds(200);
          }
          if ((state.head<2>() - fit_start_).norm() > 0.12) {
            reject("robot moved during planning");
          }
          trajectory_ = std::move(result.trajectory);
          partial_ = result.partial;
          if (field) {
            next_waypoint_ = result.next_waypoint;
          }
          fit_failure_.clear();
          fit_ms_ = result.fit_ms;
          if (trajectory_) {
            phase_ = Phase::align;
          } else {
            beginDock();
          }
          publishReference();
          return;
        } catch (const PlannerException &) {
          throw;
        } catch (const std::exception & e) {
          reject(std::string("MINCO fit failed: ") + e.what());
        }
      }
    }
    if (future_.valid() || (field && field->evaluation() <= last_fit_evaluation_)) {
      return;
    }
    fit_generation_ = generation_;
    fit_start_ = state.head<2>();
    std::vector<Eigen::Vector2d> points;
    points.reserve(guide_.poses.size() + 1);
    if (next_waypoint_ == 1 && !partial_ &&
      (fit_start_ - Eigen::Vector2d(guide_.poses.front().pose.position.x,
      guide_.poses.front().pose.position.y)).norm() > 0.45)
    {
      reject("Nav2 path start too far from live robot pose");
    }
    points.push_back(fit_start_);
    for (std::size_t i = next_waypoint_; i < guide_.poses.size(); ++i) {
      points.emplace_back(guide_.poses[i].pose.position.x, guide_.poses[i].pose.position.y);
    }
    const bool direct = (state.head<2>() - goal_.head<2>()).norm() < 0.025;
    if (points.size() == 1) {
      points.push_back(goal_.head<2>());
    }
    future_ = std::async(std::launch::async, [points = std::move(points), direct, field,
        next = next_waypoint_, penalty = esdf_penalty_, vmax = vmax_, amax = amax_, wmax = wmax_]() mutable {
      const auto start = SteadyClock::now();
      PlanResult result;
      if (field) {
        result.field_evaluation = field->evaluation();
      }
      if (!direct) {
        if (field) {
          auto prefix = esdfGuidePrefix(*field, points);
          result.partial = prefix.next < points.size();
          if (prefix.points.empty()) {
            result.failure = "guide_has_no_prefix_inside_esdf";
            return result;
          }
          result.next_waypoint = next + prefix.next - 1;
          points = std::move(prefix.points);
        }
        try {
          // Cruise follows max_linear_speed. The old hard-coded 0.17 m/s cap
          // made larger configured limits ineffective.
          result.trajectory = MincoTrajectory::fit(points, vmax, vmax, amax, wmax,
            field.get(), penalty);
        } catch (const std::runtime_error &) {
          if (!field) {
            throw;
          }
          result.failure = "no_feasible_minco_fit_with_esdf_clearance";
        }
      }
      result.fit_ms = Seconds(SteadyClock::now() - start).count() * 1000.0;
      return result;
    });
  }

  void publishReference()
  {
    auto ref = std::make_shared<Trajectory>();
    ref->header.frame_id = frame_;
    ref->header.stamp = clock_->now();
    ref->trajectory_id = static_cast<std::uint32_t>(generation_);
    ref->stop_at_end = true;
    const double duration = trajectory_ ? trajectory_->duration() : 0.05;
    const int count = std::clamp(static_cast<int>(std::ceil(duration / 0.07)), 1, 6000);
    ref->points.reserve(count + 1);
    for (int i = 0; i <= count; ++i) {
      const double t = duration * i / count;
      auto & point = ref->points.emplace_back();
      point.time_from_start = rclcpp::Duration::from_seconds(t);
      const auto s = trajectory_ ? trajectory_->sample(t) : TrajectorySample{
        goal_.head<2>(), Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero()};
      point.position.x = s.position.x();
      point.position.y = s.position.y();
      fillXYZ(point.velocity, s.velocity);
      fillXYZ(point.acceleration, s.acceleration);
      fillXYZ(point.jerk, s.jerk);
    }
    debug_reference_ = ref;
    reference_pub_->publish(*ref);
  }

  double positionTolerance(nav2_core::GoalChecker * checker) const
  {
    geometry_msgs::msg::Pose p;
    Twist v;
    if (checker && checker->getTolerances(p, v) && positive(p.position.x) && positive(p.position.y)) {
      return std::min(p.position.x, p.position.y);
    }
    rclcpp::Parameter tolerance;
    if (const auto node = node_.lock(); node &&
      node->get_parameter("goal_checker.xy_goal_tolerance", tolerance) &&
      tolerance.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE && positive(tolerance.as_double()))
    {
      return tolerance.as_double();
    }
    return 0.10;
  }

  double yawTolerance() const
  {
    rclcpp::Parameter tolerance;
    if (const auto node = node_.lock(); node &&
      node->get_parameter("goal_checker.yaw_goal_tolerance", tolerance) &&
      tolerance.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE && positive(tolerance.as_double()))
    {
      return tolerance.as_double();
    }
    return 0.20;
  }

  Pose2 goalForChecker()
  {
    const auto & end = source_.poses.back();
    if (end.header.frame_id == frame_) {
      return goal_;
    }
    Pose transformed;
    try {
      tf_->transform(end, transformed, frame_);
    } catch (const tf2::ExtrapolationException &) {
      try {
        const auto latest = tf_->lookupTransform(frame_, end.header.frame_id, tf2::TimePointZero);
        if ((rclcpp::Time(end.header.stamp) - rclcpp::Time(latest.header.stamp)).seconds() >
          costmap_ros_->getTransformTolerance())
        {
          reject("goal TF was too old for Nav2 acceptance");
        }
        tf2::doTransform(end, transformed, latest);
      } catch (const tf2::TransformException &) {
        reject("goal TF not available for Nav2 acceptance");
      }
    } catch (const tf2::TransformException &) {
      reject("goal TF not available for Nav2 acceptance");
    }
    const auto q = normalized(transformed.pose.orientation);
    if (!q || !finiteXYZ(transformed.pose.position)) {
      reject("invalid goal TF for Nav2 acceptance");
    }
    return Pose2(transformed.pose.position.x, transformed.pose.position.y, tf2::getYaw(*q));
  }

  const char * checkCollision(const Pose & pose, double yaw, const Twist & cmd)
  {
    auto * map = costmap_ros_->getCostmap();
    std::unique_lock<Costmap::mutex_t> lock(*map->getMutex(), std::defer_lock);
    // Immediate try_lock produced a zero command on every update overlap. Wait
    // at most 6 ms, then fail closed, without blocking the 100 ms control loop.
    const auto deadline = SteadyClock::now() + std::chrono::milliseconds(6);
    while (!lock.try_lock()) {
      if (SteadyClock::now() >= deadline) {
        return "costmap_lock_busy";
      }
      std::this_thread::sleep_for(std::chrono::microseconds(175));
      if (SteadyClock::now() >= deadline) {
        return "costmap_lock_busy";
      }
    }
    if (!costmap_ros_->isCurrent()) {
      return "costmap_stale";
    }
    const auto footprint = costmap_ros_->getRobotFootprint();
    if (footprint.size() < 3 || !positive(map->getResolution())) {
      return "invalid_costmap_footprint";
    }
    double radius = 0.;
    for (const auto & p : footprint) {
      if (!finiteXYZ(p)) {
        return "invalid_costmap_footprint";
      }
      radius = std::max(radius, std::hypot(p.x, p.y));
    }
    if (!positive(radius)) {
      return "invalid_costmap_footprint";
    }
    nav2_costmap_2d::FootprintCollisionChecker<Costmap *> checker(map);
    const auto & p = pose.pose.position;
    if (!footprintClear(*map, checker, footprint, p.x, p.y, yaw) ||
      ((cmd.linear.x != 0. || cmd.linear.y != 0. || cmd.angular.z != 0.) &&
      !arcClear(*map, checker, footprint, pose, yaw, radius, cmd.linear.x, cmd.linear.y,
      cmd.angular.z, collision_horizon_)))
    {
      return "footprint_or_projected_arc_blocked";
    }
    return nullptr;
  }

  void diagnose(const rclcpp::Time & now, SteadyClock::time_point start, const char * gate,
    double distance, double yaw_error, double guard_ms, const Twist & velocity, const Twist & cmd,
    double tick = 0.)
  {
    diagnostic_msgs::msg::DiagnosticArray msg;
    msg.header.stamp = now;
    auto & status = msg.status.emplace_back();
    status.name = "minco/controller";
    status.hardware_id = base_;
    status.level = std::string_view(gate) == "clear" || std::string_view(gate) == "planning" ? 0 : 1;
    status.message = gate;
    auto add = [&](const char * key, const std::string & value) {
        auto & item = status.values.emplace_back(); item.key = key; item.value = value;
      };
    auto number = [&](const char * key, double value) {add(key, std::to_string(value));};
    add("phase", phase_ == Phase::wait ? "planning" : phase_ == Phase::align ? "align" :
      phase_ == Phase::track ? "track" : phase_ == Phase::failed ? "failed" :
      dock_entry_braking_ ? "terminal_braking" :
       terminal_control_.aligning() ? "terminal_heading" : "terminal_position");
    add("plan_generation", std::to_string(generation_));
    number("xy_error_m", distance);
    number("goal_error_body_x_m", error_body_.x());
    number("goal_error_body_y_m", error_body_.y());
    number("yaw_error_rad", yaw_error);
    add("pose_filter_enabled", smooth_pose_ ? "true" : "false");
    number("pose_filter_xy_m", pose_filter_xy_m_);
    number("pose_filter_yaw_rad", pose_filter_yaw_rad_);
    number("vx_actual_mps", velocity.linear.x);
    number("vy_actual_mps", velocity.linear.y);
    number("wz_actual_radps", velocity.angular.z);
    number("cmd_vx_mps", cmd.linear.x);
    number("cmd_vy_mps", cmd.linear.y);
    number("cmd_wz_radps", cmd.angular.z);
    number("track_time_s", progress_);
    number("terminal_time_s", dock_elapsed_);
    number("fit_ms", fit_ms_);
    add("esdf_enabled", esdf_ ? "true" : "false");
    add("esdf_partial_reference", partial_ ? "true" : "false");
    number("guard_ms", guard_ms);
    number("control_interval_ms", tick * 1000.0);
    number("compute_ms", Seconds(SteadyClock::now() - start).count() * 1000.0);
    diagnostics_pub_->publish(msg);
  }

  [[noreturn]] void reject(const std::string & reason)
  {
    phase_ = Phase::failed;
    failure_ = "MINCO: " + reason;
    RCLCPP_WARN(logger_, "%s", failure_.c_str());
    if (reference_pub_ && reference_pub_->is_activated()) {
      Trajectory stop;
      stop.header.stamp = clock_->now();
      stop.header.frame_id = frame_;
      stop.trajectory_id = static_cast<std::uint32_t>(generation_);
      stop.stop = true;
      reference_pub_->publish(stop);
    }
    throw PlannerException(failure_);
  }

  std::mutex mutex_;
  Node::WeakPtr node_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("minco")};
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp_lifecycle::LifecyclePublisher<Path>::SharedPtr guide_pub_;
  rclcpp_lifecycle::LifecyclePublisher<Trajectory>::SharedPtr reference_pub_;
  rclcpp_lifecycle::LifecyclePublisher<Command>::SharedPtr command_pub_;
  rclcpp_lifecycle::LifecyclePublisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  std::unique_ptr<DifferentialMpc> mpc_;
  std::shared_ptr<EsdfInput> esdf_;
  rclcpp::Subscription<EsdfGrid::Grid>::SharedPtr field_sub_;
  EsdfPenalty esdf_penalty_;
  std::int64_t esdf_timeout_ns_{}, last_fit_evaluation_{};
  SteadyClock::time_point esdf_recheck_at_{};
  const char * esdf_reference_issue_{};
  std::string fit_failure_;
  std::size_t next_waypoint_{1};
  bool partial_{};
  std::future<PlanResult> future_;
  std::future<HandoffResult> handoff_future_;
  std::uint64_t handoff_generation_{};
  double handoff_switch_progress_{};
  std::optional<MincoTrajectory> trajectory_;
  Trajectory::ConstSharedPtr debug_reference_;
  Path source_, guide_;
  std::string frame_, base_, failure_;
  Pose2 goal_{Pose2::Zero()};
  Eigen::Vector2d fit_start_{Eigen::Vector2d::Zero()};
  Eigen::Vector3d previous_{Eigen::Vector3d::Zero()};
  Eigen::Vector2d error_body_{Eigen::Vector2d::Zero()};
  TerminalControl terminal_control_;
  std::optional<SteadyClock::time_point> last_compute_, blocked_since_;
  std::optional<std::int64_t> pose_stamp_;
  SteadyClock::time_point armed_, pose_advanced_;
  std::uint64_t generation_{}, fit_generation_{};
  Phase phase_{Phase::wait};
  bool active_{}, finished_{}, pose_ready_{}, dock_entry_braking_{}, percentage_{};
  bool smooth_pose_{};
  PoseSmoother pose_smoother_;
  double pose_filter_xy_m_{}, pose_filter_yaw_rad_{};
  static constexpr int horizon_ = 12;
  double pending_timeout_{}, rearm_timeout_{}, pose_timeout_{}, transform_timeout_{};
  double vmax_{}, wmax_{}, amax_{}, awmax_{}, tracking_limit_{}, collision_horizon_{};
  double dock_speed_{}, dock_timeout_{}, dock_radius_{}, dock_enter_radius_{};
  double frequency_{}, dt_{}, fit_ms_{};
  double progress_{}, dock_elapsed_{}, speed_limit_{nav2_costmap_2d::NO_SPEED_LIMIT};
};
}  // namespace bw_minco_navigation

PLUGINLIB_EXPORT_CLASS(bw_minco_navigation::MincoController, nav2_core::Controller)
