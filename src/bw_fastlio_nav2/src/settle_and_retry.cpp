#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "angles/angles.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"

namespace bw_fastlio_nav2
{

class SettleAndRetry : public BT::DecoratorNode
{
  using Pose = geometry_msgs::msg::PoseStamped;
  using Goals = std::vector<Pose>;
  using Odom = nav_msgs::msg::Odometry;
  using SteadyClock = std::chrono::steady_clock;

public:
  SettleAndRetry(const std::string & name, const BT::NodeConfiguration & config)
  : BT::DecoratorNode(name, config),
    node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node")),
    tf_(config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer")),
    group_(node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false))
  {
    getInput("global_frame", global_frame_);
    getInput("robot_base_frame", base_frame_);
    getInput("xy_tolerance", xy_tolerance_);
    getInput("yaw_tolerance", yaw_tolerance_);
    std::string topic;
    getInput("odom_topic", topic);
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    odom_sub_ = node_->create_subscription<Odom>(
      topic, rclcpp::SensorDataQoS(), [this](Odom::ConstSharedPtr msg) {observeOdom(*msg);},
      options);
    executor_.add_callback_group(group_, node_->get_node_base_interface());
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<Pose>("goal"), BT::InputPort<Goals>("goals"),
      BT::OutputPort<Goals>("remaining_goals"),
      BT::InputPort<std::string>("odom_topic", "/nav2_odom", "Planar odometry"),
      BT::InputPort<std::string>("global_frame", "map", "Global frame"),
      BT::InputPort<std::string>("robot_base_frame", "base_footprint", "Base frame"),
      BT::InputPort<double>("xy_tolerance", 0.15, "Final XY tolerance in metres"),
      BT::InputPort<double>("yaw_tolerance", angles::from_degrees(10.0), "Final yaw tolerance in radians"),
    };
  }

  void halt() override
  {
    phase_ = Phase::Track;
    requested_.clear();
    target_.reset();
    resetWindow();
    BT::DecoratorNode::halt();
  }

private:
  static constexpr double kStopLinear = 0.025;  // m/s
  static constexpr double kStopAngular = 0.035;  // rad/s
  static constexpr double kStopSeconds = 0.5;
  static constexpr double kDataAge = 0.6;
  static constexpr double kSampleGap = 0.3;
  static constexpr auto kRetryDelay = std::chrono::milliseconds(2000);
  static constexpr auto kTrackingRetryDelay = std::chrono::milliseconds(500);

  enum class Phase {Track, Settle, RetryWait};

  BT::NodeStatus tick() override
  {
    Goals goals;
    if (getInput("goals", goals)) {
      if (goals.empty()) {
        halt();
        return BT::NodeStatus::FAILURE;
      }
    } else {
      Pose goal;
      if (!getInput("goal", goal)) {
        halt();
        return BT::NodeStatus::FAILURE;
      }
      goals.push_back(goal);
    }

    if (requested_ != goals) {
      resetChild();
      requested_ = std::move(goals);
      if (config().output_ports.count("remaining_goals")) {
        setOutput("remaining_goals", requested_);
      }
      target_.reset();
      resetWindow();
      phase_ = Phase::Track;
    }

    executor_.spin_some();
    if (phase_ == Phase::RetryWait) {
      if (SteadyClock::now() < retry_at_) {
        return BT::NodeStatus::RUNNING;
      }
      phase_ = Phase::Track;
    }

    if (!target_) {
      try {
        target_ = requested_.back().header.frame_id == global_frame_ ? requested_.back() :
          tf_->transform(requested_.back(), global_frame_);
      } catch (const tf2::TransformException &) {
        return waitAndRetry("Cannot transform requested goal");
      }
    }

    if (phase_ == Phase::Settle) {
      return verifyStoppedGoal();
    }

    setStatus(BT::NodeStatus::RUNNING);
    switch (child()->executeTick()) {
      case BT::NodeStatus::SUCCESS:
        // FollowPath has completed and the controller has sent its stop command.
        resetChild();
        resetWindow();
        settle_started_ = node_->now();
        phase_ = Phase::Settle;
        break;
      case BT::NodeStatus::FAILURE:
        return waitAndRetry("Planning or path tracking failed", kTrackingRetryDelay);
      default:
        break;
    }
    return BT::NodeStatus::RUNNING;
  }

  void resetWindow()
  {
    stopped_since_.reset();
    last_sample_.reset();
  }

  bool isFresh(const rclcpp::Time & now, const rclcpp::Time & stamp) const
  {
    const double age = (now - stamp).seconds();
    return stamp.nanoseconds() > 0 && age >= -0.1 && age <= kDataAge;
  }

  void observeOdom(const Odom & odom)
  {
    if (phase_ != Phase::Settle || odom.child_frame_id != base_frame_) {
      return;
    }
    const auto now = node_->now();
    const rclcpp::Time stamp(odom.header.stamp, now.get_clock_type());
    if (!isFresh(now, stamp) || stamp <= settle_started_) {
      return;
    }
    const auto & twist = odom.twist.twist;
    if (!(std::hypot(twist.linear.x, twist.linear.y) <= kStopLinear &&
      std::abs(twist.angular.z) <= kStopAngular))
    {
      resetWindow();
      return;
    }
    if (last_sample_ && stamp <= *last_sample_) {
      return;
    }
    if (!last_sample_ || (stamp - *last_sample_).seconds() > kSampleGap) {
      stopped_since_ = stamp;
    }
    last_sample_ = stamp;
  }

  BT::NodeStatus verifyStoppedGoal()
  {
    const auto now = node_->now();
    if (!last_sample_ || !isFresh(now, *last_sample_)) {
      resetWindow();
      return BT::NodeStatus::RUNNING;
    }
    if ((*last_sample_ - *stopped_since_).seconds() < kStopSeconds) {
      return BT::NodeStatus::RUNNING;
    }

    geometry_msgs::msg::TransformStamped base;
    try {
      base = tf_->lookupTransform(global_frame_, base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return BT::NodeStatus::RUNNING;
    }
    const rclcpp::Time stamp(base.header.stamp, now.get_clock_type());
    if (!isFresh(now, stamp) || stamp < *stopped_since_) {
      return BT::NodeStatus::RUNNING;
    }
    const auto & position = target_->pose.position;
    const auto & translation = base.transform.translation;
    const double xy = std::hypot(position.x - translation.x, position.y - translation.y);
    const double yaw = std::abs(angles::shortest_angular_distance(
        tf2::getYaw(base.transform.rotation), tf2::getYaw(target_->pose.orientation)));
    if (xy <= xy_tolerance_ && yaw <= yaw_tolerance_) {
      RCLCPP_INFO(node_->get_logger(), "Stopped at goal: XY error %.3f m, yaw error %.1f deg",
        xy, angles::to_degrees(yaw));
      halt();
      return BT::NodeStatus::SUCCESS;
    }
    RCLCPP_INFO(node_->get_logger(), "Stopped outside goal tolerances: %.3f m, %.1f deg",
      xy, angles::to_degrees(yaw));
    return waitAndRetry("Stopped pose needs correction");
  }

  BT::NodeStatus waitAndRetry(
    const char * reason, std::chrono::milliseconds delay = kRetryDelay)
  {
    resetChild();
    const auto & blackboard = config().blackboard;
    int count = 0;
    blackboard->get("number_recoveries", count);
    blackboard->set("number_recoveries", std::min(count, std::numeric_limits<int>::max() - 1) + 1);
    retry_at_ = SteadyClock::now() + delay;
    phase_ = Phase::RetryWait;
    RCLCPP_INFO(node_->get_logger(), "%s; waiting %.1f s and retrying the same goal",
      reason, std::chrono::duration<double>(delay).count());
    return BT::NodeStatus::RUNNING;
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::string global_frame_, base_frame_;
  double xy_tolerance_{0.15}, yaw_tolerance_{angles::from_degrees(10.0)};
  Phase phase_{Phase::Track};
  Goals requested_;
  std::optional<Pose> target_;
  SteadyClock::time_point retry_at_;
  rclcpp::Time settle_started_;
  std::optional<rclcpp::Time> stopped_since_, last_sample_;
};

}  // namespace bw_fastlio_nav2

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<bw_fastlio_nav2::SettleAndRetry>("SettleAndRetry");
}
