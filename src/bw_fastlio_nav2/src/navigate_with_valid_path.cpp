#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_util/robot_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

#include "remaining_path_validity.hpp"

namespace bw_fastlio_nav2
{

class NavigateWithValidPath : public BT::ControlNode
{
public:
  NavigateWithValidPath(const std::string & name, const BT::NodeConfiguration & config)
  : BT::ControlNode(name, config),
    node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node")),
    tf_(config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer")),
    through_poses_(config.input_ports.count("goals") != 0)
  {
    getInput("global_frame", global_frame_);
    getInput("robot_base_frame", robot_base_frame_);
    getInput("allow_unknown", allow_unknown_);
    getInput("waypoint_radius", waypoint_radius_);
    node_->get_parameter("transform_tolerance", transform_tolerance_);
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(group_, node_->get_node_base_interface());
    auto options = rclcpp::SubscriptionOptions();
    options.callback_group = group_;
    costmap_sub_ = node_->create_subscription<nav2_msgs::msg::Costmap>(
      "global_costmap/costmap_raw", rclcpp::QoS(1).reliable().transient_local(),
      [this](nav2_msgs::msg::Costmap::ConstSharedPtr map) {costmap_ = std::move(map);}, options);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<Pose>("goal"),
      BT::BidirectionalPort<std::vector<Pose>>("goals"),
      BT::InputPort<nav_msgs::msg::Path>("path"),
      BT::InputPort<std::string>("global_frame", "map", "Global costmap frame"),
      BT::InputPort<std::string>("robot_base_frame", "base_footprint", "Robot base frame"),
      BT::InputPort<bool>("allow_unknown", false, "Match the planner's unknown-cell policy"),
      BT::InputPort<double>("waypoint_radius", 0.7, "Radius for pruning reached waypoints")};
  }

  void halt() override
  {
    have_path_ = false;
    have_goal_ = false;
    next_check_ = {};
    BT::ControlNode::halt();
  }

private:
  using Pose = geometry_msgs::msg::PoseStamped;
  using Clock = std::chrono::steady_clock;

  BT::NodeStatus tick() override
  {
    if (childrenCount() != 2) {
      throw BT::RuntimeError("NavigateWithValidPath requires planning and following children");
    }
    setStatus(BT::NodeStatus::RUNNING);
    std::vector<Pose> requested;
    if (through_poses_) {
      if (!getInput("goals", requested) || requested.empty()) {
        halt();
        return BT::NodeStatus::FAILURE;
      }
    } else {
      Pose goal;
      if (!getInput("goal", goal)) {
        halt();
        return BT::NodeStatus::FAILURE;
      }
      requested.push_back(std::move(goal));
    }

    if (!have_goal_ || requested != active_goals_) {
      // New or preempting goals cannot reuse the previous route.
      haltChildren();
      have_goal_ = true;
      have_path_ = false;
      active_goals_ = std::move(requested);
      next_check_ = {};
    }

    const auto now = Clock::now();
    if (now >= next_check_) {
      next_check_ = now + std::chrono::milliseconds(250);
      executor_.spin_some();
      Pose robot;
      const bool have_pose = nav2_util::getCurrentPose(
        robot, *tf_, global_frame_, robot_base_frame_, transform_tolerance_);
      if (have_pose && through_poses_) {
        // Keep the navigator's remaining-waypoint feedback up to date without
        // treating removal of a reached waypoint as a new navigation goal.
        auto first = active_goals_.begin();
        while (first != active_goals_.end() - 1 &&
          (first->header.frame_id.empty() || first->header.frame_id == global_frame_) &&
          std::hypot(first->pose.position.x - robot.pose.position.x,
          first->pose.position.y - robot.pose.position.y) <= waypoint_radius_)
        {
          ++first;
        }
        if (first != active_goals_.begin()) {
          active_goals_.erase(active_goals_.begin(), first);
          setOutput("goals", active_goals_);
        }
      }
      if (have_path_) {
        nav_msgs::msg::Path path;
        if (!getInput("path", path) || path.poses.empty() ||
          (costmap_ && have_pose &&
          !remaining_path_valid(path, robot.pose.position, *costmap_, allow_unknown_)))
        {
          // Do not continue sending the old path to the controller while replanning.
          haltChild(1);
          have_path_ = false;
        }
      }
    }

    if (!have_path_) {
      const auto result = children_nodes_[0]->executeTick();
      if (result == BT::NodeStatus::RUNNING) {
        return result;
      }
      if (result != BT::NodeStatus::SUCCESS) {
        halt();
        return result;
      }
      haltChild(0);
      // A completed planning request can already be stale (e.g. a new obstacle
      // during smoothing). Do not hand a known-invalid plan to FollowPath.
      executor_.spin_some();
      nav_msgs::msg::Path path;
      Pose robot;
      if (!getInput("path", path) || path.poses.empty() ||
        (costmap_ && nav2_util::getCurrentPose(
          robot, *tf_, global_frame_, robot_base_frame_, transform_tolerance_) &&
        !remaining_path_valid(path, robot.pose.position, *costmap_, allow_unknown_)))
      {
        halt();
        return BT::NodeStatus::FAILURE;
      }
      have_path_ = true;
    }

    const auto result = children_nodes_[1]->executeTick();
    if (result != BT::NodeStatus::RUNNING) {
      // Force a fresh plan after recovery or at the start of the next action.
      halt();
    }
    return result;
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  bool through_poses_;
  std::string global_frame_;
  std::string robot_base_frame_;
  bool allow_unknown_ = false;
  double waypoint_radius_ = 0.7;
  double transform_tolerance_ = 0.1;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr costmap_sub_;
  nav2_msgs::msg::Costmap::ConstSharedPtr costmap_;
  std::vector<Pose> active_goals_;
  Clock::time_point next_check_{};
  bool have_goal_ = false;
  bool have_path_ = false;
};

}  // namespace bw_fastlio_nav2

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<bw_fastlio_nav2::NavigateWithValidPath>("NavigateWithValidPath");
}
