#include <cmath>
#include <memory>
#include <string>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "nav2_behavior_tree/bt_action_node.hpp"
#include "nav2_msgs/action/drive_on_heading.hpp"

namespace esdf_forward_recovery
{
class RecoveryBt : public nav2_behavior_tree::BtActionNode<nav2_msgs::action::DriveOnHeading>
{
public:
  RecoveryBt(const std::string & tag, const BT::NodeConfiguration & conf)
  : BtActionNode(tag, "esdf_forward_recovery", conf) {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({
      BT::InputPort<double>("distance", 0.65, "Requested translation distance, in meters"),
      BT::InputPort<double>("speed", 0.16, "Maximum translation speed, in meters/sec"),
      BT::InputPort<double>("time_allowance", 8.0, "Wall-clock deadline, in seconds")});
  }

  void on_tick() override
  {
    double distance = 0.0, speed = 0.0, time = 0.0;
    if (!getInput("distance", distance) || !getInput("speed", speed) ||
      !getInput("time_allowance", time) || !std::isfinite(distance) || !std::isfinite(speed) ||
      !std::isfinite(time) || distance <= 0.0 || distance > 2.0 || speed <= 0.0 ||
      speed > 0.5 || time <= 0.0 || time > 60.0)
    {
      should_send_goal_ = false;
      return;
    }
    goal_.target.x = distance;
    goal_.speed = static_cast<float>(speed);
    goal_.time_allowance = rclcpp::Duration::from_seconds(time);
    increment_recovery_count();
  }

  BT::NodeStatus on_cancelled() override {return BT::NodeStatus::FAILURE;}
};
}  // namespace esdf_forward_recovery

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<esdf_forward_recovery::RecoveryBt>("EsdfForwardRecovery");
}
