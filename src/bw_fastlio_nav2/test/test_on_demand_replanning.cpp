#include <gtest/gtest.h>

#include <chrono>
#include <thread>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

#include "../src/remaining_path_validity.hpp"

using namespace std::chrono_literals;
using bw_fastlio_nav2::remaining_path_valid;
using geometry_msgs::msg::PoseStamped;
using nav2_msgs::msg::Costmap;
using nav_msgs::msg::Path;

namespace
{
class Follow : public BT::StatefulActionNode
{
public:
  Follow(const std::string & name, const BT::NodeConfiguration & config,
    int & ticks, int & cancellations, const bool & fail)
  : BT::StatefulActionNode(name, config), ticks_(ticks), cancellations_(cancellations), fail_(fail) {}

  BT::NodeStatus onStart() override {return onRunning();}
  BT::NodeStatus onRunning() override
  {
    ++ticks_;
    return fail_ ? BT::NodeStatus::FAILURE : BT::NodeStatus::RUNNING;
  }
  void onHalted() override {++cancellations_;}

private:
  int & ticks_;
  int & cancellations_;
  const bool & fail_;
};

PoseStamped pose(double x, double y = 0.5)
{
  PoseStamped result;
  result.header.frame_id = "map";
  result.pose.position.x = x;
  result.pose.position.y = y;
  result.pose.orientation.w = 1.0;
  return result;
}

Costmap costmap()
{
  Costmap map;
  map.header.frame_id = "map";
  map.metadata.resolution = 1.0;
  map.metadata.size_x = 8;
  map.metadata.size_y = 3;
  map.data.assign(24, 0);
  return map;
}
}  // namespace

TEST(OnDemandReplanning, ChecksRemainingSegmentsAndIgnoresSoftCosts)
{
  auto map = costmap();
  Path path;
  path.header.frame_id = "map";
  path.poses = {pose(0.5), pose(7.5)};
  auto robot = pose(2.5).pose.position;
  map.data[1] = 254;
  map.data[4] = 252;
  EXPECT_TRUE(remaining_path_valid(path, robot, map, false));
  map.data[4] = 254;
  EXPECT_FALSE(remaining_path_valid(path, robot, map, false));
  map.data[4] = 253;
  EXPECT_FALSE(remaining_path_valid(path, robot, map, false));
  map.data[4] = 255;
  EXPECT_FALSE(remaining_path_valid(path, robot, map, false));
  EXPECT_TRUE(remaining_path_valid(path, robot, map, true));
  map.data[4] = 0;
  path.poses.back() = pose(8.5);
  EXPECT_FALSE(remaining_path_valid(path, robot, map, false));
  path.poses.clear();
  EXPECT_FALSE(remaining_path_valid(path, robot, map, false));
}

TEST(OnDemandReplanning, PluginKeepsValidRouteAndReplansAfterLethalCellOrNewGoal)
{
  rclcpp::init(0, nullptr);
  auto node = rclcpp::Node::make_shared("on_demand_replanning_test");
  node->declare_parameter("transform_tolerance", 0.1);
  auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf->setUsingDedicatedThread(true);
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = "base_footprint";
  transform.transform.translation.x = 2.5;
  transform.transform.translation.y = 0.5;
  transform.transform.rotation.w = 1.0;
  ASSERT_TRUE(tf->setTransform(transform, "test", true));

  auto pub = node->create_publisher<Costmap>(
    "global_costmap/costmap_raw", rclcpp::QoS(1).transient_local());
  auto blackboard = BT::Blackboard::create();
  blackboard->set("node", node);
  blackboard->set("tf_buffer", tf);
  blackboard->set("goals", std::vector<PoseStamped>{pose(2.5), pose(7.5)});

  int plans = 0;
  int follow_ticks = 0;
  bool fail_follow = false;
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin(TEST_BT_PLUGIN);
  factory.registerSimpleAction("Plan", [&](BT::TreeNode &) {
      ++plans;
      Path path;
      path.header.frame_id = "map";
      const double y = plans == 1 ? 0.5 : 1.5;
      path.poses = {pose(2.5, y), pose(7.5, y)};
      blackboard->set("path", path);
      return BT::NodeStatus::SUCCESS;
    });
  int cancellations = 0;
  factory.registerBuilder<Follow>("Follow", [&](const auto & name, const auto & config) {
      return std::make_unique<Follow>(name, config, follow_ticks, cancellations, fail_follow);
    });
  auto tree = factory.createTreeFromText(R"(
    <root main_tree_to_execute="MainTree">
      <BehaviorTree ID="MainTree">
        <NavigateWithValidPath goals="{goals}" path="{path}">
          <Plan/><Follow/>
        </NavigateWithValidPath>
      </BehaviorTree>
    </root>)", blackboard);

  auto map = costmap();
  pub->publish(map);
  auto tick_until = [&](auto ready, auto duration) {
      const auto deadline = std::chrono::steady_clock::now() + duration;
      do {
        EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
        if (ready()) {
          return true;
        }
        std::this_thread::sleep_for(10ms);
      } while (std::chrono::steady_clock::now() < deadline);
      return false;
    };
  EXPECT_FALSE(tick_until([&] {return plans > 1;}, 650ms));
  EXPECT_EQ(plans, 1);
  EXPECT_GT(follow_ticks, 1);
  EXPECT_EQ(blackboard->get<std::vector<PoseStamped>>("goals").size(), 1u);

  map.data[4] = 254;
  pub->publish(map);
  EXPECT_TRUE(tick_until([&] {return plans > 1;}, 2s));
  EXPECT_EQ(plans, 2);
  EXPECT_EQ(cancellations, 1);
  EXPECT_FALSE(tick_until([&] {return plans > 2;}, 650ms));

  blackboard->set("goals", std::vector<PoseStamped>{pose(7.0, 1.5)});
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(plans, 3);
  fail_follow = true;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  fail_follow = false;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(plans, 4);
  tree.haltTree();
  rclcpp::shutdown();
}
