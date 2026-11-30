#include <action_msgs/msg/goal_status_array.hpp>
#include <action_msgs/srv/cancel_goal.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_to_server/msg/nav_to_server.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace
{
using BTStatus = BT::NodeStatus;
using Navigate = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<Navigate>;
using GoalStatus = action_msgs::msg::GoalStatus;
using StatusArray = action_msgs::msg::GoalStatusArray;
using Cancel = action_msgs::srv::CancelGoal;
using Report = nav_to_server::msg::NavToServer;
using Clock = std::chrono::steady_clock;
using Time = Clock::time_point;
using Duration = Clock::duration;
using Pose = std::array<double, 3>;
using UUID = std::array<uint8_t, 16>;

struct Config
{
  explicit Config(const std::string & file)
  {
    const auto yaml = YAML::LoadFile(file);
    nav_domain_id = yaml["nav_domain_id"].as<int>();
    server_domain_id = yaml["server_domain_id"].as<int>();
    if (nav_domain_id < 0 || nav_domain_id > 232 || server_domain_id < 0 ||
      server_domain_id > 232 || nav_domain_id == server_domain_id)
    {
      throw std::invalid_argument("Domain IDs must be distinct and between 0 and 232");
    }
    command_topic = yaml["command_topic"].as<std::string>();
    status_topic = yaml["status_topic"].as<std::string>();
    navigate_action = yaml["navigate_action"].as<std::string>();
    global_frame = yaml["global_frame"].as<std::string>();
    robot_base_frame = yaml["robot_base_frame"].as<std::string>();
    mission_actions = yaml["mission_actions"].as<std::vector<std::string>>();
    execution_actions = yaml["execution_actions"].as<std::vector<std::string>>();
    for (const auto & name : {command_topic, status_topic, navigate_action}) {
      check_absolute_name(name);
    }
    std::set<std::string> actions;
    for (const auto & group : {mission_actions, execution_actions}) {
      for (const auto & action : group) {
        check_absolute_name(action);
        if (!actions.insert(action).second) {
          throw std::invalid_argument("Duplicate action in cancellation lists: " + action);
        }
      }
    }
    if (actions.count(navigate_action) == 0 ||
      std::find(mission_actions.begin(), mission_actions.end(), navigate_action) ==
      mission_actions.end())
    {
      throw std::invalid_argument("mission_actions must include navigate_action");
    }
    if (global_frame.empty() || robot_base_frame.empty() || global_frame == robot_base_frame ||
      global_frame.front() == '/' || robot_base_frame.front() == '/')
    {
      throw std::invalid_argument("TF frame names must be distinct, nonempty and have no leading /");
    }
    patrol = {read_pose(yaml, "patrol_a"), read_pose(yaml, "patrol_b")};
    standby = read_pose(yaml, "standby");
    if (patrol[0][0] == patrol[1][0] && patrol[0][1] == patrol[1][1]) {
      throw std::invalid_argument("patrol_a and patrol_b must have different positions");
    }
    tick_period = period(yaml, "tick_hz");
    status_period = period(yaml, "status_hz");
    action_timeout = seconds(positive(yaml, "action_timeout_sec", 86400.0));
    retry = seconds(positive(yaml, "retry_sec", 86400.0));
    pose_max_age_sec = positive(yaml, "pose_max_age_sec", 86400.0);
    use_sim_time = yaml["use_sim_time"].as<bool>();
    command_transient_local = yaml["command_transient_local"].as<bool>();
  }

  int nav_domain_id, server_domain_id;
  std::string command_topic, status_topic, navigate_action, global_frame, robot_base_frame;
  std::vector<std::string> mission_actions, execution_actions;
  std::array<Pose, 2> patrol;
  Pose standby;
  Duration tick_period, status_period, action_timeout, retry;
  double pose_max_age_sec;
  bool use_sim_time, command_transient_local;

private:
  static void check_absolute_name(const std::string & name)
  {
    if (name.size() < 2 || name.front() != '/' || name.back() == '/') {
      throw std::invalid_argument("Expected an absolute ROS topic or action name: " + name);
    }
  }

  static Pose read_pose(const YAML::Node & yaml, const char * key)
  {
    const auto node = yaml[key];
    if (!node.IsSequence() || node.size() != 3) {
      throw std::invalid_argument(std::string(key) + " must be configured as [x, y, yaw]");
    }
    Pose pose{};
    for (std::size_t i = 0; i < pose.size(); ++i) {
      pose[i] = node[i].as<double>();
      if (!std::isfinite(pose[i])) {
        throw std::invalid_argument(std::string(key) + " contains a non-finite value");
      }
    }
    return pose;
  }

  static double positive(const YAML::Node & yaml, const char * key, double max)
  {
    const auto value = yaml[key].as<double>();
    if (!std::isfinite(value) || value < 0.001 || value > max) {
      throw std::invalid_argument(std::string(key) + " is out of range");
    }
    return value;
  }

  static Duration seconds(double sec)
  {
    return std::chrono::duration_cast<Duration>(std::chrono::duration<double>(sec));
  }

  static Duration period(const YAML::Node & yaml, const char * key)
  {
    return seconds(1.0 / positive(yaml, key, 1000.0));
  }
};

bool terminal(int8_t status)
{
  return status == GoalStatus::STATUS_SUCCEEDED || status == GoalStatus::STATUS_CANCELED ||
         status == GoalStatus::STATUS_ABORTED;
}

// CancelGoal and GoalStatusArray are common to all ROS 2 action types.
// Wait for status, not just the CancelGoal reply (a reply may only mean CANCELING).
class CancelEndpoint
{
public:
  CancelEndpoint(rclcpp::Node & node, const std::string & action)
  : action_(action), client_(node.create_client<Cancel>(action + "/_action/cancel_goal"))
  {
    sub_ = node.create_subscription<StatusArray>(
      action + "/_action/status", rclcpp::QoS(1).reliable().transient_local(),
      [this](StatusArray::ConstSharedPtr msg) {
        latest_status_.clear();
        for (const auto & entry : msg->status_list) {
          const auto & uuid = entry.goal_info.goal_id.uuid;
          latest_status_.emplace(uuid, entry.status);
          if (terminal(entry.status)) {
            waiting_for_terminal_.erase(uuid);
          }
        }
      });
  }

  void reset()
  {
    if (request_id_) {
      client_->remove_pending_request(*request_id_);
      request_id_.reset();
    }
    // Keep previously acknowledged UUIDs until their terminal status is observed.
    acknowledged_ = false;
    next_request_ = Time{};
  }

  bool step(Time now, Duration timeout, Duration retry)
  {
    const bool active = std::any_of(
      latest_status_.begin(), latest_status_.end(),
      [](const auto & item) {return !terminal(item.second);});
    const bool ready = client_->service_is_ready();
    if (ready && !request_id_ && acknowledged_ && waiting_for_terminal_.empty() && !active) {
      return true;
    }
    if (request_id_) {
      if (now < request_deadline_) {
        return false;
      }
      client_->remove_pending_request(*request_id_);
      request_id_.reset();
      next_request_ = now + retry;
    }
    if (!ready || now < next_request_) {
      return false;
    }
    auto request = std::make_shared<Cancel::Request>();  // zero UUID and stamp: cancel all
    request_id_ = client_->async_send_request(
      request, [this](rclcpp::Client<Cancel>::SharedFuture future) {
        const auto reply = future.get();
        request_id_.reset();
        acknowledged_ = reply->return_code == Cancel::Response::ERROR_NONE;
        for (const auto & goal : reply->goals_canceling) {
          const auto & uuid = goal.goal_id.uuid;
          const auto it = latest_status_.find(uuid);
          if (it == latest_status_.end() || !terminal(it->second)) {
            waiting_for_terminal_.insert(uuid);
          }
        }
      }).request_id;
    request_deadline_ = now + timeout;
    next_request_ = now + retry;
    return false;
  }

  const std::string & name() const {return action_;}

private:
  std::string action_;
  rclcpp::Client<Cancel>::SharedPtr client_;
  rclcpp::Subscription<StatusArray>::SharedPtr sub_;
  std::map<UUID, int8_t> latest_status_;
  std::set<UUID> waiting_for_terminal_;
  bool acknowledged_{false};
  std::optional<int64_t> request_id_;
  Time request_deadline_{}, next_request_{};
};

class PollAction : public BT::StatefulActionNode
{
public:
  PollAction(const std::string & name, const BT::NodeConfiguration & config,
    std::function<BTStatus()> step)
  : BT::StatefulActionNode(name, config), step_(std::move(step)) {}

  static BT::PortsList providedPorts() {return {};}

private:
  BTStatus onStart() override {return step_();}
  BTStatus onRunning() override {return step_();}
  // The supervisor cancels ROS goals in the explicit cancellation branch, not
  // when the tree halts a leaf. This preserves late action responses.
  void onHalted() override {}
  std::function<BTStatus()> step_;
};

class Supervisor
{
public:
  Supervisor(Config cfg, rclcpp::Node::SharedPtr nav, const rclcpp::Node::SharedPtr & server,
    rclcpp::executors::SingleThreadedExecutor & server_executor)
  : cfg_(std::move(cfg)), nav_(std::move(nav)), logger_(nav_->get_logger()),
    tf_buffer_(nav_->get_clock()), tf_listener_(tf_buffer_, nav_, false)
  {
    action_ = rclcpp_action::create_client<Navigate>(nav_, cfg_.navigate_action);
    for (const auto & name : cfg_.mission_actions) {
      mission_.push_back(std::make_unique<CancelEndpoint>(*nav_, name));
    }
    for (const auto & name : cfg_.execution_actions) {
      execution_.push_back(std::make_unique<CancelEndpoint>(*nav_, name));
    }
    status_pub_ = server->create_publisher<Report>(cfg_.status_topic, rclcpp::QoS(1).reliable());
    auto command_qos = rclcpp::QoS(1).reliable();
    if (cfg_.command_transient_local) {
      command_qos.transient_local();
    }
    command_sub_ = server->create_subscription<std_msgs::msg::Bool>(
      cfg_.command_topic, command_qos,
      [this](std_msgs::msg::Bool::ConstSharedPtr msg) {on_command(msg->data);});

    BT::BehaviorTreeFactory factory;
    factory.registerSimpleCondition("HasCommand", [this](BT::TreeNode &) {
      return desired_patrol_ ? BTStatus::SUCCESS : BTStatus::FAILURE;
    });
    factory.registerSimpleCondition("PatrolRequested", [this](BT::TreeNode &) {
      return desired_patrol_.value_or(false) ? BTStatus::SUCCESS : BTStatus::FAILURE;
    });
    const auto register_action = [&factory](const std::string & id,
        std::function<BTStatus()> step) {
        factory.registerBuilder(
          {BT::NodeType::ACTION, id, PollAction::providedPorts(), ""},
          [step = std::move(step)](const std::string & name, const BT::NodeConfiguration & cfg) {
            return std::make_unique<PollAction>(name, cfg, step);
          });
      };
    register_action("CancelPreviousTasks", [this]() {return cancel_previous_tasks();});
    register_action("PatrolBetweenPoints", [this]() {return navigate(true);});
    register_action("GoToStandby", [this]() {return navigate(false);});
    tree_ = factory.createTreeFromFile(
      ament_index_cpp::get_package_share_directory("bw_bt") + "/behavior_trees/patrol.xml");
    tick_timer_ = nav_->create_wall_timer(cfg_.tick_period, [this, &server_executor]() {
      // Drain ready Docker-domain callbacks before ticking the tree. Both
      // executors run on this thread, so command and Nav2 callbacks share state safely.
      server_executor.spin_some();
      update_pose();
      tree_.tickRoot();
    });
    status_timer_ = nav_->create_wall_timer(cfg_.status_period, [this]() {publish_status();});
    RCLCPP_INFO(logger_, "Nav2 domain %d; Docker domain %d: subscribe %s, publish %s",
      cfg_.nav_domain_id, cfg_.server_domain_id, cfg_.command_topic.c_str(),
      cfg_.status_topic.c_str());
  }

private:
  enum class GoalState {idle, sending, active, succeeded, failed};
  enum class CancelPhase {none, mission, execution};
  using Endpoints = std::vector<std::unique_ptr<CancelEndpoint>>;

  bool own_goal_pending() const
  {
    return goal_state_ == GoalState::sending || goal_state_ == GoalState::active;
  }

  void on_command(bool patrol)
  {
    if (desired_patrol_ && *desired_patrol_ == patrol) {
      return;
    }
    const bool first_command = !desired_patrol_;
    desired_patrol_ = patrol;
    patrol_index_ = 0;
    at_standby_ = false;
    retry_after_ = Time{};
    fault_ = false;
    if (!first_command || !patrol) {
      begin_cancel();
    }
    RCLCPP_INFO(logger_, "Requested mode: %s", patrol ? "patrol" : "standby");
  }

  void begin_cancel()
  {
    if (phase_ != CancelPhase::none) {
      return;
    }
    restart_mission_cancel();
    cancel_deadline_ = Clock::now() + cfg_.action_timeout;
  }

  void restart_mission_cancel()
  {
    phase_ = CancelPhase::mission;
    for (auto & endpoint : mission_) {
      endpoint->reset();
    }
    for (auto & endpoint : execution_) {
      endpoint->reset();
    }
  }

  BTStatus cancel_previous_tasks()
  {
    if (phase_ == CancelPhase::none) {
      return BTStatus::SUCCESS;
    }
    const auto now = Clock::now();
    const auto & group = phase_ == CancelPhase::mission ? mission_ : execution_;
    bool complete = true;
    for (const auto & endpoint : group) {
      if (!endpoint->step(now, cfg_.action_timeout, cfg_.retry)) {
        if (now >= cancel_deadline_) {
          RCLCPP_WARN_THROTTLE(logger_, steady_log_clock_, 3000,
            "Waiting for cancellation to complete on %s", endpoint->name().c_str());
        }
        complete = false;
      }
    }
    if (!complete || own_goal_pending()) {
      if (now >= cancel_deadline_) {
        fault_ = true;
        if (own_goal_pending()) {
          RCLCPP_WARN_THROTTLE(logger_, steady_log_clock_, 3000,
            "Still waiting for the outstanding NavigateToPose goal response/result");
        }
      }
      return BTStatus::RUNNING;
    }
    if (phase_ == CancelPhase::mission) {
      phase_ = CancelPhase::execution;
      cancel_deadline_ = now + cfg_.action_timeout;
      return BTStatus::RUNNING;
    }
    phase_ = CancelPhase::none;
    goal_state_ = GoalState::idle;
    fault_ = false;
    return BTStatus::SUCCESS;
  }

  BTStatus navigate(bool patrol)
  {
    const auto now = Clock::now();
    switch (goal_state_) {
      case GoalState::sending:
        if (now >= goal_response_deadline_) {
          fault_ = true;
          RCLCPP_WARN(logger_, "Timed out waiting for NavigateToPose goal acceptance; cancelling");
          begin_cancel();
        }
        return BTStatus::RUNNING;
      case GoalState::active:
        if (!action_->action_server_is_ready()) {
          fault_ = true;
          begin_cancel();
        }
        return BTStatus::RUNNING;
      case GoalState::succeeded:
        goal_state_ = GoalState::idle;
        if (patrol) {
          patrol_index_ = 1 - patrol_index_;
        } else {
          at_standby_ = true;
        }
        break;
      case GoalState::failed:
        goal_state_ = GoalState::idle;
        fault_ = true;
        retry_after_ = now + cfg_.retry;
        RCLCPP_WARN(logger_, "NavigateToPose failed; will retry the same destination");
        return BTStatus::RUNNING;
      case GoalState::idle:
        break;
    }
    if (!patrol && at_standby_) {
      return BTStatus::SUCCESS;
    }
    if (now < retry_after_ || !pose_valid_) {
      return BTStatus::RUNNING;
    }
    if (!action_->action_server_is_ready()) {
      fault_ = true;
      RCLCPP_WARN_THROTTLE(logger_, steady_log_clock_, 3000,
        "Waiting for NavigateToPose action server: %s", cfg_.navigate_action.c_str());
      return BTStatus::RUNNING;
    }
    send_goal(patrol ? cfg_.patrol[patrol_index_] : cfg_.standby);
    return BTStatus::RUNNING;
  }

  void send_goal(const Pose & pose)
  {
    Navigate::Goal goal;
    goal.pose.header.frame_id = cfg_.global_frame;
    goal.pose.header.stamp = nav_->now();
    goal.pose.pose.position.x = pose[0];
    goal.pose.pose.position.y = pose[1];
    goal.pose.pose.orientation.z = std::sin(pose[2] / 2.0);
    goal.pose.pose.orientation.w = std::cos(pose[2] / 2.0);
    rclcpp_action::Client<Navigate>::SendGoalOptions options;
    options.goal_response_callback = [this](GoalHandle::SharedPtr handle) {
        goal_state_ = handle ? GoalState::active : GoalState::failed;
        if (handle && phase_ != CancelPhase::none) {
          // The first cancel-all may have been processed before this goal was accepted.
          restart_mission_cancel();
        }
      };
    options.result_callback = [this](const GoalHandle::WrappedResult & result) {
        goal_state_ = result.code == rclcpp_action::ResultCode::SUCCEEDED ?
          GoalState::succeeded : GoalState::failed;
      };
    goal_state_ = GoalState::sending;
    goal_response_deadline_ = Clock::now() + cfg_.action_timeout;
    fault_ = false;
    action_->async_send_goal(goal, options);
  }

  void update_pose()
  {
    pose_valid_ = false;
    try {
      const auto tf = tf_buffer_.lookupTransform(cfg_.global_frame, cfg_.robot_base_frame,
          tf2::TimePointZero);
      const auto & p = tf.transform.translation;
      const auto & q = tf.transform.rotation;
      const rclcpp::Time stamp(tf.header.stamp, nav_->get_clock()->get_clock_type());
      // TF static transforms have a zero timestamp and do not expire.
      if (stamp.nanoseconds() != 0 && std::abs((nav_->now() - stamp).seconds()) >
        cfg_.pose_max_age_sec)
      {
        RCLCPP_WARN_THROTTLE(logger_, steady_log_clock_, 3000, "Robot pose TF is stale");
        return;
      }
      if (!(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(q.x) &&
        std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w)))
      {
        return;
      }
      report_.x = p.x;
      report_.y = p.y;
      report_.orientation = q;
      pose_valid_ = true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(logger_, steady_log_clock_, 3000, "Pose unavailable: %s", ex.what());
    }
  }

  void publish_status()
  {
    if (!desired_patrol_ || !pose_valid_ || fault_) {
      report_.status = "error";
    } else if (*desired_patrol_) {
      report_.status = "navigating";
    } else {
      report_.status = at_standby_ ? "standby" : "to_standby";
    }
    status_pub_->publish(report_);
  }

  Config cfg_;
  rclcpp::Node::SharedPtr nav_;
  rclcpp::Logger logger_;
  rclcpp::Clock steady_log_clock_{RCL_STEADY_TIME};
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp_action::Client<Navigate>::SharedPtr action_;
  Endpoints mission_, execution_;
  rclcpp::Publisher<Report>::SharedPtr status_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr command_sub_;
  rclcpp::TimerBase::SharedPtr tick_timer_, status_timer_;
  BT::Tree tree_;
  Report report_;
  std::optional<bool> desired_patrol_;
  GoalState goal_state_{GoalState::idle};
  CancelPhase phase_{CancelPhase::none};
  Time retry_after_{}, goal_response_deadline_{}, cancel_deadline_{};
  std::size_t patrol_index_{0};
  bool at_standby_{false}, pose_valid_{false}, fault_{false};
};
}  // namespace

int main(int argc, char ** argv)
{
  try {
    const auto args = rclcpp::remove_ros_arguments(argc, argv);
    if (args.size() != 2) {
      throw std::invalid_argument("Usage: bw_bt_node <config.yaml> [--ros-args ...]");
    }
    Config cfg(args[1]);
    rclcpp::InitOptions nav_options;
    nav_options.set_domain_id(cfg.nav_domain_id);
    rclcpp::init(argc, argv, nav_options);
    const auto nav_context = rclcpp::contexts::get_global_default_context();
    rclcpp::InitOptions server_options;
    server_options.set_domain_id(cfg.server_domain_id);
    server_options.auto_initialize_logging(false);
    const auto server_context = std::make_shared<rclcpp::Context>();
    server_context->init(0, nullptr, server_options);
    {
      auto nav = std::make_shared<rclcpp::Node>("bw_bt", rclcpp::NodeOptions()
          .parameter_overrides({rclcpp::Parameter("use_sim_time", cfg.use_sim_time)}));
      auto server = std::make_shared<rclcpp::Node>("bw_bt_status", rclcpp::NodeOptions()
          .context(server_context).use_global_arguments(false)
          .start_parameter_services(false).start_parameter_event_publisher(false));
      rclcpp::ExecutorOptions server_executor_options;
      server_executor_options.context = server_context;
      rclcpp::executors::SingleThreadedExecutor server_executor(server_executor_options);
      server_executor.add_node(server);
      Supervisor supervisor(std::move(cfg), nav, server, server_executor);
      rclcpp::executors::SingleThreadedExecutor executor;
      executor.add_node(nav);
      executor.spin();
    }
    server_context->shutdown("bw_bt stopped");
    rclcpp::shutdown(nav_context);
    return 0;
  } catch (const std::exception & ex) {
    std::fprintf(stderr, "bw_bt: %s\n", ex.what());
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
}
