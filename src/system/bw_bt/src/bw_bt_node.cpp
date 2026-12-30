#include "host_telemetry.hpp"
#include <bw_utils/dds_scope.hpp>
#include <action_msgs/msg/goal_status_array.hpp>
#include <action_msgs/srv/cancel_goal.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int64.hpp>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <regex>
#include <stdexcept>
#include <set>
#include <string>
#include <vector>

namespace {
using BTStatus = BT::NodeStatus;
using Navigate = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<Navigate>;
using GoalStatus = action_msgs::msg::GoalStatus;
using StatusArray = action_msgs::msg::GoalStatusArray;
using Cancel = action_msgs::srv::CancelGoal;
using Clock = std::chrono::steady_clock;
using Time = Clock::time_point;
using Duration = Clock::duration;
using Pose = std::array<double, 3>;
using UUID = std::array<uint8_t, 16>;
using String = std_msgs::msg::String;

struct Config {
  explicit Config(const std::string & file, const std::string & detected_sn) {
    auto y=YAML::LoadFile(file);
    nav_domain_id=y["nav_domain_id"].as<int>();
    server_domain_id=y["server_domain_id"].as<int>();
    if (nav_domain_id<0 || nav_domain_id>232 || server_domain_id<0 || server_domain_id>232 || nav_domain_id==server_domain_id)
      throw std::invalid_argument("ROS domain IDs must be distinct and in 0..232");
    const auto override_sn = y["robot_sn"];
    robot_sn = override_sn && !override_sn.IsNull() ? override_sn.as<std::string>() : "";
    if (robot_sn.empty()) robot_sn = detected_sn;
    if (!std::regex_match(robot_sn,std::regex("[A-Za-z_][A-Za-z0-9_]*"))) throw std::invalid_argument("Configure robot_sn");
    auto prefix="/"+robot_sn;
    command_topic=prefix+"/patrol/navigation/command";
    status_topic=prefix+"/navigation/state";
    navigate_action=y["navigate_action"].as<std::string>();
    robot_base_frame=y["robot_base_frame"].as<std::string>();
    map_topic=y["map_topic"].as<std::string>();
    diagnostics_topic=y["diagnostics_topic"].as<std::string>();
    mission_actions=y["mission_actions"].as<std::vector<std::string>>();
    require_guard = y["require_control_guard"].as<bool>(false);
    execution_actions=y["execution_actions"].as<std::vector<std::string>>();
    std::set<std::string> actions;
    for (const auto & group:{mission_actions,execution_actions}) for (const auto & a:group) {
      if (a.size()<2 || a.front()!='/' || !actions.insert(a).second) throw std::invalid_argument("Invalid/duplicate cancel action");
    }
    if (std::find(mission_actions.begin(),mission_actions.end(),navigate_action)==mission_actions.end())
      throw std::invalid_argument("mission_actions must contain navigate_action");
    for (int i=0;i<2;++i) {
      auto v=y[i==0?"patrol_a":"patrol_b"];
      patrol[i].fill(std::numeric_limits<double>::quiet_NaN());
      if (v && !v.IsNull()) {
        if (!v.IsSequence() || v.size()!=3) throw std::invalid_argument("Patrol pose must be [x,y,yaw]");
        for (int j=0;j<3;++j) patrol[i][j]=v[j].as<double>();
      }
    }
    standby.fill(std::numeric_limits<double>::quiet_NaN());
    const auto v=y["standby"];
    if (v && !v.IsNull()) {
      if (!v.IsSequence() || v.size()!=3) throw std::invalid_argument("Standby pose must be [x,y,yaw]");
      for (int i=0;i<3;++i) standby[i]=v[i].as<double>();
    }
    tick_period=seconds(1./positive(y,"tick_hz"));status_period=seconds(1./positive(y,"status_hz"));
    action_timeout=seconds(positive(y,"action_timeout_sec"));retry=seconds(positive(y,"retry_sec"));
    pose_max_age_sec=positive(y,"pose_max_age_sec");use_sim_time=y["use_sim_time"].as<bool>();
    standby_xy_tolerance = y["standby_xy_tolerance"] ? positive(y, "standby_xy_tolerance") : 0.10;
    standby_yaw_tolerance = y["standby_yaw_tolerance"] ? positive(y, "standby_yaw_tolerance") : 0.20;
  }
  bool require_guard;
  int nav_domain_id,server_domain_id;
  std::string robot_sn,command_topic,status_topic;
  std::string navigate_action,robot_base_frame,map_topic,diagnostics_topic;
  std::vector<std::string> mission_actions,execution_actions;
  std::array<Pose,2> patrol;
  Pose standby;
  Duration tick_period,status_period,action_timeout,retry;
  double pose_max_age_sec, standby_xy_tolerance, standby_yaw_tolerance;bool use_sim_time;
  static Duration seconds(double x) {return std::chrono::duration_cast<Duration>(std::chrono::duration<double>(x));}
  static double positive(const YAML::Node & y,const char * key) {
    double x=y[key].as<double>();
    if (!std::isfinite(x) || x<.001 || x>86400) throw std::invalid_argument(key);
    return x;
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

class Supervisor {
public:
  Supervisor(Config cfg,rclcpp::Node::SharedPtr nav,const rclcpp::Node::SharedPtr & server,
    rclcpp::executors::SingleThreadedExecutor & server_executor)
  : cfg_(std::move(cfg)), nav_(std::move(nav)),
    telemetry_(nav_, cfg_.robot_base_frame, cfg_.pose_max_age_sec, cfg_.map_topic, cfg_.diagnostics_topic)
  {
    status_pub_ = server->create_publisher<String>(cfg_.status_topic, 1);
    action_ = rclcpp_action::create_client<Navigate>(nav_, cfg_.navigate_action);
    for (const auto & name : cfg_.mission_actions) mission_.push_back(std::make_unique<CancelEndpoint>(*nav_, name));
    for (const auto & name : cfg_.execution_actions) execution_.push_back(std::make_unique<CancelEndpoint>(*nav_, name));
    if (cfg_.require_guard) {
      guard_sub_ = nav_->create_subscription<std_msgs::msg::UInt64>(
        "/nav/control_clear", 1, [this](std_msgs::msg::UInt64::ConstSharedPtr msg) {
          // A new token must never resume an interrupted patrol or return-to-standby.
          if (moving_task() && (!guard_ready() || msg->data != guard_token_)) {
            fault("导航控制权已变化，请重新下发巡检指令");
          }
          guard_token_ = msg->data;
          guard_seen_ = Clock::now();
        });
    }
    command_sub_ = server->create_subscription<String>(cfg_.command_topic, 10,
      [this](String::ConstSharedPtr msg) {
        if (msg->data.size() > 16384) return;
        if (const auto command = bw_bt::parse_command(msg->data)) {
          if (!guard_ready()) {
            fault("导航控制权未就绪，未接收巡检或返航任务");
            return;
          }
          const auto next = *command == bw_bt::Command::start ? Mode::patrol : Mode::standby;
          if (mode_ == next) return;  // Repeated desired state must not restart/cancel the goal.
          mode_ = next;
          patrol_index_ = 0;
          standby_reached_ = false;
          patrol_started_ = false;
          retry_after_ = Time{};
          begin_cancel();
        } else {
          RCLCPP_WARN(nav_->get_logger(), "Invalid patrol command JSON");
        }
      });
    BT::BehaviorTreeFactory factory;
    factory.registerSimpleCondition("PatrolRequested",[this](BT::TreeNode &) {
      return mode_ == Mode::patrol ? BTStatus::SUCCESS : BTStatus::FAILURE;
    });
    auto leaf=[&factory](const std::string & id,std::function<BTStatus()> step) {
      factory.registerBuilder({BT::NodeType::ACTION,id,PollAction::providedPorts(),""},
        [step](const std::string & name,const BT::NodeConfiguration & c) {return std::make_unique<PollAction>(name,c,step);});
    };
    leaf("PatrolBetweenPoints",[this](){return patrol();});
    leaf("StopNavigation",[this](){return stop();});
    tree_=factory.createTreeFromFile(ament_index_cpp::get_package_share_directory("bw_bt")+"/behavior_trees/patrol.xml");
    tick_timer_=nav_->create_wall_timer(cfg_.tick_period,[this,&server_executor]() {
      if (moving_task() && !guard_ready()) fault("导航控制权心跳超时");
      server_executor.spin_some();
      telemetry_.update();
      tree_.tickRoot();
    });
    status_timer_=nav_->create_wall_timer(cfg_.status_period,[this]() {
      String msg;
      msg.data = telemetry_.report(status()).dump();
      status_pub_->publish(msg);
    });
  }
private:
  enum class Mode {idle, patrol, standby, fault};
  enum class GoalState {idle, sending, active, succeeded, failed};
  using Endpoints = std::vector<std::unique_ptr<CancelEndpoint>>;

  bool moving_task() const
  {
    return mode_ == Mode::patrol || (mode_ == Mode::standby && !standby_reached_);
  }

  bool guard_ready() const
  {
    return !cfg_.require_guard ||
           (guard_token_ != 0 && Clock::now() - guard_seen_ < std::chrono::milliseconds(500));
  }

  bool own_goal_pending() const
  {
    return goal_state_ == GoalState::sending || goal_state_ == GoalState::active;
  }

  void begin_cancel()
  {
    if (cancelling_) return;
    cancelling_ = true;
    cancel_started_ = Clock::now();
    for (auto & e : mission_) e->reset();
    for (auto & e : execution_) e->reset();
  }

  bool cancel()
  {
    const auto now = Clock::now();
    bool complete = true;
    for (auto & e : mission_) if (!e->step(now, cfg_.action_timeout, cfg_.retry)) complete = false;
    if (!complete || own_goal_pending()) return false;
    for (auto & e : execution_) if (!e->step(now, cfg_.action_timeout, cfg_.retry)) complete = false;
    if (!complete) return false;
    cancelling_ = false;
    goal_state_ = GoalState::idle;
    return true;
  }

  void fault(const std::string & reason)
  {
    RCLCPP_WARN(nav_->get_logger(), "%s", reason.c_str());
    mode_ = Mode::fault;
    if (own_goal_pending()) begin_cancel();
  }

  bool at_standby() const
  {
    return telemetry_.at(cfg_.standby, cfg_.standby_xy_tolerance, cfg_.standby_yaw_tolerance);
  }

  const char * status() const
  {
    if (!telemetry_.localization_valid() || mode_ == Mode::fault) return "error";
    if (mode_ == Mode::standby) {
      if (standby_reached_) return at_standby() ? "standby" : "error";
      if (cancelling_ && Clock::now() - cancel_started_ > cfg_.action_timeout) return "error";
      if (!telemetry_.target_error(cfg_.standby, "待机点").empty()) return "error";
      if (!cancelling_ && (Clock::now() < retry_after_ || !action_->action_server_is_ready())) return "error";
      return "to_standby";
    }
    if (mode_ == Mode::patrol) {
      return !cancelling_ && patrol_started_ && goal_state_ != GoalState::failed ? "navigating" : "error";
    }
    return at_standby() ? "standby" : "error";
  }

  BTStatus stop()
  {
    if (cancelling_ && !cancel()) return BTStatus::RUNNING;
    if (mode_ != Mode::standby || standby_reached_) return BTStatus::SUCCESS;
    const auto error = telemetry_.target_error(cfg_.standby, "待机点");
    if (!error.empty()) {
      fault(error);
      return BTStatus::RUNNING;
    }
    if (!own_goal_pending() && at_standby()) {
      standby_reached_ = true;
      goal_state_ = GoalState::idle;
      return BTStatus::SUCCESS;
    }
    // A nominal Nav2 success is not enough when the reported pose is outside the configured tolerance.
    if (goal_state_ == GoalState::succeeded) goal_state_ = GoalState::failed;
    return advance(cfg_.standby);
  }

  BTStatus patrol()
  {
    if (cancelling_ && !cancel()) return BTStatus::RUNNING;
    const auto error = telemetry_.start_error(cfg_.patrol);
    if (!error.empty()) {
      fault(error);
      return BTStatus::RUNNING;
    }
    if (goal_state_ == GoalState::succeeded) {
      patrol_index_ = 1 - patrol_index_;
      goal_state_ = GoalState::idle;
    }
    return advance(cfg_.patrol[patrol_index_]);
  }

  BTStatus advance(const Pose & target)
  {
    const auto now = Clock::now();
    if (goal_state_ == GoalState::sending && now >= goal_deadline_) {
      fault("等待Nav2接受目标超时");
    } else if (goal_state_ == GoalState::active && !action_->action_server_is_ready()) {
      fault("Nav2服务失联");
    }
    if (own_goal_pending()) return BTStatus::RUNNING;
    if (goal_state_ == GoalState::failed) {
      goal_state_ = GoalState::idle;
      patrol_started_ = false;
      retry_after_ = now + cfg_.retry;
      RCLCPP_WARN(nav_->get_logger(), "NavigateToPose failed; retrying goal");
    }
    if (now >= retry_after_ && action_->action_server_is_ready()) send_goal(target);
    return BTStatus::RUNNING;
  }

  void send_goal(const Pose & p) {
    Navigate::Goal goal;goal.pose.header.frame_id="map";goal.pose.header.stamp=nav_->now();
    goal.pose.pose.position.x=p[0];goal.pose.pose.position.y=p[1];
    goal.pose.pose.orientation.z=std::sin(p[2]/2.);goal.pose.pose.orientation.w=std::cos(p[2]/2.);
    rclcpp_action::Client<Navigate>::SendGoalOptions options;
    options.goal_response_callback=[this](GoalHandle::SharedPtr h) {
      goal_state_=h?GoalState::active:GoalState::failed;
      if (h && mode_ == Mode::patrol && !cancelling_) patrol_started_ = true;
      if (h && cancelling_) {
        cancelling_=false;begin_cancel(); // cancel-all may precede a late acceptance
      }
    };
    options.result_callback=[this](const GoalHandle::WrappedResult & r) {
      if (r.code == rclcpp_action::ResultCode::CANCELED && !cancelling_) {
        goal_state_ = GoalState::idle;
        fault("导航任务被外部取消，请重新下发巡检指令");
        return;
      }
      goal_state_ = r.code == rclcpp_action::ResultCode::SUCCEEDED ?
        GoalState::succeeded : GoalState::failed;
    };
    goal_state_=GoalState::sending;goal_deadline_=Clock::now()+cfg_.action_timeout;
    action_->async_send_goal(goal,options);
  }
  Config cfg_;
  rclcpp::Node::SharedPtr nav_;
  bw_bt::HostTelemetry telemetry_;
  rclcpp_action::Client<Navigate>::SharedPtr action_;
  Endpoints mission_, execution_;
  rclcpp::Publisher<String>::SharedPtr status_pub_;
  rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr guard_sub_;
  uint64_t guard_token_{0};
  Time guard_seen_{};
  rclcpp::Subscription<String>::SharedPtr command_sub_;
  rclcpp::TimerBase::SharedPtr tick_timer_, status_timer_;
  BT::Tree tree_;
  Mode mode_{Mode::idle};
  GoalState goal_state_{GoalState::idle};
  bool cancelling_{false}, standby_reached_{false}, patrol_started_{false};
  Time goal_deadline_{}, cancel_started_{}, retry_after_{};
  size_t patrol_index_{0};
};
} // namespace

int main(int argc, char ** argv)
{
  try {
    const auto args = rclcpp::remove_ros_arguments(argc, argv);
    if (args.size() != 2 && args.size() != 3) {
      throw std::invalid_argument("Usage: bw_bt_node <config.yaml> [detected_sn] [--ros-args ...]");
    }
    Config cfg(args[1], args.size() == 3 ? args[2] : "");
    const bw_utils::DdsScope scope(cfg.nav_domain_id);
    rclcpp::InitOptions nav_options;
    nav_options.set_domain_id(cfg.nav_domain_id);
    rclcpp::init(argc, argv, nav_options);
    const auto nav_context = rclcpp::contexts::get_global_default_context();
    rclcpp::InitOptions server_options;
    server_options.set_domain_id(cfg.server_domain_id);
    server_options.auto_initialize_logging(false);
    const auto server_context = std::make_shared<rclcpp::Context>();
    {
      auto nav = std::make_shared<rclcpp::Node>("bw_bt", "/" + cfg.robot_sn, rclcpp::NodeOptions()
          .parameter_overrides({rclcpp::Parameter("use_sim_time", cfg.use_sim_time)}));
      scope.select(cfg.server_domain_id);
      server_context->init(0, nullptr, server_options);
      auto server = std::make_shared<rclcpp::Node>("bw_bt_status", "/" + cfg.robot_sn, rclcpp::NodeOptions()
          .context(server_context).use_global_arguments(false)
          .start_parameter_services(false).start_parameter_event_publisher(false));
      scope.select(cfg.nav_domain_id);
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
