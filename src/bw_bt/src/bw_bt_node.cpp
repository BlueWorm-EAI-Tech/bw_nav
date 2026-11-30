#include "host_telemetry.hpp"
#include <action_msgs/msg/goal_status_array.hpp>
#include <action_msgs/srv/cancel_goal.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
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
using Json = bw_bt::Json;
using String = std_msgs::msg::String;

struct Config {
  explicit Config(const std::string & file) {
    auto y=YAML::LoadFile(file);
    nav_domain_id=y["nav_domain_id"].as<int>();
    server_domain_id=y["server_domain_id"].as<int>();
    if (nav_domain_id<0 || nav_domain_id>232 || server_domain_id<0 || server_domain_id>232 || nav_domain_id==server_domain_id)
      throw std::invalid_argument("ROS domain IDs must be distinct and in 0..232");
    robot_sn=y["robot_sn"].as<std::string>();
    if (!std::regex_match(robot_sn,std::regex("[A-Za-z0-9_]+"))) throw std::invalid_argument("Configure robot_sn");
    auto prefix="/"+robot_sn;
    command_topic=prefix+"/patrol/navigation/command";
    result_topic=prefix+"/patrol/navigation/result";
    lease_topic=prefix+"/patrol/navigation/lease";
    status_topic=prefix+"/navigation/state";
    state_file=y["state_file"].as<std::string>();
    snapshot_root=y["map_snapshot_root"].as<std::string>();
    route_snapshot_id=y["route_snapshot_id"].as<std::string>("");
    if (!std::filesystem::path(state_file).is_absolute() || !std::filesystem::path(snapshot_root).is_absolute())
      throw std::invalid_argument("State and map snapshot paths must be absolute");
    navigate_action=y["navigate_action"].as<std::string>();
    robot_base_frame=y["robot_base_frame"].as<std::string>();
    map_topic=y["map_topic"].as<std::string>();
    diagnostics_topic=y["diagnostics_topic"].as<std::string>();
    odom_topic=y["odom_topic"].as<std::string>();
    mission_actions=y["mission_actions"].as<std::vector<std::string>>();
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
    tick_period=seconds(1./positive(y,"tick_hz"));status_period=seconds(1./positive(y,"status_hz"));
    action_timeout=seconds(positive(y,"action_timeout_sec"));retry=seconds(positive(y,"retry_sec"));
    pose_max_age_sec=positive(y,"pose_max_age_sec");use_sim_time=y["use_sim_time"].as<bool>();
  }
  int nav_domain_id,server_domain_id;
  std::string robot_sn,command_topic,result_topic,lease_topic,status_topic,state_file,snapshot_root,route_snapshot_id;
  std::string navigate_action,robot_base_frame,map_topic,diagnostics_topic,odom_topic;
  std::vector<std::string> mission_actions,execution_actions;
  std::array<Pose,2> patrol;
  Duration tick_period,status_period,action_timeout,retry;
  double pose_max_age_sec;bool use_sim_time;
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
  : cfg_(std::move(cfg)),nav_(std::move(nav)),
    telemetry_(nav_,cfg_.snapshot_root,cfg_.robot_sn,cfg_.robot_base_frame,cfg_.pose_max_age_sec,
      cfg_.map_topic,cfg_.diagnostics_topic,cfg_.odom_topic) {
    result_pub_=server->create_publisher<String>(cfg_.result_topic,10);
    status_pub_=server->create_publisher<String>(cfg_.status_topic,1);
    protocol_=std::make_unique<bw_bt::PatrolProtocol>(cfg_.state_file,[this](const Json & j) {
      String m;m.data=j.dump();result_pub_->publish(m);
    });
    action_=rclcpp_action::create_client<Navigate>(nav_,cfg_.navigate_action);
    permit_pub_=nav_->create_publisher<std_msgs::msg::Bool>("/"+cfg_.robot_sn+"/patrol/motion_permit",1);
    for (const auto & name:cfg_.mission_actions) mission_.push_back(std::make_unique<CancelEndpoint>(*nav_,name));
    for (const auto & name:cfg_.execution_actions) execution_.push_back(std::make_unique<CancelEndpoint>(*nav_,name));
    command_sub_=server->create_subscription<String>(cfg_.command_topic,10,[this](String::ConstSharedPtr m) {
      try {
        if (m->data.size()>16384) return;
        auto c=Json::parse(m->data);telemetry_.update();
        auto before=protocol_->request();
        protocol_->command(c,telemetry_.start_error(cfg_.route_snapshot_id,cfg_.patrol));
        if (c.value("action",std::string())=="start" && protocol_->phase()=="starting" && before!=protocol_->request()) {
          patrol_index_=0;goal_state_=GoalState::idle;
          // Clear any external Nav2 goal before starting this round.
          begin_cancel();
        }
      } catch (const std::exception & e) {RCLCPP_WARN(nav_->get_logger(),"Invalid patrol command: %s",e.what());}
    });
    lease_sub_=server->create_subscription<String>(cfg_.lease_topic,10,[this](String::ConstSharedPtr m) {
      try {if (m->data.size()<=16384) protocol_->lease(Json::parse(m->data));}
      catch (const std::exception & e) {RCLCPP_WARN(nav_->get_logger(),"Invalid patrol lease: %s",e.what());}
    });
    BT::BehaviorTreeFactory factory;
    factory.registerSimpleCondition("PatrolRequested",[this](BT::TreeNode &) {
      return protocol_->wants_patrol()?BTStatus::SUCCESS:BTStatus::FAILURE;
    });
    auto leaf=[&factory](const std::string & id,std::function<BTStatus()> step) {
      factory.registerBuilder({BT::NodeType::ACTION,id,PollAction::providedPorts(),""},
        [step](const std::string & name,const BT::NodeConfiguration & c) {return std::make_unique<PollAction>(name,c,step);});
    };
    leaf("PatrolBetweenPoints",[this](){return patrol();});
    leaf("StopNavigation",[this](){return stop();});
    tree_=factory.createTreeFromFile(ament_index_cpp::get_package_share_directory("bw_bt")+"/behavior_trees/patrol.xml");
    tick_timer_=nav_->create_wall_timer(cfg_.tick_period,[this,&server_executor]() {
      server_executor.spin_some();telemetry_.update();protocol_->tick();
      if (protocol_->phase()=="running" && !telemetry_.valid()) protocol_->stop("地图或定位失效");
      std_msgs::msg::Bool permit;
      permit.data=protocol_->phase()=="running" && protocol_->allowed() && telemetry_.valid() &&
        !cancelling_ && goal_state_==GoalState::active;
      permit_pub_->publish(permit);
      tree_.tickRoot();
    });
    status_timer_=nav_->create_wall_timer(cfg_.status_period,[this]() {
      String m;m.data=telemetry_.report(boot_,++sequence_,protocol_->navigation()).dump();status_pub_->publish(m);
    });
  }
private:
  enum class GoalState {idle,sending,active,succeeded,failed};
  using Endpoints=std::vector<std::unique_ptr<CancelEndpoint>>;
  bool own_goal_pending() const {return goal_state_==GoalState::sending || goal_state_==GoalState::active;}
  void begin_cancel() {
    if (cancelling_) return;
    cancelling_=true;
    for (auto & e:mission_) e->reset();
    for (auto & e:execution_) e->reset();
  }
  bool cancel() {
    bool complete=true;
    for (auto & e:mission_) if (!e->step(Clock::now(),cfg_.action_timeout,cfg_.retry)) complete=false;
    if (!complete || own_goal_pending()) return false;
    for (auto & e:execution_) if (!e->step(Clock::now(),cfg_.action_timeout,cfg_.retry)) complete=false;
    if (!complete) return false;
    cancelling_=false;goal_state_=GoalState::idle;return true;
  }
  BTStatus stop() {
    if (!protocol_->needs_stop()) return BTStatus::SUCCESS;
    begin_cancel();
    if (cancel() && telemetry_.stationary()) protocol_->stopped();
    return protocol_->needs_stop()?BTStatus::RUNNING:BTStatus::SUCCESS;
  }
  BTStatus patrol() {
    if (cancelling_ && !cancel()) return BTStatus::RUNNING;
    if (!protocol_->allowed()) return BTStatus::RUNNING;
    const auto error=telemetry_.start_error(cfg_.route_snapshot_id,cfg_.patrol);
    if (!error.empty()) {protocol_->stop(error);return BTStatus::RUNNING;}
    if (goal_state_==GoalState::sending) {
      if (Clock::now()>=goal_deadline_) protocol_->stop("等待Nav2接受目标超时");
      return BTStatus::RUNNING;
    }
    if (goal_state_==GoalState::active) {
      if (!action_->action_server_is_ready()) protocol_->stop("Nav2服务失联");
      return BTStatus::RUNNING;
    }
    if (goal_state_==GoalState::failed) {protocol_->stop("Nav2导航失败");return BTStatus::RUNNING;}
    if (goal_state_==GoalState::succeeded) {patrol_index_=1-patrol_index_;goal_state_=GoalState::idle;}
    if (!action_->action_server_is_ready()) {protocol_->stop("Nav2服务不可用");return BTStatus::RUNNING;}
    send_goal(cfg_.patrol[patrol_index_]);return BTStatus::RUNNING;
  }
  void send_goal(const Pose & p) {
    Navigate::Goal goal;goal.pose.header.frame_id="map";goal.pose.header.stamp=nav_->now();
    goal.pose.pose.position.x=p[0];goal.pose.pose.position.y=p[1];
    goal.pose.pose.orientation.z=std::sin(p[2]/2.);goal.pose.pose.orientation.w=std::cos(p[2]/2.);
    rclcpp_action::Client<Navigate>::SendGoalOptions options;
    options.goal_response_callback=[this](GoalHandle::SharedPtr h) {
      goal_state_=h?GoalState::active:GoalState::failed;
      if (h && protocol_->wants_patrol() && !cancelling_) protocol_->started();
      if (h && (cancelling_ || !protocol_->wants_patrol())) {
        cancelling_=false;begin_cancel(); // cancel-all may precede a late acceptance
      }
    };
    options.result_callback=[this](const GoalHandle::WrappedResult & r) {
      goal_state_=r.code==rclcpp_action::ResultCode::SUCCEEDED?GoalState::succeeded:GoalState::failed;
    };
    goal_state_=GoalState::sending;goal_deadline_=Clock::now()+cfg_.action_timeout;
    action_->async_send_goal(goal,options);
  }
  Config cfg_;rclcpp::Node::SharedPtr nav_;bw_bt::HostTelemetry telemetry_;
  std::unique_ptr<bw_bt::PatrolProtocol> protocol_;
  rclcpp_action::Client<Navigate>::SharedPtr action_;Endpoints mission_,execution_;
  rclcpp::Publisher<String>::SharedPtr result_pub_,status_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr permit_pub_;
  rclcpp::Subscription<String>::SharedPtr command_sub_,lease_sub_;
  rclcpp::TimerBase::SharedPtr tick_timer_,status_timer_;BT::Tree tree_;
  GoalState goal_state_{GoalState::idle};bool cancelling_{false};
  Time goal_deadline_{};size_t patrol_index_{0};std::string boot_=bw_bt::new_uuid();uint64_t sequence_{0};
};
} // namespace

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
