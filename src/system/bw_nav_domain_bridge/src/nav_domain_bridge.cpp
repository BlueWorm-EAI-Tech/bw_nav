// Explicit per-SN allowlist. No global /cmd_vel, TF, or generic ROS graph relay.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <iostream>
#include <memory>
#include <regex>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <domain_bridge/domain_bridge.hpp>
#include <bw_serial/srv/set_ctrl_src.hpp>
#include <bw_utils/dds_scope.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Joint = sensor_msgs::msg::JointState;
using Mode = std_msgs::msg::String;
using Twist = geometry_msgs::msg::Twist;
using Power = bw_serial::srv::SetCtrlSrc;
using Header = std::shared_ptr<rmw_request_id_t>;
volatile std::sig_atomic_t stopping = 0;
void stop(int) {stopping = 1;}

struct Config {
  int nav = -1, teleop = -1;
  std::string prefix;
  double rate = 0;
  bool feedback = true, control = true;

  explicit Config(const std::vector<std::string> & args) {
    for (size_t i = 1; i < args.size(); ++i) {
      const auto & key = args[i];
      if (key == "--feedback-only") {control = false; continue;}
      if (key == "--control-only") {feedback = false; continue;}
      if (++i == args.size()) throw std::invalid_argument("Missing value for " + key);
      const auto & v = args[i];
      size_t consumed = 0;
      if (key == "--sn") {prefix = "/" + v; continue;}
      if (key == "--nav-domain") nav = std::stoi(v, &consumed);
      else if (key == "--teleop-domain") teleop = std::stoi(v, &consumed);
      else if (key == "--feedback-rate") rate = std::stod(v, &consumed);
      else throw std::invalid_argument("Unknown option " + key);
      if (consumed != v.size()) throw std::invalid_argument("Bad value for " + key);
    }
    if (nav < 0 || teleop < 0 || nav > 232 || teleop > 232 || nav == teleop ||
        !std::regex_match(prefix, std::regex("/[A-Za-z_][A-Za-z0-9_]*")) ||
        !std::isfinite(rate) || rate < 0 || (!control && !feedback)) {
      throw std::invalid_argument("Expected distinct --nav-domain/--teleop-domain, --sn, "
        "[--feedback-rate HZ] [--feedback-only | --control-only]");
    }
  }
};

// No signal-triggered shutdown until the final stop has been submitted.
rclcpp::Node::SharedPtr endpoint(
  const std::string & name, const std::string & prefix, int id, const bw_utils::DdsScope & scope) {
  scope.select(id);
  auto context = std::make_shared<rclcpp::Context>();
  rclcpp::InitOptions init;
  init.auto_initialize_logging(false).set_domain_id(id);
  context->init(0, nullptr, init);
  rclcpp::NodeOptions options;
  options.context(context).use_global_arguments(false).start_parameter_services(false)
    .start_parameter_event_publisher(false);
  return std::make_shared<rclcpp::Node>(name, prefix, options);
}

// Both domains are on this host. Reject buffered/pre-ACK commands by their DDS
// publication timestamp, not by the time the executor happened to dispatch them.
bool fresh(const rclcpp::MessageInfo & info, int64_t after, int64_t max_age_ns) {
  const auto stamp = info.get_rmw_message_info().source_timestamp;
  const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  return stamp > after && stamp <= now && now - stamp <= max_age_ns;
}

// Single-threaded executor: all ownership changes, timeouts and ACKs serialize.
class Sdk {
  rclcpp::Node::SharedPtr nav_, ext_;
  std::string mode_topic_, owner_;
  rclcpp::Publisher<Mode>::SharedPtr mode_out_;
  rclcpp::Subscription<Mode>::SharedPtr mode_in_, state_;
  rclcpp::Subscription<Joint>::SharedPtr feedback_;
  rclcpp::Publisher<Twist>::SharedPtr velocity_out_;
  rclcpp::Subscription<Twist>::SharedPtr velocity_in_;
  rclcpp::Client<Power>::SharedPtr client_;
  rclcpp::Service<Power>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr timer_;
  Header pending_;
  int64_t sequence_ = 0, armed_at_ = 0;
  uint64_t request_id_ = 0;
  Clock::time_point expires_{}, feedback_until_{}, velocity_until_{};
  bool moving_ = false;

  bool healthy() const {return Clock::now() < feedback_until_;}
  void zero() {
    if (moving_ && owner_ == "sdk") velocity_out_->publish(Twist{});
    moving_ = false;
  }
  void reject(Header header, uint64_t id, const std::string & reason) {
    Power::Response error;
    error.request_id = id;
    error.source = owner_;
    error.message = reason;
    server_->send_response(*header, error);
  }
  void invalidate(const std::string & reason) {
    zero();
    armed_at_ = 0;
    if (pending_) {
      client_->remove_pending_request(sequence_);
      auto header = pending_;
      pending_.reset();
      reject(header, request_id_, reason);
    }
  }

  // Humble's generic bridge_service does not expire unanswered calls. Keep a
  // single deferred request; retirement also prevents late ACKs rearming us.
  void power(Header header, Power::Request::SharedPtr request) {
    if (stopping || pending_ || owner_ != "sdk" || request->source != "sdk" ||
        (request->value != 0 && request->value != 1) || !client_->service_is_ready() ||
        (request->value == 1 && !healthy())) {
      reject(header, request->request_id, "SDK owner/feedback unavailable, busy or invalid request");
      return;
    }
    zero();
    armed_at_ = 0;
    pending_ = header;
    request_id_ = request->request_id;
    expires_ = Clock::now() + 1s;
    sequence_ = client_->async_send_request(request,
      [this, header, request](rclcpp::Client<Power>::SharedFuture future) {
        if (pending_ != header) return;
        pending_.reset();
        const auto response = future.get();
        if (stopping || Clock::now() >= expires_ || owner_ != "sdk" ||
            response->request_id != request->request_id ||
            (response->success && (!response->authorized || response->source != "sdk" ||
             request->control_epoch == 0 || response->control_epoch != request->control_epoch ||
             (request->value == 1 && !healthy())))) {
          reject(header, request->request_id, "Invalid or expired SDK acknowledgment");
          return;
        }
        if (response->success && request->value == 1) {
          armed_at_ = rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds();
        }
        server_->send_response(*header, *response);
      }).request_id;
  }

  void tick() {
    const auto now = Clock::now();
    if (moving_ && now >= velocity_until_) zero();
    if ((armed_at_ && !healthy()) || (pending_ && now >= expires_)) {
      invalidate("SDK feedback or service timeout");
    }
    // Only advertise a nav-side mode subscriber after the downstream router
    // matches. This makes a one-shot source request safe during discovery.
    if (!mode_in_ && !owner_.empty() && healthy() && client_->service_is_ready() &&
        mode_out_->get_subscription_count()) {
      mode_in_ = nav_->create_subscription<Mode>(mode_topic_, 1,
        [this](Mode::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
          if (stopping || !fresh(info, 0, 1000000000)) return;
          if (msg->data == "sdk" && owner_ == "none" && healthy() && client_->service_is_ready()) {
            mode_out_->publish(*msg);
          } else if (msg->data == "none" && owner_ == "sdk") {
            invalidate("SDK released");
            mode_out_->publish(*msg);
          }
        });
    }
  }

public:
  Sdk(rclcpp::Node::SharedPtr nav, rclcpp::Node::SharedPtr ext, const std::string & prefix)
  : nav_(nav), ext_(ext), mode_topic_(prefix + "/sys/input_mode") {
    const auto speed = prefix + "/input/sdk/cmd_vel";
    const auto service = prefix + "/set_ctrl_src";
    mode_out_ = ext_->create_publisher<Mode>(mode_topic_, 1);
    velocity_out_ = ext_->create_publisher<Twist>(speed, 1);
    state_ = ext_->create_subscription<Mode>(prefix + "/sys/input_mode_state",
      rclcpp::QoS(1).reliable().transient_local(), [this](Mode::ConstSharedPtr msg) {
        if (owner_ == msg->data) return;
        owner_ = msg->data;
        invalidate("SDK owner changed");
      });
    feedback_ = ext_->create_subscription<Joint>(prefix + "/joint_states_fdb_V3",
      rclcpp::QoS(1).best_effort(), [this](Joint::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
        if (!msg->name.empty() && msg->name.size() == msg->position.size() &&
            std::all_of(msg->position.begin(), msg->position.end(), [](double q){return std::isfinite(q);}) &&
            fresh(info, 0, 500000000)) feedback_until_ = Clock::now() + 500ms;
      });
    client_ = ext_->create_client<Power>(service);
    server_ = nav_->create_service<Power>(service,
      [this](Header header, Power::Request::SharedPtr msg) {power(header, msg);});
    velocity_in_ = nav_->create_subscription<Twist>(speed, 1,
      [this](Twist::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
        if (stopping || owner_ != "sdk" || !armed_at_ || !healthy()) return;
        const double x = msg->linear.x, y = msg->linear.y, w = msg->angular.z;
        if (!fresh(info, armed_at_, 250000000) || !std::isfinite(x) || !std::isfinite(y) ||
            !std::isfinite(w) || msg->angular.x != 0 || msg->angular.y != 0 || msg->linear.z != 0) {
          zero();
          return;
        }
        velocity_out_->publish(*msg);
        moving_ = x != 0 || y != 0 || w != 0;
        velocity_until_ = Clock::now() + 250ms;
      });
    timer_ = nav_->create_wall_timer(10ms, [this](){tick();});
  }
  void finish() {
    if (moving_ && owner_ == "sdk") {
      zero();
      velocity_out_->wait_for_all_acked(100ms);
    }
  }
};

void run(const Config & c, const bw_utils::DdsScope & scope) {
  const auto role = c.control ? "bw_sdk_bridge" : "bw_feedback_bridge";
  domain_bridge::DomainBridgeOptions options;
  // domain_bridge 另建自己的两个 context，不能只隔离下方手动创建的端点。
  options.name(c.prefix.substr(1) + "_" + role);
  options.on_new_domain_callback([&scope](size_t domain) {scope.select(static_cast<int>(domain));});
  domain_bridge::DomainBridge bridge(options);
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Node::SharedPtr nav, ext;
  if (c.control || c.rate > 0) {
    nav = endpoint(std::string(role) + "_nav", c.prefix, c.nav, scope);
    ext = endpoint(std::string(role) + "_external", c.prefix, c.teleop, scope);
    executor.add_node(nav);
    executor.add_node(ext);
  }
  std::unique_ptr<Sdk> sdk;
  if (c.control) {
    domain_bridge::QosOptions qos;
    qos.depth(1).reliability(rclcpp::ReliabilityPolicy::Reliable)
      .durability(rclcpp::DurabilityPolicy::TransientLocal).lifespan(-1).deadline(-1);
    domain_bridge::TopicBridgeOptions state;
    state.qos_options(qos).auto_remove(domain_bridge::TopicBridgeOptions::AutoRemove::OnNoPublisher);
    bridge.bridge_topic(c.prefix + "/sys/input_mode_state", "std_msgs/msg/String", c.teleop, c.nav, state);
    sdk = std::make_unique<Sdk>(nav, ext, c.prefix);
  }
  Clock::time_point last{};
  rclcpp::Subscription<Joint>::SharedPtr throttled;
  if (c.feedback) {
    const auto topic = c.prefix + "/joint_states_fdb_V3";
    if (c.rate == 0) {
      domain_bridge::QosOptions qos;
      qos.depth(1).lifespan(-1).deadline(-1);
      domain_bridge::TopicBridgeOptions feedback;
      feedback.qos_options(qos);
      bridge.bridge_topic(topic, "sensor_msgs/msg/JointState", c.teleop, c.nav, feedback);
    } else {
      auto pub = nav->create_publisher<Joint>(topic, 1);
      throttled = ext->create_subscription<Joint>(topic, rclcpp::QoS(1).best_effort(),
        [pub, interval = std::chrono::duration<double>(1.0 / c.rate), &last]
        (Joint::ConstSharedPtr msg) {
          const auto now = Clock::now();
          if (last == Clock::time_point{} || now - last >= interval) {
            pub->publish(*msg);
            last = now;
          }
        });
    }
  }
  scope.select(c.nav);
  bridge.add_to_executor(executor);
  std::cout << role << " " << c.prefix << " nav=" << c.nav << " teleop=" << c.teleop
            << " control=" << c.control << " feedback=" << c.feedback << " rate=" << c.rate << std::endl;
  try {
    while (!stopping && rclcpp::ok()) executor.spin_once(10ms);
  } catch (...) {
    if (sdk) sdk->finish();
    throw;
  }
  if (sdk) sdk->finish();
}
}  // namespace

int main(int argc, char ** argv) {
  std::signal(SIGINT, stop);
  std::signal(SIGTERM, stop);
  try {
    const Config config(rclcpp::remove_ros_arguments(argc, argv));
    const bw_utils::DdsScope scope(config.nav);
    rclcpp::InitOptions init;
    init.set_domain_id(config.nav);
    rclcpp::init(argc, argv, init, rclcpp::SignalHandlerOptions::None);
    run(config, scope);
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & e) {
    std::cerr << "nav_domain_bridge: " << e.what() << std::endl;
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
