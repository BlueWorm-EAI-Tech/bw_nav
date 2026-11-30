#pragma once
#include "patrol_protocol.hpp"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <openssl/sha.h>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/time.h>
#include <vector>
#include <array>
#include <map>

namespace bw_bt {
class HostTelemetry {
public:
  HostTelemetry(rclcpp::Node::SharedPtr node,std::filesystem::path root,std::string sn,
    std::string base,double timeout,const std::string & map_topic,const std::string & diagnostics,
    const std::string & odometry)
  : node_(std::move(node)),root_(std::move(root)),sn_(std::move(sn)),base_(std::move(base)),timeout_(timeout),
    buffer_(node_->get_clock()),listener_(buffer_,node_,false) {
    map_sub_=node_->create_subscription<nav_msgs::msg::OccupancyGrid>(map_topic,
      rclcpp::QoS(1).reliable().transient_local(),[this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m){map(*m);});
    diag_sub_=node_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(diagnostics,10,
      [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr m){diagnostic(*m);});
    odom_sub_=node_->create_subscription<nav_msgs::msg::Odometry>(odometry,rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m){
        odom_seen_=steady_now();odom_age_=age(m->header.stamp);
        speed_=std::abs(m->twist.twist.linear.x)+std::abs(m->twist.twist.linear.y)+std::abs(m->twist.twist.angular.z);
      });
  }
  void update() {
    pose_valid_=false;
    try {
      auto t=buffer_.lookupTransform("map",base_,tf2::TimePointZero);
      const auto & p=t.transform.translation;const auto & q=t.transform.rotation;
      pose_age_=age(t.header.stamp);
      const double norm=std::sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w);
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(norm) || norm<1e-8 ||
        pose_age_<-.1 || pose_age_>timeout_ || (t.header.stamp.sec==0 && t.header.stamp.nanosec==0)) {
        pose_valid_=false;
      } else {
        x_=p.x;y_=p.y;orientation_={q.x/norm,q.y/norm,q.z/norm,q.w/norm};pose_valid_=true;
      }
    } catch (const tf2::TransformException &) {}
    try {
      auto pointer=read_json(root_/"active.json");auto id=pointer.at("snapshot_id").get<std::string>();
      if (!std::regex_match(id,std::regex("[0-9a-f]{64}"))) throw std::runtime_error("Invalid snapshot identity");
      auto folder=root_/"releases"/id;
      if (std::filesystem::is_symlink(folder)) throw std::runtime_error("Snapshot symlink is forbidden");
      auto source=read_json(folder/"source-manifest.json");
      if (source.at("snapshot_id")!=id || source.at("occupancy_digest")!=map_.at("occupancy_digest"))
        throw std::runtime_error("Loaded /map differs from active snapshot");
      auto expected=source.at("geometry"),actual=map_.at("geometry");
      if (expected.at("width")!=actual.at("width") || expected.at("height")!=actual.at("height") ||
        std::abs(expected.at("resolution").get<double>()-actual.at("resolution").get<double>())>1e-7)
        throw std::runtime_error("Map geometry differs from active snapshot");
      for (int i=0;i<3;++i) if (std::abs(expected.at("origin")[i].get<double>()-actual.at("origin")[i].get<double>())>1e-7)
        throw std::runtime_error("Map origin differs from active snapshot");
      map_["snapshot_id"]=id;map_ready_=true;map_error_.clear();
    } catch (const std::exception & e) {map_ready_=false;map_error_=e.what();}
  }
  bool localization_valid() const {
    double a=alignment_age_+steady_now()-alignment_seen_;
    return alignment_ok_ && a>=0 && a<=timeout_;
  }
  bool valid() const {return pose_valid_ && localization_valid() && map_ready_;}
  bool stationary() const {
    return steady_now()-odom_seen_<.5 && odom_age_>=-.1 && odom_age_+steady_now()-odom_seen_<.5 && std::isfinite(speed_) && speed_<.025;
  }
  std::string start_error(const std::string & route_snapshot,const std::array<std::array<double,3>,2> & points) const {
    if (!map_ready_) return "宿主机实际地图与快照不一致："+map_error_;
    if (!valid()) return "宿主机定位诊断或TF无效";
    if (route_snapshot.empty() || route_snapshot!=map_.at("snapshot_id").get<std::string>()) return "巡检点尚未绑定当前地图快照";
    if (points[0][0]==points[1][0] && points[0][1]==points[1][1]) return "两个巡检点不能相同";
    auto g=map_.at("geometry");double resolution=g.at("resolution");
    for (const auto & p:points) {
      if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2])) return "巡检坐标未配置";
      int x=static_cast<int>(std::floor((p[0]-g.at("origin")[0].get<double>())/resolution));
      int y=static_cast<int>(std::floor((p[1]-g.at("origin")[1].get<double>())/resolution));
      if (x<0 || y<0 || x>=g.at("width").get<int>() || y>=g.at("height").get<int>() ||
        cells_[static_cast<size_t>(y)*g.at("width").get<size_t>()+x]!=0) return "巡检点越界或不在已知可通行区域";
    }
    return "";
  }
  Json report(const std::string & boot,uint64_t sequence,const Json & navigation) const {
    Json value={{"protocol",1},{"robot_sn",sn_},{"boot_id",boot},{"sequence",sequence},{"observed_at",wall_now()},
      {"frame_id","map"},{"child_frame_id",base_},{"pose_valid",pose_valid_},{"localization_valid",localization_valid()},
      {"pose_age_seconds",std::max(0.,std::max(pose_age_,alignment_age_+steady_now()-alignment_seen_))},
      {"position_error",map_ready_?"定位诊断或TF不可用":map_error_},{"navigation",navigation}};
    value["map"]=map_ready_?map_:Json(nullptr);
    value["x"]=pose_valid_?Json(x_):Json(nullptr);value["y"]=pose_valid_?Json(y_):Json(nullptr);
    value["orientation"]=pose_valid_?Json(orientation_):Json(nullptr);
    return value;
  }
private:
  double age(const builtin_interfaces::msg::Time & stamp) const {
    return (node_->now()-rclcpp::Time(stamp,node_->get_clock()->get_clock_type())).seconds();
  }
  void map(const nav_msgs::msg::OccupancyGrid & message) {
    map_ready_=false;
    const auto & info=message.info;const auto & o=info.origin;
    if (message.header.frame_id!="map" || !info.width || !info.height ||
      message.data.size()!=static_cast<size_t>(info.width)*info.height || message.data.size()>16000000 ||
      !std::isfinite(info.resolution) || info.resolution<=0 ||
      !std::isfinite(o.position.x) || !std::isfinite(o.position.y) ||
      !std::isfinite(o.orientation.x) || !std::isfinite(o.orientation.y) ||
      !std::isfinite(o.orientation.z) || !std::isfinite(o.orientation.w) ||
      std::abs(o.orientation.x)>1e-6 || std::abs(o.orientation.y)>1e-6 ||
      std::abs(o.orientation.z)>1e-6 || std::abs(std::abs(o.orientation.w)-1)>1e-6) {map_=Json::object();return;}
    unsigned char bytes[SHA256_DIGEST_LENGTH];
    SHA256(reinterpret_cast<const unsigned char *>(message.data.data()),message.data.size(),bytes);
    std::ostringstream fingerprint;
    for (auto b:bytes) fingerprint << std::hex << std::setfill('0') << std::setw(2) << static_cast<int>(b);
    map_={{"occupancy_digest",fingerprint.str()},{"geometry",{{"width",info.width},{"height",info.height},
      {"resolution",info.resolution},{"origin",{o.position.x,o.position.y,0.}}}}};
    cells_=message.data;
  }
  void diagnostic(const diagnostic_msgs::msg::DiagnosticArray & message) {
    for (const auto & item:message.status) if (item.name=="lidar_localization_ros2/alignment") {
      alignment_ok_=false;alignment_seen_=steady_now();alignment_age_=age(message.header.stamp);
      try {
        std::map<std::string,std::string> fields;
        for (const auto & field:item.values) fields[field.key]=field.value;
        double fitness=std::stod(fields.at("fitness_score"));
        double gap=fields.count("accepted_gap_sec")?std::stod(fields.at("accepted_gap_sec")):0.;
        alignment_ok_=item.level==0 && fields.at("has_converged")=="true" && fields.at("failure_category")=="healthy" &&
          fields["reinitialization_requested"]!="true" && std::isfinite(fitness) && std::isfinite(gap) &&
          gap>=0 && gap<=timeout_ && alignment_age_>=-.1;
      } catch (const std::exception &) {}
    }
  }
  rclcpp::Node::SharedPtr node_;std::filesystem::path root_;std::string sn_,base_;double timeout_;
  tf2_ros::Buffer buffer_;tf2_ros::TransformListener listener_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  Json map_=Json::object();std::vector<int8_t> cells_;
  bool map_ready_{false},pose_valid_{false},alignment_ok_{false};std::string map_error_="等待/map和地图快照";
  double x_{0},y_{0},pose_age_{0},alignment_age_{0},alignment_seen_{-1e9},odom_seen_{-1e9},odom_age_{0},speed_{0};
  std::array<double,4> orientation_{};
};
}  // namespace bw_bt
