#pragma once
#include <algorithm>
// 云端轮次身份、去重、独立截止及租约。ROS/行为树只执行这里确认过的意图。
#include <nlohmann/json.hpp>
#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <random>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

namespace bw_bt {
using Json = nlohmann::json;
inline double wall_now() {
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}
inline double steady_now() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
inline bool uuid(const std::string & value) {
  static const std::regex pattern("[0-9a-fA-F]{8}-[0-9a-fA-F]{4}-[0-9a-fA-F]{4}-[0-9a-fA-F]{4}-[0-9a-fA-F]{12}");
  return std::regex_match(value, pattern);
}
inline std::string new_uuid() {
  std::random_device source; std::ostringstream out;
  for (int i=0;i<16;++i) {
    if (i==4 || i==6 || i==8 || i==10) out << '-';
    unsigned int b=source() & 255;
    if (i==6) b=(b & 15) | 64;
    if (i==8) b=(b & 63) | 128;
    out << std::hex << std::setfill('0') << std::setw(2) << b;
  }
  return out.str();
}
inline Json read_json(const std::filesystem::path & path) {
  if (std::filesystem::is_symlink(path) || !std::filesystem::is_regular_file(path) ||
    std::filesystem::file_size(path)>1024*1024) throw std::runtime_error("Invalid JSON state file");
  std::ifstream stream(path); Json result; stream >> result; return result;
}
inline void save_json(const std::filesystem::path & path, const Json & value) {
  auto temporary=path; temporary += ".tmp";
  const auto data=value.dump();
  int fd=::open(temporary.c_str(), O_WRONLY|O_CREAT|O_TRUNC|O_NOFOLLOW, 0600);
  if (fd<0) throw std::runtime_error("Cannot open durable patrol state");
  size_t offset=0;
  while (offset<data.size()) {
    auto written=::write(fd,data.data()+offset,data.size()-offset);
    if (written<=0) {::close(fd);throw std::runtime_error("Cannot persist patrol state");}
    offset+=static_cast<size_t>(written);
  }
  if (::fsync(fd)!=0) {::close(fd);throw std::runtime_error("Cannot sync patrol state");}
  ::close(fd);std::filesystem::rename(temporary,path);
  fd=::open(path.parent_path().c_str(),O_RDONLY|O_DIRECTORY);
  if (fd>=0) {::fsync(fd);::close(fd);}
}
inline double epoch(const std::string & value) {
  static const std::regex pattern("([0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9]{2}:[0-9]{2}:[0-9]{2})(\\.[0-9]+)?(Z|[+-][0-9]{2}:[0-9]{2})");
  std::smatch parts;
  if (!std::regex_match(value,parts,pattern)) throw std::runtime_error("Timestamp must have timezone");
  std::tm tm{};std::istringstream input(parts[1].str());input >> std::get_time(&tm,"%Y-%m-%dT%H:%M:%S");
  if (input.fail()) throw std::runtime_error("Invalid timestamp");
  double result=static_cast<double>(::timegm(&tm));
  if (parts[2].matched) result+=std::stod(parts[2].str());
  auto zone=parts[3].str();
  if (zone!="Z") {
    int hours=std::stoi(zone.substr(1,2)),minutes=std::stoi(zone.substr(4,2));
    if (hours>23 || minutes>59) throw std::runtime_error("Invalid UTC offset");
    result-=(zone[0]=='+'?1:-1)*(hours*3600+minutes*60);
  }
  return result;
}
inline Json reply(const Json & request,const std::string & state,const std::string & error="") {
  Json value={{"state",state},{"error",error}};
  for (const auto & key:{"command_uid","queue_id","run_uid","generation","action"}) value[key]=request.at(key);
  return value;
}
inline void validate_command(const Json & value) {
  if (!value.is_object() || !value.at("protocol").is_number_integer() || value.at("protocol")!=1 ||
    !value.at("generation").is_number_integer() || value.at("generation").get<int64_t>()<1)
    throw std::runtime_error("Invalid patrol protocol/generation");
  for (const auto & key:{"command_uid","run_uid","identity_uid"})
    if (!uuid(value.at(key).get<std::string>())) throw std::runtime_error("Invalid patrol UUID");
  auto queue=value.at("queue_id").get<std::string>();
  if (queue.empty() || queue.size()>64) throw std::runtime_error("Invalid queue identity");
  if (value.at("action")!="start" && value.at("action")!="stop") throw std::runtime_error("Invalid patrol action");
  if (epoch(value.at("starts_at"))>=epoch(value.at("ends_at"))) throw std::runtime_error("Invalid patrol time window");
}

class PatrolProtocol {
public:
  explicit PatrolProtocol(const std::filesystem::path & path,std::function<void(const Json &)> send)
  : path_(path),send_(std::move(send)) {
    std::filesystem::create_directories(path.parent_path());
    auto lock=path;lock += ".lock";
    lock_=::open(lock.c_str(),O_CREAT|O_RDWR|O_NOFOLLOW,0600);
    if (lock_<0 || ::flock(lock_,LOCK_EX|LOCK_NB)!=0) throw std::runtime_error("Another bw_bt owns patrol state");
    if (std::filesystem::exists(path)) state_=read_json(path);
    if (!state_.is_object() || !state_.contains("phase") || !state_.contains("generation") ||
      !state_.at("generation").is_number_integer() || !state_.contains("retired") ||
      !state_.at("retired").is_array() || !state_.contains("queue_id") || !state_.at("queue_id").is_string() ||
      (phase()!="starting" && phase()!="running" && phase()!="stopping" && phase()!="stopped"))
      throw std::runtime_error("Patrol state is corrupt");
    if (state_.contains("request")) validate_command(state_.at("request"));
    if (phase()!="stopped" && !state_.contains("request")) throw std::runtime_error("Missing patrol request");
    if (phase()!="stopped") {
      state_["phase"]="stopping";state_["reason"]="宿主巡检进程重启，等待停止确认";persist();
    }
  }
  ~PatrolProtocol() {if (lock_>=0) ::close(lock_);}
  std::string phase() const {return state_.at("phase").get<std::string>();}
  bool wants_patrol() const {return phase()=="starting" || phase()=="running";}
  bool needs_stop() const {return phase()=="stopping";}
  Json request() const {return state_.value("request",Json::object());}
  Json navigation() const {
    Json value={{"phase",phase()},{"error",state_.value("reason",std::string())}};
    if (state_.contains("request")) for (const auto & key:{"queue_id","run_uid","generation"}) value[key]=state_["request"][key];
    return value;
  }
  void command(const Json & c,const std::string & precondition="") {
    validate_command(c);
    auto respond=[&](const std::string & s,const std::string & e=""){send_(reply(c,s,e));};
    const auto uid=c.at("command_uid").get<std::string>();
    if (state_.contains("rejected") && state_["rejected"].contains(uid)) {
      respond("failed",state_["rejected"][uid].get<std::string>());return;
    }
    const bool same_queue=c["queue_id"]==state_["queue_id"];
    for (const auto & old:state_["retired"]) if (c["queue_id"]==old) {respond("failed","控制队列已退役");return;}
    auto generation=c["generation"].get<int64_t>();
    if (same_queue && generation<state_["generation"].get<int64_t>()) {respond("failed","旧巡检轮次已失效");return;}
    if (!same_queue && phase()!="stopped") {respond("pending","上一控制队列尚未停止");return;}
    bool same_run=same_queue && c["generation"]==state_["generation"];
    if (state_.contains("request") && c["command_uid"]==state_["request"]["command_uid"] && c!=state_["request"])
      {respond("failed","同一命令UUID的内容不能改变");return;}
    if (same_run && state_.contains("request") && (c["run_uid"]!=state_["request"]["run_uid"] ||
      c["identity_uid"]!=state_["request"]["identity_uid"]))
      {respond("failed","轮次UUID与代次不一致");return;}
    if (c["action"]=="start") {
      if (wall_now()<epoch(c["starts_at"]) || wall_now()>=epoch(c["ends_at"]))
        {state_["rejected"][uid]="巡检启动未到时间或已过期";persist();respond("failed","巡检启动未到时间或已过期");return;}
      if (same_run) {
        if (wants_patrol()) {respond(phase()=="running"?"running":"pending");return;}
        respond("failed","本轮已经结束或中断，禁止恢复旧启动");return;
      }
      if (phase()!="stopped") {respond("pending","上一轮巡检尚未停止");return;}
      if (!precondition.empty()) {
        state_["rejected"][uid]=precondition;persist();respond("failed",precondition);return;
      }
    } else if (phase()!="stopped" && !same_run) {
      respond("failed","停止请求不属于当前巡检轮次");return;
    }
    if (!same_queue) {
      if (!state_["queue_id"].get<std::string>().empty()) state_["retired"].push_back(state_["queue_id"]);
      state_["queue_id"]=c["queue_id"];
    }
    state_["generation"]=generation;state_["request"]=c;state_["reason"]="";
    if (c["action"]=="start") {
      state_["phase"]="starting";lease_until_=steady_now()+5;allowed_=false;
      deadline_=steady_now()+std::max(0.,epoch(c["ends_at"])-wall_now());
    } else state_["phase"]="stopping";
    persist();respond(phase()=="stopped"?"stopped":"pending");
  }
  void lease(const Json & value) {
    if (!wants_patrol() || value.at("protocol")!=1) return;
    for (const auto & key:{"queue_id","run_uid","generation","identity_uid"})
      if (value.at(key)!=state_["request"].at(key)) return;
    auto boot=value.at("agent_boot_id").get<std::string>();
    if (!uuid(boot) || !value.at("sequence").is_number_integer()) return;
    if (retired_boots_.count(boot)) return;
    auto seq=value.at("sequence").get<int64_t>();
    if (lease_boot_==boot && seq<=lease_seq_) return;
    const double observed=value.at("observed_at").get<double>();
    const double age=wall_now()-observed;
    const double ttl=value.at("ttl_seconds").get<double>();
    const bool allowed=value.at("control_allowed").get<bool>();
    if (!std::isfinite(age) || !std::isfinite(ttl) || age<-.5 || ttl<=0 || ttl>5 || age>=ttl) return;
    if (!lease_boot_.empty() && lease_boot_!=boot && observed<=lease_observed_) return;
    if (!lease_boot_.empty() && lease_boot_!=boot) retired_boots_.insert(lease_boot_);
    lease_boot_=boot;lease_seq_=seq;lease_observed_=observed;lease_until_=steady_now()+ttl-std::max(0.,age);
    allowed_=allowed;
    if (!allowed_ && phase()=="running") stop("人工控制接管或设备健康检查未通过");
  }
  bool allowed() const {return wants_patrol() && allowed_ && steady_now()<lease_until_;}
  void tick() {
    if (wants_patrol() && (wall_now()>=epoch(state_["request"]["ends_at"]) || steady_now()>=deadline_)) stop("巡检时间已结束");
    if (wants_patrol() && steady_now()>=lease_until_) stop("容器控制租约已过期");
  }
  void started() {
    if (phase()=="starting") {state_["phase"]="running";persist();send_(reply(request(),"running"));}
  }
  void stopped() {
    if (needs_stop()) {state_["phase"]="stopped";allowed_=false;persist();
      if (request().value("action",std::string())=="stop") send_(reply(request(),"stopped"));}
  }
  void stop(const std::string & reason) {
    if (!wants_patrol()) return;
    state_["reason"]=reason;state_["phase"]="stopping";allowed_=false;persist();
    if (request().value("action",std::string())=="start") send_(reply(request(),"failed",reason));
  }
private:
  void persist() {save_json(path_,state_);}
  std::filesystem::path path_;
  std::function<void(const Json &)> send_;
  Json state_={{"phase","stopped"},{"queue_id",""},{"generation",0},{"retired",Json::array()},{"reason",""}};
  int lock_{-1};bool allowed_{false};
  double lease_until_{0},deadline_{0},lease_observed_{0};
  std::string lease_boot_;int64_t lease_seq_{0};
  std::set<std::string> retired_boots_;
};
}  // namespace bw_bt
