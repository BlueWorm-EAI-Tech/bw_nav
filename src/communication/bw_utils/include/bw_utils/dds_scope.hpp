#pragma once

#include <cstdlib>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace bw_utils {
// Humble 在 rcl_init 时读取 ROS_LOCALHOST_ONLY。只在启动时依次创建 context，
// 不在执行器回调中切换。导航侧默认关闭外部发现，控制侧保留原有范围。
class DdsScope {
public:
  explicit DdsScope(int navigation_domain) : navigation_domain_(navigation_domain) {
    // launch 已备份控制域设置。直接运行可执行文件时，从当前环境读取控制域配置。
    const bool wrapped = std::getenv("BW_CONTROL_ROS_LOCALHOST_ONLY") != nullptr;
    for (auto & setting : settings_) {
      const std::string key = wrapped ? std::string("BW_CONTROL_") + setting.key : setting.key;
      if (const auto * value = std::getenv(key.c_str())) setting.control = value;
    }
    select(navigation_domain_);
  }

  void select(int domain) const {
    for (const auto & setting : settings_) {
      const auto & value = domain == navigation_domain_ ? setting.local : setting.control;
      const int result = value ? ::setenv(setting.key, value->c_str(), 1) : ::unsetenv(setting.key);
      if (result != 0) throw std::runtime_error("Cannot set ROS domain communication scope");
    }
  }

private:
  struct Setting {
    const char * key;
    std::optional<std::string> local;
    std::optional<std::string> control{};
  };

  int navigation_domain_;
  // 与 dds_scope.py 的 LOCAL、UNSET 保持一致。不要将外部网卡或远端发现配置带入导航域。
  std::vector<Setting> settings_{
    {"ROS_LOCALHOST_ONLY", "1"},
    {"CYCLONEDDS_URI", "<CycloneDDS><Domain><Discovery><ParticipantIndex>auto</ParticipantIndex>"
      "<MaxAutoParticipantIndex>100</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>"},
    {"SKIP_DEFAULT_XML", "1"},
    {"FASTDDS_BUILTIN_TRANSPORTS", "UDPv4"},
    {"FASTRTPS_DEFAULT_PROFILES_FILE", {}},
    {"FASTDDS_DEFAULT_PROFILES_FILE", {}},
    {"FASTDDS_ENVIRONMENT_FILE", {}},
    {"ROS_DISCOVERY_SERVER", {}},
    {"ROS_SUPER_CLIENT", {}},
  };
};
}  // namespace bw_utils
