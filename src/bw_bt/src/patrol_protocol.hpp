#pragma once

#include <nlohmann/json.hpp>

#include <optional>
#include <string>

namespace bw_bt {
using Json = nlohmann::json;
enum class Command {start, stop};

inline std::optional<Command> parse_command(const std::string & payload)
{
  // Count keys in the input too: the DOM would silently collapse duplicate keys.
  int keys = 0;
  const auto value = Json::parse(payload, [&keys](int, Json::parse_event_t event, Json &) {
    if (event == Json::parse_event_t::key) ++keys;
    return true;
  }, false);
  if (!value.is_object() || keys != 1 || value.size() != 1 ||
    !value.contains("action") || !value["action"].is_string())
  {
    return std::nullopt;
  }
  if (value["action"] == "start") return Command::start;
  if (value["action"] == "stop") return Command::stop;
  return std::nullopt;
}
}  // namespace bw_bt
