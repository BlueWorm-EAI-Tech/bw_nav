#include "patrol_protocol.hpp"
#include <gtest/gtest.h>

TEST(PatrolProtocol, AcceptsOnlyStartOrStopObjects)
{
  using bw_bt::Command;
  using bw_bt::parse_command;
  EXPECT_EQ(parse_command(R"({"action":"start"})"), Command::start);
  EXPECT_EQ(parse_command(R"( { "action" : "stop" } )"), Command::stop);
  for (const auto * invalid : {"", "start", "{}", "[]", "null",
    R"({"action":true})", R"({"action":"pause"})", R"({"action":"map_request"})",
    R"({"action":"start","request_id":"x"})", R"({"action":"start","action":"stop"})",
    R"({"action":"start"}[])"})
  {
    EXPECT_EQ(parse_command(invalid), std::nullopt) << invalid;
  }
}
