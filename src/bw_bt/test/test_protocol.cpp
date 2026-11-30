#include "patrol_protocol.hpp"
#include <gtest/gtest.h>
#include <filesystem>
#include <vector>

namespace {
using bw_bt::Json;
Json command() {
  return {{"protocol",1},{"command_uid",bw_bt::new_uuid()},{"queue_id","queue"},
    {"run_uid",bw_bt::new_uuid()},{"identity_uid",bw_bt::new_uuid()},{"generation",1},
    {"action","start"},{"starts_at","2020-01-01T00:00:00Z"},{"ends_at","2099-01-01T00:00:00Z"}};
}
class ProtocolTest : public ::testing::Test {
protected:
  std::filesystem::path root=std::filesystem::temp_directory_path()/bw_bt::new_uuid();
  std::vector<Json> replies;
  void TearDown() override {std::filesystem::remove_all(root);}
};
TEST_F(ProtocolTest, DuplicateCannotRestartStoppedRoundAndRestartCannotResume) {
  auto c=command();
  {
    bw_bt::PatrolProtocol p(root/"patrol.json",[this](const Json & j){replies.push_back(j);});
    p.command(c);EXPECT_EQ(p.phase(),"starting");EXPECT_FALSE(p.allowed());
    p.started();p.command(c);EXPECT_EQ(replies.back()["state"],"running");
  }
  bw_bt::PatrolProtocol p(root/"patrol.json",[this](const Json & j){replies.push_back(j);});
  EXPECT_EQ(p.phase(),"stopping");p.command(c);EXPECT_EQ(replies.back()["state"],"failed");
  p.stopped();p.command(c);EXPECT_EQ(p.phase(),"stopped");
  auto stop=c;stop["action"]="stop";stop["command_uid"]=bw_bt::new_uuid();
  p.command(stop);EXPECT_EQ(replies.back()["state"],"pending");
  p.stopped();EXPECT_EQ(replies.back()["state"],"stopped");
}
TEST_F(ProtocolTest, RejectedCommandIsDurableAndCannotExecuteAfterRepair) {
  auto c=command();
  {bw_bt::PatrolProtocol p(root/"patrol.json",[this](const Json & j){replies.push_back(j);});p.command(c,"map mismatch");}
  bw_bt::PatrolProtocol p(root/"patrol.json",[this](const Json & j){replies.push_back(j);});
  p.command(c);EXPECT_EQ(p.phase(),"stopped");EXPECT_EQ(replies.back()["state"],"failed");
}
TEST_F(ProtocolTest, LeaseRejectsWrongIdentityAndManualTakeoverStops) {
  auto c=command();bw_bt::PatrolProtocol p(root/"patrol.json",[](const Json &){});p.command(c);
  auto lease=c;lease["agent_boot_id"]=bw_bt::new_uuid();lease["sequence"]=1;
  lease["observed_at"]=bw_bt::wall_now();lease["ttl_seconds"]=3.;lease["control_allowed"]=true;
  auto wrong=lease;wrong["identity_uid"]=bw_bt::new_uuid();p.lease(wrong);EXPECT_FALSE(p.allowed());
  p.lease(lease);EXPECT_TRUE(p.allowed());p.started();
  lease["sequence"]=2;lease["control_allowed"]=false;p.lease(lease);EXPECT_EQ(p.phase(),"stopping");
}
TEST_F(ProtocolTest, StopFromOtherGenerationCannotCancelCurrentRun) {
  auto c=command();bw_bt::PatrolProtocol p(root/"patrol.json",[](const Json &){});p.command(c);p.started();
  auto stop=c;stop["generation"]=2;stop["action"]="stop";stop["command_uid"]=bw_bt::new_uuid();p.command(stop);
  EXPECT_EQ(p.phase(),"running");
}
} // namespace
