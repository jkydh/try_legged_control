#include <colt_motor_hw/FourLegRuntime.h>
#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <memory>
#include <thread>

using namespace colt_motor_hw;
using namespace std::chrono;
namespace {
struct Stats {
  std::array<std::atomic<int>,4> brakes{}, foc{};
  std::array<std::atomic<int>,12> jointFoc{};
  std::atomic<int> failingLeg{-1};
  std::atomic<int> stalledLeg{-1};
  std::atomic<bool> badCommand{false};
  std::array<std::atomic<double>,12> torque{};
};
class FakeBus final : public RuntimeBus {
 public:
  FakeBus(Stats& stats, int leg) : stats_(stats), leg_(leg) {}
  bool exchange(unsigned joint, const VirtualMotorCommand& command, RotorSample& sample) override {
    if (stats_.stalledLeg.load()==leg_ && !command.brake) std::this_thread::sleep_for(milliseconds(120));
    if (command.brake) ++stats_.brakes[leg_];
    else {
      ++stats_.foc[leg_];
      ++stats_.jointFoc[3*leg_+joint];
      stats_.torque[3*leg_+joint].store(command.rotorTorque);
      if (!std::isfinite(command.rotorTorque) || std::abs(command.rotorTorque)>4.000001) stats_.badCommand=true;
    }
    sample = {0.,0.,0.};
    return stats_.failingLeg.load()!=leg_ || command.brake;
  }
 private:
  Stats& stats_;
  int leg_;
};
template<class Predicate> bool waitFor(Predicate predicate, milliseconds timeout=milliseconds(500)) {
  auto deadline=steady_clock::now()+timeout;
  while (steady_clock::now()<deadline) {
    if (predicate()) return true;
    std::this_thread::sleep_for(milliseconds(1));
  }
  return predicate();
}
FourLegRuntime::Config config() {
  RuntimeJointConfig joint{JointMapping(0,0,1,5), JointLimits{-2,2,0.001,0.01,20}};
  return {{joint,joint,joint,joint,joint,joint,joint,joint,joint,joint,joint,joint}};
}
FourLegRuntime::BusArray buses(Stats& stats) {
  FourLegRuntime::BusArray result;
  for(int i=0;i<4;++i) result[i].reset(new FakeBus(stats,i));
  return result;
}
FourLegRuntime::Commands commands() {
  FourLegRuntime::Commands result;
  for (auto& cmd:result) cmd={1.,0.,40.,0.,0.};
  return result;
}
bool allReceived(const FourLegRuntime::Inputs& inputs) {
  for (const auto& input:inputs) if(!input.received) return false;
  return true;
}
FourLegRuntime::EnableMask allEnabled() { FourLegRuntime::EnableMask value; value.fill(true); return value; }
}

TEST(FourLegRuntime, StartsInBrakeAndLimitsCommandsThenLatchesStaleCommand) {
  Stats stats;
  FourLegRuntime runtime(config(),buses(stats),milliseconds(2),milliseconds(80),allEnabled());
  runtime.start();
  ASSERT_TRUE(waitFor([&]{return allReceived(runtime.snapshot());}));
  for(auto& count:stats.foc) EXPECT_EQ(count.load(),0);
  runtime.setCommands(commands());
  EXPECT_FALSE(runtime.armForSimulation(false));
  ASSERT_TRUE(runtime.armForSimulation(true));
  ASSERT_TRUE(waitFor([&]{for (auto& count:stats.foc) if(count.load()==0) return false; return true;}));
  EXPECT_FALSE(stats.badCommand.load());
  ASSERT_TRUE(waitFor([&]{return runtime.faulted();}));
  EXPECT_FALSE(runtime.armed());
  const auto faultReason = runtime.faultReason();
  EXPECT_NE(faultReason.find("watchdog"), std::string::npos);
  EXPECT_NE(faultReason.find("command_age_ms="), std::string::npos);
  EXPECT_NE(faultReason.find("feedback_age_ms="), std::string::npos);
  runtime.setCommands(commands());
  EXPECT_FALSE(runtime.armForSimulation(true));
  EXPECT_NE(runtime.armRejectionReason().find("latched_reason=watchdog"), std::string::npos);
  EXPECT_NE(runtime.armRejectionReason().find("command_age_ms="), std::string::npos);
  runtime.stop();
}

TEST(FourLegRuntime, FailureOnOneBusDisarmsAndAttemptsBrakeOnAllLegs) {
  Stats stats;
  FourLegRuntime runtime(config(),buses(stats),milliseconds(2),milliseconds(100),allEnabled());
  runtime.start();
  ASSERT_TRUE(waitFor([&]{return allReceived(runtime.snapshot());}));
  runtime.setCommands(commands());
  ASSERT_TRUE(runtime.armForSimulation(true));
  ASSERT_TRUE(waitFor([&]{return stats.foc[0].load()>0;}));
  std::array<int,4> before;
  for(int i=0;i<4;++i) before[i]=stats.brakes[i].load();
  stats.failingLeg=1;
  ASSERT_TRUE(waitFor([&]{return runtime.faulted();}));
  runtime.stop();
  EXPECT_FALSE(runtime.armed());
  for(int i=0;i<4;++i) EXPECT_GE(stats.brakes[i].load()-before[i],3);
  for(bool ack:runtime.stopAcknowledgements()) EXPECT_TRUE(ack);
}

TEST(FourLegRuntime, StaleFeedbackFaultsEvenWithFreshCommands) {
  Stats stats;
  FourLegRuntime runtime(config(),buses(stats),milliseconds(2),milliseconds(50),allEnabled());
  runtime.start();
  ASSERT_TRUE(waitFor([&]{return allReceived(runtime.snapshot());}));
  runtime.setCommands(commands());
  ASSERT_TRUE(runtime.armForSimulation(true));
  stats.stalledLeg=2;
  const auto deadline=steady_clock::now()+milliseconds(400);
  while (!runtime.faulted() && steady_clock::now()<deadline) {
    runtime.setCommands(commands());
    std::this_thread::sleep_for(milliseconds(5));
  }
  EXPECT_TRUE(runtime.faulted());
  EXPECT_FALSE(runtime.armed());
  EXPECT_NE(runtime.faultReason().find("oldest_feedback_index="), std::string::npos);
  runtime.setCommands(commands());
  EXPECT_FALSE(runtime.armForSimulation(true));
  EXPECT_NE(runtime.armRejectionReason().find("latched_reason=watchdog"), std::string::npos);
  EXPECT_NE(runtime.armRejectionReason().find("feedback_age_ms="), std::string::npos);
  runtime.stop();
}

TEST(FourLegRuntime, FourBusesApplySignAndBlockOutwardTorqueAtKneeStop) {
  Stats stats;
  auto settings=config();
  for (size_t i=0;i<12;++i) {
    const int sign=i<6 ? 1 : -1;
    settings[i]={JointMapping(0,-2.72,sign,6.33), JointLimits{-2.72,0,0.001,0.01,20}};
  }
  FourLegRuntime runtime(settings,buses(stats),milliseconds(2),milliseconds(300),allEnabled());
  runtime.start();
  ASSERT_TRUE(waitFor([&]{return allReceived(runtime.snapshot());}));
  FourLegRuntime::Commands command;
  for(auto& cmd:command) cmd={-1.44,0,40,0,0};
  runtime.setCommands(command);
  ASSERT_TRUE(runtime.armForSimulation(true));
  ASSERT_TRUE(waitFor([&]{
    for(size_t i=0;i<12;++i)
      if(std::abs(stats.torque[i].load()-(i<6 ? 1. : -1.)*20./6.33)>1e-9) return false;
    return true;
  }));
  for(size_t i=0;i<12;++i) EXPECT_NEAR(stats.torque[i].load(), (i<6 ? 1. : -1.)*20./6.33, 1e-9);
  for(auto& cmd:command) cmd={-2.72,0,0,0,-5};
  runtime.setCommands(command);
  ASSERT_TRUE(waitFor([&]{for (const auto& value:stats.torque) if(value.load()!=0.) return false; return true;}));
  EXPECT_FALSE(runtime.faulted());
  runtime.stop();
}

TEST(FourLegRuntime, EnableMaskLeavesOtherElevenMotorsInBrake) {
  Stats stats;
  FourLegRuntime::EnableMask mask{}; mask[0]=true;
  FourLegRuntime runtime(config(),buses(stats),milliseconds(2),milliseconds(100),mask);
  runtime.start();
  ASSERT_TRUE(waitFor([&]{return allReceived(runtime.snapshot());}));
  runtime.setCommands(commands());
  ASSERT_TRUE(runtime.armForSimulation(true));
  ASSERT_TRUE(waitFor([&]{return stats.jointFoc[0].load()>=3;}));
  runtime.stop();
  for(size_t i=1;i<12;++i) EXPECT_EQ(stats.jointFoc[i].load(),0);
}

TEST(FourLegRuntime, SingleJointGateAndPositiveOnlyApplyAcrossEntireRange) {
  Stats stats;
  auto settings=config();
  settings[0].limits.maxOutputTorque=2;
  settings[0].positiveTorqueOnly=true;
  FourLegRuntime::EnableMask mask{}; mask[0]=true;
  FourLegRuntime runtime(settings,buses(stats),milliseconds(2),milliseconds(100),mask);
  runtime.start();
  ASSERT_TRUE(waitFor([&]{return allReceived(runtime.snapshot());}));
  FourLegRuntime::Commands command;
  for(auto& c:command) c={0,0,0,0,-1};
  runtime.setCommands(command);
  EXPECT_FALSE(runtime.armForConfirmedSingleJointTest(false));
  ASSERT_TRUE(runtime.armForConfirmedSingleJointTest(true));
  ASSERT_TRUE(waitFor([&]{return stats.jointFoc[0].load()>2;}));
  EXPECT_DOUBLE_EQ(stats.torque[0].load(),0);
  command[0].feedforward=1;
  runtime.setCommands(command);
  ASSERT_TRUE(waitFor([&]{return stats.torque[0].load()>0;}));
  EXPECT_NEAR(stats.torque[0].load(),0.2,1e-12);
  runtime.stop();
  for(size_t i=1;i<12;++i) EXPECT_EQ(stats.jointFoc[i].load(),0);
}
