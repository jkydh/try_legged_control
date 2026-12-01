#include <colt_motor_hw/TorqueRuntimeBus.h>
#include <gtest/gtest.h>
#include <cmath>
#include <memory>

using namespace colt_motor_hw;
namespace {
struct State {
  int calls=0;
  bool transportOk=true;
  bool wrongId=false;
  bool nonfinite=false;
  unsigned mode=99;
  float torque=99, kp=99, kd=99;
};
class FakeSdkTransport final : public SdkTransport {
 public:
  explicit FakeSdkTransport(State& state) : state_(state) {}
  bool exchange(MotorCmd& cmd, MotorData& data) override {
    ++state_.calls;
    state_.mode=cmd.mode; state_.torque=cmd.tau; state_.kp=cmd.kp; state_.kd=cmd.kd;
    data.correct=true; data.motor_id=cmd.id+(state_.wrongId ? 1 : 0); data.mode=cmd.mode; data.merror=0;
    data.q=state_.nonfinite ? NAN : 1.f; data.dq=0; data.tau=0;
    return state_.transportOk;
  }
 private:
  State& state_;
};
}
TEST(TorqueRuntimeBus, ChecksModeTorqueAndLimitsWithoutPhysicalTransport) {
  State state;
  const double ratio=queryGearRatio(MotorType::GO_M8010_6);
  TorqueRuntimeBus bus(std::unique_ptr<SdkTransport>(new FakeSdkTransport(state)),{{2,0,1}},ratio,20);
  RotorSample sample{};
  ASSERT_TRUE(bus.exchange(0,{true,0},sample));
  EXPECT_EQ(state.mode,queryMotorMode(MotorType::GO_M8010_6,MotorMode::BRAKE));
  EXPECT_EQ(state.torque,0); EXPECT_EQ(state.kp,0); EXPECT_EQ(state.kd,0);
  ASSERT_TRUE(bus.exchange(0,{false,10./ratio},sample));
  EXPECT_EQ(state.mode,queryMotorMode(MotorType::GO_M8010_6,MotorMode::FOC));
  EXPECT_NEAR(state.torque,10./ratio,1e-6); EXPECT_EQ(state.kp,0); EXPECT_EQ(state.kd,0);
  const int calls=state.calls;
  EXPECT_FALSE(bus.exchange(0,{false,21./ratio},sample));
  EXPECT_FALSE(bus.exchange(0,{true,1.},sample));
  EXPECT_FALSE(bus.exchange(3,{true,0.},sample));
  EXPECT_EQ(state.calls,calls);
}
TEST(TorqueRuntimeBus, RejectsBadFeedbackAndTransportErrors) {
  State state;
  const double ratio=queryGearRatio(MotorType::GO_M8010_6);
  TorqueRuntimeBus bus(std::unique_ptr<SdkTransport>(new FakeSdkTransport(state)),{{2,0,1}},ratio,20);
  RotorSample sample{};
  state.wrongId=true; EXPECT_FALSE(bus.exchange(0,{true,0},sample));
  state.wrongId=false; state.nonfinite=true; EXPECT_FALSE(bus.exchange(0,{true,0},sample));
  state.nonfinite=false; state.transportOk=false; EXPECT_FALSE(bus.exchange(0,{true,0},sample));
}
