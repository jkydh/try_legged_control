#include <colt_motor_hw/TorqueRuntimeBus.h>
#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <thread>

using namespace colt_motor_hw;
using namespace std::chrono;
namespace {
struct State {
  std::array<std::atomic<int>,12> foc;
  std::array<std::atomic<float>,12> tau;
  bool hybrid=false;
  std::array<ControlData_t,12> packets{};
  std::atomic<int> failedLeg{-1};
  State() { for(auto& v:foc) v=0; for(auto& v:tau) v=0; }
};
class FakeSdkTransport final : public SdkTransport {
 public:
  FakeSdkTransport(State& state,unsigned leg) : state_(state),leg_(leg) {}
  bool exchange(MotorCmd& cmd,MotorData& data) override {
    static const std::array<std::array<int,3>,4> ids{{{{2,0,1}},{{5,3,4}},{{8,6,7}},{{11,9,10}}}};
    unsigned local=3;
    for(unsigned i=0;i<3;++i) if(ids[leg_][i]==cmd.id) local=i;
    if(local==3) return false;
    if (cmd.mode==queryMotorMode(MotorType::GO_M8010_6,MotorMode::FOC)) {
      if(state_.failedLeg.load()==static_cast<int>(leg_)) return false;
      state_.tau[3*leg_+local]=cmd.tau;
      ++state_.foc[3*leg_+local];
      cmd.modify_data(&cmd);
      if (cmd.hex_len != sizeof(ControlData_t)) return false;
      std::memcpy(&state_.packets[3*leg_+local],cmd.get_motor_send_data(),sizeof(ControlData_t));
      if(!state_.hybrid && (cmd.kp!=0 || cmd.kd!=0)) return false;
    }
    data.correct=true; data.motor_id=cmd.id; data.mode=cmd.mode; data.merror=0;
    data.q=data.dq=data.tau=0;
    return true;
  }
 private:
  State& state_;
  unsigned leg_;
};
template<class Predicate> bool waitFor(Predicate f, milliseconds duration=milliseconds(500)) {
  const auto until=steady_clock::now()+duration;
  do { if(f()) return true; std::this_thread::sleep_for(milliseconds(1)); } while(steady_clock::now()<until);
  return f();
}
}
TEST(SdkFourLegStack, SimulatedControllerToEncodedMotorPacketsAndBusFault) {
  State state;
  const double ratio=queryGearRatio(MotorType::GO_M8010_6);
  const std::array<int,12> signs{{1,1,1,-1,1,1,1,-1,-1,-1,-1,-1}};
  RuntimeJointConfig initial{JointMapping(0,0,1,ratio),{-3,3,0.01,0.01,20}};
  FourLegRuntime::Config config{{initial,initial,initial,initial,initial,initial,initial,initial,initial,initial,initial,initial}};
  for(size_t i=0;i<12;++i) config[i]={JointMapping(0,0,signs[i],ratio),{-3,3,0.01,0.01,20}};
  const std::array<std::array<int,3>,4> ids{{{{2,0,1}},{{5,3,4}},{{8,6,7}},{{11,9,10}}}};
  FourLegRuntime::BusArray buses;
  for(unsigned i=0;i<4;++i) buses[i].reset(new TorqueRuntimeBus(
      std::unique_ptr<SdkTransport>(new FakeSdkTransport(state,i)),ids[i],ratio,20));
  FourLegRuntime::EnableMask enabled; enabled.fill(true);
  FourLegRuntime runtime(config,std::move(buses),microseconds(1900),milliseconds(100),enabled);
  runtime.start();
  ASSERT_TRUE(waitFor([&]{return runtime.feedbackFresh();}));
  FourLegRuntime::Commands commands;
  for(auto& c:commands) c={0,0,0,0,50};
  runtime.setCommands(commands);
  ASSERT_TRUE(runtime.armForSimulation(true));
  ASSERT_TRUE(waitFor([&]{for(auto& n:state.foc) if(n.load()==0) return false; return true;}));
  for(size_t i=0;i<12;++i) EXPECT_NEAR(state.tau[i].load(),signs[i]*20./ratio,1e-6);
  state.failedLeg=2;
  ASSERT_TRUE(waitFor([&]{return runtime.faulted();}));
  EXPECT_FALSE(runtime.armed());
  runtime.stop();
}

TEST(SdkFourLegStack, NativeHybridPacketMatchesUrdfCommandForAllIds) {
  State state;
  state.hybrid=true;
  const double ratio=queryGearRatio(MotorType::GO_M8010_6);
  RuntimeJointConfig joint{JointMapping(1.5,-0.3,1,ratio),{-3,3,0.01,0.01,20},false,true};
  FourLegRuntime::Config config{{joint,joint,joint,joint,joint,joint,joint,joint,joint,joint,joint,joint}};
  const std::array<int,12> ids{{2,0,1,5,3,4,8,6,7,11,9,10}};
  FourLegRuntime::BusArray buses;
  for(unsigned leg=0;leg<4;++leg) {
    buses[leg].reset(new TorqueRuntimeBus(std::unique_ptr<SdkTransport>(new FakeSdkTransport(state,leg)),
        {{ids[3*leg],ids[3*leg+1],ids[3*leg+2]}},ratio,20,true));
  }
  for(size_t i=0;i<12;++i) config[i].mapping=JointMapping(1.5,-0.3,i%2 ? -1 : 1,ratio);
  FourLegRuntime::EnableMask enabled;
  enabled.fill(true);
  FourLegRuntime runtime(config,std::move(buses),microseconds(2000),milliseconds(100),enabled);
  FourLegRuntime::Commands commands;
  for(auto& c:commands) c={-0.2,0.5,10.,2.,1.5};
  runtime.start();
  ASSERT_TRUE(waitFor([&]{return runtime.feedbackFresh();}));
  runtime.setCommands(commands);
  ASSERT_TRUE(runtime.armForHybridControl());
  ASSERT_TRUE(waitFor([&]{for(auto& n:state.foc) if(n.load()==0) return false; return true;}));
  runtime.stop();
  const auto brakes=runtime.stopAcknowledgements();
  constexpr double turn=6.283185307179586;
  for(size_t i=0;i<12;++i) {
    const int sign=i%2 ? -1 : 1;
    auto p=state.packets[i];
    EXPECT_TRUE(brakes[i]);
    EXPECT_EQ(int(p.mode.id),ids[i]);
    EXPECT_EQ(int(p.mode.status),queryMotorMode(MotorType::GO_M8010_6,MotorMode::FOC));
    EXPECT_NEAR(p.comd.pos_des*turn/32768.,1.5+sign*0.1*ratio,turn/32768.+1e-5);
    EXPECT_NEAR(p.comd.spd_des*turn/256.,sign*0.5*ratio,turn/256.);
    EXPECT_NEAR(p.comd.k_pos/1280.,10./(ratio*ratio),1./1280.);
    EXPECT_NEAR(p.comd.k_spd/1280.,2./(ratio*ratio),1./1280.);
    EXPECT_NEAR(p.comd.tor_des/256.,sign*1.5/ratio,1./256.);
  }
}
