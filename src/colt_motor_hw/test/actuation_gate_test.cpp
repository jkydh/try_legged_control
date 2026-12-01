#include <colt_motor_hw/ActuationGate.h>
#include <gtest/gtest.h>

using namespace colt_motor_hw;
GateInputs allReady() { return {true,true,true,true,true,true,true,true,true}; }

TEST(ActuationGate, RefusesUnknownContactOrUnverifiedCalibration) {
  ActuationGate gate;
  auto input=allReady(); input.contactEvidenceValid=false;
  EXPECT_FALSE(gate.requestArm(input));
  EXPECT_EQ(gate.state(),GateState::Disarmed);
  input=allReady(); input.calibrationVerified=false;
  EXPECT_FALSE(gate.requestArm(input));
  input=allReady(); EXPECT_TRUE(gate.requestArm(input));
}

TEST(ActuationGate, TimeoutLatchesFaultAndCannotAutomaticallyRearm) {
  ActuationGate gate; auto input=allReady();
  ASSERT_TRUE(gate.requestArm(input));
  input.controllerCommandFresh=false;
  EXPECT_FALSE(gate.update(input));
  EXPECT_EQ(gate.state(),GateState::Fault);
  input=allReady();
  EXPECT_FALSE(gate.requestArm(input));
  EXPECT_FALSE(gate.resetFault(true,input));  // release the arm request first
  input.operatorArm=false;
  EXPECT_FALSE(gate.resetFault(false,input));
  EXPECT_TRUE(gate.resetFault(true,input));
  EXPECT_EQ(gate.state(),GateState::Disarmed);
  EXPECT_FALSE(gate.requestArm(input));
  input.operatorArm=true;
  EXPECT_TRUE(gate.requestArm(input));
}

TEST(ActuationGate, EmergencyStopLatchesFault) {
  ActuationGate gate; auto input=allReady(); ASSERT_TRUE(gate.requestArm(input));
  input.emergencyStopReleased=false;
  EXPECT_FALSE(gate.update(input));
  input.operatorArm=false;
  EXPECT_FALSE(gate.resetFault(true,input));
  EXPECT_EQ(gate.state(),GateState::Fault);
}
