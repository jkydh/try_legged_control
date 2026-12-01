#include <colt_motor_hw/HybridCommand.h>
#include <gtest/gtest.h>
#include <limits>

TEST(HybridCommand, LimitsCombinedPdAndFeedforwardBeforeGearConversion) {
  colt_motor_hw::JointMapping mapping(0,0,-1,5);
  colt_motor_hw::JointLimits limits{-3,3,0.001,0.01,2};
  auto result=colt_motor_hw::evaluateHybridCommand(mapping,{0,1},{1,0,3,1,1},limits);
  EXPECT_DOUBLE_EQ(result.requestedOutputTorque,3);
  EXPECT_DOUBLE_EQ(result.limitedOutputTorque,2);
  EXPECT_DOUBLE_EQ(result.rotorFeedforward,-0.4);
  EXPECT_TRUE(result.torqueLimited);
}

TEST(HybridCommand, AtKneeLowerLimitBlocksOutwardButAllowsInwardTorque) {
  colt_motor_hw::JointMapping mapping(0,0,1,6.33);
  colt_motor_hw::JointLimits limits{-2.72,0,0.001,0.01,5};
  auto outward=colt_motor_hw::evaluateHybridCommand(mapping,{-2.72005,0},{-2.72,0,0,0,-1},limits);
  EXPECT_TRUE(outward.outwardBlocked);
  EXPECT_DOUBLE_EQ(outward.limitedOutputTorque,0);
  auto inward=colt_motor_hw::evaluateHybridCommand(mapping,{-2.72005,0},{-1.44,0,1,0,0},limits);
  EXPECT_FALSE(inward.outwardBlocked);
  EXPECT_GT(inward.limitedOutputTorque,0);
}

TEST(HybridCommand, RejectsInvalidFeedbackAndTargets) {
  colt_motor_hw::JointMapping mapping(0,0,1,6.33);
  colt_motor_hw::JointLimits limits{-2.72,0,0.001,0.01,5};
  EXPECT_THROW(colt_motor_hw::evaluateHybridCommand(mapping,{-2.73,0},{-1.44,0,1,0,0},limits),std::out_of_range);
  EXPECT_THROW(colt_motor_hw::evaluateHybridCommand(mapping,{-2.72,0},{-2.73,0,1,0,0},limits),std::out_of_range);
  EXPECT_THROW(colt_motor_hw::evaluateHybridCommand(mapping,{-2.72,std::numeric_limits<double>::quiet_NaN()},
                                                     {-1.44,0,1,0,0},limits),std::invalid_argument);
}
