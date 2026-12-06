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

TEST(HybridCommand, FeedforwardIsIncludedBeforeTotalTorqueLimit) {
  colt_motor_hw::JointMapping mapping(0,0,1,6.33);
  colt_motor_hw::JointLimits limits{-1,1,0.001,0.01,2};
  auto low=colt_motor_hw::evaluateHybridCommand(mapping,{0,0},{0.01,0,40,0,0.3},limits);
  EXPECT_NEAR(low.requestedOutputTorque,0.7,1e-12);
  EXPECT_FALSE(low.torqueLimited);
  auto high=colt_motor_hw::evaluateHybridCommand(mapping,{0,0},{0.08,0,40,0,0.3},limits);
  EXPECT_NEAR(high.requestedOutputTorque,3.5,1e-12);
  EXPECT_DOUBLE_EQ(high.limitedOutputTorque,2.0);
  EXPECT_TRUE(high.torqueLimited);
}

TEST(HybridCommand, HighPositionGainStillLimitsTheCombinedRequest) {
  colt_motor_hw::JointMapping mapping(0,0,1,6.33);
  colt_motor_hw::JointLimits limits{-1,1,0.001,0.01,2};
  const auto result=colt_motor_hw::evaluateHybridCommand(mapping,{0,0},{0.01,0,400,0.2,0.3},limits);
  EXPECT_NEAR(result.requestedOutputTorque,4.3,1e-12);
  EXPECT_DOUBLE_EQ(result.limitedOutputTorque,2.0);
  EXPECT_TRUE(result.torqueLimited);
  EXPECT_NEAR(result.rotorFeedforward,2.0/6.33,1e-12);
}

TEST(HybridCommand, RejectsInvalidFeedbackAndTargets) {
  colt_motor_hw::JointMapping mapping(0,0,1,6.33);
  colt_motor_hw::JointLimits limits{-2.72,0,0.001,0.01,5};
  EXPECT_THROW(colt_motor_hw::evaluateHybridCommand(mapping,{-2.73,0},{-1.44,0,1,0,0},limits),std::out_of_range);
  EXPECT_THROW(colt_motor_hw::evaluateHybridCommand(mapping,{-2.72,0},{-2.73,0,1,0,0},limits),std::out_of_range);
  EXPECT_THROW(colt_motor_hw::evaluateHybridCommand(mapping,{-2.72,std::numeric_limits<double>::quiet_NaN()},
                                                     {-1.44,0,1,0,0},limits),std::invalid_argument);
}
