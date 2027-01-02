#include <colt_motor_hw/JointMapping.h>
#include <gtest/gtest.h>

TEST(JointMapping, UsesUrdfZeroAndDirectionForPositionVelocityAndTorque) {
  colt_motor_hw::JointMapping m(5.0, 0.7, -1, 6.0);
  EXPECT_NEAR(m.jointPosition(6.2), 0.5, 1e-12);
  EXPECT_NEAR(m.jointVelocity(-3.0), 0.5, 1e-12);
  EXPECT_NEAR(m.estimatedJointTorque(-0.5), 3.0, 1e-12);
  EXPECT_NEAR(m.rotorPosition(0.5), 6.2, 1e-12);
  EXPECT_NEAR(m.rotorVelocity(0.5), -3.0, 1e-12);
  EXPECT_NEAR(m.rotorFeedforward(3.0), -0.5, 1e-12);
  EXPECT_NEAR(m.rotorGain(36.0), 1.0, 1e-12);
}

TEST(JointMapping, RejectsMissingDirectionOrInvalidRatio) {
  EXPECT_THROW(colt_motor_hw::JointMapping(0, 0, 0, 6.33), std::invalid_argument);
  EXPECT_THROW(colt_motor_hw::JointMapping(0, 0, 1, 0), std::invalid_argument);
}

TEST(JointMapping, ReversedTwoToOneExternalGearConservesIdealPower) {
  const double totalRatio = 6.33 * 2.;
  colt_motor_hw::JointMapping m(1., -1., -1, totalRatio);
  EXPECT_NEAR(m.jointPosition(1. + totalRatio), -2., 1e-12);
  EXPECT_NEAR(m.jointVelocity(totalRatio), -1., 1e-12);
  EXPECT_NEAR(m.rotorPosition(-2.), 1. + totalRatio, 1e-12);
  EXPECT_NEAR(m.rotorVelocity(-1.), totalRatio, 1e-12);
  EXPECT_NEAR(m.rotorFeedforward(-totalRatio), 1., 1e-12);
  EXPECT_NEAR(m.estimatedJointTorque(1.), -totalRatio, 1e-12);
  EXPECT_NEAR(m.rotorGain(totalRatio * totalRatio), 1., 1e-12);
}
