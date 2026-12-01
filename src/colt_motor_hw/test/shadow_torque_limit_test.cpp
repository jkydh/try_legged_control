#include <colt_motor_hw/ShadowTorqueLimit.h>
#include <gtest/gtest.h>
#include <limits>

TEST(ShadowTorqueLimit, LimitsCompleteRequestSymmetrically) {
  EXPECT_DOUBLE_EQ(colt_motor_hw::limitShadowTorque(51.4,20),20);
  EXPECT_DOUBLE_EQ(colt_motor_hw::limitShadowTorque(-51.4,20),-20);
  EXPECT_DOUBLE_EQ(colt_motor_hw::limitShadowTorque(8,20),8);
}
TEST(ShadowTorqueLimit, RejectsInvalidOrUnsafeValues) {
  EXPECT_THROW(colt_motor_hw::limitShadowTorque(0,21),std::invalid_argument);
  EXPECT_THROW(colt_motor_hw::limitShadowTorque(0,0),std::invalid_argument);
  EXPECT_THROW(colt_motor_hw::limitShadowTorque(std::numeric_limits<double>::quiet_NaN(),20),std::invalid_argument);
}
