#include <gtest/gtest.h>
#include "legged_controllers/PhaseJointGains.h"

TEST(PhaseJointGains, SelectsDiagonalTrotAndStanceGains) {
  const legged::PhaseJointGains stance{100., 3.}, trot{150., 3.};
  for (const auto mode : {6u, 9u}) {
    const auto gains = legged::jointGainsForMode(mode, stance, trot);
    EXPECT_DOUBLE_EQ(gains.kp, 150.);
    EXPECT_DOUBLE_EQ(gains.kd, 3.);
  }
  for (const auto mode : {0u, 1u, 15u}) {
    const auto gains = legged::jointGainsForMode(mode, stance, trot);
    EXPECT_DOUBLE_EQ(gains.kp, 100.);
    EXPECT_DOUBLE_EQ(gains.kd, 3.);
  }
}
