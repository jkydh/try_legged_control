#include <gtest/gtest.h>
#include "legged_controllers/RaibertMath.h"

TEST(RaibertMath, VelocityFeedbackChangesFootPlacementAndRespectsLimits) {
  const Eigen::Vector2d nominal(.2, .1);
  const Eigen::Vector2d zero(0., 0.);
  auto offset = legged::raibertOffset(nominal, zero, zero, 0., 0., .15, .035, .1, .065, .3);
  EXPECT_NEAR(offset.norm(), 0., 1e-12);
  offset = legged::raibertOffset(nominal, Eigen::Vector2d(1., 0.), zero, 0., 0., .15, .035, .1, .065, .3);
  EXPECT_NEAR(offset.x(), .1, 1e-12);
  offset = legged::raibertOffset(nominal, zero, Eigen::Vector2d(.5, 0.), 0., 0., .15, .035, .1, .065, .3);
  EXPECT_LT(offset.x(), 0.);
  offset = legged::raibertOffset(nominal, zero, zero, 2., 0., .15, .035, .1, .065, .3);
  EXPECT_GT(offset.y(), 0.);
}

TEST(RaibertMath, SwingInterpolationIsSmoothAtEndpoints) {
  EXPECT_DOUBLE_EQ(legged::raibertSmooth(0.), 0.);
  EXPECT_DOUBLE_EQ(legged::raibertSmooth(1.), 1.);
  EXPECT_DOUBLE_EQ(legged::raibertSmoothDerivative(0.), 0.);
  EXPECT_DOUBLE_EQ(legged::raibertSmoothDerivative(1.), 0.);
}
