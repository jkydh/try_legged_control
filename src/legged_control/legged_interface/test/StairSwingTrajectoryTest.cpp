#include <gtest/gtest.h>
#include <cmath>
#include <legged_interface/constraint/SwingTrajectoryPlanner.h>

using namespace ocs2;
using namespace ocs2::legged_robot;

TEST(StairSwingTrajectory, UsesDifferentTakeoffAndLandingHeights) {
  SwingTrajectoryPlanner::Config config;
  config.swingHeight = 0.035;
  SwingTrajectoryPlanner planner(config, 4);
  ModeSchedule schedule;
  schedule.modeSequence = {15, 7, 15};  // LF swings while the other legs support.
  schedule.eventTimes = {0.0, 1.0};
  feet_array_t<scalar_array_t> lift, touchdown;
  for (size_t leg = 0; leg < 4; ++leg) {
    lift[leg] = {0.019, 0.019, 0.019};
    touchdown[leg] = {0.019, 0.019, 0.019};
  }
  touchdown[0][1] = 0.139;
  planner.update(schedule, lift, touchdown);
  feet_array_t<std::vector<SwingTrajectoryPlanner::HorizontalSwing>> horizontal;
  for (auto& leg : horizontal) leg.resize(3);
  horizontal[0][1].startTime = 0.0;
  horizontal[0][1].endTime = 1.0;
  horizontal[0][1].start << -3.9, -2.1;
  horizontal[0][1].end << -4.05, -2.1;
  planner.setHorizontalTrajectories(horizontal);
  EXPECT_NEAR(planner.getZpositionConstraint(0, 0.0001), 0.019, 1e-4);
  EXPECT_NEAR(planner.getZpositionConstraint(0, 0.9999), 0.139, 1e-4);
  EXPECT_GT(planner.getZpositionConstraint(0, 0.5), 0.139);
  EXPECT_TRUE(std::isfinite(planner.getZvelocityConstraint(0, 0.5)));
  EXPECT_NEAR(planner.getHorizontalReference(0, 0.000001).first.x(), -3.9, 1e-9);
  EXPECT_NEAR(planner.getHorizontalReference(0, 0.5).first.x(), -3.975, 1e-9);
  EXPECT_NEAR(planner.getHorizontalReference(0, 0.5).second.x(), -0.225, 1e-9);
  EXPECT_NEAR(planner.getHorizontalReference(0, 0.9999).first.x(), -4.05, 1e-6);
}
