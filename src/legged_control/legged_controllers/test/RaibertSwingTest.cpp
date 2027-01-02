#include <pinocchio/fwd.hpp>
#include <gtest/gtest.h>
#include <ocs2_centroidal_model/FactoryFunctions.h>
#include <ocs2_centroidal_model/CentroidalModelRbdConversions.h>
#include <ocs2_legged_robot/common/ModelSettings.h>
#include "legged_controllers/RaibertSwing.h"

TEST(RaibertSwing, FinalRcModelShapesSwingAndKeepsTouchdownContinuous) {
  const ocs2::legged_robot::ModelSettings settings;
  auto pin = ocs2::centroidal_model::createPinocchioInterface(FINAL_RC_URDF_PATH, settings.jointNames);
  ocs2::vector_t nominal(12);
  for (int i = 0; i < 4; ++i) nominal.segment<3>(i * 3) << 0., .785398163397, -1.57079632679;
  auto info = ocs2::centroidal_model::createCentroidalModelInfo(pin,
      ocs2::CentroidalModelType::FullCentroidalDynamics, nominal, settings.contactNames3DoF, {});
  legged::RaibertSwing shaper(pin, info, settings.contactNames3DoF, nominal, .3);
  ocs2::CentroidalModelRbdConversions conversions(pin, info);
  ocs2::vector_t rbd = ocs2::vector_t::Zero(36);
  rbd[5] = .243;
  rbd.segment<12>(6) = nominal;
  rbd[21] = .04;
  auto baseline = conversions.computeCentroidalStateFromRbdModel(rbd);
  const auto zeroInput = ocs2::vector_t::Zero(24).eval();
  ocs2::PrimalSolution policy;
  policy.timeTrajectory_ = {-.1, 1.};
  policy.stateTrajectory_ = {baseline, baseline};
  policy.modeSchedule_ = ocs2::ModeSchedule({0., .3, .6}, {15, 9, 6, 9});
  auto command = baseline;
  command[0] = .02;
  ocs2::TargetTrajectories target({-.1, 1.}, {command, command});
  auto position = baseline;
  auto input = zeroInput;
  ASSERT_NO_THROW(shaper.update(-.002, .002, 15, policy, target, rbd, position, input));
  bool changed = false;
  ocs2::vector_t previous = position.tail(12);
  for (int tick = 1; tick < 300; ++tick) {
    const double time = tick * .002;
    position = baseline;
    input = zeroInput;
    const auto mode = time <= .3 ? 9u : 6u;
    ASSERT_NO_THROW(shaper.update(time, .002, mode, policy, target, rbd, position, input)) << "time=" << time;
    ASSERT_TRUE(position.allFinite());
    ASSERT_TRUE(input.allFinite());
    changed |= (position.tail(12) - baseline.tail(12)).norm() > 1e-4;
    EXPECT_LT((position.tail(12) - previous).cwiseAbs().maxCoeff(), .05) << "time=" << time;
    previous = position.tail(12);
  }
  EXPECT_TRUE(changed);
}
