#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>
#include <ocs2_centroidal_model/CentroidalModelInfo.h>
#include <ocs2_centroidal_model/CentroidalModelPinocchioMapping.h>
#include <ocs2_centroidal_model/CentroidalModelRbdConversions.h>
#include <ocs2_oc/oc_data/PrimalSolution.h>
#include <ocs2_core/reference/TargetTrajectories.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>

namespace legged {
// Optional post-MPC swing reference shaping, applied to both WBC and joint PD.
class RaibertSwing {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  RaibertSwing(const ocs2::PinocchioInterface& pinocchio, ocs2::CentroidalModelInfo info,
               const std::vector<std::string>& feet, const ocs2::vector_t& nominalJoints,
               double stanceDuration);
  void reset();
  void update(double time, double period, std::size_t mode, const ocs2::PrimalSolution& policy,
              const ocs2::TargetTrajectories& target, const ocs2::vector_t& measuredRbd,
              ocs2::vector_t& state, ocs2::vector_t& input);

 private:
  struct Leg {
    std::array<int, 3> qIndex{};
    Eigen::Vector2d nominal = Eigen::Vector2d::Zero();
    Eigen::Vector2d start = Eigen::Vector2d::Zero();
    Eigen::Vector2d end = Eigen::Vector2d::Zero();
    Eigen::Vector2d shift = Eigen::Vector2d::Zero();
    bool swing = false;
    bool corrected = false;
    bool handoff = false;
    double handoffStart = 0.;
    Eigen::Vector3d handoffPosition = Eigen::Vector3d::Zero();
    Eigen::Vector3d handoffVelocity = Eigen::Vector3d::Zero();
  };
  ocs2::PinocchioInterface pinocchio_;
  ocs2::CentroidalModelInfo info_;
  ocs2::CentroidalModelPinocchioMapping mapping_;
  ocs2::CentroidalModelRbdConversions conversions_;
  std::array<Leg, 4> legs_;
  ocs2::vector_t previousPosition_, previousVelocity_;
  double halfStance_;
  double swingStart_ = 0., swingEnd_ = 0.;
  std::size_t swingMode_ = 15;
  bool previousValid_ = false, updatedLanding_ = false;
};
}  // namespace legged
