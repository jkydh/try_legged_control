#include <pinocchio/fwd.hpp>
#include "legged_controllers/RaibertSwing.h"
#include "legged_controllers/RaibertMath.h"

#include <ocs2_core/misc/LinearInterpolation.h>
#include <ocs2_robotic_tools/common/RotationDerivativesTransforms.h>
#include <ocs2_legged_robot/gait/MotionPhaseDefinition.h>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <Eigen/Cholesky>
#include <algorithm>
#include <stdexcept>

namespace legged {
namespace {
using ocs2::vector_t;
constexpr double kMaxOffset = .025, kMaxCorrectionSpeed = .8, kHandoff = .08;

Eigen::Rotation2Dd heading(double yaw) { return Eigen::Rotation2Dd(yaw); }

vector_t pose(const vector_t& rbd) {
  vector_t q(18);
  q.head<3>() = rbd.segment<3>(3);
  q.segment<3>(3) = rbd.head<3>();
  q.tail<12>() = rbd.segment<12>(6);
  return q;
}

vector_t velocity(const vector_t& rbd, const vector_t& q) {
  vector_t v(18);
  v.head<3>() = rbd.segment<3>(21);
  v.segment<3>(3) = ocs2::getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<double>(
      q.segment<3>(3), rbd.segment<3>(18));
  v.tail<12>() = rbd.tail<12>();
  return v;
}
}  // namespace

RaibertSwing::RaibertSwing(const ocs2::PinocchioInterface& pinocchio, ocs2::CentroidalModelInfo info,
                           const std::vector<std::string>& feet, const vector_t& nominalJoints,
                           double stanceDuration)
    : pinocchio_(pinocchio), info_(std::move(info)), mapping_(info_), conversions_(pinocchio, info_),
      previousPosition_(vector_t::Zero(12)), previousVelocity_(vector_t::Zero(12)),
      halfStance_(stanceDuration / 2.) {
  if (feet.size() != 4 || info_.actuatedDofNum != 12 || info_.generalizedCoordinatesNum != 18 ||
      nominalJoints.size() != 12 || !nominalJoints.allFinite() || !std::isfinite(stanceDuration) || stanceDuration <= 0.)
    throw std::invalid_argument("Raibert requires four feet, 12 single-DoF joints and a valid stance duration");
  const auto& model = pinocchio_.getModel();
  vector_t q = vector_t::Zero(18);
  q.tail<12>() = nominalJoints;
  pinocchio::framesForwardKinematics(model, pinocchio_.getData(), q);
  const std::array<std::string, 4> expected{{"LF", "RF", "LH", "RH"}};
  for (std::size_t i = 0; i < 4; ++i) {
    if (feet[i].size() < 3 || feet[i][2] != '_' || feet[i].substr(0, 2) != expected[i])
      throw std::invalid_argument("Raibert contact order must be LF, RF, LH, RH");
    const auto prefix = feet[i].substr(0, 2);
    for (int j = 0; j < 3; ++j) {
      const std::string name = prefix + (j == 0 ? "_HAA" : j == 1 ? "_HFE" : "_KFE");
      if (!model.existJointName(name)) throw std::invalid_argument("Raibert joint not found: " + name);
      const auto id = model.getJointId(name);
      const int index = model.idx_qs[id];
      if (index < 6 || index >= 18 || model.nqs[id] != 1 || model.idx_vs[id] != index)
        throw std::invalid_argument("Raibert requires aligned single-DoF joint indices");
      legs_[i].qIndex[j] = index;
    }
    legs_[i].nominal = pinocchio_.getData().oMf[info_.endEffectorFrameIndices.at(i)].translation().head<2>();
  }
}

void RaibertSwing::reset() {
  swingMode_ = 15;
  previousValid_ = updatedLanding_ = false;
  for (auto& leg : legs_) leg.swing = leg.corrected = leg.handoff = false;
}

void RaibertSwing::update(double time, double period, std::size_t mode, const ocs2::PrimalSolution& policy,
                          const ocs2::TargetTrajectories& target, const vector_t& measured,
                          vector_t& state, vector_t& input) {
  if (!std::isfinite(time) || !std::isfinite(period) || period <= 0. || measured.size() != 36 ||
      !measured.allFinite() || state.size() != 24 || input.size() != 24 || !state.allFinite() || !input.allFinite())
    throw std::runtime_error("Invalid Raibert input");
  if (!policy.timeTrajectory_.empty() && policy.timeTrajectory_.size() != policy.stateTrajectory_.size())
    throw std::runtime_error("Invalid Raibert policy trajectory");
  if (!target.empty() && (target.timeTrajectory.size() != target.stateTrajectory.size() ||
      target.stateTrajectory.front().size() != 24 || target.stateTrajectory.back().size() != 24))
    throw std::runtime_error("Invalid Raibert target trajectory");
  const auto contacts = ocs2::legged_robot::modeNumber2StanceLeg(mode);
  const bool trot = mode == 6 || mode == 9;
  auto reference = conversions_.computeRbdStateFromCentroidalModel(state, input);
  if (!reference.allFinite()) throw std::runtime_error("Invalid Raibert RBD reference");
  auto& data = pinocchio_.getData();
  const auto& model = pinocchio_.getModel();

  // Keep the reference continuous when a corrected swing becomes support.
  for (std::size_t i = 0; i < 4; ++i) {
    auto& leg = legs_[i];
    const bool swing = trot && !contacts[i];
    if (leg.swing && !swing && leg.corrected && previousValid_) {
      leg.handoff = true;
      leg.handoffStart = time;
      for (int j = 0; j < 3; ++j) {
        const int k = leg.qIndex[j];
        leg.handoffPosition[j] = previousPosition_[k - 6] - reference[k];
        leg.handoffVelocity[j] = previousVelocity_[k - 6] - reference[18 + k];
      }
    }
    if (swing) leg.handoff = false;
    leg.swing = swing;
  }

  // OCS2 assigns a timestamp exactly at an event to the preceding mode.
  const auto nextEvent = std::lower_bound(policy.modeSchedule_.eventTimes.begin(), policy.modeSchedule_.eventTimes.end(), time);
  if (trot && mode != swingMode_) {
    swingMode_ = 15;
    if (nextEvent != policy.modeSchedule_.eventTimes.end() && nextEvent != policy.modeSchedule_.eventTimes.begin() &&
        time - *(nextEvent - 1) < .03 && *nextEvent - time > .05 &&
        !policy.timeTrajectory_.empty() && *nextEvent >= policy.timeTrajectory_.front() &&
        *nextEvent <= policy.timeTrajectory_.back() && !target.empty()) {
      const auto touchdown = ocs2::LinearInterpolation::interpolate(*nextEvent, policy.timeTrajectory_, policy.stateTrajectory_);
      if (touchdown.size() != 24 || !touchdown.allFinite()) throw std::runtime_error("Invalid Raibert touchdown prediction");
      vector_t qMeasured = pose(measured);
      pinocchio::framesForwardKinematics(model, data, qMeasured);
      const auto targetState = target.getDesiredState(time);
      if (targetState.size() != state.size() || !targetState.allFinite()) throw std::runtime_error("Invalid Raibert command");
      const double yawRateCommand = target.size() > 1 && target.timeTrajectory.back() > target.timeTrajectory.front()
          ? (target.stateTrajectory.back()[9] - target.stateTrajectory.front()[9]) /
                (target.timeTrajectory.back() - target.timeTrajectory.front()) : 0.;
      if (!std::isfinite(yawRateCommand)) throw std::runtime_error("Invalid Raibert yaw command");
      const Eigen::Vector2d measuredSpeed = heading(-measured[0]) * measured.segment<2>(21);
      const Eigen::Vector2d commandSpeed = heading(-measured[0]) * targetState.head<2>();
      const auto touchHeading = heading(touchdown[9]);
      for (std::size_t i = 0; i < 4; ++i) {
        auto& leg = legs_[i];
        leg.corrected = false;
        leg.shift.setZero();
        if (!leg.swing) continue;
        leg.start = data.oMf[info_.endEffectorFrameIndices[i]].translation().head<2>();
        leg.end = touchdown.segment<2>(6) + touchHeading * (leg.nominal + raibertOffset(
            leg.nominal, measuredSpeed, commandSpeed, measured[20], yawRateCommand,
            halfStance_, .035, .10, .065, .30));
      }
      swingStart_ = time;
      swingEnd_ = *nextEvent;
      swingMode_ = mode;
      updatedLanding_ = false;
    }
  }
  if (!trot) swingMode_ = 15;

  if (trot && mode == swingMode_ && (nextEvent == policy.modeSchedule_.eventTimes.end() ||
      std::abs(*nextEvent - swingEnd_) > .015))
    throw std::runtime_error("Raibert swing schedule changed while shaping");

  bool changed = false;
  if (trot && mode == swingMode_ && time >= swingStart_ && time <= swingEnd_) {
    const double duration = swingEnd_ - swingStart_;
    const double phase = (time - swingStart_) / duration;
    const double travel = std::min(1., phase / .85);
    const double tail = std::max(0., std::min(1., (phase - .5) / .3));
    if (!updatedLanding_ && phase >= .5 && nextEvent != policy.modeSchedule_.eventTimes.end() &&
        std::abs(*nextEvent - swingEnd_) <= .015 && *nextEvent <= policy.timeTrajectory_.back() && !target.empty()) {
      const auto touchdown = ocs2::LinearInterpolation::interpolate(*nextEvent, policy.timeTrajectory_, policy.stateTrajectory_);
      const auto targetState = target.getDesiredState(time);
      const double yawRateCommand = target.size() > 1 && target.timeTrajectory.back() > target.timeTrajectory.front()
          ? (target.stateTrajectory.back()[9] - target.stateTrajectory.front()[9]) /
                (target.timeTrajectory.back() - target.timeTrajectory.front()) : 0.;
      if (touchdown.size() != 24 || targetState.size() != 24 || !touchdown.allFinite() || !targetState.allFinite() ||
          !std::isfinite(yawRateCommand))
        throw std::runtime_error("Invalid Raibert landing refresh");
      for (auto& leg : legs_) if (leg.swing) {
        const Eigen::Vector2d next = touchdown.segment<2>(6) + heading(touchdown[9]) *
            (leg.nominal + raibertOffset(leg.nominal, heading(-measured[0]) * measured.segment<2>(21),
              heading(-measured[0]) * targetState.head<2>(), measured[20], yawRateCommand, halfStance_, .035, .10, .065, .30));
        leg.shift = next - leg.end;
        const double limit = std::min(.012, .4 * .3 * duration / 1.875);
        if (leg.shift.norm() > limit) leg.shift *= limit / leg.shift.norm();
      }
      updatedLanding_ = true;
    }
    vector_t q = pose(reference), v = velocity(reference, q);
    pinocchio::forwardKinematics(model, data, q, v);
    pinocchio::computeJointJacobians(model, data, q);
    pinocchio::updateFramePlacements(model, data);
    for (std::size_t i = 0; i < 4; ++i) {
      auto& leg = legs_[i];
      if (!leg.swing) continue;
      const auto frame = info_.endEffectorFrameIndices[i];
      Eigen::Vector3d goal = data.oMf[frame].translation();
      Eigen::Vector3d desiredVel = pinocchio::getFrameVelocity(model, data, frame, pinocchio::LOCAL_WORLD_ALIGNED).linear();
      const Eigen::Vector2d step = leg.end - leg.start;
      Eigen::Vector2d delta = leg.start + raibertSmooth(travel) * step + raibertSmooth(tail) * leg.shift - goal.head<2>();
      Eigen::Vector2d rate = raibertSmoothDerivative(travel) / (.85 * duration) * step +
          raibertSmoothDerivative(tail) / (.3 * duration) * leg.shift - desiredVel.head<2>();
      const double norm = delta.norm();
      if (norm > kMaxOffset) {
        rate = (kMaxOffset / norm) * (rate - delta * (delta.dot(rate) / delta.squaredNorm()));
        delta *= kMaxOffset / norm;
      }
      // Start from the running MPC reference, rather than stepping directly
      // toward a potentially different measured lift-off position.
      const double enter = std::min(1., phase / .1);
      rate = raibertSmooth(enter) * rate + raibertSmoothDerivative(enter) / (.1 * duration) * delta;
      delta *= raibertSmooth(enter);
      if (rate.norm() > kMaxCorrectionSpeed) rate *= kMaxCorrectionSpeed / rate.norm();
      goal.head<2>() += delta;
      desiredVel.head<2>() += rate;
      Eigen::Matrix<double, 6, Eigen::Dynamic> jac(6, 18);
      Eigen::Matrix3d J;
      for (int iteration = 0; iteration < 3; ++iteration) {
        pinocchio::computeJointJacobians(model, data, q);
        pinocchio::updateFramePlacements(model, data);
        jac.setZero();
        pinocchio::getFrameJacobian(model, data, frame, pinocchio::LOCAL_WORLD_ALIGNED, jac);
        for (int j = 0; j < 3; ++j) J.col(j) = jac.col(leg.qIndex[j]).head<3>();
        const Eigen::Vector3d error = goal - data.oMf[frame].translation();
        Eigen::Matrix3d normal = J * J.transpose();
        normal.diagonal().array() += .000025;
        if (iteration < 2) {
          const Eigen::Vector3d dq = J.transpose() * normal.ldlt().solve(error);
          for (int j = 0; j < 3; ++j) q[leg.qIndex[j]] += std::max(-.10, std::min(.10, dq[j]));
        } else {
          if (error.norm() > .0005) throw std::runtime_error("Raibert swing inverse kinematics failed");
          const Eigen::Vector3d change = J.transpose() * normal.ldlt().solve(desiredVel - jac.topRows<3>() * v);
          for (int j = 0; j < 3; ++j) {
            const int index = leg.qIndex[j];
            if (q[index] < model.lowerPositionLimit[index] || q[index] > model.upperPositionLimit[index] ||
                std::abs(q[index] - reference[index]) > .20 ||
                std::abs(v[index] + change[j]) > model.velocityLimit[index])
              throw std::runtime_error("Raibert swing exceeds joint reference bounds");
            reference[index] = q[index];
            reference[18 + index] = v[index] + change[j];
          }
          leg.corrected = true;
          changed = true;
        }
      }
    }
  }
  for (auto& leg : legs_) if (leg.handoff) {
    const double u = std::max(0., std::min(1., (time - leg.handoffStart) / kHandoff));
    for (int j = 0; j < 3; ++j) {
      const int index = leg.qIndex[j];
      reference[index] += (1. - raibertSmooth(u)) * leg.handoffPosition[j] +
          kHandoff * leg.handoffVelocity[j] * u * (1. - u) * (1. - u);
      reference[18 + index] += -raibertSmoothDerivative(u) / kHandoff * leg.handoffPosition[j] +
          leg.handoffVelocity[j] * (1. - 4. * u + 3. * u * u);
      if (reference[index] < model.lowerPositionLimit[index] || reference[index] > model.upperPositionLimit[index] ||
          std::abs(reference[18 + index]) > model.velocityLimit[index])
        throw std::runtime_error("Raibert support handoff exceeds joint reference bounds");
    }
    changed = true;
    if (u >= 1.) { leg.handoff = false; leg.corrected = false; }
  }
  // Bound the velocity step before it is shared with WBC and motor PD. WBC
  // differentiates this input, so a discontinuity can produce a large demand.
  if (changed && previousValid_) {
    const double maxStep = 400. * period;
    for (const auto& leg : legs_) if (leg.swing || leg.handoff) {
      for (int j = 0; j < 3; ++j) {
        const int index = leg.qIndex[j];
        const double last = previousVelocity_[index - 6];
        reference[18 + index] = std::max(last - maxStep, std::min(last + maxStep, reference[18 + index]));
      }
    }
  }
  previousPosition_ = reference.segment<12>(6);
  previousVelocity_ = reference.tail<12>();
  previousValid_ = true;
  if (changed) {
    state = conversions_.computeCentroidalStateFromRbdModel(reference);
    input.tail<12>() = reference.tail<12>();
    if (!state.allFinite() || !input.allFinite()) throw std::runtime_error("Invalid shaped Raibert reference");
  }
}
}  // namespace legged
