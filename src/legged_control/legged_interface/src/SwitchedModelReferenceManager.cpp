/******************************************************************************
Copyright (c) 2021, Farbod Farshidian. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

 * Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

 * Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

 * Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
******************************************************************************/

#include "legged_interface/SwitchedModelReferenceManager.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>

namespace ocs2 {
namespace legged_robot {

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
SwitchedModelReferenceManager::SwitchedModelReferenceManager(std::shared_ptr<GaitSchedule> gaitSchedulePtr,
                                                             std::shared_ptr<SwingTrajectoryPlanner> swingTrajectoryPtr,
                                                             scalar_t terrainHeight, bool roboconStairs,
                                                             const PinocchioInterface* pinocchio,
                                                             std::vector<std::string> contactNames)
    : ReferenceManager(TargetTrajectories(), ModeSchedule()),
      gaitSchedulePtr_(std::move(gaitSchedulePtr)),
      swingTrajectoryPtr_(std::move(swingTrajectoryPtr)), terrainHeight_(terrainHeight), roboconStairs_(roboconStairs),
      stairPinocchio_(roboconStairs && pinocchio ? new PinocchioInterface(*pinocchio) : nullptr),
      stairContactNames_(std::move(contactNames)) {
  if (roboconStairs_ && (!stairPinocchio_ || stairContactNames_.size() != 4)) {
    throw std::invalid_argument("ROBOCON stair planning requires a model and four contact frames");
  }
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void SwitchedModelReferenceManager::setModeSchedule(const ModeSchedule& modeSchedule) {
  ReferenceManager::setModeSchedule(modeSchedule);
  gaitSchedulePtr_->setModeSchedule(modeSchedule);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
contact_flag_t SwitchedModelReferenceManager::getContactFlags(scalar_t time) const {
  return modeNumber2StanceLeg(this->getModeSchedule().modeAtTime(time));
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void SwitchedModelReferenceManager::modifyReferences(scalar_t initTime, scalar_t finalTime, const vector_t& initState,
                                                     TargetTrajectories& targetTrajectories, ModeSchedule& modeSchedule) {
  const auto timeHorizon = finalTime - initTime;
  modeSchedule = gaitSchedulePtr_->getModeSchedule(initTime - timeHorizon, finalTime + timeHorizon);

  if (!roboconStairs_ || targetTrajectories.empty()) {
    swingTrajectoryPtr_->update(modeSchedule, terrainHeight_);
    if (roboconStairs_) {
      feet_array_t<std::vector<SwingTrajectoryPlanner::HorizontalSwing>> placeholders;
      for (auto& leg : placeholders) leg.resize(modeSchedule.modeSequence.size());
      swingTrajectoryPtr_->setHorizontalTrajectories(placeholders);
    }
    return;
  }
  if (initState.size() < 10 || !initState.allFinite()) {
    throw std::runtime_error("ROBOCON stair planning received an invalid robot state");
  }

  // Approximate the future foot locations from the commanded base trajectory
  // and nominal Colt stance. This experiment assumes the known ROBOCON stairs;
  // it is not perception or a general foothold planner.
  const auto footHeight = [&](size_t leg, scalar_t t) {
    vector_t state = t <= initTime ? initState : targetTrajectories.getDesiredState(t);
    if (state.size() < 10 || !state.allFinite()) return terrainHeight_;
    const scalar_t xOffset = leg < 2 ? 0.1866 : -0.1866;
    const scalar_t yOffset = (leg == 0 || leg == 2) ? 0.15 : -0.15;
    const scalar_t x = state[6] + std::cos(state[9]) * xOffset - std::sin(state[9]) * yOffset;
    const scalar_t y = state[7] + std::sin(state[9]) * xOffset + std::cos(state[9]) * yOffset;
    if (y < -2.4 || y > -1.6 || x > -4.0 || x < -5.44) return terrainHeight_;
    if (x > -4.32) return terrainHeight_ + 0.12;
    if (x > -4.64) return terrainHeight_ + 0.24;
    return terrainHeight_ + 0.36;
  };

  const size_t count = modeSchedule.modeSequence.size();
  auto& model = stairPinocchio_->getModel();
  auto& data = stairPinocchio_->getData();
  if (initState.size() < model.nq) {
    throw std::runtime_error("ROBOCON stair planning received an invalid robot state");
  }
  pinocchio::forwardKinematics(model, data, initState.tail(model.nq));
  pinocchio::updateFramePlacements(model, data);
  const auto leftFrontFrame = model.getBodyId(stairContactNames_[0]);
  const auto leftFront = data.oMf[leftFrontFrame].translation();
  // Geometric precondition only. The experiment script separately checks
  // actual contact before requesting the front-right step.
  const bool leftFrontNearStep = modeNumber2StanceLeg(modeSchedule.modeAtTime(initTime))[0] &&
                                 leftFront.x() < -4.019 && leftFront.x() > -4.301 &&
                                 leftFront.y() > -2.381 && leftFront.y() < -1.619 &&
                                 std::abs(leftFront.z() - (terrainHeight_ + 0.12)) < 0.015;
  const auto rightFrontFrame = model.getBodyId(stairContactNames_[1]);
  const auto rightFront = data.oMf[rightFrontFrame].translation();
  const bool rightFrontNearStep = modeNumber2StanceLeg(modeSchedule.modeAtTime(initTime))[1] &&
                                  rightFront.x() < -4.019 && rightFront.x() > -4.301 &&
                                  rightFront.y() > -2.381 && rightFront.y() < -1.619 &&
                                  std::abs(rightFront.z() - (terrainHeight_ + 0.12)) < 0.015;
  feet_array_t<scalar_array_t> lift, touchdown;
  feet_array_t<std::vector<SwingTrajectoryPlanner::HorizontalSwing>> horizontal;
  for (size_t leg = 0; leg < 4; ++leg) {
    auto& cache = liftHeightCache_[leg];
    auto& xyCache = horizontalCache_[leg];
    while (!cache.empty() && cache.begin()->first < initTime - 10.0) cache.erase(cache.begin());
    while (!xyCache.empty() && xyCache.begin()->first < initTime - 10.0) xyCache.erase(xyCache.begin());
    const auto frame = model.getBodyId(stairContactNames_[leg]);
    const scalar_t currentZ = data.oMf[frame].translation().z();
    const scalar_t currentSurface = terrainHeight_ + 0.12 * std::max(0.0, std::min(3.0, std::round((currentZ - terrainHeight_) / 0.12)));
    lift[leg].assign(count, terrainHeight_);
    touchdown[leg].assign(count, terrainHeight_);
    horizontal[leg].resize(count);
    size_t phase = 0;
    while (phase < count) {
      if (modeNumber2StanceLeg(modeSchedule.modeSequence[phase])[leg]) {
        ++phase;
        continue;
      }
      const size_t start = phase;
      while (phase < count && !modeNumber2StanceLeg(modeSchedule.modeSequence[phase])[leg]) ++phase;
      const size_t end = phase - 1;
      if (start == 0 || end >= modeSchedule.eventTimes.size()) continue;
      const scalar_t liftTime = modeSchedule.eventTimes[start - 1];
      const auto cached = cache.emplace(liftTime, currentSurface);
      const scalar_t liftHeight = cached.first->second;
      const scalar_t touchdownTime = modeSchedule.eventTimes[end];
      auto xyIt = xyCache.find(liftTime);
      if (xyIt == xyCache.end()) {
        SwingTrajectoryPlanner::HorizontalSwing plan;
        plan.startTime = liftTime;
        plan.endTime = touchdownTime;
        plan.start = data.oMf[frame].translation().head<2>();
        const vector_t target = targetTrajectories.getDesiredState(touchdownTime);
        if (target.size() < 10 || !target.allFinite()) {
          throw std::runtime_error("ROBOCON stair planning received an invalid target state");
        }
        const scalar_t xOffset = leg < 2 ? 0.1866 : -0.1866;
        const scalar_t yOffset = (leg == 0 || leg == 2) ? 0.15 : -0.15;
        const scalar_t yaw = target[9];
        vector2_t nominal;
        nominal << target[6] + std::cos(yaw) * xOffset - std::sin(yaw) * yOffset,
                   target[7] + std::sin(yaw) * xOffset + std::cos(yaw) * yOffset;
        const vector2_t delta = nominal - plan.start;
        plan.end = plan.start + delta.cwiseMax(-0.06).cwiseMin(0.06);
        // When a front foot approaches the first stair, explicitly target a
        // point just inside its top surface. This is an experimental known-map plan.
        const bool approachFirstStep = (leg == 0 && initState[6] < -3.75 && plan.start.x() < -3.85) ||
                                       (leg == 1 && leftFrontNearStep && plan.start.x() < -3.88);
        if (approachFirstStep &&
            plan.start.y() > -2.36 && plan.start.y() < -1.64 && currentSurface < terrainHeight_ + 0.06) {
          plan.end.x() = -4.05;
        }
        if (leg >= 2 && leftFrontNearStep && rightFrontNearStep && plan.start.x() > -3.85 &&
            currentSurface < terrainHeight_ + 0.06) {
          plan.end.x() = std::max(-3.85, plan.start.x() - 0.05);
        }
        xyIt = xyCache.emplace(liftTime, plan).first;
      }
      const auto& plan = xyIt->second;
      const bool firstStep = plan.end.x() < -4.019 && plan.end.x() > -4.301 &&
                             plan.end.y() > -2.381 && plan.end.y() < -1.619;
      const scalar_t touchdownHeight = firstStep ? terrainHeight_ + 0.12 : footHeight(leg, touchdownTime);
      for (size_t i = start; i <= end; ++i) {
        lift[leg][i] = liftHeight;
        touchdown[leg][i] = touchdownHeight;
        horizontal[leg][i] = plan;
      }
    }
  }
  swingTrajectoryPtr_->update(modeSchedule, lift, touchdown);
  swingTrajectoryPtr_->setHorizontalTrajectories(horizontal);
}

}  // namespace legged_robot
}  // namespace ocs2
