#pragma once

namespace colt_motor_hw {
// Logic only. A future hardware implementation must derive every input from
// trustworthy sources and must independently implement motor stop/watchdog.
struct GateInputs {
  bool operatorArm = false;
  bool emergencyStopReleased = false;
  bool calibrationVerified = false;
  bool jointLimitsVerified = false;
  bool feedbackFresh = false;
  bool imuFresh = false;
  bool controllerCommandFresh = false;
  bool estimatorValid = false;
  bool contactEvidenceValid = false;
};

enum class GateState { Disarmed, Armed, Fault };

class ActuationGate {
 public:
  GateState state() const { return state_; }
  bool requestArm(const GateInputs& inputs) {
    if (state_ != GateState::Disarmed || !allValid(inputs)) return false;
    state_ = GateState::Armed;
    return true;
  }
  // Any loss of a prerequisite while armed latches a fault; no automatic re-arm.
  bool update(const GateInputs& inputs) {
    if (state_ == GateState::Armed && !allValid(inputs)) state_ = GateState::Fault;
    return state_ == GateState::Armed;
  }
  void disarm() { if (state_ == GateState::Armed) state_ = GateState::Disarmed; }
  bool resetFault(bool operatorReset, const GateInputs& inputs) {
    if (state_ != GateState::Fault || !operatorReset || inputs.operatorArm ||
        !inputs.emergencyStopReleased || !inputs.feedbackFresh || !inputs.imuFresh) return false;
    state_ = GateState::Disarmed;
    return true;
  }
 private:
  static bool allValid(const GateInputs& i) {
    return i.operatorArm && i.emergencyStopReleased && i.calibrationVerified && i.jointLimitsVerified &&
           i.feedbackFresh && i.imuFresh && i.controllerCommandFresh && i.estimatorValid && i.contactEvidenceValid;
  }
  GateState state_ = GateState::Disarmed;
};
}  // namespace colt_motor_hw
