#pragma once
#include <colt_motor_hw/Bus.h>
#include <colt_motor_hw/FourLegRuntime.h>
#include <array>
#include <stdexcept>

namespace colt_motor_hw {
// Physical transport adapter for diagnostic BRAKE feedback only. Any virtual
// torque command is refused before encoding or transmitting it. Do not run
// alongside colt_motor_feedback or another user of the same serial port.
class BrakeOnlyRuntimeBus final : public RuntimeBus {
 public:
  BrakeOnlyRuntimeBus(const char* path, std::array<int,3> ids) : port_(path), ids_(ids) {
    for (auto id: ids_) if (id < 0 || id > 14) throw std::invalid_argument("invalid motor ID");
  }
  bool exchange(unsigned joint, const VirtualMotorCommand& command, RotorSample& sample) override {
    if (joint >= ids_.size() || !command.brake || command.rotorTorque != 0.) return false;
    MotorCmd cmd{};
    MotorData data{};
    cmd.motorType = data.motorType = MotorType::GO_M8010_6;
    cmd.id = ids_[joint];
    cmd.mode = queryMotorMode(cmd.motorType, MotorMode::BRAKE);
    // MotorCmd has a user-provided empty constructor; do not assume its
    // scalar control fields were zero-initialized by MotorCmd{}.
    cmd.tau = cmd.q = cmd.dq = cmd.kp = cmd.kd = 0.f;
    if (!port_.exchange(cmd, data)) return false;
    sample = {data.q, data.dq, data.tau};
    return true;
  }
 private:
  Bus port_;
  std::array<int,3> ids_;
};
}  // namespace colt_motor_hw
