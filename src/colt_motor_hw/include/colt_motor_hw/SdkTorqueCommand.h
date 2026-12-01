#pragma once
#include <unitreeMotor/unitreeMotor.h>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace colt_motor_hw {
// Encodes in memory only. Does not open or write to a device. Before an
// eventual physical transport can use it, software watchdog, torque scaling,
// actuator behavior and independent power cutoff must be validated on hardware.
inline MotorCmd encodeTorqueOnlyForValidation(int motorId, double rotorTorque,
                                               double ratio, double outputLimit) {
  if (motorId < 0 || motorId > 14 || !std::isfinite(rotorTorque) ||
      !std::isfinite(ratio) || ratio <= 0 || !std::isfinite(outputLimit) ||
      outputLimit <= 0 || outputLimit > 20.0 || std::abs(rotorTorque) > 127.0 ||
      std::abs(rotorTorque)*ratio > outputLimit + 1e-9)
    throw std::invalid_argument("invalid or excessive torque command");
  MotorCmd cmd{};
  cmd.motorType=MotorType::GO_M8010_6;
  cmd.id=static_cast<unsigned short>(motorId);
  cmd.mode=queryMotorMode(cmd.motorType,MotorMode::FOC);
  cmd.tau=static_cast<float>(rotorTorque);
  cmd.q=cmd.dq=cmd.kp=cmd.kd=0.f;
  cmd.modify_data(&cmd);
  if (cmd.hex_len != sizeof(ControlData_t)) throw std::runtime_error("invalid SDK packet length");
  ControlData_t packet{};
  std::memcpy(&packet, cmd.get_motor_send_data(), sizeof(packet));
  // Verify the actual quantized packet, not only the floating point input.
  if (packet.mode.id != motorId || packet.mode.status != cmd.mode || packet.comd.k_pos != 0 ||
      packet.comd.k_spd != 0 || packet.comd.pos_des != 0 || packet.comd.spd_des != 0 ||
      std::abs(static_cast<double>(packet.comd.tor_des)/256.)*ratio > outputLimit + 1e-9)
    throw std::runtime_error("SDK packet violates torque-only limit");
  return cmd;
}
}  // namespace colt_motor_hw
