#pragma once

#include <colt_motor_hw/Bus.h>
#include <colt_motor_hw/FourLegRuntime.h>
#include <colt_motor_hw/SdkTorqueCommand.h>
#include <array>
#include <cmath>
#include <memory>
#include <stdexcept>

namespace colt_motor_hw {
// SDK transport shared by the physical bus and in-memory packet tests.
class SdkTransport {
 public:
  virtual ~SdkTransport() = default;
  virtual bool exchange(MotorCmd& command, MotorData& data) = 0;
};
class SdkSerialTransport final : public SdkTransport {
 public:
  explicit SdkSerialTransport(const char* port) : bus_(port) {}
  bool exchange(MotorCmd& command, MotorData& data) override { return bus_.exchange(command,data); }
 private:
  Bus bus_;
};

// Native hybrid packets are explicitly enabled by the full-body driver.
class TorqueRuntimeBus final : public RuntimeBus {
 public:
  TorqueRuntimeBus(std::unique_ptr<SdkTransport> transport, std::array<int,3> ids,
                   double ratio, double outputLimit, bool nativeHybrid=false)
      : transport_(std::move(transport)), ids_(ids), ratio_(ratio), outputLimit_(outputLimit), nativeHybrid_(nativeHybrid) {
    if (!transport_ || !std::isfinite(ratio_) || ratio_<=0. || !std::isfinite(outputLimit_) ||
        outputLimit_<=0. || outputLimit_>20. || ids_[0]==ids_[1] || ids_[0]==ids_[2] || ids_[1]==ids_[2])
      throw std::invalid_argument("invalid torque transport configuration");
    for (int id:ids_) if(id<0 || id>14) throw std::invalid_argument("invalid motor ID");
  }
  bool exchange(unsigned joint, const VirtualMotorCommand& requested, RotorSample& sample) override {
    if (joint>=ids_.size() || !std::isfinite(requested.rotorTorque)) return false;
    MotorCmd command{};
    const bool hasPd = requested.rotorPosition != 0. || requested.rotorVelocity != 0. ||
                       requested.rotorKp != 0. || requested.rotorKd != 0.;
    if (hasPd && (!nativeHybrid_ || requested.brake)) return false;
    if (requested.brake) {
      if (requested.rotorTorque!=0.) return false;
      command.motorType=MotorType::GO_M8010_6;
      command.id=ids_[joint];
      command.mode=queryMotorMode(command.motorType,MotorMode::BRAKE);
      command.tau=command.q=command.dq=command.kp=command.kd=0.f;
    } else if (hasPd) {
      const double fields[] = {requested.rotorPosition, requested.rotorVelocity, requested.rotorKp, requested.rotorKd};
      for (double x : fields) if (!std::isfinite(x)) return false;
      if (std::abs(requested.rotorPosition)>411000. || std::abs(requested.rotorVelocity)>804. ||
          requested.rotorKp<0. || requested.rotorKp>25.59 || requested.rotorKd<0. || requested.rotorKd>25.59 ||
          std::abs(requested.rotorTorque)*ratio_ > outputLimit_+1e-9) return false;
      command.motorType=MotorType::GO_M8010_6;
      command.id=ids_[joint];
      command.mode=queryMotorMode(command.motorType,MotorMode::FOC);
      command.q=requested.rotorPosition;
      command.dq=requested.rotorVelocity;
      command.kp=requested.rotorKp;
      command.kd=requested.rotorKd;
      command.tau=requested.rotorTorque;
    } else {
      try { command=encodeTorqueOnlyForValidation(ids_[joint],requested.rotorTorque,ratio_,outputLimit_); }
      catch (const std::exception&) { return false; }
    }
    MotorData data{};
    data.motorType=MotorType::GO_M8010_6;
    if (!transport_->exchange(command,data) || !data.correct || data.motor_id!=command.id || data.mode!=command.mode ||
        data.merror!=0 || !std::isfinite(data.q) || !std::isfinite(data.dq) || !std::isfinite(data.tau)) return false;
    sample={data.q,data.dq,data.tau};
    return true;
  }
 private:
  std::unique_ptr<SdkTransport> transport_;
  std::array<int,3> ids_;
  double ratio_,outputLimit_;
  bool nativeHybrid_;
};
} // namespace colt_motor_hw
