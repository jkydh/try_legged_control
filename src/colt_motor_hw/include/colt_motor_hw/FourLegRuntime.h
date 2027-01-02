#pragma once

#include <colt_motor_hw/HybridCommand.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace colt_motor_hw {
// Four parallel serial workers. Each owns one three-motor leg.
// stop/brake are best effort, not a replacement for a hardware power cutoff.
struct RotorSample { double q, dq, tau; };
struct VirtualMotorCommand {
  bool brake;
  double rotorTorque;
  double rotorPosition=0., rotorVelocity=0., rotorKp=0., rotorKd=0.;
};
class RuntimeBus {
 public:
  virtual ~RuntimeBus() = default;
  virtual bool exchange(unsigned joint, const VirtualMotorCommand& command, RotorSample& sample) = 0;
};
struct RuntimeJointConfig { JointMapping mapping; JointLimits limits; bool positiveTorqueOnly=false; bool nativeHybrid=false; };
struct RuntimeJointData { JointState state{0., 0.}; double torque = 0.; bool received = false; };

class FourLegRuntime {
 public:
  using Clock = std::chrono::steady_clock;
  using Config = std::array<RuntimeJointConfig, 12>;
  using Commands = std::array<HybridCommand, 12>;
  using Inputs = std::array<RuntimeJointData, 12>;
  using BusArray = std::array<std::unique_ptr<RuntimeBus>, 4>;
  using EnableMask = std::array<bool,12>;
  FourLegRuntime(Config config, BusArray buses, std::chrono::microseconds cycle,
                 std::chrono::milliseconds maxAge, EnableMask enabled = {})
      : config_(std::move(config)), buses_(std::move(buses)), cycle_(cycle), maxAge_(maxAge), enabled_(enabled) {
    if (cycle_.count() <= 0 || maxAge_ <= cycle_) throw std::invalid_argument("invalid runtime timing");
    for (const auto& bus : buses_) if (!bus) throw std::invalid_argument("missing bus");
    for (auto& count : exchanges_) count.store(0);
    for (auto& ack : stopAck_) ack.store(false);
  }
  ~FourLegRuntime() { stop(); }
  FourLegRuntime(const FourLegRuntime&) = delete;
  FourLegRuntime& operator=(const FourLegRuntime&) = delete;

  void start() {
    bool expected = false;
    if (!started_.compare_exchange_strong(expected, true)) throw std::logic_error("runtime already started");
    stopRequested_.store(false);
    try {
      for (unsigned leg = 0; leg < 4; ++leg) workers_.emplace_back(&FourLegRuntime::runLeg, this, leg);
    } catch (...) { stop(); throw; }
  }
  // Prerequisites have to be provided by independent real sources. In this
  // prototype the only caller is a test; this is not a physical arming API.
  bool armForSimulation(bool allExternalPrerequisitesValid) {
    return tryArm(allExternalPrerequisitesValid);
  }
  bool armForHybridControl() {
    for (size_t i=0; i<enabled_.size(); ++i)
      if (!enabled_[i] || !config_[i].nativeHybrid || config_[i].positiveTorqueOnly) {
        std::lock_guard<std::mutex> lock(mutex_);
        armRejection_ = "invalid hybrid configuration at joint index " + std::to_string(i);
        return false;
      }
    return tryArm(true);
  }
  void disarm() {
    std::lock_guard<std::mutex> lock(mutex_);
    armed_ = false;
    haveCommands_ = false;
  }
  // Restricted validation mode only. Caller must ensure an independent power
  // cutoff and safe physical envelope; software cannot verify either one.
  bool armForConfirmedSingleJointTest(bool operatorConfirmed) {
    if (!enabled_[0] || !config_[0].positiveTorqueOnly || config_[0].limits.maxOutputTorque>2.) return false;
    for(size_t i=1;i<enabled_.size();++i) if(enabled_[i]) return false;
    return tryArm(operatorConfirmed);
  }
 private:
  bool tryArm(bool allExternalPrerequisitesValid) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = Clock::now();
    if (!started_ || stopRequested_ || fault_ || !allExternalPrerequisitesValid || !allFresh(now) || !haveCommands_ ||
        now-commandAt_ > maxAge_) {
      armRejection_ = "started=" + std::to_string(started_.load()) + " stop=" + std::to_string(stopRequested_.load()) +
          " fault=" + std::to_string(fault_) + " prerequisites=" + std::to_string(allExternalPrerequisitesValid) +
          " " + timingDetails(now);
      if (!faultReason_.empty()) armRejection_ += " latched_reason=" + faultReason_;
      return false;
    }
    armed_ = true;
    return true;
  }
 public:
  void setCommands(const Commands& commands) {
    std::lock_guard<std::mutex> lock(mutex_);
    commands_ = commands;
    commandAt_ = Clock::now();
    haveCommands_ = true;
  }
  Inputs snapshot(std::array<Clock::time_point,12>* stamps=nullptr) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stamps) *stamps = sampleAt_;
    return inputs_;
  }
  std::array<std::uint64_t,12> exchanges() const {
    std::array<std::uint64_t,12> result{};
    for (size_t i=0; i<result.size(); ++i) result[i]=exchanges_[i].load();
    return result;
  }
  std::array<bool,12> stopAcknowledgements() const {
    std::array<bool,12> result{};
    for (size_t i=0; i<result.size(); ++i) result[i]=stopAck_[i].load();
    return result;
  }
  bool feedbackFresh() const { std::lock_guard<std::mutex> lock(mutex_); return allFresh(Clock::now()); }
  bool faulted() const { std::lock_guard<std::mutex> lock(mutex_); return fault_; }
  std::string armRejectionReason() const { std::lock_guard<std::mutex> lock(mutex_); return armRejection_; }
  // A worker records the command and feedback ages while holding the same
  // lock that protects the watchdog decision. The snapshot remains available
  // even if subsequent BRAKE exchanges refresh or fail.
  std::string faultReason() const { std::lock_guard<std::mutex> lock(mutex_); return faultReason_; }
  std::string currentTimingDetails() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return timingDetails(Clock::now());
  }
  int failedExchangeIndex() const { return failedExchangeIndex_.load(); }
  bool armed() const { std::lock_guard<std::mutex> lock(mutex_); return armed_; }
  void stop() noexcept {
    stopRequested_.store(true);
    for (auto& worker : workers_) if (worker.joinable()) worker.join();
    workers_.clear();
    std::lock_guard<std::mutex> lock(mutex_);
    armed_ = false;
  }
 private:
  bool allFresh(Clock::time_point now) const {
    for (unsigned i=0; i<12; ++i)
      if (!inputs_[i].received || now - sampleAt_[i] > maxAge_) return false;
    return true;
  }
  // Called with mutex_ held. Record the triggering ages before later samples overwrite them.
  std::string timingDetails(Clock::time_point now) const {
    std::string detail = "have_commands=" + std::to_string(haveCommands_);
    if (haveCommands_) detail += " command_age_ms=" + std::to_string(std::chrono::duration<double,std::milli>(now-commandAt_).count());
    for (size_t i=0; i<inputs_.size(); ++i) {
      if (!inputs_[i].received) return detail + " missing_feedback_index=" + std::to_string(i);
    }
    const size_t oldest = std::min_element(sampleAt_.begin(), sampleAt_.end()) - sampleAt_.begin();
    return detail + " oldest_feedback_index=" + std::to_string(oldest) + " feedback_age_ms=" +
           std::to_string(std::chrono::duration<double,std::milli>(now-sampleAt_[oldest]).count());
  }
  void setFault() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!fault_) faultReason_ = "motor exchange or worker failure";
    fault_ = true;
    armed_ = false;
  }
  void runLeg(unsigned leg) noexcept {
    try {
      auto next = Clock::now();
      while (!stopRequested_.load()) {
        for (unsigned j=0; j<3 && !stopRequested_.load(); ++j) {
          const auto i = 3*leg+j;
          VirtualMotorCommand cmd{true, 0.};
          {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto now = Clock::now();
            if (armed_ && (!haveCommands_ || now-commandAt_ > maxAge_ || !allFresh(now))) {
              faultReason_ = "watchdog " + timingDetails(now);
              fault_ = true; armed_ = false;
            }
            if (armed_ && !fault_ && enabled_[i]) {
              auto desired = commands_[i];
              const auto& limits = config_[i].limits;
              // Stand-up starts at the measured angle, including encoder
              // quantization at the mechanical stop. Keep the transmitted
              // target inside the URDF and reject larger excursions.
              if (config_[i].nativeHybrid && desired.qDes >= limits.lower-limits.positionTolerance &&
                  desired.qDes <= limits.upper+limits.positionTolerance)
                desired.qDes = std::max(limits.lower, std::min(limits.upper, desired.qDes));
              const auto value = evaluateHybridCommand(config_[i].mapping, inputs_[i].state, desired, limits);
              const double torque = config_[i].positiveTorqueOnly && value.limitedOutputTorque<0. ? 0. : value.limitedOutputTorque;
              const auto& mapping = config_[i].mapping;
              cmd = {false, mapping.rotorFeedforward(torque)};
              if (config_[i].nativeHybrid && !value.torqueLimited && !value.outwardBlocked &&
                  std::abs(desired.feedforward) <= config_[i].limits.maxOutputTorque) {
                cmd = {false, mapping.rotorFeedforward(desired.feedforward),
                       mapping.rotorPosition(desired.qDes), mapping.rotorVelocity(desired.dqDes),
                       mapping.rotorGain(desired.kp), mapping.rotorGain(desired.kd)};
              }
            }
          }
          RotorSample raw{};
          if (!buses_[leg]->exchange(j, cmd, raw) || !std::isfinite(raw.q) || !std::isfinite(raw.dq) || !std::isfinite(raw.tau)) {
            int unset = -1;
            failedExchangeIndex_.compare_exchange_strong(unset, static_cast<int>(i));
            setFault(); stopRequested_.store(true); break;
          }
          const auto& mapping = config_[i].mapping;
          std::lock_guard<std::mutex> lock(mutex_);
          inputs_[i] = {{mapping.jointPosition(raw.q), mapping.jointVelocity(raw.dq)}, mapping.estimatedJointTorque(raw.tau), true};
          sampleAt_[i] = Clock::now();
          ++exchanges_[i];
        }
        next += cycle_;
        if (Clock::now() > next) next = Clock::now();
        std::this_thread::sleep_until(next);
      }
    } catch (...) { setFault(); stopRequested_.store(true); }
    // Attempt each joint even if a previous attempt fails. Another bus may
    // still have an exchange in flight when the fault is latched.
    for (unsigned j=0; j<3; ++j) {
      try { RotorSample ignored{}; stopAck_[3*leg+j].store(buses_[leg]->exchange(j, {true, 0.}, ignored)); } catch (...) {}
    }
  }
  Config config_;
  BusArray buses_;
  const std::chrono::microseconds cycle_;
  const std::chrono::milliseconds maxAge_;
  const EnableMask enabled_;
  mutable std::mutex mutex_;
  Inputs inputs_{};
  std::array<Clock::time_point,12> sampleAt_{};
  Commands commands_{};
  Clock::time_point commandAt_{};
  bool haveCommands_=false, armed_=false, fault_=false;
  std::string faultReason_, armRejection_;
  std::atomic<bool> started_{false}, stopRequested_{false};
  std::atomic<int> failedExchangeIndex_{-1};
  std::array<std::atomic<std::uint64_t>,12> exchanges_{};
  std::array<std::atomic<bool>,12> stopAck_{};
  std::vector<std::thread> workers_;
};
}  // namespace colt_motor_hw
