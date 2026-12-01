#include <serialPort/SerialPort.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/json_parser.hpp>

namespace {
volatile std::sig_atomic_t interrupted = 0;
void onSignal(int) { interrupted = 1; }
using Clock = std::chrono::steady_clock;
constexpr const char* portName = "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if00-port0";
constexpr int id = 2;
bool exchange(SerialPort& port, MotorCmd& cmd, MotorData& data) {
  data.correct = false;
  return port.sendRecv(&cmd, &data) && data.correct && data.motor_id == id && data.merror == 0 &&
         std::isfinite(data.q) && std::isfinite(data.dq) && std::isfinite(data.tau);
}
}

int main(int argc, char** argv) {
  std::cerr << "Motion disabled pending investigation of commanded response and physical movement.\n";
  return 2;
  if (argc != 3 || std::string(argv[1]) != "--diagnose-lf-haa-5deg") {
    std::cerr << "Usage: colt_motor_move --diagnose-lf-haa-5deg CALIBRATION_JSON\n";
    return 2;
  }
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
  try {
    boost::property_tree::ptree config;
    boost::property_tree::read_json(argv[2], config);
    if (config.get<std::string>("motor_type") != "GO-M8010-6") throw std::runtime_error("Wrong motor type in calibration");
    double zero = NAN;
    int direction = 0;
    for (const auto& item : config.get_child("motors")) {
      const auto& motor = item.second;
      if (motor.get<std::string>("joint") == "LF_HAA" && motor.get<int>("id") == id &&
          motor.get<int>("channel") == 0 && std::abs(motor.get<int>("ccw_rotor_sign", 0)) == 1) {
        if (std::isfinite(zero)) throw std::runtime_error("Duplicate calibration entries");
        zero = motor.get<double>("rotor_zero_rad");
        direction = motor.get<int>("ccw_rotor_sign");
      }
    }
    if (!std::isfinite(zero)) throw std::runtime_error("LF_HAA zero or CCW sign missing");
    SerialPort port(portName);
    MotorCmd cmd{}; MotorData data{};
    cmd.motorType = data.motorType = MotorType::GO_M8010_6;
    cmd.id = id;
    cmd.mode = queryMotorMode(cmd.motorType, MotorMode::BRAKE);
    if (!exchange(port, cmd, data)) throw std::runtime_error("Initial stopped feedback invalid");
    const double ratio = queryGearRatio(cmd.motorType);
    if (!std::isfinite(ratio) || ratio < 6.0 || ratio > 7.0) throw std::runtime_error("Unexpected gear ratio");
    const double initial = data.q;
    const double degree = (3.14159265358979323846 / 180.0) * ratio;
    const double currentDeg = direction * (initial - zero) / degree;
    std::cout << "initial_rotor_rad=" << initial << " zero_rotor_rad=" << zero
              << " initial_ccw_deg=" << currentDeg << std::endl;
    if (std::abs(currentDeg) > 0.75)
      throw std::runtime_error("Current position outside expected calibration window; no FOC command sent");
    std::cout << "initial_ccw_deg=" << currentDeg << " target_ccw_deg=5" << std::endl;
    constexpr double duration = 5.0;
    constexpr double hold = 2.0;
    constexpr double kp = 0.4;
    constexpr double kd = 0.02;
    bool ok = true;
    std::string reason;
    auto next = Clock::now();
    double measured = 0;
    double minQ = initial, maxQ = initial, maxSpeed = 0, maxTorque = 0;
    unsigned feedbackCount = 0;
    unsigned lastMode = 0;
    cmd.mode = queryMotorMode(cmd.motorType, MotorMode::FOC);
    cmd.kp = kp; cmd.kd = kd; cmd.tau = 0; cmd.dq = 0;
    try {
    for (int step = 5; step <= 5 && !interrupted && ok; ++step) {
      const double stepStart = data.q;
      const double goal = zero + direction * step * degree;
      const auto start = Clock::now();
      bool reached = false;
      double nextLog = 0;
      while (!interrupted) {
      double t = std::chrono::duration<double>(Clock::now() - start).count();
      if (t >= duration + hold) break;
      double s = std::min(1.0, t / duration);
      double blend = s * s * (3 - 2 * s);
      const double ramp = stepStart + (goal - stepStart) * blend;
      // Bound commanded rotor position error to about 2.7 output degrees.
      cmd.q = std::max(static_cast<double>(data.q) - 0.30, std::min(static_cast<double>(data.q) + 0.30, ramp));
      if (!exchange(port, cmd, data)) { ok = false; reason = "invalid or missing feedback"; break; }
      ++feedbackCount;
      lastMode = data.mode;
      minQ = std::min(minQ, static_cast<double>(data.q));
      maxQ = std::max(maxQ, static_cast<double>(data.q));
      maxSpeed = std::max(maxSpeed, std::abs(static_cast<double>(data.dq)));
      maxTorque = std::max(maxTorque, std::abs(static_cast<double>(data.tau)) * ratio);
      measured = data.q - initial;
      if (data.mode != cmd.mode) { ok = false; reason = "motor did not report FOC mode"; break; }
      if (t >= nextLog) {
        std::cout << "t=" << t << " desired_ccw_deg=" << direction * (cmd.q - zero) / degree
                  << " actual_ccw_deg=" << direction * (data.q - zero) / degree
                  << " rotor_velocity_rad_s=" << data.dq << " reported_rotor_torque_Nm=" << data.tau
                  << " mode=" << static_cast<int>(data.mode) << std::endl;
        nextLog += 0.5;
      }
      if (data.q < std::min(stepStart, goal) - degree || data.q > std::max(stepStart, goal) + degree ||
          std::abs(data.dq) > 2.0 || std::abs(data.tau) * ratio > 1.0) {
        ok = false; reason = "position, speed, or measured torque limit exceeded"; break;
      }
      next += std::chrono::milliseconds(10);
      if (Clock::now() > next + std::chrono::milliseconds(50)) { ok = false; reason = "control loop delayed"; break; }
      if (t >= duration && std::abs(data.q - goal) <= 0.3 * degree && std::abs(data.dq) < 0.5) {
        reached = true;
        std::cout << "step=" << step << " ccw_deg=" << direction * (data.q - zero) / degree << std::endl;
        break;
      }
      std::this_thread::sleep_until(next);
      }
      if (ok && !interrupted && !reached) { ok = false; reason = "step " + std::to_string(step) + " did not settle"; }
    }
    } catch (const std::exception& error) { ok = false; reason = error.what(); }
    if (interrupted) { ok = false; reason = "interrupted"; }
    std::cout << "foc_samples=" << feedbackCount << " last_mode=" << lastMode
              << " foc_final_ccw_deg=" << direction * (initial + measured - zero) / degree
              << " observed_ccw_range_deg=[" << std::min(direction * (minQ - zero), direction * (maxQ - zero)) / degree
              << "," << std::max(direction * (minQ - zero), direction * (maxQ - zero)) / degree << "]"
              << " max_rotor_speed_rad_s=" << maxSpeed << " max_reported_output_torque_Nm=" << maxTorque << '\n';
    cmd.mode = queryMotorMode(cmd.motorType, MotorMode::BRAKE);
    cmd.kp = cmd.kd = cmd.tau = cmd.dq = cmd.q = 0;
    bool stopped = false;
    try { stopped = exchange(port, cmd, data) && data.mode == cmd.mode; }
    catch (const std::exception& error) { std::cerr << "Stop communication error: " << error.what() << '\n'; }
    if (stopped) measured = data.q - initial;
    std::cout << "final_ccw_from_zero_deg=" << direction * (initial + measured - zero) / degree
              << " stop_ack=" << stopped << '\n';
    if (!stopped) { std::cerr << "Stop was not acknowledged: disconnect motor power.\n"; return 1; }
    if (!ok) { std::cerr << "Stopped: " << reason << '\n'; return 1; }
    if (std::abs(initial + measured - (zero + direction * 5.0 * degree)) > 0.3 * degree) {
      std::cerr << "Final position is more than one degree from target; inspect loading and feedback.\n"; return 1;
    }
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "Error: " << error.what() << '\n';
    return 1;
  }
}
