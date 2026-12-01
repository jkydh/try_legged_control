#include <serialPort/SerialPort.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <boost/property_tree/json_parser.hpp>

namespace {
using Clock = std::chrono::steady_clock;
volatile std::sig_atomic_t interrupted = 0;
void onSignal(int) { interrupted = 1; }
constexpr const char* PORT = "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if00-port0";
bool exchange(SerialPort& port, MotorCmd& cmd, MotorData& data) {
  data.correct = false;
  return port.sendRecv(&cmd, &data) && data.correct && data.motor_id == 2 && data.merror == 0 &&
         std::isfinite(data.q) && std::isfinite(data.dq) && std::isfinite(data.tau);
}
}

int main(int argc, char** argv) {
  if (argc != 3 || std::string(argv[1]) != "--confirm-unloaded-id2-ccw-10deg") {
    std::cerr << "Usage: colt_motor_no_load --confirm-unloaded-id2-ccw-10deg CALIBRATION_JSON\n";
    return 2;
  }
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
  try {
    boost::property_tree::ptree config;
    boost::property_tree::read_json(argv[2], config);
    if (config.get<std::string>("motor_type") != "GO-M8010-6") throw std::runtime_error("Wrong motor type");
    int direction = 0;
    for (const auto& item : config.get_child("motors")) {
      const auto& motor = item.second;
      if (motor.get<std::string>("joint") == "LF_HAA" && motor.get<int>("id") == 2 &&
          motor.get<int>("channel") == 0) {
        if (direction) throw std::runtime_error("Duplicate ID 2 calibration");
        direction = motor.get<int>("ccw_rotor_sign", 0);
      }
    }
    if (std::abs(direction) != 1) throw std::runtime_error("ID 2 direction calibration missing");
    SerialPort port(PORT);
    MotorCmd cmd{}; MotorData data{};
    cmd.motorType = data.motorType = MotorType::GO_M8010_6;
    cmd.id = 2;
    cmd.mode = queryMotorMode(cmd.motorType, MotorMode::BRAKE);
    if (!exchange(port, cmd, data) || data.mode != cmd.mode) throw std::runtime_error("Initial BRAKE feedback failed");
    const double ratio = queryGearRatio(cmd.motorType);
    if (!std::isfinite(ratio) || ratio < 6 || ratio > 7) throw std::runtime_error("Unexpected gear ratio");
    const double initial = data.q;
    const double perDegree = ratio * 3.14159265358979323846 / 180.0;
    const double goal = initial + direction * 10.0 * perDegree;
    std::cout << "initial_rotor_rad=" << initial << " target_ccw_deg=10" << std::endl;
    cmd.mode = queryMotorMode(cmd.motorType, MotorMode::FOC);
    cmd.kp = 1.0; cmd.kd = 0.04; cmd.dq = 0; cmd.tau = 0;
    auto start = Clock::now(), next = start;
    double measured = initial, nextLog = 0;
    bool ok = true;
    std::string reason;
    try {
      while (!interrupted) {
        const double t = std::chrono::duration<double>(Clock::now() - start).count();
        if (t >= 12.0) break;
        const double s = std::min(1.0, t / 10.0);
        const double ramp = initial + (goal - initial) * (s * s * (3.0 - 2.0 * s));
        cmd.q = std::max(measured - 0.30, std::min(measured + 0.30, ramp));
        if (!exchange(port, cmd, data)) { ok = false; reason = "invalid or missing feedback"; break; }
        measured = data.q;
        if (data.mode != cmd.mode || measured < std::min(initial, goal) - perDegree || measured > std::max(initial, goal) + perDegree ||
            std::abs(data.dq) > 2.0 || std::abs(data.tau) * ratio > 5.0) {
          ok = false;
          if (data.mode != cmd.mode) reason = "unexpected motor mode";
          else if (measured < std::min(initial, goal) - perDegree || measured > std::max(initial, goal) + perDegree) reason = "position limit";
          else if (std::abs(data.dq) > 2.0) reason = "rotor speed limit";
          else reason = "reported torque limit";
          std::cerr << "fault_values: mode=" << static_cast<int>(data.mode)
                    << " actual_ccw_deg=" << direction * (measured - initial) / perDegree
                    << " rotor_velocity_rad_s=" << data.dq
                    << " reported_rotor_torque_Nm=" << data.tau
                    << " estimated_output_torque_Nm=" << std::abs(data.tau) * ratio << std::endl;
          break;
        }
        if (t >= nextLog) {
          std::cout << "t=" << t << " desired_ccw_deg=" << direction * (cmd.q - initial) / perDegree
                    << " actual_ccw_deg=" << direction * (measured - initial) / perDegree
                    << " rotor_velocity_rad_s=" << data.dq << " reported_rotor_torque_Nm=" << data.tau
                    << " mode=" << static_cast<int>(data.mode) << std::endl;
          nextLog += 0.5;
        }
        next += std::chrono::milliseconds(10);
        if (Clock::now() > next + std::chrono::milliseconds(50)) { ok = false; reason = "control loop delayed"; break; }
        std::this_thread::sleep_until(next);
      }
    } catch (const std::exception& error) { ok = false; reason = error.what(); }
    if (interrupted) { ok = false; reason = "interrupted"; }
    cmd.mode = queryMotorMode(cmd.motorType, MotorMode::BRAKE);
    cmd.kp = cmd.kd = cmd.q = cmd.dq = cmd.tau = 0;
    bool stopped = false;
    try { stopped = exchange(port, cmd, data) && data.mode == cmd.mode; }
    catch (const std::exception& error) { std::cerr << "Stop communication error: " << error.what() << '\n'; }
    if (stopped) measured = data.q;
    std::cout << "final_ccw_deg=" << direction * (measured - initial) / perDegree << " stop_ack=" << stopped << '\n';
    if (!stopped) { std::cerr << "Stop not acknowledged: disconnect motor power.\n"; return 1; }
    if (!ok) { std::cerr << "Stopped: " << reason << '\n'; return 1; }
    if (std::abs(measured - goal) > 0.5 * perDegree) { std::cerr << "Target not reached.\n"; return 1; }
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "Error: " << error.what() << '\n';
    return 1;
  }
}
