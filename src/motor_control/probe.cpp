#include <serialPort/SerialPort.h>
#include <colt_motor_hw/Bus.h>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <set>
#include <string>
#include <thread>

namespace {
int parseId(const char* argument) {
  size_t used = 0;
  const std::string value(argument);
  const int id = std::stoi(value, &used);
  if (used != value.size() || id < 0 || id > 14) throw std::out_of_range("id");
  return id;
}

int captureLeg(const char* path, const std::array<int, 3>& ids) {
  Bus bus(path);
  std::cout << std::setprecision(10);
  for (int round = 0; round < 5; ++round) {
    for (int id : ids) {
      MotorCmd command{};
      command.motorType = MotorType::GO_M8010_6;
      command.id = id;
      command.mode = queryMotorMode(command.motorType, MotorMode::BRAKE);
      command.tau = command.q = command.dq = command.kp = command.kd = 0.f;
      MotorData feedback{};
      feedback.motorType = MotorType::GO_M8010_6;
      bool valid = false;
      for (int attempt = 0; attempt < 3 && !valid; ++attempt) {
        if (attempt > 0) {
          std::this_thread::sleep_for(std::chrono::milliseconds(20));
          if (!bus.discardPendingInput()) throw std::runtime_error("cannot discard stale serial input");
        }
        valid = bus.exchange(command, feedback);
      }
      if (!valid) {
        std::cerr << "Capture failed on " << path << " id=" << id << " after 3 attempts\n";
        return 1;
      }
      std::cout << "sample id=" << id << " rotor_q_rad=" << feedback.q << '\n';
    }
    if (round < 4) std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  return 0;
}
}

// A probe sends a mode command. Never scan or move motors implicitly.
int main(int argc, char** argv) {
  if (argc == 6 && std::string(argv[1]) == "--capture-brake") {
    try {
      const std::array<int, 3> ids{{parseId(argv[3]), parseId(argv[4]), parseId(argv[5])}};
      if (std::set<int>(ids.begin(), ids.end()).size() != ids.size()) throw std::invalid_argument("duplicate IDs");
      return captureLeg(argv[2], ids);
    } catch (const std::exception& e) {
      std::cerr << "Capture error: " << e.what() << '\n';
      return 1;
    }
  }
  if (argc != 4 || std::string(argv[1]) != "--send-brake") {
    std::cerr << "Usage: colt_motor_probe --send-brake PORT ID\n"
                 "       colt_motor_probe --capture-brake PORT ID1 ID2 ID3\n"
                 "Sends Unitree BRAKE commands; secure the mechanism first.\n";
    return 2;
  }
  int id;
  try {
    id = parseId(argv[3]);
  } catch (const std::exception&) {
    std::cerr << "ID must be an integer in [0, 14].\n";
    return 2;
  }
  try {
    SerialPort port(argv[2]);
    MotorCmd cmd{};
    MotorData data{};
    cmd.motorType = data.motorType = MotorType::GO_M8010_6;
    cmd.id = static_cast<unsigned short>(id);
    cmd.mode = queryMotorMode(cmd.motorType, MotorMode::BRAKE);
    const bool ok = port.sendRecv(&cmd, &data);
    if (!ok || !data.correct || data.motor_id != id || !std::isfinite(data.q) ||
        !std::isfinite(data.dq) || !std::isfinite(data.tau)) {
      std::cerr << "No valid matching feedback; no conclusion about motor state.\n";
      return 1;
    }
    std::cout << "id=" << static_cast<int>(data.motor_id) << " mode=" << static_cast<int>(data.mode)
              << " rotor_q_rad=" << data.q << " rotor_dq_rad_s=" << data.dq
              << " rotor_tau_Nm=" << data.tau << " temperature_C=" << data.temp
              << " error=" << data.merror << '\n';
    return data.merror == 0 ? 0 : 1;
  } catch (const std::exception& e) {
    std::cerr << "Serial error: " << e.what() << '\n';
    return 1;
  }
}
