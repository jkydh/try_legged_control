#include <serialPort/SerialPort.h>
#include <cmath>
#include <cstring>
#include <iostream>
#include <string>

// A probe sends a mode command. Never scan or move motors implicitly.
int main(int argc, char** argv) {
  if (argc != 4 || std::string(argv[1]) != "--send-brake") {
    std::cerr << "Usage: colt_motor_probe --send-brake PORT ID\n"
                 "Sends one Unitree BRAKE mode command; secure the mechanism first.\n";
    return 2;
  }
  int id;
  try {
    size_t used = 0;
    const std::string value(argv[3]);
    id = std::stoi(value, &used);
    if (used != value.size() || id < 0 || id > 14) throw std::out_of_range("id");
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
