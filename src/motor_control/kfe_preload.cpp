#include <colt_motor_hw/Bus.h>
#include <colt_motor_hw/SdkTorqueCommand.h>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <iostream>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

namespace {
volatile std::sig_atomic_t interrupted = 0;
void interruptHandler(int) { interrupted = 1; }
constexpr std::array<int, 4> ids{{1, 4, 7, 10}};
constexpr std::array<std::array<int, 3>, 4> legIds{{
    {{2, 0, 1}}, {{5, 3, 4}}, {{8, 6, 7}}, {{11, 9, 10}}}};
// final_rc_reference.preview.yaml: positive URDF KFE direction.
constexpr std::array<int, 4> signs{{-1, -1, 1, 1}};
constexpr double jointTorque = 1.0;
constexpr double externalReduction = 2.0;
using Time = std::chrono::steady_clock;

MotorCmd brake(int id) {
  MotorCmd command{};
  command.motorType = MotorType::GO_M8010_6;
  command.id = id;
  command.mode = queryMotorMode(command.motorType, MotorMode::BRAKE);
  return command;
}
bool exchangeBrake(Bus& bus, int id) {
  auto command = brake(id);
  MotorData feedback{};
  feedback.motorType = MotorType::GO_M8010_6;
  return bus.exchange(command, feedback);
}
}

int main(int argc, char** argv) {
  if (argc != 5) {
    std::cerr << "Usage: colt_kfe_preload LF_PORT LH_PORT RF_PORT RH_PORT\n";
    return 2;
  }
  std::signal(SIGINT, interruptHandler);
  std::signal(SIGTERM, interruptHandler);
  const double internalRatio = queryGearRatio(MotorType::GO_M8010_6);
  if (!std::isfinite(internalRatio) || internalRatio <= 0.) return 2;
  // Reject aliased device paths before any torque is applied.
  std::set<std::string> ports;
  for (int i = 1; i < argc; ++i) {
    char resolved[PATH_MAX];
    if (!realpath(argv[i], resolved) || !ports.insert(resolved).second) {
      std::cerr << "Missing or duplicate serial device: " << argv[i] << '\n';
      return 2;
    }
  }
  std::atomic<bool> failed{false};
  std::mutex mutex;
  std::condition_variable readyCondition;
  int ready = 0;
  Time::time_point deadline;
  std::array<bool, 4> stopped{{false, false, false, false}};
  std::vector<std::thread> workers;
  for (std::size_t i = 0; i < ids.size(); ++i) {
    workers.emplace_back([&, i] {
      std::unique_ptr<Bus> bus;
      try {
        bus.reset(new Bus(argv[i + 1]));
        for (int id : legIds[i]) {
          if (!exchangeBrake(*bus, id)) throw std::runtime_error("initial BRAKE feedback failed");
        }
      } catch (const std::exception& error) {
        std::cerr << "Preload setup leg " << i << ": " << error.what() << '\n';
        failed = true;
      }
      {
        std::unique_lock<std::mutex> lock(mutex);
        if (++ready == 4) { deadline = Time::now() + std::chrono::milliseconds(300); readyCondition.notify_all(); }
        else readyCondition.wait(lock, [&] { return ready == 4; });
      }
      if (bus && !failed && !interrupted) {
        try {
          auto command = colt_motor_hw::encodeTorqueOnlyForValidation(
              ids[i], signs[i] * jointTorque / (internalRatio * externalReduction),
              internalRatio, 1.0);
          bool sent = false;
          while (!failed && !interrupted && Time::now() < deadline) {
            MotorData feedback{};
            feedback.motorType = MotorType::GO_M8010_6;
            if (!bus->exchange(command, feedback)) { failed = true; break; }
            sent = true;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
          }
          if (!sent) failed = true;
        } catch (const std::exception& error) {
          std::cerr << "Preload leg " << i << ": " << error.what() << '\n';
          failed = true;
        }
      }
      if (bus) {
        try {
          if (failed) bus->discardPendingInput();
          stopped[i] = exchangeBrake(*bus, ids[i]);
        }
        catch (const std::exception& error) { std::cerr << "BRAKE leg " << i << ": " << error.what() << '\n'; }
        if (!stopped[i]) failed = true;
      }
    });
  }
  for (auto& worker : workers) worker.join();
  std::cout << "Final KFE BRAKE acknowledgements (LF,LH,RF,RH): ";
  for (bool acknowledged : stopped) std::cout << (acknowledged ? '1' : '0');
  std::cout << '\n';
  if (failed || interrupted) {
    std::cerr << "Preload failed or interrupted; do not record zero. Check the mechanism and power.\n";
    return 1;
  }
  std::cout << "Preload finished. Confirm the actual reference posture before recording zero.\n";
  return 0;
}
