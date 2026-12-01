#include <serialPort/SerialPort.h>
#include <boost/property_tree/json_parser.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cerrno>
#include <fstream>
#include <iostream>
#include <limits.h>
#include <mutex>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <thread>
#include <fcntl.h>
#include <linux/serial.h>
#include <sys/ioctl.h>
#include <unistd.h>

using Clock = std::chrono::steady_clock;
volatile std::sig_atomic_t interrupted = 0;
void onSignal(int) { interrupted = 1; }
struct Leg { const char* name; const char* port; std::array<int, 3> ids; int direction; };
const std::array<Leg, 4> legs{{
 {"LF", "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if00-port0", {{2,0,1}}, 1},
 {"LH", "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if01-port0", {{5,3,4}}, -1},
 {"RF", "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if02-port0", {{8,6,7}}, -1},
 {"RH", "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if03-port0", {{11,9,10}}, 1}
}};

class Bus {
 public:
  explicit Bus(const char* path) : port_(path) {
    char resolved[PATH_MAX];
    if (!realpath(path, resolved)) throw std::runtime_error("cannot resolve serial path");
    fd_ = open(resolved, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) throw std::runtime_error("cannot open receive descriptor");
    try {
      std::string dev(resolved); dev = dev.substr(dev.find_last_of('/') + 1);
      latencyPath_ = "/sys/bus/usb-serial/devices/" + dev + "/latency_timer";
      std::ifstream in(latencyPath_);
      if (!(in >> oldLatency_) || ioctl(fd_, TIOCGSERIAL, &original_) != 0) throw std::runtime_error("cannot read FTDI settings");
      serial_struct adjusted = original_;
      adjusted.flags &= ~ASYNC_LOW_LATENCY;
      if (adjusted.flags != original_.flags) {
        if (ioctl(fd_, TIOCSSERIAL, &adjusted) != 0) throw std::runtime_error("cannot clear low_latency");
        restoreFlags_ = true;
      }
      std::ofstream out(latencyPath_); out << 0; out.close();
      if (!out) throw std::runtime_error("cannot set FTDI latency");
      int actual = -1; std::ifstream check(latencyPath_);
      if (!(check >> actual) || actual != 0) throw std::runtime_error("FTDI zero latency unavailable");
    } catch (...) { restore(); throw; }
  }
  ~Bus() { restore(); }
  Bus(const Bus&) = delete;
  Bus& operator=(const Bus&) = delete;

  bool exchange(MotorCmd& cmd, MotorData& data) {
    cmd.modify_data(&cmd);
    data.hex_len = sizeof(MotorData_t);
    bool ok = cmd.hex_len == sizeof(ControlData_t) &&
              port_.send(cmd.get_motor_send_data(), cmd.hex_len) == static_cast<size_t>(cmd.hex_len);
    size_t received = 0;
    const auto deadline = Clock::now() + std::chrono::milliseconds(10);
    while (ok && received < sizeof(MotorData_t) && Clock::now() < deadline) {
      const auto us = std::chrono::duration_cast<std::chrono::microseconds>(deadline - Clock::now()).count();
      pollfd pfd{fd_, POLLIN, 0};
      int rc = poll(&pfd, 1, static_cast<int>(std::max<int64_t>(1, (us + 999) / 1000)));
      if (rc < 0 && errno == EINTR) continue;
      if (rc <= 0 || (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))) return false;
      auto n = read(fd_, data.get_motor_recv_data() + received, sizeof(MotorData_t) - received);
      if (n > 0) received += static_cast<size_t>(n);
      else if (n < 0 && errno != EAGAIN && errno != EINTR) return false;
    }
    return ok && received == sizeof(MotorData_t) && data.extract_data(&data) && data.correct &&
           data.motor_id == cmd.id && data.mode == cmd.mode && data.merror == 0 &&
           std::isfinite(data.q) && std::isfinite(data.dq) && std::isfinite(data.tau);
  }
 private:
  void restore() noexcept {
    if (oldLatency_ >= 0) { std::ofstream out(latencyPath_); out << oldLatency_; }
    if (restoreFlags_ && fd_ >= 0 && ioctl(fd_, TIOCSSERIAL, &original_) != 0)
      std::cerr << "WARNING: failed to restore serial flags for " << latencyPath_ << '\n';
    if (fd_ >= 0) { close(fd_); fd_ = -1; }
  }
  SerialPort port_;
  int fd_ = -1, oldLatency_ = -1;
  bool restoreFlags_ = false;
  serial_struct original_{};
  std::string latencyPath_;
};

struct Report {
  std::string error;
  double initial = 0, last = 0, elapsed = 0;
  std::array<unsigned,3> count{{0,0,0}};
  unsigned late = 0;
  std::array<bool,3> stopAck{{false,false,false}};
  bool targetReached = false;
};

int main(int argc, char** argv) {
  if (argc != 3 || (std::string(argv[1]) != "--confirm-fixed-four-haa-10deg" &&
                    std::string(argv[1]) != "--preview")) {
    std::cerr << "Usage: colt_four_leg_haa --preview|--confirm-fixed-four-haa-10deg CALIBRATION_JSON\n"; return 2;
  }
  try {
    boost::property_tree::ptree cfg; boost::property_tree::read_json(argv[2], cfg);
    if (cfg.get<std::string>("motor_type") != "GO-M8010-6") throw std::runtime_error("wrong motor type");
    for (size_t i = 0; i < 4; ++i) for (size_t j = 0; j < 3; ++j) {
      int found = 0;
      const std::string name = std::string(legs[i].name) + (j == 0 ? "_HAA" : j == 1 ? "_HFE" : "_KFE");
      for (const auto& node : cfg.get_child("motors")) {
        const auto& m = node.second;
        if (m.get<std::string>("joint") == name && m.get<int>("id") == legs[i].ids[j] &&
            m.get<int>("channel") == static_cast<int>(i) && m.get<int>("ccw_rotor_sign",0) == 1 &&
            std::isfinite(m.get<double>("rotor_zero_rad"))) ++found;
      }
      if (found != 1) throw std::runtime_error("missing or invalid calibration: " + name);
    }
  } catch (const std::exception& e) { std::cerr << "Calibration error: " << e.what() << '\n'; return 2; }
  if (std::string(argv[1]) == "--preview") {
    for (const auto& leg : legs)
      std::cout << leg.name << " HAA id=" << leg.ids[0] << " relative_ccw_deg=" << 10*leg.direction
                << " HFE/KFE BRAKE ids=" << leg.ids[1] << ',' << leg.ids[2] << '\n';
    return 0;
  }
  std::signal(SIGINT, onSignal); std::signal(SIGTERM, onSignal);
  std::atomic<bool> stop{false}, start{false}, finished{false};
  std::atomic<int> ready{0};
  std::array<std::atomic<bool>,4> settled{};
  for (auto& item : settled) item.store(false);
  std::array<Report,4> reports;
  std::array<std::thread,4> workers;
  for (size_t i = 0; i < 4; ++i) workers[i] = std::thread([&, i] {
    auto& r = reports[i];
    try {
      Bus bus(legs[i].port);
      const auto type = MotorType::GO_M8010_6;
      const auto brake = queryMotorMode(type, MotorMode::BRAKE);
      const auto foc = queryMotorMode(type, MotorMode::FOC);
      const double ratio = queryGearRatio(type);
      const double degree = ratio * 3.14159265358979323846 / 180.0;
      if (!std::isfinite(ratio) || ratio < 6 || ratio > 7) throw std::runtime_error("invalid gear ratio");
      auto stopAll = [&] {
        for (size_t j=0;j<3;++j) {
          MotorCmd cmd{}; MotorData data{}; cmd.motorType=data.motorType=type;
          cmd.id=legs[i].ids[j]; cmd.mode=brake;
          try { r.stopAck[j]=bus.exchange(cmd,data); } catch (...) { r.stopAck[j]=false; }
        }
      };
      try {
        std::array<double,3> position{};
        for (size_t j=0;j<3;++j) {
          MotorCmd cmd{}; MotorData data{}; cmd.motorType=data.motorType=type;
          cmd.id=legs[i].ids[j]; cmd.mode=brake;
          if (!bus.exchange(cmd,data)) throw std::runtime_error("initial feedback failed for id " + std::to_string(cmd.id));
          position[j]=data.q;
        }
        r.initial=r.last=position[0];
        ++ready;
        while (!start.load() && !stop.load() && !interrupted) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        if (interrupted) stop.store(true);
        if (!stop.load()) {
          const auto begin=Clock::now(); auto next=begin;
          Clock::time_point stableSince{};
          const double goal=r.initial + legs[i].direction * 10.0 * degree;
          while (!stop.load() && !interrupted && !finished.load()) {
            std::this_thread::sleep_until(next);
            double t=std::chrono::duration<double>(Clock::now()-begin).count();
            if (t >= 20.0) { r.error="target did not settle before timeout"; stop.store(true); break; }
            double s=std::min(1.0,t/10.0), blend=s*s*(3-2*s);
            for (size_t j=0;j<3 && !stop.load() && !interrupted;++j) {
              MotorCmd cmd{}; MotorData data{}; cmd.motorType=data.motorType=type; cmd.id=legs[i].ids[j];
              if (j==0) {
                cmd.mode=foc; cmd.kp=1.0; cmd.kd=0.04;
                const double ramp=r.initial+(goal-r.initial)*blend;
                cmd.q=std::max(position[0]-0.30,std::min(position[0]+0.30,ramp));
              } else cmd.mode=brake;
              if (!bus.exchange(cmd,data)) throw std::runtime_error("invalid feedback for id " + std::to_string(cmd.id));
              position[j]=data.q; ++r.count[j];
              if (j==0) {
                r.last=data.q;
                if (data.q < std::min(r.initial,goal)-degree || data.q > std::max(r.initial,goal)+degree ||
                    std::abs(data.dq)>2.0 || std::abs(data.tau)*ratio>5.0)
                  throw std::runtime_error("HAA position, velocity or feedback torque limit");
                const bool within = t >= 10.0 && std::abs(data.q-goal) <= 0.5*degree && std::abs(data.dq) < 0.5;
                if (!within) { stableSince=Clock::time_point{}; settled[i].store(false); }
                else {
                  if (stableSince == Clock::time_point{}) stableSince=Clock::now();
                  if (Clock::now()-stableSince >= std::chrono::milliseconds(500)) settled[i].store(true);
                }
              }
            }
            if (settled[0].load() && settled[1].load() && settled[2].load() && settled[3].load()) finished.store(true);
            next+=std::chrono::microseconds(1900);
            if (Clock::now()>next) { ++r.late; next=Clock::now(); }
          }
          if (interrupted) { r.error="interrupted"; stop.store(true); }
          r.elapsed=std::chrono::duration<double>(Clock::now()-begin).count();
          r.targetReached=std::abs(r.last-goal)<=0.5*degree;
          if (!r.targetReached && !stop.load()) { r.error="target not reached within 0.5 degrees"; stop.store(true); }
        }
      } catch (const std::exception& e) { r.error=e.what(); stop.store(true); }
      stopAll();
    } catch (const std::exception& e) { r.error=e.what(); stop.store(true); }
  });
  const auto deadline=Clock::now()+std::chrono::seconds(10);
  while (ready.load()!=4 && !stop.load() && !interrupted && Clock::now()<deadline)
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  if (ready.load()==4 && !stop.load() && !interrupted) start.store(true);
  else { stop.store(true); std::cerr << "Not all legs ready; motion not started.\n"; }
  for (auto& worker:workers) worker.join();
  bool success=!stop.load();
  const double degree=queryGearRatio(MotorType::GO_M8010_6)*3.14159265358979323846/180.0;
  for (size_t i=0;i<4;++i) {
    const auto& r=reports[i];
    std::cout << legs[i].name << " commanded_deg=" << legs[i].direction*10
              << " measured_ccw_deg=" << (r.last-r.initial)/degree << " elapsed_s=" << r.elapsed
              << " initial_rotor_rad=" << r.initial << " final_foc_rotor_rad=" << r.last
              << " feedback_counts=" << r.count[0] << ',' << r.count[1] << ',' << r.count[2]
              << " late_cycles=" << r.late << " brake_ack=" << r.stopAck[0] << ',' << r.stopAck[1] << ',' << r.stopAck[2];
    if (!r.error.empty()) std::cout << " error=" << r.error;
    std::cout << '\n';
    if (!r.targetReached || !r.stopAck[0] || !r.stopAck[1] || !r.stopAck[2]) success=false;
  }
  std::cout << (success ? "PASS" : "FAIL") << '\n';
  return success ? 0 : 1;
}
