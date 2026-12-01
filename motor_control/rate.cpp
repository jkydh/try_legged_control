#include <serialPort/SerialPort.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <fstream>
#include <limits.h>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <fcntl.h>
#include <linux/serial.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <poll.h>
#include <cerrno>

using Clock = std::chrono::steady_clock;
struct Motor { const char* name; int id; };
struct Leg { const char* name; const char* port; std::array<Motor, 3> motors; };
const std::array<Leg, 4> legs{{
  {"LF", "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if00-port0", {{{"LF_HAA",2},{"LF_HFE",0},{"LF_KFE",1}}}},
  {"LH", "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if01-port0", {{{"LH_HAA",5},{"LH_HFE",3},{"LH_KFE",4}}}},
  {"RF", "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if02-port0", {{{"RF_HAA",8},{"RF_HFE",6},{"RF_KFE",7}}}},
  {"RH", "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if03-port0", {{{"RH_HAA",11},{"RH_HFE",9},{"RH_KFE",10}}}}
}};

struct Stats { unsigned sent = 0, valid = 0, failed = 0; double max_ms = 0; };
struct Report { std::array<Stats, 3> motors{}; unsigned cycles = 0, late = 0; double elapsed = 0; std::string error; };

int main(int argc, char** argv) {
  if ((argc != 3 && argc != 4) || std::string(argv[1]) != "--send-brake-seconds" ||
      (argc == 4 && std::string(argv[3]) != "--latency-zero")) {
    std::cerr << "Usage: colt_motor_rate --send-brake-seconds DURATION [--latency-zero] (0 < seconds <= 30)\n";
    return 2;
  }
  char* end = nullptr;
  const double duration = std::strtod(argv[2], &end);
  if (!end || *end || end == argv[2] || !std::isfinite(duration) || duration <= 0 || duration > 30) {
    std::cerr << "Invalid duration.\n"; return 2;
  }
  std::atomic<bool> stop{false};
  const bool latency_zero = argc == 4;
  std::array<Report, 4> reports;
  std::array<std::thread, 4> threads;
  for (size_t i = 0; i < legs.size(); ++i) {
    threads[i] = std::thread([&, i] {
      auto& report = reports[i];
      try {
        SerialPort port(legs[i].port);
        struct RestoreLatency {
          std::string path;
          int old = -1;
          int fd = -1;
          serial_struct serial{};
          bool restore_flags = false;
          ~RestoreLatency() {
            if (old >= 0) { std::ofstream out(path); out << old; }
            if (restore_flags && ioctl(fd, TIOCSSERIAL, &serial) != 0)
              std::cerr << "WARNING: failed to restore serial flags for " << path << '\n';
            if (fd >= 0) close(fd);
          }
        } latency;
        char resolved[PATH_MAX];
        if (!realpath(legs[i].port, resolved)) throw std::runtime_error("Cannot resolve serial device");
        latency.fd = open(resolved, O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (latency.fd < 0) throw std::runtime_error("Cannot open serial receive descriptor");
        if (latency_zero) {
          std::string device(resolved);
          device = device.substr(device.find_last_of('/') + 1);
          latency.path = "/sys/bus/usb-serial/devices/" + device + "/latency_timer";
          std::ifstream input(latency.path);
          if (!(input >> latency.old)) throw std::runtime_error("Cannot read latency_timer");
          if (ioctl(latency.fd, TIOCGSERIAL, &latency.serial) != 0)
            throw std::runtime_error("Cannot read serial flags");
          serial_struct adjusted = latency.serial;
          adjusted.flags &= ~ASYNC_LOW_LATENCY;
          if (adjusted.flags != latency.serial.flags) {
            if (ioctl(latency.fd, TIOCSSERIAL, &adjusted) != 0)
              throw std::runtime_error("Cannot clear low_latency flag");
            latency.restore_flags = true;
          }
          std::ofstream output(latency.path);
          output << 0;
          output.close();
          if (!output) throw std::runtime_error("Driver rejected latency_timer=0");
          int actual = -1;
          std::ifstream check(latency.path);
          if (!(check >> actual) || actual != 0) throw std::runtime_error("latency_timer=0 not applied");
        }
        const auto start = Clock::now();
        const auto end_time = start + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(duration));
        auto next = start;
        while (!stop.load() && Clock::now() < end_time) {
          std::this_thread::sleep_until(next);
          if (stop.load() || Clock::now() >= end_time) break;
          for (size_t j = 0; j < 3 && !stop.load(); ++j) {
            MotorCmd cmd{}; MotorData data{};
            cmd.motorType = data.motorType = MotorType::GO_M8010_6;
            cmd.mode = queryMotorMode(cmd.motorType, MotorMode::BRAKE);
            cmd.id = legs[i].motors[j].id;
            auto& s = report.motors[j];
            const auto before = Clock::now();
            ++s.sent;
            // The SDK's typed sendRecv resets serial settings on every call.
            // Keep its encoder/decoder, but configure the port only in its constructor.
            cmd.modify_data(&cmd);
            data.hex_len = sizeof(MotorData_t);
            bool ok = cmd.hex_len == sizeof(ControlData_t) &&
                      port.send(cmd.get_motor_send_data(), cmd.hex_len) == static_cast<size_t>(cmd.hex_len);
            size_t received = 0;
            const auto deadline = Clock::now() + std::chrono::milliseconds(10);
            while (ok && received < sizeof(MotorData_t) && Clock::now() < deadline) {
              const auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(deadline - Clock::now()).count();
              pollfd pfd{latency.fd, POLLIN, 0};
              int result = poll(&pfd, 1, static_cast<int>(std::max<int64_t>(1, (remaining + 999) / 1000)));
              if (result < 0 && errno == EINTR) continue;
              if (result <= 0 || (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))) { ok = false; break; }
              auto n = read(latency.fd, data.get_motor_recv_data() + received, sizeof(MotorData_t) - received);
              if (n > 0) received += static_cast<size_t>(n);
              else if (n < 0 && errno != EAGAIN && errno != EINTR) { ok = false; break; }
            }
            ok = ok && received == sizeof(MotorData_t) && data.extract_data(&data);
            const double ms = std::chrono::duration<double, std::milli>(Clock::now() - before).count();
            s.max_ms = std::max(s.max_ms, ms);
            if (!ok || !data.correct || data.motor_id != cmd.id || data.merror != 0 ||
                !std::isfinite(data.q) || !std::isfinite(data.dq) || !std::isfinite(data.tau)) {
              ++s.failed; report.error = std::string(legs[i].motors[j].name) + " invalid/missing feedback or motor error";
              stop.store(true); break;
            }
            ++s.valid;
          }
          ++report.cycles;
          // Aim slightly above 500 Hz so scheduling overhead remains measurable.
          next += std::chrono::microseconds(1900);
          if (Clock::now() > next) { ++report.late; next = Clock::now(); }
        }
        report.elapsed = std::chrono::duration<double>(Clock::now() - start).count();
      } catch (const std::exception& e) { report.error = e.what(); stop.store(true); }
    });
  }
  for (auto& thread : threads) thread.join();
  bool pass = !stop.load();
  std::cout << std::fixed << std::setprecision(2);
  for (size_t i = 0; i < legs.size(); ++i) {
    const auto& r = reports[i];
    std::cout << legs[i].name << " elapsed_s=" << r.elapsed << " cycles=" << r.cycles << " late_cycles=" << r.late;
    if (!r.error.empty()) std::cout << " error=" << r.error;
    std::cout << '\n';
    for (size_t j = 0; j < 3; ++j) {
      const auto& s = r.motors[j];
      const double hz = r.elapsed > 0 ? s.valid / r.elapsed : 0;
      std::cout << "  " << legs[i].motors[j].name << " id=" << legs[i].motors[j].id
                << " sent=" << s.sent << " valid=" << s.valid << " failed=" << s.failed
                << " valid_hz=" << hz << " max_rtt_ms=" << s.max_ms << '\n';
      if (s.failed || hz < 500.0) pass = false;
    }
  }
  std::cout << (pass ? "PASS" : "FAIL") << ": each motor >= 500 valid replies/s with no failures\n";
  return pass ? 0 : 1;
}
