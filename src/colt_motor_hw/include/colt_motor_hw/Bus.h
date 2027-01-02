#pragma once
#include <colt_motor_hw/FeedbackFrame.h>
#include <serialPort/SerialPort.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cerrno>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits.h>
#include <memory>
#include <sys/file.h>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <fcntl.h>
#include <linux/serial.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <termios.h>
using Clock = std::chrono::steady_clock;
class Bus {
 public:
  explicit Bus(const char* path) {
    char resolved[PATH_MAX];
    if (!realpath(path, resolved)) throw std::runtime_error("cannot resolve serial path");
    fd_ = open(resolved, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) throw std::runtime_error("cannot open receive descriptor");
    try {
      // Lock the actual tty before the SDK configures or flushes it. All
      // feedback, diagnostic and FOC nodes in this package share this lock.
      if (flock(fd_, LOCK_EX | LOCK_NB) != 0)
        throw std::runtime_error(std::string("serial port already in use: ") + resolved);
      port_.reset(new SerialPort(path));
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

  bool discardPendingInput() { return tcflush(fd_, TCIFLUSH) == 0; }

  bool exchange(MotorCmd& cmd, MotorData& data) {
    size_t received = 0;
    const auto fail = [&](const std::string& reason) {
      std::cerr << "GM8010 exchange failed: id=" << static_cast<int>(cmd.id)
                << " mode=" << static_cast<int>(cmd.mode) << " received=" << received
                << '/' << sizeof(MotorData_t) << " reason=" << reason << std::endl;
      return false;
    };
    cmd.modify_data(&cmd);
    data.hex_len = sizeof(MotorData_t);
    if (cmd.hex_len != sizeof(ControlData_t)) return fail("invalid command length");
    if (port_->send(cmd.get_motor_send_data(), cmd.hex_len) != static_cast<size_t>(cmd.hex_len))
      return fail("serial send failed or incomplete");
    const auto deadline = Clock::now() + std::chrono::milliseconds(10);
    while (received < sizeof(MotorData_t) && Clock::now() < deadline) {
      const auto us = std::chrono::duration_cast<std::chrono::microseconds>(deadline - Clock::now()).count();
      pollfd pfd{fd_, POLLIN, 0};
      int rc = poll(&pfd, 1, static_cast<int>(std::max<int64_t>(1, (us + 999) / 1000)));
      if (rc < 0 && errno == EINTR) continue;
      if (rc < 0) return fail("poll errno=" + std::to_string(errno));
      if (rc == 0) return fail("feedback timeout");
      if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))
        return fail("serial poll error flags=" + std::to_string(pfd.revents));
      auto n = read(fd_, data.get_motor_recv_data() + received, sizeof(MotorData_t) - received);
      if (n > 0) received += static_cast<size_t>(n);
      else if (n < 0 && errno != EAGAIN && errno != EINTR)
        return fail("serial read errno=" + std::to_string(errno));
    }
    // The SDK checks the CRC, but does not guarantee that this is a feedback
    // frame. Reject malformed headers before decoding or exposing state.
    const auto* raw = data.get_motor_recv_data();
    if (received != sizeof(MotorData_t)) return fail("feedback timeout or incomplete frame");
    if (!colt_motor_hw::isFeedbackHeader(raw, received)) return fail("invalid feedback header");
    if (!data.extract_data(&data) || !data.correct) return fail("SDK decode or checksum failed");
    if (data.motor_id != cmd.id) return fail("unexpected feedback id=" + std::to_string(data.motor_id));
    if (data.mode != cmd.mode) return fail("unexpected feedback mode=" + std::to_string(data.mode));
    if (data.merror != 0) {
      std::ostringstream detail;
      detail << "motor error code=" << data.merror << " temperature_c=" << data.temp << " frame=";
      for (size_t i = 0; i < received; ++i) {
        if (i != 0) detail << ' ';
        detail << std::hex << std::setw(2) << std::setfill('0') << static_cast<unsigned>(raw[i]);
      }
      return fail(detail.str());
    }
    if (!std::isfinite(data.q) || !std::isfinite(data.dq) || !std::isfinite(data.tau))
      return fail("nonfinite feedback");
    return true;
  }
 private:
  void restore() noexcept {
    if (oldLatency_ >= 0) { std::ofstream out(latencyPath_); out << oldLatency_; }
    if (restoreFlags_ && fd_ >= 0 && ioctl(fd_, TIOCSSERIAL, &original_) != 0)
      std::cerr << "WARNING: failed to restore serial flags for " << latencyPath_ << '\n';
    port_.reset();
    if (fd_ >= 0) { close(fd_); fd_ = -1; }
  }
  std::unique_ptr<SerialPort> port_;
  int fd_ = -1, oldLatency_ = -1;
  bool restoreFlags_ = false;
  serial_struct original_{};
  std::string latencyPath_;
};
