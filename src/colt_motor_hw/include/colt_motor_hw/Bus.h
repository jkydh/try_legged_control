#pragma once
#include <colt_motor_hw/FeedbackFrame.h>
#include <serialPort/SerialPort.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cerrno>
#include <fstream>
#include <iostream>
#include <limits.h>
#include <memory>
#include <sys/file.h>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <fcntl.h>
#include <linux/serial.h>
#include <sys/ioctl.h>
#include <unistd.h>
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

  bool exchange(MotorCmd& cmd, MotorData& data) {
    cmd.modify_data(&cmd);
    data.hex_len = sizeof(MotorData_t);
    bool ok = cmd.hex_len == sizeof(ControlData_t) &&
              port_->send(cmd.get_motor_send_data(), cmd.hex_len) == static_cast<size_t>(cmd.hex_len);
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
    // The SDK checks the CRC, but does not guarantee that this is a feedback
    // frame. Reject malformed headers before decoding or exposing state.
    const auto* raw = data.get_motor_recv_data();
    return ok && received == sizeof(MotorData_t) && colt_motor_hw::isFeedbackHeader(raw, received) &&
           data.extract_data(&data) && data.correct &&
           data.motor_id == cmd.id && data.mode == cmd.mode && data.merror == 0 &&
           std::isfinite(data.q) && std::isfinite(data.dq) && std::isfinite(data.tau);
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
