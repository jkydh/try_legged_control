#include "control.hpp"
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <fcntl.h>
#include <functional>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <set>
#include <sstream>
#include <stdexcept>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <termios.h>
#include <thread>
#include <unistd.h>

namespace {
using Clock = std::chrono::steady_clock;
volatile std::sig_atomic_t interrupted = 0;
void onSignal(int signal) { interrupted = signal; }
std::mutex outputMutex;
struct Options {
  std::string action = "help", config = MOTOR_CONFIG_PATH, report, cpus;
  std::vector<std::string> joints;
  std::string leg;
  bool all = false, execute = false, noAffinity = false;
  double duration = 3, ramp = 0.5, hold = 1, hz = 100;
  double delta = 0, speed = 0, torque = 0, kp = 5, kd = 0.2;
  double maxTravel = 0.5, torqueLimit = 2;
  std::set<std::string> provided;
};
void usage() {
  std::cout << R"(Standalone Unitree GO-M8010-6 control (no ROS)
Usage: motorctl ACTION [OPTIONS]
Actions:
  map        show joint / port / ID mapping, never opens a device
  status     request feedback with SDK BRAKE mode 0 (changes motor mode)
  bench      measure communication with FOC and ALL command fields zero
  stop       send SDK BRAKE mode 0 with zero command fields
  damping    FOC damping, zero desired velocity and feedforward
  move       move ONE joint by --delta RAD relative to initial feedback
  velocity   run ONE joint at --speed RAD/S, with smooth ramps
  torque     command ONE joint with --torque NM, with smooth ramps
Options:
  --joint NAME     select one joint (repeat for status/stop/damping)
  --leg LF|LH|RF|RH  select one leg (status/stop/damping)
  --all            select all joints (status/stop/damping)
  --config FILE    override CSV mapping (e.g. stable /dev/serial/by-id paths)
  --cpus LIST      comma-separated logical CPUs, one per selected bus; default: distinct physical cores
  --no-affinity    leave worker threads unpinned (inherited process affinity)
  --execute        open devices and send commands; default is offline preview
  --duration SEC   motion/monitor duration [0.1,60], default 3
  --hold SEC       hold after move [0,10], default 1
  --ramp SEC       velocity/torque ramp duration, default 0.5
  --hz HZ          requested per-motor rate [1,500], default 100;
                   bench allows [1,6000], or 0 for unthrottled measurement
  --report FILE    save per-motor benchmark CSV (new file, bench only)
  --delta RAD      relative output angle [-0.25,0.25], required by move
  --speed RAD/S    output velocity [-0.5,0.5], required by velocity
  --torque NM      output feedforward torque, required by torque
  --kp NM/RAD      output stiffness [0.1,20], default 5 (move only)
  --kd NM*S/RAD    output damping [0.01,2], default 0.2
  --max-travel RAD stop if displacement from startup exceeds this [0.01,1]
  --torque-limit NM output guard [0.1,40], default 2; 40 requires geared KFE

Angles are after the configured external reduction, without URDF zero calibration.
Every execution starts with BRAKE feedback and finishes by sending BRAKE.
status also sends mode-0 commands; it is not a passive/read-only query.
The torque guard is a host-side check, not a motor firmware torque limit.
)";
}
double number(const std::string& value) {
  size_t end;
  const double result = std::stod(value, &end);
  if (end != value.size() || !std::isfinite(result)) throw std::runtime_error("Expected finite number: " + value);
  return result;
}
Options parse(int argc, char** argv) {
  Options o;
  if (argc < 2) return o;
  o.action = argv[1];
  if (o.action == "--help" || o.action == "-h") o.action = "help";
  const std::set<std::string> actions{"help", "map", "status", "bench", "stop", "damping", "move", "velocity", "torque"};
  if (!actions.count(o.action)) throw std::runtime_error("Unknown action: " + o.action);
  for (int i = 2; i < argc; ++i) {
    const std::string key = argv[i];
    if (key != "--joint" && !o.provided.insert(key).second) throw std::runtime_error("Duplicate option: " + key);
    if (key == "--execute") { o.execute = true; continue; }
    if (key == "--all") { o.all = true; continue; }
    if (key == "--no-affinity") { o.noAffinity = true; continue; }
    if (i + 1 >= argc) throw std::runtime_error("Missing value: " + key);
    const std::string value = argv[++i];
    if (key == "--joint") o.joints.push_back(value);
    else if (key == "--leg") o.leg = value;
    else if (key == "--config") o.config = value;
    else if (key == "--report") o.report = value;
    else if (key == "--cpus") o.cpus = value;
    else if (key == "--duration") o.duration = number(value);
    else if (key == "--hold") o.hold = number(value);
    else if (key == "--ramp") o.ramp = number(value);
    else if (key == "--hz") o.hz = number(value);
    else if (key == "--delta") o.delta = number(value);
    else if (key == "--speed") o.speed = number(value);
    else if (key == "--torque") o.torque = number(value);
    else if (key == "--kp") o.kp = number(value);
    else if (key == "--kd") o.kd = number(value);
    else if (key == "--max-travel") o.maxTravel = number(value);
    else if (key == "--torque-limit") o.torqueLimit = number(value);
    else throw std::runtime_error("Unknown option: " + key);
  }
  auto require = [](bool condition, const std::string& message) { if (!condition) throw std::runtime_error(message); };
  require(o.duration >= 0.1 && o.duration <= 60, "duration must be in [0.1,60] seconds");
  require(!o.noAffinity || !o.provided.count("--cpus"), "--no-affinity and --cpus are mutually exclusive");
  require(o.hold >= 0 && o.hold <= 10, "hold must be in [0,10] seconds");
  require(o.action == "bench" ? (o.hz == 0 || (o.hz >= 1 && o.hz <= 6000)) : (o.hz >= 1 && o.hz <= 500),
          "hz must be [1,500], or for bench: 0 (unthrottled) / [1,6000]");
  require(!o.provided.count("--report") || (o.action == "bench" && !o.report.empty()), "--report needs a nonempty path and bench action");
  require(o.action != "bench" || (!o.provided.count("--kd") && !o.provided.count("--ramp")), "bench always uses zero gains and no motion ramps");
  require(o.ramp > 0, "ramp must be positive");
  require(o.maxTravel >= 0.01 && o.maxTravel <= 1, "max-travel must be in [0.01,1] rad");
  require(o.torqueLimit >= 0.1 && o.torqueLimit <= 40, "torque-limit must be in [0.1,40] Nm");
  require(o.kp >= 0.1 && o.kp <= 20 && o.kd >= 0.01 && o.kd <= 2, "kp/kd outside commissioning limits");
  require(o.leg.empty() || std::set<std::string>{"LF","LH","RF","RH"}.count(o.leg), "Unknown leg");
  require(int(o.all) + int(!o.leg.empty()) + int(!o.joints.empty()) <= 1, "Choose --joint, --leg or --all");
  const bool single = o.action == "move" || o.action == "velocity" || o.action == "torque";
  require(!single || (o.joints.size() == 1 && !o.all && o.leg.empty()), "Motion requires exactly one --joint");
  require(o.action != "damping" || o.all || !o.joints.empty() || !o.leg.empty(), "damping requires an explicit selection");
  require(o.action != "move" || (o.provided.count("--delta") && std::abs(o.delta) <= 0.25 &&
          std::abs(o.delta) <= o.maxTravel && 1.5*std::abs(o.delta)/o.duration <= 0.5),
          "move needs --delta within +/-0.25 rad, max-travel, and peak trajectory speed <=0.5 rad/s");
  require(o.action != "velocity" || (o.provided.count("--speed") && std::abs(o.speed) <= 0.5), "velocity needs --speed within +/-0.5 rad/s");
  require(o.action != "torque" || (o.provided.count("--torque") && std::abs(o.torque) <= o.torqueLimit), "torque needs --torque within torque-limit");
  require((o.action != "velocity" && o.action != "torque") || 2*o.ramp <= o.duration, "duration must be at least twice ramp");
  // Reject typo-like combinations instead of silently ignoring motion parameters.
  for (const auto& item : std::map<std::string, std::string>{{"--delta","move"},{"--speed","velocity"},{"--torque","torque"},
                                                          {"--kp","move"},{"--hold","move"}}) {
    require(!o.provided.count(item.first) || o.action == item.second, item.first + " is only valid for " + item.second);
  }
  return o;
}
std::vector<int> selectCpus(const Options& o, size_t buses) {
  cpu_set_t allowed;
  CPU_ZERO(&allowed);
  if (sched_getaffinity(0,sizeof(allowed),&allowed)) throw std::runtime_error("Cannot read process CPU affinity");
  std::vector<int> result;
  if (!o.cpus.empty()) {
    std::istringstream input(o.cpus);
    std::string field;
    std::set<int> unique;
    while (std::getline(input,field,',')) {
      size_t end=0;
      int cpu=std::stoi(field,&end);
      if (end!=field.size() || cpu<0 || cpu>=CPU_SETSIZE || !CPU_ISSET(cpu,&allowed) || !unique.insert(cpu).second)
        throw std::runtime_error("Invalid, unavailable or duplicate CPU: " + field);
      result.push_back(cpu);
    }
    if (o.cpus.back()==',' || result.size()!=buses) throw std::runtime_error("--cpus requires exactly one CPU per selected bus");
  } else {
    std::set<std::pair<int,int>> cores;
    for (int cpu=0;cpu<CPU_SETSIZE && result.size()<buses;++cpu) {
      if (!CPU_ISSET(cpu,&allowed)) continue;
      const auto base="/sys/devices/system/cpu/cpu"+std::to_string(cpu)+"/topology/";
      int package=-1,core=-1;
      std::ifstream p(base+"physical_package_id"), c(base+"core_id");
      if (!(p>>package) || !(c>>core)) throw std::runtime_error("Cannot read CPU topology; specify --cpus explicitly");
      if (cores.insert({package,core}).second) result.push_back(cpu);
    }
    if (result.size()!=buses) throw std::runtime_error("Not enough permitted physical CPU cores; specify --cpus explicitly");
  }
  return result;
}
void bindCpu(int cpu, const std::string& port) {
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(cpu,&set);
  const int status=pthread_setaffinity_np(pthread_self(),sizeof(set),&set);
  if (status) throw std::runtime_error(port+": CPU affinity failed: "+std::strerror(status));
  std::lock_guard<std::mutex> lock(outputMutex);
  std::cout << "CPU_BIND " << port << " cpu=" << cpu << std::endl;
}
std::vector<colt::Joint> select(const std::vector<colt::Joint>& mapping, const Options& o) {
  std::vector<colt::Joint> result;
  std::set<std::string> requested(o.joints.begin(), o.joints.end());
  if (requested.size() != o.joints.size()) throw std::runtime_error("Duplicate --joint");
  for (const auto& joint : mapping) {
    if ((!requested.empty() && requested.count(joint.name)) || (!o.leg.empty() && joint.name.rfind(o.leg+"_",0) == 0) ||
        (requested.empty() && o.leg.empty())) result.push_back(joint);
  }
  if (result.empty() || (!requested.empty() && result.size() != requested.size())) throw std::runtime_error("Unknown joint/empty selection");
  return result;
}

// Use ordinary Linux USB serial operations; the official SDK still performs
// ALL packet packing/CRC/decoding. Its SerialPort binary requires legacy serial
// ioctls unavailable on PTYs and some USB adapters. No SDK files are modified.
class PortGuard {
 public:
  explicit PortGuard(const std::string& path) {
    fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) throw std::runtime_error("Open " + path + ": " + std::strerror(errno));
    struct stat info{};
    if (fstat(fd_, &info) || !S_ISCHR(info.st_mode) || flock(fd_, LOCK_EX | LOCK_NB) || tcgetattr(fd_, &saved_)) {
      const std::string error = path + ": not an available serial character device: " + std::strerror(errno);
      ::close(fd_); fd_ = -1;
      throw std::runtime_error(error);
    }
    try {
      if (ioctl(fd_, TIOCEXCL)) throw std::runtime_error("Cannot exclusively claim serial device");
      exclusive_ = true;
      termios settings = saved_;
      cfmakeraw(&settings);
      settings.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS | HUPCL);
      settings.c_cflag |= CS8 | CREAD | CLOCAL;
      settings.c_cc[VMIN] = 1;
      settings.c_cc[VTIME] = 0;
      if (cfsetispeed(&settings, B4000000) || cfsetospeed(&settings, B4000000) || tcsetattr(fd_, TCSANOW, &settings)) {
        throw std::runtime_error("Cannot configure 4000000 baud, 8N1: " + std::string(std::strerror(errno)));
      }
      termios actual{};
      if (tcgetattr(fd_, &actual) || cfgetispeed(&actual) != B4000000 || cfgetospeed(&actual) != B4000000) {
        throw std::runtime_error("USB serial driver did not accept 4000000 baud");
      }
    } catch (...) { closePort(); throw; }
  }
  ~PortGuard() { closePort(); }
  PortGuard(const PortGuard&) = delete;
  PortGuard& operator=(const PortGuard&) = delete;
  void transact(MotorCmd& cmd, MotorData& data) {
    cmd.modify_data(&cmd);
    if (cmd.hex_len != 17) throw std::runtime_error("Unexpected SDK GO packet length");
    if (tcflush(fd_, TCIFLUSH)) throw std::runtime_error("Cannot flush stale serial input");
    const auto deadline = Clock::now() + std::chrono::milliseconds(20);
    size_t sent = 0;
    while (sent < 17) {
      wait(POLLOUT, deadline);
      const auto count = ::write(fd_, cmd.get_motor_send_data() + sent, 17-sent);
      if (count < 0 && (errno == EINTR || errno == EAGAIN)) continue;
      if (count <= 0) throw std::runtime_error("Serial write failed/disconnected");
      sent += size_t(count);
    }
    std::vector<uint8_t> bytes;
    while (true) {
      wait(POLLIN, deadline);
      uint8_t chunk[128];
      const auto count = ::read(fd_,chunk,sizeof(chunk));
      if (count < 0 && (errno == EINTR || errno == EAGAIN)) continue;
      if (count <= 0) throw std::runtime_error("Serial read failed/disconnected");
      bytes.insert(bytes.end(),chunk,chunk+count);
      while (bytes.size() >= 2 && (bytes[0] != 0xFD || bytes[1] != 0xEE)) bytes.erase(bytes.begin());
      if (bytes.size() >= 16) {
        std::memcpy(data.get_motor_recv_data(),bytes.data(),16);
        if (!data.extract_data(&data)) throw std::runtime_error("SDK rejected feedback CRC");
        return;
      }
    }
  }
 private:
  void closePort() noexcept {
    if (fd_ >= 0) {
      if (exclusive_) ioctl(fd_, TIOCNXCL);
      tcsetattr(fd_, TCSANOW, &saved_);
      ::close(fd_);
      fd_ = -1;
    }
  }
  void wait(short events, Clock::time_point deadline) {
    while (true) {
      const auto remaining = std::chrono::duration<double,std::milli>(deadline-Clock::now()).count();
      if (remaining <= 0) throw std::runtime_error("Serial transaction timed out (20 ms)");
      pollfd descriptor{fd_,events,0};
      const int result = ::poll(&descriptor,1,int(std::ceil(remaining)));
      if (result < 0 && errno == EINTR) continue;
      if (result < 0 || (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL))) throw std::runtime_error("Serial disconnected/I/O error");
      if (result > 0 && (descriptor.revents & events)) return;
    }
  }
  int fd_ = -1;
  termios saved_{};
  bool exclusive_ = false;
};
class Bus {
 public:
  Bus(std::string path, std::vector<colt::Joint> joints) : path_(std::move(path)), joints_(std::move(joints)), guard_(path_) {}
  colt::Feedback exchange(const colt::Joint& joint, const colt::Setpoint& output, bool foc) {
    auto cmd = colt::command(joint, output, foc);
    MotorData data;
    data.motorType = colt::motorType;
    data.correct = false;
    try { guard_.transact(cmd,data); }
    catch (const std::exception& error) { throw std::runtime_error(joint.name + ": " + error.what()); }
    const auto* wire = data.get_motor_recv_data();
    if (wire[0] != 0xFD || wire[1] != 0xEE) throw std::runtime_error(joint.name + ": invalid feedback header");
    colt::checkReply(joint, data, cmd.mode);
    return colt::feedback(joint, data);
  }
  bool stop() noexcept {
    bool success = true;
    // Every selected motor gets a stop attempt even when a previous one fails.
    for (const auto& joint : joints_) {
      try {
        const auto data = exchange(joint, {}, false);
        if (data.error) {
          std::lock_guard<std::mutex> lock(outputMutex);
          std::cerr << joint.name << ": BRAKE acknowledged with motor error=" << data.error << '\n';
        }
      } catch (const std::exception& error) {
        success = false;
        std::lock_guard<std::mutex> lock(outputMutex);
        std::cerr << "STOP NOT ACKNOWLEDGED: " << error.what() << '\n';
      }
    }
    return success;
  }
  const std::vector<colt::Joint>& joints() const { return joints_; }
 private:
  std::string path_;
  std::vector<colt::Joint> joints_;
  PortGuard guard_;
};
void print(const colt::Joint& joint, const colt::Feedback& f) {
  std::lock_guard<std::mutex> lock(outputMutex);
  std::cout << std::fixed << std::setprecision(5) << joint.name << " id=" << joint.id
            << " mode=" << f.mode << " q_out=" << f.q << " dq_out=" << f.dq << " tau_out=" << f.tau
            << " temp=" << f.temperature << " error=" << f.error << std::endl;
}
void guardFeedback(const colt::Feedback& data, double start, const Options& o, bool active) {
  if (data.error) throw std::runtime_error("Motor error=" + std::to_string(data.error));
  if (active && (data.temperature >= 60 || std::abs(data.tau) > o.torqueLimit || std::abs(data.dq) > 2 ||
                 std::abs(data.q-start) > o.maxTravel)) {
    throw std::runtime_error("Feedback exceeded temperature/torque/speed/travel guard");
  }
}
struct JointMetrics {
  size_t attempted = 0, success = 0, errors = 0;
  double sumRtt = 0, maxGap = 0, lastArrival = -1, maxTorque = 0;
  std::vector<double> rtt;
};
struct BenchResult {
  std::vector<JointMetrics> joints;
  double seconds = 0;
  size_t cycles = 0, overruns = 0;
  bool stopOk = false, complete = false;
};
double percentile(std::vector<double> values, double fraction) {
  if (values.empty()) return 0;
  std::sort(values.begin(),values.end());
  return values[size_t(std::ceil(fraction*values.size()))-1];
}
void benchmarkWorker(Bus& bus, const Options& o, BenchResult& result, std::atomic<bool>& failed, int cpu) {
  result.joints.resize(bus.joints().size());
  const auto start = Clock::now();
  auto next = start;
  const auto tick = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(o.hz > 0 ? 1/o.hz : 0));
  try {
    if (cpu >= 0) bindCpu(cpu,bus.joints().front().port);
    while (!failed && !interrupted && std::chrono::duration<double>(Clock::now()-start).count() < o.duration) {
      for (size_t i=0; i<bus.joints().size(); ++i) {
        if (failed || interrupted) break;
        auto& metrics = result.joints[i];
        const auto transactionStart = Clock::now();
        ++metrics.attempted;
        try {
          // Deliberately do NOT use the normal control setpoint or default kd.
          const auto data = bus.exchange(bus.joints()[i],colt::Setpoint{},true);
          if (data.error || data.temperature >= 60) throw std::runtime_error("Motor error or temperature guard during benchmark");
          const auto received = Clock::now();
          const double rtt = std::chrono::duration<double,std::milli>(received-transactionStart).count();
          const double arrival = std::chrono::duration<double>(received-start).count();
          if (metrics.lastArrival >= 0) metrics.maxGap = std::max(metrics.maxGap,1000*(arrival-metrics.lastArrival));
          metrics.lastArrival = arrival;
          ++metrics.success;
          metrics.sumRtt += rtt;
          metrics.rtt.push_back(rtt);
          metrics.maxTorque = std::max(metrics.maxTorque,std::abs(data.tau));
        } catch (...) { ++metrics.errors; throw; }
      }
      ++result.cycles;
      if (o.hz > 0) {
        next += tick;
        if (Clock::now() > next) { ++result.overruns; next=Clock::now(); }
        while (!failed && !interrupted && Clock::now() < next &&
               std::chrono::duration<double>(Clock::now()-start).count() < o.duration) {
          std::this_thread::sleep_until(std::min(next,Clock::now()+std::chrono::milliseconds(1)));
        }
      }
    }
    result.complete = !failed && !interrupted;
  } catch (const std::exception& error) {
    failed = true;
    std::lock_guard<std::mutex> lock(outputMutex);
    std::cerr << "BENCHMARK STOPPED: " << error.what() << '\n';
  }
  // Exclude initial probes and final stop requests from measurement statistics.
  result.seconds = std::chrono::duration<double>(Clock::now()-start).count();
  result.stopOk = bus.stop();
  if (!result.stopOk) failed = true;
}
int benchmark(const Options& o, std::vector<std::unique_ptr<Bus>>& buses, const std::vector<int>& cpus) {
  int reportFd = -1;
  if (!o.report.empty()) {
    reportFd = ::open(o.report.c_str(),O_WRONLY|O_CREAT|O_EXCL|O_CLOEXEC,0666);
    if (reportFd < 0) throw std::runtime_error("Cannot create NEW report: " + o.report + ": " + std::strerror(errno));
  }
  std::vector<BenchResult> results(buses.size());
  std::atomic<bool> failed{false};
  std::vector<std::thread> threads;
  try {
    for (size_t i=0;i<buses.size();++i) threads.emplace_back(benchmarkWorker,std::ref(*buses[i]),std::cref(o),std::ref(results[i]),std::ref(failed),cpus[i]);
  } catch (...) {
    failed=true;
    for (auto& thread:threads) thread.join();
    for (auto& bus:buses) bus->stop();
    if (reportFd>=0) ::close(reportFd);
    throw;
  }
  for (auto& thread:threads) thread.join();
  std::ostringstream csv;
  csv << "joint,port,id,requested_hz,window_s,attempted,success,errors,actual_hz,rtt_mean_ms,rtt_p95_ms,rtt_p99_ms,rtt_max_ms,max_gap_ms,max_abs_feedback_torque_Nm,cycles,overruns,complete,stop_acknowledged\n";
  csv << std::fixed << std::setprecision(6);
  for (size_t i=0;i<buses.size();++i) {
    const auto& result=results[i];
    for (size_t j=0;j<buses[i]->joints().size();++j) {
      const auto& joint=buses[i]->joints()[j];
      const auto& metrics=result.joints[j];
      const double hz=result.seconds>0 ? metrics.success/result.seconds : 0;
      const double mean=metrics.success ? metrics.sumRtt/metrics.success : 0;
      const double maximum=metrics.rtt.empty()?0:*std::max_element(metrics.rtt.begin(),metrics.rtt.end());
      csv << joint.name << ',' << joint.port << ',' << joint.id << ',' << o.hz << ',' << result.seconds << ','
          << metrics.attempted << ',' << metrics.success << ',' << metrics.errors << ',' << hz << ',' << mean << ','
          << percentile(metrics.rtt,0.95) << ',' << percentile(metrics.rtt,0.99) << ',' << maximum << ',' << metrics.maxGap << ','
          << metrics.maxTorque << ',' << result.cycles << ',' << result.overruns << ',' << result.complete << ',' << result.stopOk << '\n';
    }
  }
  const auto text=csv.str();
  std::cout << "BENCHMARK RESULTS (FOC, q=dq=tau=kp=kd=0):\n" << text;
  if (reportFd>=0) {
    size_t offset=0;
    while (offset<text.size()) {
      const auto count=::write(reportFd,text.data()+offset,text.size()-offset);
      if (count<0 && errno==EINTR) continue;
      if (count<=0) { failed=true; std::cerr << "Failed writing benchmark report\n"; break; }
      offset+=size_t(count);
    }
    ::close(reportFd);
    std::cout << "Report: " << o.report << '\n';
  }
  return failed ? 1 : interrupted ? 128+interrupted : 0;
}
void worker(Bus& bus, const Options& o, const std::map<std::string,double>& initial, std::atomic<bool>& failed, int cpu) {
  const auto start = Clock::now();
  auto next = start;
  double nextPrint = 0;
  size_t cycles = 0, overruns = 0;
  const bool active = o.action != "status";
  const double total = o.duration + (o.action == "move" ? o.hold : 0);
  const auto tick = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1/o.hz));
  try {
    if (cpu >= 0) bindCpu(cpu,bus.joints().front().port);
    while (!failed && !interrupted) {
      const double elapsed = std::chrono::duration<double>(Clock::now()-start).count();
      for (const auto& joint : bus.joints()) {
        if (failed || interrupted) break;
        colt::Setpoint set;
        set.kd = o.kd;
        if (o.action == "move") {
          set.q = initial.at(joint.name) + o.delta*colt::blend(elapsed/o.duration);
          set.dq = o.delta*colt::blendRate(elapsed/o.duration,o.duration);
          set.kp = o.kp;
        } else if (o.action == "velocity") {
          set.dq = o.speed*colt::envelope(elapsed,o.duration,o.ramp);
        } else if (o.action == "torque") {
          set.tau = o.torque*colt::envelope(elapsed,o.duration,o.ramp);
          set.kd = 0;  // Pure feedforward torque; no hidden damping term.
        }
        const auto data = bus.exchange(joint,set,active);
        guardFeedback(data,initial.at(joint.name),o,active);
        if (elapsed >= nextPrint) print(joint,data);
      }
      if (elapsed >= nextPrint) nextPrint = elapsed+0.2;
      ++cycles;
      if (elapsed >= total) break;
      next += tick;
      if (Clock::now() > next) { ++overruns; next = Clock::now(); }
      while (!failed && !interrupted && Clock::now() < next) {
        std::this_thread::sleep_until(std::min(next,Clock::now()+std::chrono::milliseconds(5)));
      }
    }
  } catch (const std::exception& error) {
    failed = true;
    std::lock_guard<std::mutex> lock(outputMutex);
    std::cerr << "CONTROL STOPPED: " << error.what() << '\n';
  }
  if (!bus.stop()) failed = true;
  const double wall = std::chrono::duration<double>(Clock::now()-start).count();
  std::lock_guard<std::mutex> lock(outputMutex);
  std::cout << bus.joints().front().port << ": cycles=" << cycles << " effective_hz=" << cycles/wall
            << " overruns=" << overruns << std::endl;
}
int run(const Options& o, const std::vector<colt::Joint>& selected) {
  std::cout << "GO-M8010-6, 4000000 baud, 8N1, gear ratio=" << colt::gearRatio() << '\n';
  for (const auto& j : selected)
    std::cout << j.name << "\t" << j.port << "\tid=" << j.id << "\tdirection=" << j.direction
              << "\texternal_reduction=" << j.externalReduction << "\ttotal_reduction=" << colt::gearRatio(j) << '\n';
  if (o.action == "map") return 0;
  for (const auto& j : selected) {
    const bool knee = j.name.size() >= 4 && j.name.compare(j.name.size()-4, 4, "_KFE") == 0;
    const double cap = std::min(knee ? 40.0 : 20.0, 20.0 * j.externalReduction);
    if (o.torqueLimit > cap) throw std::runtime_error(j.name + ": torque-limit exceeds joint/motor cap " + std::to_string(cap));
  }
  std::cout << "Action=" << o.action << ", output units: rad, rad/s, Nm; duration=" << o.duration << " s\n";
  if (o.action == "move") std::cout << "delta=" << o.delta << " rad, kp=" << o.kp << ", kd=" << o.kd << ", hold=" << o.hold << " s\n";
  if (o.action == "velocity") std::cout << "speed=" << o.speed << " rad/s, kd=" << o.kd << ", ramp=" << o.ramp << " s\n";
  if (o.action == "torque") std::cout << "torque=" << o.torque << " Nm, ramp=" << o.ramp << " s\n";
  if (o.action == "damping") std::cout << "kd=" << o.kd << " Nm*s/rad\n";
  if (o.action == "bench") std::cout << "Zero torque benchmark: FOC, q=dq=tau=kp=kd=0; requested_hz=" << o.hz << " (0=unthrottled)\n";
  if (!o.execute) {
    std::cout << "OFFLINE PREVIEW: no serial port opened. Add --execute to send commands.\n";
    return 0;
  }
  std::map<std::string,std::vector<colt::Joint>> grouped;
  for (const auto& j : selected) grouped[j.port].push_back(j);
  const auto cpus = o.action == "stop" ? std::vector<int>{} :
                    o.noAffinity ? std::vector<int>(grouped.size(),-1) : selectCpus(o,grouped.size());
  std::vector<std::unique_ptr<Bus>> buses;
  bool openFailed = false;
  // Normal control opens every port before any command transmission. Emergency
  // stop is best effort: an unplugged leg must not prevent stopping other legs.
  for (const auto& group : grouped) {
    try { buses.push_back(std::make_unique<Bus>(group.first,group.second)); }
    catch (const std::exception& error) {
      if (o.action != "stop") throw;
      openFailed = true;
      std::cerr << "STOP PORT UNAVAILABLE: " << error.what() << '\n';
    }
  }
  if (o.action == "stop") {
    bool ok = !openFailed;
    for (auto& bus : buses) if (!bus->stop()) ok = false;
    return ok ? 0 : 1;
  }
  std::map<std::string,double> initial;
  try {
    // Check every selected motor before any FOC command; seed relative trajectory.
    for (auto& bus : buses) for (const auto& joint : bus->joints()) {
      if (interrupted) throw std::runtime_error("Interrupted during preflight");
      const auto data = bus->exchange(joint,{},false);
      guardFeedback(data,data.q,o,o.action != "status");
      print(joint,data);
      initial[joint.name] = data.q;
      if (o.action == "move") {
        colt::Setpoint target{data.q+o.delta,0,0,o.kp,o.kd};
        (void)colt::command(joint,target,true);  // Check absolute wire range before FOC.
      }
    }
  } catch (...) {
    for (auto& bus : buses) bus->stop();
    throw;
  }
  if (o.action == "bench") return benchmark(o,buses,cpus);
  std::atomic<bool> failed{false};
  std::vector<std::thread> threads;
  try {
    for (size_t i=0;i<buses.size();++i) threads.emplace_back(worker,std::ref(*buses[i]),std::cref(o),std::cref(initial),std::ref(failed),cpus[i]);
  } catch (...) {
    failed = true;
    for (auto& thread : threads) thread.join();
    for (auto& bus : buses) bus->stop();
    throw;
  }
  for (auto& thread : threads) thread.join();
  if (failed) return 1;
  return interrupted ? 128+interrupted : 0;
}
}  // namespace
int main(int argc,char** argv) {
  std::signal(SIGINT,onSignal);
  std::signal(SIGTERM,onSignal);
  try {
    const auto o = parse(argc,argv);
    if (o.action == "help") { usage(); return 0; }
    return run(o,select(colt::loadMap(o.config),o));
  } catch (const std::exception& error) {
    std::cerr << "ERROR: " << error.what() << '\n';
    return interrupted ? 128+interrupted : 1;
  }
}
