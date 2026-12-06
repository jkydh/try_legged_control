#pragma once
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <stdexcept>

namespace colt_motor_hw {
// Receive times are host-side after exchange(), not motor acquisition times.
class FeedbackTiming {
 public:
  using Clock = std::chrono::steady_clock;
  struct Sample { Clock::time_point received; std::uint64_t sequence; };
  struct MotorStats { std::uint64_t received=0, fresh=0, duplicates=0, skipped=0; double maxAgeMs=0.; };
  struct Report {
    double duration=0., maxSkewMs=0.; std::uint64_t published=0, allFresh=0;
    std::array<MotorStats,12> motors{};
  };

  void observe(Clock::time_point now, const std::array<Sample,12>& samples) {
    for (size_t i=0;i<12;++i) {
      if (samples[i].sequence==0 || samples[i].received==Clock::time_point{} || samples[i].received>now ||
          (initialized_ && samples[i].sequence<last_[i])) throw std::invalid_argument("invalid feedback timing snapshot");
    }
    if (!initialized_) {
      begin_=now; initialized_=true;
      for(size_t i=0;i<12;++i) { last_[i]=samples[i].sequence; baseline_[i]=samples[i].sequence; }
    } else {
      bool allFresh=true;
      for(size_t i=0;i<12;++i) {
        const auto delta=samples[i].sequence-last_[i];
        if(delta==0) { ++stats_[i].duplicates; allFresh=false; }
        else { ++stats_[i].fresh; stats_[i].skipped+=delta-1; }
        last_[i]=samples[i].sequence;
      }
      if(allFresh) ++allFresh_;
    }
    auto oldest=samples[0].received, newest=samples[0].received;
    for(size_t i=0;i<12;++i) {
      oldest=std::min(oldest,samples[i].received); newest=std::max(newest,samples[i].received);
      stats_[i].maxAgeMs=std::max(stats_[i].maxAgeMs,std::chrono::duration<double,std::milli>(now-samples[i].received).count());
    }
    maxSkewMs_=std::max(maxSkewMs_,std::chrono::duration<double,std::milli>(newest-oldest).count());
    ++published_;
  }

  Report take(Clock::time_point now) {
    if(!initialized_ || now<=begin_) throw std::invalid_argument("invalid timing report interval");
    Report result; result.duration=std::chrono::duration<double>(now-begin_).count();
    result.maxSkewMs=maxSkewMs_; result.published=published_; result.allFresh=allFresh_; result.motors=stats_;
    for(size_t i=0;i<12;++i) { result.motors[i].received=last_[i]-baseline_[i]; baseline_[i]=last_[i]; }
    stats_={}; maxSkewMs_=0.; published_=0; allFresh_=0; begin_=now;
    return result;
  }
 private:
  bool initialized_=false;
  Clock::time_point begin_{};
  std::array<std::uint64_t,12> last_{},baseline_{};
  std::array<MotorStats,12> stats_{};
  double maxSkewMs_=0.;
  std::uint64_t published_=0,allFresh_=0;
};
}  // namespace colt_motor_hw
