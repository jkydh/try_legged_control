#pragma once

namespace legged {
class ObservationThrottle {
 public:
  void reset() { lastTime_ = -1.; }
  bool allow(double time, double rate) {
    if (rate > 0. && lastTime_ >= 0. && time >= lastTime_ && time - lastTime_ < 1. / rate) return false;
    lastTime_ = time;
    return true;
  }
 private:
  double lastTime_ = -1.;
};
}  // namespace legged
