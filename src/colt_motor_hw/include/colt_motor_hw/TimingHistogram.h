#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace colt_motor_hw {
// Fixed-size, allocation-free timing histogram. Percentiles are upper bounds
// rounded to 0.1 ms; values above 100 ms are counted in the overflow bucket.
class TimingHistogram {
 public:
  void add(double milliseconds) {
    if (!std::isfinite(milliseconds) || milliseconds < 0.) return;
    const auto bucket = milliseconds >= 100. ? 1000u : static_cast<unsigned>(milliseconds * 10.);
    ++counts_[bucket];
    ++samples_;
  }
  double percentile(double fraction) const {
    if (!samples_) return 0.;
    const auto rank = std::max<std::uint64_t>(1, static_cast<std::uint64_t>(std::ceil(fraction * samples_)));
    std::uint64_t cumulative = 0;
    for (unsigned i = 0; i < counts_.size(); ++i) {
      cumulative += counts_[i];
      if (cumulative >= rank) return i == 1000 ? 100. : (i + 1) / 10.;
    }
    return 100.;
  }
  std::uint64_t overflow() const { return counts_.back(); }
  void reset() { counts_.fill(0); samples_ = 0; }
 private:
  std::array<std::uint64_t,1001> counts_{};
  std::uint64_t samples_ = 0;
};
}  // namespace colt_motor_hw
