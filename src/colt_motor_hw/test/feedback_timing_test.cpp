#include <colt_motor_hw/FeedbackTiming.h>
#include <colt_motor_hw/TimingHistogram.h>
#include <gtest/gtest.h>
#include <limits>

using Timing=colt_motor_hw::FeedbackTiming;
using namespace std::chrono;

TEST(TimingHistogram, ReportsTailAndOverflowAndResets) {
  colt_motor_hw::TimingHistogram timing;
  for (int i=0; i<98; ++i) timing.add(2.01);
  timing.add(8.01);
  timing.add(110.);
  timing.add(std::numeric_limits<double>::quiet_NaN());
  EXPECT_DOUBLE_EQ(timing.percentile(0.95), 2.1);
  EXPECT_DOUBLE_EQ(timing.percentile(0.99), 8.1);
  EXPECT_DOUBLE_EQ(timing.percentile(1.0), 100.);
  EXPECT_EQ(timing.overflow(), 1u);
  timing.reset();
  EXPECT_DOUBLE_EQ(timing.percentile(0.99), 0.);
  EXPECT_EQ(timing.overflow(), 0u);
}

TEST(FeedbackTiming, TracksDuplicateSkippedAndWindowBoundaries) {
  Timing timing;
  const auto t=Timing::Clock::now();
  std::array<Timing::Sample,12> samples;
  for(auto& sample:samples) sample={t,10};
  timing.observe(t+milliseconds(1),samples);
  for(auto& sample:samples) { sample.sequence++; sample.received=t+milliseconds(2); }
  timing.observe(t+milliseconds(3),samples);
  samples[0].sequence+=2; samples[0].received=t+milliseconds(4);
  timing.observe(t+milliseconds(5),samples);
  const auto r=timing.take(t+milliseconds(6));
  EXPECT_EQ(r.published,3); EXPECT_EQ(r.allFresh,1);
  EXPECT_EQ(r.motors[0].received,3); EXPECT_EQ(r.motors[0].fresh,2);
  EXPECT_EQ(r.motors[0].duplicates,0); EXPECT_EQ(r.motors[0].skipped,1);
  EXPECT_EQ(r.motors[1].received,1); EXPECT_EQ(r.motors[1].fresh,1);
  EXPECT_EQ(r.motors[1].duplicates,1); EXPECT_EQ(r.motors[1].skipped,0);
  EXPECT_DOUBLE_EQ(r.maxSkewMs,2.);
  timing.observe(t+milliseconds(7),samples);
  const auto next=timing.take(t+milliseconds(8));
  EXPECT_EQ(next.motors[0].received,0); EXPECT_EQ(next.motors[0].duplicates,1);
}

TEST(FeedbackTiming, RejectsFutureOrReversedSamples) {
  Timing timing; const auto t=Timing::Clock::now(); std::array<Timing::Sample,12> samples;
  for(auto& sample:samples) sample={t,2};
  EXPECT_THROW(timing.observe(t-milliseconds(1),samples),std::invalid_argument);
  timing.observe(t+milliseconds(1),samples);
  samples[0].sequence=1;
  EXPECT_THROW(timing.observe(t+milliseconds(2),samples),std::invalid_argument);
}

TEST(FeedbackTiming, FasterMotorUpdatesAreNotMistakenForExtraPublishedSamples) {
  Timing timing; const auto t=Timing::Clock::now(); std::array<Timing::Sample,12> samples;
  for(auto& sample:samples) sample={t,1};
  timing.observe(t,samples);
  for(int i=1;i<=2500;++i) {
    const auto elapsed=microseconds(2000LL*i);
    const auto update=elapsed.count()/1900;
    for(auto& sample:samples) sample={t+microseconds(update*1900),static_cast<std::uint64_t>(update+1)};
    timing.observe(t+elapsed,samples);
  }
  const auto r=timing.take(t+seconds(5));
  EXPECT_EQ(r.allFresh,2500); EXPECT_EQ(r.motors[0].fresh,2500);
  EXPECT_EQ(r.motors[0].received,2631); EXPECT_EQ(r.motors[0].skipped,131);
  EXPECT_EQ(r.motors[0].duplicates,0);
  EXPECT_GT(r.motors[0].received/r.duration,500.);
  EXPECT_DOUBLE_EQ(r.motors[0].fresh/r.duration,500.);
}
