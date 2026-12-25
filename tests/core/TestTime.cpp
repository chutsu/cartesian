#include <gtest/gtest.h>

#include "core/Time.hpp"

namespace cartesian {

TEST(Time, sec2ts_and_ts2sec) {
  ASSERT_EQ(sec2ts(2.0), 2000000000);
  ASSERT_EQ(sec2ts(0.5), 500000000);
  ASSERT_DOUBLE_EQ(ts2sec(1500000000), 1.5);
  ASSERT_DOUBLE_EQ(ns2sec(250000000), 0.25);
}

TEST(Time, tsdecomp_and_tsform) {
  const timestamp_t ts = 1403636579763555584;
  long int sec = 0;
  long int nsec = 0;
  tsdecomp(ts, sec, nsec);
  ASSERT_EQ(sec, 1403636579);
  ASSERT_EQ(nsec, 763555584);
  ASSERT_EQ(tsform(sec, nsec), ts);
}

TEST(Time, tic_toc) {
  struct timespec t = tic();
  ASSERT_GE(toc(&t), 0.0);
  ASSERT_GE(mtoc(&t), 0.0);
  ASSERT_GT(time_now(), 0.0);
}

TEST(Time, profiler) {
  profiler_t profiler;
  profiler.start("work");
  ASSERT_GE(profiler.stop("work"), 0.0);
  ASSERT_EQ(profiler.record.at("work").size(), 1);

  // Stopping a timer that was not started is a bug
  EXPECT_DEATH(profiler.stop("unknown"), "unknown");
}

} // namespace cartesian
