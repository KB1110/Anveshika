#include <gtest/gtest.h>

#include <cstdint>
#include <cstdlib>
#include <random>

#include "../src/stm32_clock.hpp"

using anveshika_hardware::Stm32Clock;

constexpr int64_t MS = 1'000'000;  // [ns]

TEST(Stm32Clock, FollowsTheClockThroughDelaysDriftAndWrapAround)
{
  std::mt19937 random(1);
  std::exponential_distribution<double> delay(1.0 / 2.0);  // [ms]
  Stm32Clock clock;
  uint32_t time = 0xFFFFFFFF - 30'000'000;  // wraps after 30 s
  const int64_t start = 1'700'000'000'000 * MS;
  int64_t last = 0;
  for (int i = 0; i < 20000; ++i, time += 10'000) {
    // This STM32's clock is 50 ppm slow
    const int64_t sent = start + i * (10 * MS + 500);
    const int64_t stamp = clock.update(time, sent + static_cast<int64_t>(delay(random) * MS));
    EXPECT_EQ(clock.restarted(), i == 0);
    EXPECT_GT(stamp, last);
    last = stamp;
    if (i > 100) {
      EXPECT_LT(std::abs(stamp - sent), MS) << i;
    }
  }
}

TEST(Stm32Clock, NoticesARestart)
{
  Stm32Clock clock;
  // Before and after half of the wrap-around time
  for (const uint32_t uptime : {5'000'000u, 3'000'000'000u}) {
    clock.update(uptime, 100 * MS);
    clock.update(uptime + 10'000, 110 * MS);
    EXPECT_FALSE(clock.restarted());
    EXPECT_EQ(clock.update(1000, 900 * MS), 900 * MS);
    EXPECT_TRUE(clock.restarted());
  }
}

TEST(Stm32Clock, FollowsWhenRosTimeIsSet)
{
  for (const int64_t jump : {3600'000 * MS, -3600'000 * MS}) {
    Stm32Clock clock;
    clock.update(0, 0);
    clock.update(10'000, 10 * MS);
    EXPECT_EQ(clock.update(20'000, 20 * MS + jump), 20 * MS + jump);
    EXPECT_FALSE(clock.restarted());
  }
}
