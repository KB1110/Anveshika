#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

#include "anveshika_hardware/wheel_control.hpp"

using namespace anveshika_hardware;  // NOLINT

namespace
{
constexpr float DT = 0.01f;

/// Wheels on motors that need `load` more throttle than their speed alone does.
struct Bench
{
  WheelControl control{ControlSettings{}};
  float speed[WHEEL_COUNT]{};
  float load = 0.0f;
  float dead_band = 50.0f;  // what the motor controller really ignores [us]
  bool blocked = false, encoder_broken = false;
  uint32_t now = 0, count = 0;

  void run(float seconds, float wanted, float steer = 0.0f, bool connected = true)
  {
    for (float t = 0; t < seconds; t += DT) {
      if (connected && count++ % 2 == 0) {
        Command command;
        for (int i = 0; i < WHEEL_COUNT; ++i) {
          command.speed[i] = wanted;
          command.steer[i] = steer;
        }
        control.on_command(command, now);
      }
      for (int i = 0; i < WHEEL_COUNT; ++i) {
        const float pulse = drive_pulse(control.throttle()[i], 1500.0f, 500.0f, 50.0f) - 1500.0f;
        const float power = std::copysign(
          std::max(std::abs(pulse) - dead_band, 0.0f) / (500.0f - dead_band), pulse);
        const float reached = blocked ? 0.0f : 2.3f * (power - load);
        speed[i] += (reached - speed[i]) * DT / 0.15f;
      }
      const float unseen[WHEEL_COUNT]{};
      control.step(encoder_broken ? unseen : speed, DT, now);
      now += 10;
    }
  }
};
}  // namespace

TEST(WheelControl, ReachesTheSpeedOnFlatGroundAndUphill)
{
  for (const float load : {0.0f, 0.3f}) {
    Bench bench;
    bench.load = load;
    bench.run(2.0f, 1.4f);
    EXPECT_NEAR(bench.speed[0], 1.4f, 0.03f) << "load " << load;
    bench.run(3.0f, -1.4f);
    EXPECT_NEAR(bench.speed[3], -1.4f, 0.03f) << "load " << load;
  }
}

TEST(WheelControl, DrivesSlowlyDespiteTheMotorControllersDeadBand)
{
  for (const float dead_band : {50.0f, 100.0f}) {
    for (const float wanted : {0.15f, -0.15f, 0.6f}) {
      Bench bench;
      bench.dead_band = dead_band;
      bench.run(3.0f, wanted);
      EXPECT_NEAR(bench.speed[0], wanted, 0.03f) << "dead band " << dead_band;
      bench.run(2.0f, 0.0f);
      for (int i = 0; i < 100; ++i) {
        bench.run(DT, 0.0f);
        ASSERT_NEAR(bench.speed[0], 0.0f, 0.01f) << "dead band " << dead_band;
      }
    }
  }
}

TEST(DrivePulse, SkipsTheDeadBand)
{
  EXPECT_FLOAT_EQ(drive_pulse(0.0f, 1500, 500, 50), 1500);
  EXPECT_FLOAT_EQ(drive_pulse(0.01f, 1500, 500, 50), 1500);
  EXPECT_FLOAT_EQ(drive_pulse(0.1f, 1500, 500, 50), 1595);
  EXPECT_FLOAT_EQ(drive_pulse(-0.1f, 1500, 500, 50), 1405);
  EXPECT_FLOAT_EQ(drive_pulse(1.0f, 1500, 500, 100), 2000);
  EXPECT_FLOAT_EQ(drive_pulse(-1.0f, 1500, 500, 100), 1000);
}

TEST(WheelControl, HoldsStillOnASlope)
{
  Bench bench;
  bench.load = 0.3f;
  bench.run(2.0f, 1.4f);
  bench.run(2.0f, 0.0f);
  EXPECT_NEAR(bench.speed[0], 0.0f, 0.01f);
  EXPECT_NEAR(bench.control.throttle()[0], 0.3f, 0.02f);
}

TEST(WheelControl, StopsWhenCommandsStop)
{
  Bench bench;
  bench.run(1.0f, 1.8f);
  EXPECT_EQ(bench.control.flags(), 0);
  bench.run(0.3f, 0.0f, 0.0f, false);
  EXPECT_EQ(bench.control.flags(), State::NO_COMMAND);
  bench.run(1.5f, 0.0f, 0.0f, false);
  EXPECT_NEAR(bench.speed[0], 0.0f, 0.02f);
  // And goes on when they come back
  bench.run(2.0f, 1.8f);
  EXPECT_EQ(bench.control.flags(), 0);
  EXPECT_NEAR(bench.speed[0], 1.8f, 0.03f);
}

TEST(WheelControl, WorksWhenTheClockWrapsAround)
{
  Bench bench;
  bench.now = std::numeric_limits<uint32_t>::max() / 10 * 10 - 500;
  bench.run(2.0f, 1.8f);
  EXPECT_EQ(bench.control.flags(), 0);
  EXPECT_NEAR(bench.speed[0], 1.8f, 0.03f);
}

TEST(WheelControl, StopsWhenAWheelIsBlockedUntilToldToStopOrReverse)
{
  for (const float next : {0.0f, -1.0f}) {
    Bench bench;
    bench.blocked = true;
    bench.run(6.0f, 1.0f);
    EXPECT_TRUE(bench.control.flags() & State::STALLED);
    EXPECT_LT(std::abs(bench.control.throttle()[0]), 0.05f);
    bench.blocked = false;
    bench.run(1.0f, 1.0f);
    EXPECT_NEAR(bench.speed[0], 0.0f, 0.02f);
    bench.run(1.5f, next);
    EXPECT_FALSE(bench.control.flags() & State::STALLED);
    EXPECT_NEAR(bench.speed[0], next, 0.03f);
  }
}

TEST(WheelControl, DoesNotRunAwayWhenAnEncoderBreaks)
{
  Bench bench;
  bench.encoder_broken = true;
  bench.run(6.0f, 1.0f);
  EXPECT_TRUE(bench.control.flags() & State::STALLED);
  EXPECT_NEAR(bench.speed[0], 0.0f, 0.02f);
}

TEST(WheelControl, SteersAtALimitedSpeedAndHolds)
{
  Bench bench;
  bench.run(0.1f, 0.0f, 0.6f);
  EXPECT_NEAR(bench.control.steer()[0], 0.3f, 0.04f);
  bench.run(0.5f, 0.0f, 0.6f);
  EXPECT_FLOAT_EQ(bench.control.steer()[0], 0.6f);
  bench.run(1.0f, 0.0f, 0.0f, false);
  EXPECT_FLOAT_EQ(bench.control.steer()[0], 0.6f);
  bench.run(2.0f, 0.0f, 5.0f);
  EXPECT_FLOAT_EQ(bench.control.steer()[0], 1.5707963f);
}

TEST(WheelControl, IgnoresCommandsThatAreNotNumbers)
{
  WheelControl control{ControlSettings{}};
  Command command{};
  command.steer[2] = std::numeric_limits<float>::quiet_NaN();
  control.on_command(command, 0);
  EXPECT_EQ(control.flags(), State::NO_COMMAND);
}

TEST(BatteryGauge, AsksForASwapOnceWhenLow)
{
  BatteryGauge gauge(10.0f, 12.0f);
  gauge.update(12.0f);
  EXPECT_FLOAT_EQ(gauge.level(), 1.0f);
  gauge.update(9.0f);  // a short dip
  EXPECT_FALSE(gauge.swap());
  for (int i = 0; i < 100; ++i) {
    gauge.update(10.3f);
  }
  EXPECT_NEAR(gauge.level(), 0.15f, 0.01f);
  EXPECT_TRUE(gauge.swap());
  for (int i = 0; i < 100; ++i) {
    gauge.update(10.5f);  // recovers a little without load
  }
  EXPECT_TRUE(gauge.swap());
  for (int i = 0; i < 100; ++i) {
    gauge.update(12.0f);
  }
  EXPECT_FALSE(gauge.swap());
}
