#include <gtest/gtest.h>

#include <cmath>

#include "anveshika_hardware/arm_control.hpp"

using namespace anveshika_hardware;  // NOLINT

namespace
{
constexpr float DT = 0.01f;
const ArmCommand STOWED{{0.0f, -1.134f, 2.705f, 1.5708f, 0.0f, -0.2f}};

/// Step for a while, with commands or without.
void run(ArmControl & arm, uint32_t & now, float seconds, const ArmCommand * command)
{
  for (int i = 0; i < std::lround(seconds / DT); ++i) {
    now += 10;
    if (command) {
      arm.on_command(*command, now);
    }
    arm.step(DT, now);
  }
}
}  // namespace

TEST(ArmControl, IsOffUntilTheFirstCommand)
{
  ArmControl arm{ArmSettings{}};
  uint32_t now = 0;
  run(arm, now, 1.0f, nullptr);
  EXPECT_FALSE(arm.started());
  EXPECT_EQ(arm.flags(), State::ARM_OFF);
  arm.on_command(STOWED, now);
  EXPECT_TRUE(arm.started());
  EXPECT_EQ(arm.flags(), 0);
  for (int i = 0; i < ARM_COUNT; ++i) {
    EXPECT_FLOAT_EQ(arm.angle()[i], STOWED.angle[i]);
  }
}

TEST(ArmControl, LimitsTheSpeedWhenACommandJumps)
{
  ArmControl arm{ArmSettings{}};
  uint32_t now = 0;
  arm.on_command(STOWED, now);
  ArmCommand command = STOWED;
  command.angle[1] = 1.0f;
  float last = arm.angle()[1];
  for (int i = 0; i < 200; ++i) {
    run(arm, now, DT, &command);
    EXPECT_LE(arm.angle()[1] - last, 1.5f * DT + 1e-5f);
    last = arm.angle()[1];
  }
  EXPECT_NEAR(last, 1.0f, 1e-5f);
}

TEST(ArmControl, HoldsStillWithoutCommands)
{
  ArmControl arm{ArmSettings{}};
  uint32_t now = 0;
  arm.on_command(STOWED, now);
  ArmCommand command = STOWED;
  command.angle[1] = 1.0f;
  run(arm, now, 0.5f, &command);
  run(arm, now, 0.3f, nullptr);
  const float held = arm.angle()[1];
  EXPECT_LT(held, 0.5f);
  run(arm, now, 5.0f, nullptr);
  EXPECT_FLOAT_EQ(arm.angle()[1], held);
  EXPECT_TRUE(arm.started());  // still holding, not limp
}

TEST(ArmControl, StaysWithinTheLimitsAndIgnoresNonsense)
{
  ArmControl arm{ArmSettings{}};
  uint32_t now = 0;
  const ArmCommand far{{9.0f, 9.0f, 9.0f, -9.0f, -9.0f, 9.0f}};
  arm.on_command(STOWED, now);
  run(arm, now, 10.0f, &far);
  const ArmSettings settings;
  for (int i = 0; i < ARM_COUNT; ++i) {
    EXPECT_GE(arm.angle()[i], settings.lower[i]);
    EXPECT_LE(arm.angle()[i], settings.upper[i]);
  }
  const float before = arm.angle()[0];
  ArmCommand broken = STOWED;
  broken.angle[3] = NAN;
  run(arm, now, 1.0f, &broken);
  EXPECT_FLOAT_EQ(arm.angle()[0], before);
}

TEST(ArmControl, PulsesFitTheOldServoAngles)
{
  // 500 to 2500 us for 0 to 180 degrees. The shoulder stands upright at 110 and leans forward
  // towards 0
  const float scale = 2000.0f / static_cast<float>(M_PI);
  const ArmSettings settings;
  EXPECT_NEAR(servo_pulse(0.0f, 1722, -scale, 500, 2500), 500 + 2000 * 110 / 180.0, 0.5);
  EXPECT_NEAR(servo_pulse(settings.upper[1], 1722, -scale, 500, 2500), 500, 0.5);
  EXPECT_NEAR(servo_pulse(settings.lower[1], 1722, -scale, 500, 2500), 2500, 0.5);
  EXPECT_NEAR(servo_pulse(9.0f, 1722, -scale, 500, 2500), 500, 1e-3);
}
