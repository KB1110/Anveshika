// What the STM32 decides: throttle and servo angles from the Jetson's commands and the wheels'
// measured speeds, and when to stop by itself. No hardware access, so that it can be tested on
// a computer. Used by the firmware, so plain C++ only.
#ifndef ANVESHIKA_HARDWARE__WHEEL_CONTROL_HPP_
#define ANVESHIKA_HARDWARE__WHEEL_CONTROL_HPP_

#include <math.h>
#include <stdint.h>

#include "anveshika_hardware/protocol.hpp"

namespace anveshika_hardware
{

/// The values for this rover.
struct ControlSettings
{
  // Speed control: throttle = feed_forward * wanted speed + kp * error + ki * sum of the error.
  // Tune it with the wheels off the ground, then on it
  float max_speed = 2.3f;             // the motors' top speed, 22 rpm [rad/s]
  float feed_forward = 1.0f / 2.3f;   // throttle per rad/s: 1 / top speed
  float kp = 0.4f;
  float ki = 2.0f;

  // Servos are led to their target at this speed, slower than they can go. So they keep up,
  // and the angle they are told is close to where they really are
  float steer_speed = 3.0f;           // also with the rover's weight on them [rad/s]
  float steer_limit = 1.5707963f;     // [rad]

  uint32_t command_timeout = 250;     // stop if no command arrives for this long [ms]

  // A wheel that hardly turns at a high throttle is blocked, or its encoder is broken. Then
  // stop, before the motor burns out or runs away
  float stall_throttle = 0.6f;
  float stall_speed = 0.1f;           // [rad/s]
  float stall_time = 2.0f;            // [s]
};

class WheelControl
{
public:
  explicit WheelControl(const ControlSettings & settings)
  : settings_(settings) {}

  void on_command(const Command & command, uint32_t now)
  {
    for (int i = 0; i < WHEEL_COUNT; ++i) {
      if (!isfinite(command.speed[i]) || !isfinite(command.steer[i])) {
        return;
      }
    }
    command_ = command;
    command_time_ = now;
    commanded_ = true;
  }

  /// Advance by dt [s], given the wheels' speeds [rad/s] and the time [ms].
  void step(const float (& speed)[WHEEL_COUNT], float dt, uint32_t now)
  {
    if (commanded_ && now - command_time_ > settings_.command_timeout) {
      commanded_ = false;
    }
    if (stalled_wheel_ >= 0 && commanded_ &&
      command_.speed[stalled_wheel_] * stalled_direction_ <= 0.0f)
    {
      stalled_wheel_ = -1;  // told to stop or to go the other way, so try again
    }

    for (int i = 0; i < WHEEL_COUNT; ++i) {
      if (commanded_) {
        const float target = clamp(command_.steer[i], settings_.steer_limit);
        steer_[i] += clamp(target - steer_[i], settings_.steer_speed * dt);
      }
      // Stopping means holding the wheels still, not letting go, so it does not roll downhill
      const float target = commanded_ && stalled_wheel_ < 0 ?
        clamp(command_.speed[i], settings_.max_speed) : 0.0f;
      const float error = target - speed[i];
      const float direct = settings_.feed_forward * target + settings_.kp * error;
      const float sum = sum_[i] + settings_.ki * error * dt;
      // Do not let the sum grow while the throttle is at its limit
      if (fabsf(direct + sum) < 1.0f || fabsf(sum) < fabsf(sum_[i])) {
        sum_[i] = sum;
      }
      throttle_[i] = clamp(direct + sum_[i], 1.0f);
    }
    watch_for_stall(speed, dt);
  }

  const float (& throttle() const)[WHEEL_COUNT] {return throttle_;}
  const float (& steer() const)[WHEEL_COUNT] {return steer_;}

  uint8_t flags() const
  {
    return (commanded_ ? 0 : State::NO_COMMAND) | (stalled_wheel_ >= 0 ? State::STALLED : 0);
  }

private:
  static float clamp(float value, float limit)
  {
    return value > limit ? limit : value < -limit ? -limit : value;
  }

  void watch_for_stall(const float (& speed)[WHEEL_COUNT], float dt)
  {
    for (int i = 0; i < WHEEL_COUNT; ++i) {
      const bool blocked = commanded_ && stalled_wheel_ < 0 && command_.speed[i] != 0.0f &&
        fabsf(throttle_[i]) > settings_.stall_throttle &&
        fabsf(speed[i]) < settings_.stall_speed;
      blocked_time_[i] = blocked ? blocked_time_[i] + dt : 0.0f;
      if (blocked_time_[i] > settings_.stall_time) {
        stalled_wheel_ = i;
        stalled_direction_ = command_.speed[i];
        for (int j = 0; j < WHEEL_COUNT; ++j) {
          throttle_[j] = sum_[j] = 0.0f;
        }
        return;
      }
    }
  }

  const ControlSettings settings_;
  Command command_{};
  uint32_t command_time_ = 0;
  bool commanded_ = false;
  float steer_[WHEEL_COUNT]{}, throttle_[WHEEL_COUNT]{}, sum_[WHEEL_COUNT]{};
  float blocked_time_[WHEEL_COUNT]{};
  int stalled_wheel_ = -1;
  float stalled_direction_ = 0.0f;
};

/// Pulse for a motor controller [us]: `stop` stands still, `range` more or less is full speed.
/// The controller ignores pulses within `dead_band` of `stop`, so skip those.
inline float drive_pulse(float throttle, float stop, float range, float dead_band)
{
  // So that noise around zero does not make the motor twitch back and forth
  constexpr float SMALLEST = 0.02f;
  if (!(fabsf(throttle) >= SMALLEST)) {
    return stop;
  }
  return stop + copysignf(dead_band, throttle) + throttle * (range - dead_band);
}

/// How full a battery is, and whether to swap it.
class BatteryGauge
{
public:
  /// Voltages [V] when empty and full.
  BatteryGauge(float empty, float full)
  : empty_(empty), full_(full) {}

  void update(float voltage)
  {
    // Smoothed, as the voltage dips whenever the motors pull hard
    voltage_ = started_ ? voltage_ + 0.1f * (voltage - voltage_) : voltage;
    started_ = true;
    const float level = (voltage_ - empty_) / (full_ - empty_);
    level_ = level < 0.0f ? 0.0f : level > 1.0f ? 1.0f : level;
    swap_ = level_ < (swap_ ? 0.3f : 0.2f);
  }

  float voltage() const {return voltage_;}
  float level() const {return level_;}
  bool swap() const {return swap_;}

private:
  const float empty_, full_;
  float voltage_ = 0.0f, level_ = 0.0f;
  bool started_ = false, swap_ = false;
};

}  // namespace anveshika_hardware

#endif  // ANVESHIKA_HARDWARE__WHEEL_CONTROL_HPP_
