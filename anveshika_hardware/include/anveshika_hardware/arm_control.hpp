// What the STM32 decides for the arm: which angle to tell each servo. No hardware access, so that
// it can be tested on a computer. Used by the firmware, so plain C++ only.
#ifndef ANVESHIKA_HARDWARE__ARM_CONTROL_HPP_
#define ANVESHIKA_HARDWARE__ARM_CONTROL_HPP_

#include <math.h>
#include <stdint.h>

#include "anveshika_hardware/protocol.hpp"

namespace anveshika_hardware
{

/// The values for this rover, in the order of protocol.hpp.
struct ArmSettings
{
  // As in arm.xacro [rad]
  float lower[ARM_COUNT] = {-1.5708f, -1.2217f, 0.0f, -1.5708f, -1.5708f, -0.2618f};
  float upper[ARM_COUNT] = {1.5708f, 1.9199f, 2.8798f, 1.5708f, 1.5708f, 0.6981f};
  // The Jetson plans slower motions than this. It only matters when a command jumps, as after
  // the Jetson's program has started again [rad/s]
  float speed = 1.5f;
  uint32_t command_timeout = 250;  // hold still if no command arrives for this long [ms]
};

/// Leads the servos to the angles that the Jetson commands. They get no pulses before the first
/// command, as nobody knows where the arm is. Without commands the arm stays where it is, so that
/// it neither falls nor drops its sample.
class ArmControl
{
public:
  explicit ArmControl(const ArmSettings & settings)
  : settings_(settings) {}

  void on_command(const ArmCommand & command, uint32_t now)
  {
    for (int i = 0; i < ARM_COUNT; ++i) {
      if (!isfinite(command.angle[i])) {
        return;
      }
    }
    for (int i = 0; i < ARM_COUNT; ++i) {
      const float angle = command.angle[i];
      target_[i] = angle < settings_.lower[i] ? settings_.lower[i] :
        angle > settings_.upper[i] ? settings_.upper[i] : angle;
      if (!started_) {
        angle_[i] = target_[i];
      }
    }
    command_time_ = now;
    started_ = commanded_ = true;
  }

  /// Advance by dt [s] at a time [ms].
  void step(float dt, uint32_t now)
  {
    if (commanded_ && now - command_time_ > settings_.command_timeout) {
      commanded_ = false;
    }
    if (!commanded_) {
      return;
    }
    const float most = settings_.speed * dt;
    for (int i = 0; i < ARM_COUNT; ++i) {
      const float left = target_[i] - angle_[i];
      angle_[i] += left > most ? most : left < -most ? -most : left;
    }
  }

  /// Whether the servos get pulses.
  bool started() const {return started_;}
  const float (& angle() const)[ARM_COUNT] {return angle_;}
  uint8_t flags() const {return started_ ? 0 : State::ARM_OFF;}

private:
  const ArmSettings settings_;
  float target_[ARM_COUNT]{}, angle_[ARM_COUNT]{};
  uint32_t command_time_ = 0;
  bool started_ = false, commanded_ = false;
};

/// Pulse for a servo [us], from where it is at an angle of 0 and how much it changes per radian.
inline float servo_pulse(float angle, float zero, float scale, float least, float most)
{
  const float pulse = zero + scale * angle;
  return pulse < least ? least : pulse > most ? most : pulse;
}

}  // namespace anveshika_hardware

#endif  // ANVESHIKA_HARDWARE__ARM_CONTROL_HPP_
