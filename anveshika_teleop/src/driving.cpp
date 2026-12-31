#include "anveshika_teleop/driving.hpp"

#include <algorithm>
#include <cmath>

namespace anveshika_teleop
{

namespace
{
constexpr int STEER_STEP = 5;     // [deg]
constexpr int SPEED_STEP = 2;     // [cm/s]
constexpr double CRAWL = 1e-4;    // [m/s]
}  // namespace

bool Driving::press(char key)
{
  switch (key) {
    case 'w': motion_ = Motion::FORWARD; break;
    case 'a': motion_ = Motion::LEFT; break;
    case 's': motion_ = Motion::REVERSE; break;
    case 'd': motion_ = Motion::RIGHT; break;
    case 'q': motion_ = Motion::SPIN_LEFT; break;
    case 'e': motion_ = Motion::SPIN_RIGHT; break;
    case 'x': stop(); break;
    case 'i':
      speed_ = std::min<int>(speed_ + SPEED_STEP, std::lround(100 * rover_.max_wheel_speed));
      break;
    case 'k': speed_ = std::max(speed_ - SPEED_STEP, SPEED_STEP); break;
    case 'j': steer_by(STEER_STEP); break;
    case 'l': steer_by(-STEER_STEP); break;
    case 'b': set_mode(Mode::ACKERMANN); break;
    case 'n': set_mode(Mode::OMNI); break;
    case 'm': set_mode(Mode::DIFFERENTIAL); break;
    default: return false;
  }
  return true;
}

void Driving::set_mode(Mode mode)
{
  mode_ = mode;
  steer_ = 0;
  stop();
}

int Driving::max_steer() const
{
  switch (mode_) {
    case Mode::ACKERMANN: return std::lround(rover_.max_ackermann_steer);
    case Mode::OMNI: return 90;
    default: return 0;
  }
}

void Driving::steer_by(int change)
{
  if (mode_ == Mode::DIFFERENTIAL) {
    return;  // the wheels stay straight
  }
  // Left and right are forward with the wheels turned all the way, so go on from there
  if (motion_ == Motion::LEFT || motion_ == Motion::RIGHT) {
    steer_ = motion_ == Motion::LEFT ? max_steer() : -max_steer();
    motion_ = Motion::FORWARD;
  }
  steer_ = std::clamp(steer_ + change, -max_steer(), max_steer());
}

Eigen::Vector3d Driving::twist() const
{
  const double x = rover_.wheelbase / 2, y = rover_.track / 2;
  const double skid_arm = y * rover_.skid_factor;
  if (motion_ == Motion::SPIN_LEFT || motion_ == Motion::SPIN_RIGHT) {
    const double turn = speed() / (mode_ == Mode::DIFFERENTIAL ? skid_arm : std::hypot(x, y));
    return {0.0, 0.0, motion_ == Motion::SPIN_LEFT ? turn : -turn};
  }

  const double speed = !moves() ? CRAWL :
    motion_ == Motion::REVERSE ? -this->speed() : this->speed();
  const int side = motion_ == Motion::LEFT ? 1 : motion_ == Motion::RIGHT ? -1 : 0;
  const double angle = (side ? side * max_steer() : steer_) * M_PI / 180;
  switch (mode_) {
    case Mode::ACKERMANN: {
        // The inner front wheel is at this angle
        const double slope = std::tan(angle);
        return {speed, 0.0, speed * slope / (x + y * std::abs(slope))};
      }
    case Mode::OMNI:
      return {speed * std::cos(angle), speed * std::sin(angle), 0.0};
    default:
      // Left and right turn around the wheels of that side
      return {speed, 0.0, side * speed / skid_arm};
  }
}

std::string Driving::describe() const
{
  switch (motion_) {
    case Motion::FORWARD: return "forward";
    case Motion::LEFT: return "left";
    case Motion::RIGHT: return "right";
    case Motion::REVERSE: return "reverse";
    case Motion::SPIN_LEFT: return "turning left in place";
    case Motion::SPIN_RIGHT: return "turning right in place";
    default: return "stopped";
  }
}

}  // namespace anveshika_teleop
