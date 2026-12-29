#include "anveshika_drive/safety_stop.hpp"

#include <algorithm>
#include <cmath>

#include "anveshika_drive/kinematics.hpp"

namespace anveshika_drive
{

constexpr double STEP = 0.02;  // [m], between the poses that are checked along the path
constexpr double CLOSER = 1e-3;  // [m], smaller changes in distance are ignored
constexpr double LEAST_MARGIN = 0.05;  // [m], see below

SafetyStop::SafetyStop(const SafetySettings & settings)
: settings_(settings), radius_(std::hypot(settings.length, settings.width) / 2)
{
}

double SafetyStop::clearance(const Eigen::Vector2d & point) const
{
  return std::hypot(
    std::max(std::abs(point.x()) - settings_.length / 2, 0.0),
    std::max(std::abs(point.y()) - settings_.width / 2, 0.0));
}

double SafetyStop::reach(double max_speed) const
{
  const double braking = max_speed * max_speed / (2 * settings_.linear_accel);
  return radius_ + settings_.margin + braking + max_speed * settings_.reaction + STEP;
}

double SafetyStop::allowed(
  const Eigen::Vector3d & twist, const std::vector<Eigen::Vector2d> & no_go) const
{
  const double linear = twist.head<2>().norm(), angular = std::abs(twist.z());
  const double fastest = linear + angular * radius_;  // of any point of the rover
  if (fastest < STOPPED || no_go.empty()) {
    return 1.0;
  }

  // Times are for driving at the full twist. Braking from it covers as much path as driving
  // for this long, and from a part k of it, k^2 times that
  const double braking = std::max(
    linear / (2 * settings_.linear_accel), angular / (2 * settings_.angular_accel));
  // Look at least a step ahead, or a slow rover could creep on unnoticed
  const double horizon = std::max(braking + settings_.reaction, STEP / fastest);
  const int steps = static_cast<int>(std::ceil(horizon * fastest / STEP));

  // If the rover is inside the margin already, let it drive along the edge
  double margin = settings_.margin;
  std::vector<double> now;
  for (const Eigen::Vector2d & cell : no_go) {
    now.push_back(clearance(cell));
    if (now.back() > 0.0) {
      margin = std::min(margin, now.back() - CLOSER);
    }
  }
  margin = std::max(margin, std::min(LEAST_MARGIN, settings_.margin));
  double free = horizon;
  for (int i = 1; i <= steps && free == horizon; ++i) {
    const double time = horizon * i / steps;
    const Eigen::Vector3d pose = integrate(Eigen::Vector3d::Zero(), twist * time);
    const Eigen::Rotation2Dd to_rover(-pose.z());
    for (size_t c = 0; c < no_go.size(); ++c) {
      if (now[c] <= 0.0) {
        continue;
      }
      const double then = clearance(to_rover * (no_go[c] - pose.head<2>()));
      if (then < margin && then < now[c] - CLOSER) {
        free = horizon * (i - 1) / steps;
        break;
      }
    }
  }
  if (free == horizon) {
    return 1.0;
  }
  // Solve braking * k^2 + reaction * k = free
  const double r = settings_.reaction;
  const double k = (std::sqrt(r * r + 4 * braking * free) - r) / (2 * braking);
  return std::clamp(k, 0.0, 1.0);
}

}  // namespace anveshika_drive
