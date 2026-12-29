// Slows the rover down so that it stops before ground it must not drive on.
#ifndef ANVESHIKA_DRIVE__SAFETY_STOP_HPP_
#define ANVESHIKA_DRIVE__SAFETY_STOP_HPP_

#include <vector>

#include <Eigen/Geometry>

namespace anveshika_drive
{

struct SafetySettings
{
  double length = 0.70;        // of the rectangle around the wheels [m]
  double width = 0.47;         // [m]
  double margin = 0.25;        // distance to keep from no-go ground [m]
  double linear_accel = 1.0;   // for braking [m/s^2]
  double angular_accel = 3.0;  // [rad/s^2]
  double reaction = 0.2;       // time before the brakes work [s]
};

class SafetyStop
{
public:
  explicit SafetyStop(const SafetySettings & settings = SafetySettings());

  /// The part of a twist (vx, vy, wz), 0 to 1, from which the rover can still stop in time.
  ///
  /// no_go holds the centres of the no-go cells in the body frame. If the rover is
  /// within the margin already, only getting closer is blocked, so it can always leave. Ground
  /// that is already under the rover blocks nothing.
  double allowed(const Eigen::Vector3d & twist, const std::vector<Eigen::Vector2d> & no_go) const;

  /// Cells farther than this from the rover's centre never matter at this speed or below [m].
  double reach(double max_speed) const;

private:
  double clearance(const Eigen::Vector2d & point) const;

  SafetySettings settings_;
  double radius_;  // of the circle around the rectangle
};

}  // namespace anveshika_drive

#endif  // ANVESHIKA_DRIVE__SAFETY_STOP_HPP_
