// Kinematics of the rover's three drive modes.
//
// differential: wheels stay straight, and the rover turns by skidding
// ackermann:    front and back wheels turn in opposite directions
// omni:         all wheels turn in the same direction, and the body does not rotate
//
// In ackermann and omni, a pure rotation turns the wheels into an X and spins in place.
// Twists are (vx, vy, wz) in the body frame.
#ifndef ANVESHIKA_DRIVE__KINEMATICS_HPP_
#define ANVESHIKA_DRIVE__KINEMATICS_HPP_

#include <array>
#include <optional>
#include <string>

#include <Eigen/Dense>

namespace anveshika_drive
{

enum class Mode { ACKERMANN, OMNI, DIFFERENTIAL };

// Wheel order used throughout
constexpr std::array<const char *, 4> WHEELS{
  "front_left", "back_left", "front_right", "back_right"};

constexpr double STEER_LIMIT = M_PI / 2;
constexpr double STOPPED = 1e-6;

std::optional<Mode> mode_from_name(const std::string & name);
std::string to_name(Mode mode);

/// Wrap to [-pi, pi).
double wrap(double angle);

struct WheelCommands
{
  Eigen::Array4d angles;  // [rad]
  Eigen::Array4d speeds;  // at the ground [m/s]
};

class DriveKinematics
{
public:
  DriveKinematics(
    double wheelbase, double track, double max_ackermann_steer, double skid_factor);

  /// Whether this command means spinning in place with the wheels in an X.
  bool is_spin(Mode mode, const Eigen::Vector3d & twist) const;

  /// Drop whatever part of the twist the mode cannot do.
  Eigen::Vector3d shape(Mode mode, bool spin, const Eigen::Vector3d & twist) const;

  /// Scale the twist down so no wheel is too fast, keeping the path's shape.
  Eigen::Vector3d limit(Mode mode, const Eigen::Vector3d & twist, double max_wheel_speed) const;

  /// Wheel angles and speeds for a twist that shape() allows.
  WheelCommands wheel_commands(
    Mode mode, const Eigen::Vector3d & twist, const Eigen::Array4d & current_angles) const;

  /// The (dx, dy, dyaw) that the wheels' rolling adds up to.
  Eigen::Vector3d body_motion(
    Mode mode, const Eigen::Array4d & angles, const Eigen::Array4d & distances) const;

private:
  using WheelVectors = Eigen::Matrix<double, 4, 2, Eigen::RowMajor>;
  WheelVectors wheel_velocities(const Eigen::Vector3d & twist) const;

  Eigen::Matrix<double, 8, 3> matrix_;  // twist to the x and y velocity of each wheel
  Eigen::Matrix<double, 3, 8> inverse_;
  Eigen::Array4d skid_arm_;
  double min_radius_;
};

/// Advance (x, y, yaw) by a small body-frame motion.
Eigen::Vector3d integrate(const Eigen::Vector3d & pose, const Eigen::Vector3d & motion);

}  // namespace anveshika_drive

#endif  // ANVESHIKA_DRIVE__KINEMATICS_HPP_
