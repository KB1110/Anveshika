#include "anveshika_drive/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace anveshika_drive
{

std::optional<Mode> mode_from_name(const std::string & name)
{
  for (const Mode mode : {Mode::ACKERMANN, Mode::OMNI, Mode::DIFFERENTIAL}) {
    if (name == to_name(mode)) {
      return mode;
    }
  }
  return std::nullopt;
}

std::string to_name(Mode mode)
{
  switch (mode) {
    case Mode::ACKERMANN: return "ackermann";
    case Mode::OMNI: return "omni";
    default: return "differential";
  }
}

double wrap(double angle)
{
  return angle - 2 * M_PI * std::floor((angle + M_PI) / (2 * M_PI));
}

DriveKinematics::DriveKinematics(
  double wheelbase, double track, double max_ackermann_steer, double skid_factor)
{
  const double x = wheelbase / 2, y = track / 2;
  const Eigen::Array4d px(x, -x, x, -x), py(y, y, -y, -y);
  for (int i = 0; i < 4; ++i) {
    matrix_.row(2 * i) << 1.0, 0.0, -py[i];
    matrix_.row(2 * i + 1) << 0.0, 1.0, px[i];
  }
  inverse_ = (matrix_.transpose() * matrix_).inverse() * matrix_.transpose();  // least squares
  skid_arm_ = py * skid_factor;
  // Tightest ackermann turn: the inner wheels are the first to reach the limit
  min_radius_ = y + x / std::tan(max_ackermann_steer);
}

bool DriveKinematics::is_spin(Mode mode, const Eigen::Vector3d & twist) const
{
  if (mode == Mode::DIFFERENTIAL) {
    return false;
  }
  const double linear = mode == Mode::OMNI ? twist.head<2>().norm() : std::abs(twist.x());
  return linear < STOPPED && std::abs(twist.z()) >= STOPPED;
}

Eigen::Vector3d DriveKinematics::shape(Mode mode, bool spin, const Eigen::Vector3d & twist) const
{
  if (mode == Mode::DIFFERENTIAL) {
    return {twist.x(), 0.0, twist.z()};
  }
  if (spin) {
    return {0.0, 0.0, twist.z()};
  }
  if (mode == Mode::ACKERMANN) {
    const double most = std::abs(twist.x()) / min_radius_;
    return {twist.x(), 0.0, std::clamp(twist.z(), -most, most)};
  }
  return {twist.x(), twist.y(), 0.0};
}

Eigen::Vector3d DriveKinematics::limit(
  Mode mode, const Eigen::Vector3d & twist, double max_wheel_speed) const
{
  const double fastest = mode == Mode::DIFFERENTIAL ?
    (twist.x() - skid_arm_ * twist.z()).abs().maxCoeff() :
    wheel_velocities(twist).rowwise().norm().maxCoeff();
  return fastest > max_wheel_speed ? twist * (max_wheel_speed / fastest) : twist;
}

WheelCommands DriveKinematics::wheel_commands(
  Mode mode, const Eigen::Vector3d & twist, const Eigen::Array4d & current_angles) const
{
  if (mode == Mode::DIFFERENTIAL) {
    return {Eigen::Array4d::Zero(), twist.x() - skid_arm_ * twist.z()};
  }
  if (twist.cwiseAbs().maxCoeff() < STOPPED) {
    return {current_angles, Eigen::Array4d::Zero()};
  }

  const WheelVectors velocities = wheel_velocities(twist);
  Eigen::Array4d speeds = velocities.rowwise().norm();
  Eigen::Array4d forward, backward;
  for (int i = 0; i < 4; ++i) {
    forward[i] = std::atan2(velocities(i, 1), velocities(i, 0));
    // A wheel can also point the opposite way and roll backwards
    backward[i] = wrap(forward[i] + M_PI);
  }

  Eigen::Array4d angles = forward;
  if (std::abs(twist.z()) < STOPPED) {
    // Moving without rotation: treat all wheels alike so they stay parallel. Take the closer
    // of the two directions, and forward if they are equally close
    const auto allowed = [](const Eigen::Array4d & a) {
        return a.abs().maxCoeff() <= STEER_LIMIT + 1e-6;
      };
    const auto change = [&](const Eigen::Array4d & a) {
        return (a - current_angles).abs().maxCoeff();
      };
    if (!allowed(forward) ||
      (allowed(backward) && change(backward) < change(forward) - 1e-3))
    {
      angles = backward;
      speeds = -speeds;
    }
  } else {
    for (int i = 0; i < 4; ++i) {
      if (std::abs(forward[i]) > STEER_LIMIT) {
        angles[i] = backward[i];
        speeds[i] = -speeds[i];
      }
    }
  }
  return {angles.max(-STEER_LIMIT).min(STEER_LIMIT), speeds};
}

Eigen::Vector3d DriveKinematics::body_motion(
  Mode mode, const Eigen::Array4d & angles, const Eigen::Array4d & distances) const
{
  if (mode == Mode::DIFFERENTIAL) {
    const double turn = -(distances * skid_arm_).sum() / skid_arm_.square().sum();
    return {distances.mean(), 0.0, turn};
  }
  Eigen::Matrix<double, 8, 1> vectors;
  for (int i = 0; i < 4; ++i) {
    vectors[2 * i] = distances[i] * std::cos(angles[i]);
    vectors[2 * i + 1] = distances[i] * std::sin(angles[i]);
  }
  return inverse_ * vectors;
}

DriveKinematics::WheelVectors DriveKinematics::wheel_velocities(
  const Eigen::Vector3d & twist) const
{
  const Eigen::Matrix<double, 8, 1> velocities = matrix_ * twist;
  return Eigen::Map<const WheelVectors>(velocities.data());
}

Eigen::Vector3d integrate(const Eigen::Vector3d & pose, const Eigen::Vector3d & motion)
{
  const double mid = pose.z() + motion.z() / 2;
  return {
    pose.x() + motion.x() * std::cos(mid) - motion.y() * std::sin(mid),
    pose.y() + motion.x() * std::sin(mid) + motion.y() * std::cos(mid),
    wrap(pose.z() + motion.z())};
}

}  // namespace anveshika_drive
