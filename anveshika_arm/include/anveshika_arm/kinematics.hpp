#ifndef ANVESHIKA_ARM__KINEMATICS_HPP_
#define ANVESHIKA_ARM__KINEMATICS_HPP_

#include <optional>
#include <string>

#include <Eigen/Core>

namespace anveshika_arm
{

enum Joint {BASE, SHOULDER, ELBOW, WRIST_ROLL, WRIST_PITCH, JOINT_COUNT};
constexpr const char * JOINT_NAMES[JOINT_COUNT] =
{"base", "shoulder", "elbow", "wrist_roll", "wrist_pitch"};

/// [rad]. All 0 points the arm straight up; positive pitch angles lean it forward.
using Angles = Eigen::Matrix<double, JOINT_COUNT, 1>;

/// Lengths in [m], positions in the rover's base_link frame.
struct ArmModel
{
  Eigen::Vector3d shoulder{0.09, 0.0, 0.21};  // above the base joint
  double upper_arm = 0.30;                    // shoulder to elbow
  double forearm = 0.30;                      // elbow to the wrist's pitch joint
  double grasp = 0.13;                        // wrist to the middle of what the claw holds
  double tip = 0.15;                          // wrist to fingertips
  Angles lower = Angles::Constant(-1.57);
  Angles upper = Angles::Constant(1.57);

  /// Read it from the rover's description. Throws std::runtime_error if the arm is not there.
  static ArmModel from_urdf(const std::string & urdf);

  bool within_limits(const Angles & angles) const;
};

/// Where the parts of the arm are.
struct Posture
{
  Eigen::Vector3d shoulder, elbow, wrist, grasp, tip;
  Eigen::Matrix3d hand;  // columns: across the fingers' height, the way they close, forward

  Eigen::Vector3d closing() const {return hand.col(1);}
  Eigen::Vector3d approach() const {return hand.col(2);}
};

Posture posture(const ArmModel & model, const Angles & angles);

/// Joint angles that hold the claw around a point with these angles of the wrist. Empty if out of
/// reach.
std::optional<Angles> reach(
  const ArmModel & model, const Eigen::Vector3d & grasp, double roll, double pitch);

/// How to hold the hand. The wrist cannot do everything, as it rolls before it bends.
struct Hold
{
  enum Kind
  {
    TILT,   // keep the angle between the hand and straight up: 90 deg is level, 180 deg down
    PITCH,  // keep the wrist's pitch joint
  } kind;
  double angle;  // [rad]
};

/// Joint angles that hold the claw around a point of a sample, with fingers that close across the
/// sample's axis. The wrist's roll stays near a former one, if there is one. Empty if out of
/// reach.
std::optional<Angles> reach_across(
  const ArmModel & model, const Eigen::Vector3d & grasp, const Eigen::Vector3d & axis,
  const Hold & hold, std::optional<double> former_roll = std::nullopt);

/// The same with a hand that points straight ahead of the base, so the fingers close sideways.
std::optional<Angles> reach_ahead(
  const ArmModel & model, const Eigen::Vector3d & grasp, double tilt);

}  // namespace anveshika_arm

#endif  // ANVESHIKA_ARM__KINEMATICS_HPP_
