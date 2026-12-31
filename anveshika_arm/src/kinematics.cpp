#include "anveshika_arm/kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <Eigen/Geometry>

#include "urdf/model.h"

namespace anveshika_arm
{

using Eigen::AngleAxisd;
using Eigen::Vector3d;

ArmModel ArmModel::from_urdf(const std::string & text)
{
  urdf::Model rover;
  if (!rover.initString(text)) {
    throw std::runtime_error("The robot description is not valid");
  }
  const auto joint = [&rover](const std::string & name) {
      const auto found = rover.getJoint("arm_" + name + "_joint");
      if (!found) {
        throw std::runtime_error("The robot description has no joint arm_" + name + "_joint");
      }
      return found;
    };
  const auto offset = [&joint](const std::string & name) {
      const auto & p = joint(name)->parent_to_joint_origin_transform.position;
      return Vector3d(p.x, p.y, p.z);
    };
  ArmModel model;
  model.shoulder = offset("base") + offset("shoulder");
  model.upper_arm = offset("elbow").z();
  model.forearm = offset("wrist_roll").z() + offset("wrist_pitch").z();
  model.grasp = offset("grasp").z();
  model.tip = offset("tip").z();
  for (int i = 0; i < JOINT_COUNT; ++i) {
    const auto limits = joint(JOINT_NAMES[i])->limits;
    if (!limits) {
      throw std::runtime_error(std::string("No limits for the joint ") + JOINT_NAMES[i]);
    }
    model.lower[i] = limits->lower;
    model.upper[i] = limits->upper;
  }
  return model;
}

bool ArmModel::within_limits(const Angles & angles) const
{
  return ((angles - lower).array() > -1e-6).all() && ((upper - angles).array() > -1e-6).all();
}

Posture posture(const ArmModel & model, const Angles & angles)
{
  const auto lean = [&angles](double pitch) {
      return (AngleAxisd(angles[BASE], Vector3d::UnitZ()) *
             AngleAxisd(pitch, Vector3d::UnitY())).toRotationMatrix();
    };
  const double upper = angles[SHOULDER];
  const double fore = upper + angles[ELBOW];
  Posture p;
  p.shoulder = model.shoulder;
  p.elbow = p.shoulder + lean(upper).col(2) * model.upper_arm;
  p.wrist = p.elbow + lean(fore).col(2) * model.forearm;
  p.hand = lean(fore) * AngleAxisd(angles[WRIST_ROLL], Vector3d::UnitZ()) *
    AngleAxisd(angles[WRIST_PITCH], Vector3d::UnitY());
  p.grasp = p.wrist + p.approach() * model.grasp;
  p.tip = p.wrist + p.approach() * model.tip;
  return p;
}

std::optional<Angles> reach(
  const ArmModel & model, const Vector3d & grasp, double roll, double pitch)
{
  // Forearm and hand are one stiff part from the elbow to the grasp point. Where that point is,
  // seen along the forearm: x is on the inside of the elbow, y to the left
  const Vector3d part(
    model.grasp * std::sin(pitch) * std::cos(roll), model.grasp * std::sin(pitch) * std::sin(roll),
    model.forearm + model.grasp * std::cos(pitch));
  const Vector3d target = grasp - model.shoulder;
  const double distance = target.head<2>().norm();
  if (distance <= std::abs(part.y())) {
    return std::nullopt;
  }
  Angles angles;
  angles[BASE] = std::atan2(target.y(), target.x()) - std::asin(part.y() / distance);
  // Seen from the side: how far ahead of the shoulder, and how far above
  const double ahead = std::sqrt(distance * distance - part.y() * part.y());
  const double above = target.z();
  const double a = model.upper_arm, b = std::hypot(part.x(), part.z());
  const double cosine = (ahead * ahead + above * above - a * a - b * b) / (2 * a * b);
  if (std::abs(cosine) > 1.0) {
    return std::nullopt;
  }
  // The elbow is always on the upper side, away from the ground
  const double bend = std::acos(cosine);
  angles[SHOULDER] =
    std::atan2(ahead, above) - std::atan2(b * std::sin(bend), a + b * std::cos(bend));
  angles[ELBOW] = bend - std::atan2(part.x(), part.z());
  angles[WRIST_ROLL] = roll;
  angles[WRIST_PITCH] = pitch;
  return angles;
}

std::optional<Angles> reach_ahead(const ArmModel & model, const Vector3d & grasp, double tilt)
{
  // The sample's axis only has to be in the plane of the arm
  return reach_across(model, grasp, Vector3d::UnitZ(), {Hold::TILT, tilt}, 0.0);
}

std::optional<Angles> reach_across(
  const ArmModel & model, const Vector3d & grasp, const Vector3d & axis, const Hold & hold,
  std::optional<double> former_roll)
{
  constexpr double PRECISE = 1e-7;               // [rad]
  constexpr double SPARE = 3 * M_PI / 180;       // [rad], see below
  double roll = former_roll.value_or(0.0);
  double pitch = hold.kind == Hold::PITCH ? hold.angle : 0.0;
  // The roll depends on the forearm's direction, and that on the roll, so go round until they fit
  for (int i = 0; i < 100; ++i) {
    const auto angles = reach(model, grasp, roll, pitch);
    if (!angles) {
      return std::nullopt;
    }
    Angles straight = *angles;
    straight[WRIST_ROLL] = straight[WRIST_PITCH] = 0.0;
    const Vector3d local = posture(model, straight).hand.transpose() * axis;
    // The fingers are alike, so half a turn makes no difference
    double next_roll = std::hypot(local.x(), local.y()) < 1e-6 ? roll :
      std::abs(local.x()) < 1e-9 ? M_PI_2 : std::atan(local.y() / local.x());
    // At the end of its range, rather stay a little beside than go to the other end
    const double other = next_roll - std::copysign(M_PI, next_roll);
    if (former_roll && std::abs(other - *former_roll) < std::abs(next_roll - *former_roll) &&
      std::abs(other) < M_PI_2 + SPARE)
    {
      next_roll = std::copysign(M_PI_2, other);
    }
    double next_pitch = pitch;
    if (hold.kind == Hold::TILT) {
      const double tilt =
        std::atan2(posture(model, *angles).approach().head<2>().norm(),
          posture(model, *angles).approach().z());
      next_pitch = pitch + (hold.angle - tilt) * std::cos(roll);
    }
    const double change = std::max(std::abs(next_roll - roll), std::abs(next_pitch - pitch));
    if (change < PRECISE) {
      return model.within_limits(*angles) ? angles : std::nullopt;
    }
    roll = next_roll;
    pitch = next_pitch;
  }
  return std::nullopt;
}

}  // namespace anveshika_arm
