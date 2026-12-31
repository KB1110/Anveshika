#ifndef ANVESHIKA_ARM__PLANNER_HPP_
#define ANVESHIKA_ARM__PLANNER_HPP_

#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "anveshika_arm/kinematics.hpp"

namespace anveshika_arm
{

struct Cylinder
{
  Eigen::Vector3d centre;
  Eigen::Vector3d axis;  // unit length
  double radius;
  double length;
};

/// The rover's parts that the arm must not touch, in base_link.
using Boxes = std::vector<Eigen::AlignedBox3d>;

struct PlannerSettings
{
  Angles stowed = Angles::Zero();
  double claw_open = 0.35;      // [rad]
  double claw_closed = -0.2;    // [rad], beyond the sample's surface, so that it presses
  double claw_time = 1.0;       // [s], to open or close
  double joint_speed = 0.8;     // [rad/s]
  double hand_speed = 0.1;      // [m/s], near the sample
  double approach = 0.10;       // [m], the straight way to the sample
  double lift = 0.12;           // [m]
  double drop_height = 0.04;    // [m], above the container's rim
  double clearance = 0.01;      // [m], to everything
};

/// One part of a motion: the joints go along the path while the claw goes to its angle.
struct Step
{
  std::string stage;
  std::vector<Angles> path;
  double claw;
  double duration;  // [s]

  /// The joints' angles at a time since the start. Starts and ends smoothly.
  Angles at(double time) const;
};
using Motion = std::vector<Step>;

/// What the claw holds, relative to the hand.
struct Held
{
  Cylinder sample;  // in the hand's frame, from the grasp point
  double tilt;      // of the hand when it was picked up
};

struct PickPlan
{
  Motion motion;  // ends stowed, with the sample
  Held held;
};

/// Plans motions that keep the arm away from the rover and the ground. All positions are in
/// base_link, which should be about level.
class Planner
{
public:
  Planner(const ArmModel & model, const Boxes & rover, const PlannerSettings & settings);

  const Angles & stowed() const {return settings_.stowed;}
  const ArmModel & model() const {return model_;}

  /// Whether the arm and what it holds keep away from the rover, wherever the ground is.
  bool is_clear(const Angles & angles, const std::optional<Held> & held, double claw) const;

  /// Empty if the sample cannot be reached.
  std::optional<PickPlan> pick(const Angles & from, const Cylinder & sample) const;

  /// Drops what the claw holds into a container and stows the arm. rim is the middle of its
  /// opening.
  std::optional<Motion> place(
    const Angles & from, const std::optional<Held> & held, const Eigen::Vector3d & rim,
    double diameter, double height) const;

  std::optional<Motion> stow(const Angles & from, const std::optional<Held> & held) const;

private:
  struct Surroundings
  {
    double ground;                     // [m], height
    Boxes boxes;
    const Held * held = nullptr;
    double claw = 0.0;
  };

  bool is_clear(const Angles & angles, const Surroundings & around) const;
  bool is_clear(const std::vector<Angles> & path, const Surroundings & around) const;
  /// Straight in the joints' angles, or by way of a raised arm if something is in between.
  std::optional<std::vector<Step>> move(
    const std::string & stage, const Angles & from, const Angles & to, double claw,
    const Surroundings & around) const;
  /// In a straight line with the claw, holding the hand the same and across the sample.
  std::optional<std::vector<Angles>> straight(
    const Eigen::Vector3d & from, const Eigen::Vector3d & to, const Eigen::Vector3d & axis,
    const Hold & hold, double former_roll) const;
  Step step(
    const std::string & stage, std::vector<Angles> path, double claw, double distance) const;

  ArmModel model_;
  Boxes rover_;
  PlannerSettings settings_;
};

}  // namespace anveshika_arm

#endif  // ANVESHIKA_ARM__PLANNER_HPP_
