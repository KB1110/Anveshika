// Hybrid A*: finds a cheap path that the rover can drive in ackermann mode.
//
// The search is over position and heading. From each pose it tries arcs forwards and
// backwards, and spinning in place. Backwards only over ground that has been seen, because
// the camera looks forwards. Side slopes cost more than climbs, because the rover is narrower
// than it is long and slides or tips sideways first.
#ifndef ANVESHIKA_NAVIGATION__HYBRID_ASTAR_HPP_
#define ANVESHIKA_NAVIGATION__HYBRID_ASTAR_HPP_

#include <array>
#include <optional>
#include <vector>

#include <Eigen/Core>

#include "anveshika_drive/safety_stop.hpp"
#include "anveshika_navigation/planning_map.hpp"

namespace anveshika_navigation
{

struct Pose
{
  Eigen::Vector2d position = Eigen::Vector2d::Zero();
  double yaw = 0.0;
};

enum class Motion { FORWARD, REVERSE, SPIN };

struct PathPoint
{
  Pose pose;
  Motion motion;  // that leads to this pose
};

struct Path
{
  std::vector<PathPoint> points;  // the first is the start
  double cost = 0.0;
};

/// Costs are in metres of easy driving forwards.
struct PlannerSettings
{
  double length = 0.70;         // of the rectangle around the wheels [m]
  double width = 0.47;          // [m]
  double margin = 0.30;         // distance to keep from no-go ground [m]
  double safety_margin = 0.25;  // of the drive node's safety stop [m]
  double comfort = 0.30;        // beyond the margin, where being close still costs extra [m]
  double turning_radius = 0.6;  // [m]
  double terrain_weight = 6.0;  // extra cost per metre of the hardest ground that is allowed
  double unknown_cost = 15.0;   // assumed terrain cost where nothing was seen, 0 to 99
  double unknown_reach = 1.0;   // unseen ground this close to no-go ground costs more [m]
  double free_side_slope = 10.0;  // [deg], costs nothing extra
  double max_side_slope = 25.0;   // [deg], not allowed beyond this
  double max_climb = 40.0;        // [deg], uphill in the direction of driving
  double reverse_factor = 2.0;  // driving backwards costs this much more
  double spin_cost = 0.4;       // per radian
  double switch_cost = 0.5;     // for changing between forwards, backwards and spinning
  double goal_tolerance = 0.15;  // [m]
  int max_expansions = 60000;  // about 0.5 s
};

double wrap(double angle);

class HybridAStar
{
public:
  explicit HybridAStar(const PlannerSettings & settings = PlannerSettings());

  /// The path to the goal, ending with a spin to its heading if there is room for that.
  /// Continuing with the current motion saves the cost of a switch.
  std::optional<Path> plan(
    const PlanningMap & map, const Pose & start, const Pose & goal,
    std::optional<Motion> current = std::nullopt) const;

  void set_max_climb(double degrees) {settings_.max_climb = degrees;}

  /// How steep the ground under the rover is if a motion goes uphill on it, also at a slant
  /// [deg]. Zero or less if it goes along the slope or down.
  double climb(const PlanningMap & map, const Pose & pose, Motion motion) const;

  /// Cost of a path on this map, or infinity if it comes too close to no-go ground.
  double cost(const PlanningMap & map, const std::vector<PathPoint> & points) const;

  /// The place nearest to the goal, within a distance, that is far enough from no-go ground.
  std::optional<Eigen::Vector2d> nearest_free(
    const PlanningMap & map, const Eigen::Vector2d & goal, double distance) const;

private:
  /// Distance between the rover's rectangle and no-go ground; negative on it.
  double clearance(const PlanningMap & map, const Pose & pose) const;
  /// Cost of moving to a pose from a neighbouring one.
  double step_cost(
    const PlanningMap & map, const Pose & from, const Pose & to, Motion motion,
    double clearance) const;
  double ground_factor(const PlanningMap & map, const Eigen::Vector2d & place) const;
  double closeness(double clearance) const;
  /// Average rise per metre under the rover, along the map's x and y.
  Eigen::Vector2d gradient(const PlanningMap & map, const Pose & pose) const;
  /// How much the ground leans to the rover's side [rad].
  double side_slope(const PlanningMap & map, const Pose & pose) const;
  /// Whether the ground allows a motion into a pose: not too steep to the side or uphill.
  bool allowed(
    const PlanningMap & map, const Pose & pose, Motion motion, double max_side_slope,
    double max_climb) const;
  /// Whether the safety stop would let the rover drive on like this from a pose.
  bool lets_go(
    const std::vector<Eigen::Vector2d> & no_go, const Pose & from, Motion motion,
    double curvature) const;
  double side_factor(double side_slope) const;
  std::vector<float> cost_to_go(
    const PlanningMap & map, const Eigen::Vector2d & goal, const Eigen::Vector2d & start) const;
  std::vector<PathPoint> spin(
    const PlanningMap & map, const Pose & from, double yaw, double least_clearance) const;
  std::array<Eigen::Vector2d, 3> circles(const Pose & pose) const;

  PlannerSettings settings_;
  // The rectangle is covered by three circles along its length
  double circle_radius_, circle_spacing_;
  anveshika_drive::SafetyStop safety_stop_;
};

}  // namespace anveshika_navigation

#endif  // ANVESHIKA_NAVIGATION__HYBRID_ASTAR_HPP_
