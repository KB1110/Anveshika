// Hybrid A*: finds a cheap path that the rover can drive in ackermann mode.
//
// The search is over position and heading. From each pose it tries arcs forwards and
// backwards, and spinning in place. Backwards only over ground that has been seen, because
// the camera looks forwards.
#ifndef ANVESHIKA_NAVIGATION__HYBRID_ASTAR_HPP_
#define ANVESHIKA_NAVIGATION__HYBRID_ASTAR_HPP_

#include <array>
#include <optional>
#include <vector>

#include <Eigen/Core>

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
  double comfort = 0.30;        // beyond the margin, where being close still costs extra [m]
  double turning_radius = 0.6;  // [m]
  double terrain_weight = 6.0;  // extra cost per metre of the hardest ground that is allowed
  double unknown_cost = 15.0;   // assumed terrain cost where nothing was seen, 0 to 99
  double unknown_reach = 1.0;   // unseen ground this close to no-go ground costs more [m]
  double reverse_factor = 2.0;  // driving backwards costs this much more
  double spin_cost = 0.4;       // per radian
  double switch_cost = 0.5;     // for changing between forwards, backwards and spinning
  double goal_tolerance = 0.15;  // [m]
  int max_expansions = 200000;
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
  std::vector<float> cost_to_go(
    const PlanningMap & map, const Eigen::Vector2d & goal, const Eigen::Vector2d & start) const;
  std::vector<PathPoint> spin(
    const PlanningMap & map, const Pose & from, double yaw, double least_clearance) const;
  std::array<Eigen::Vector2d, 3> circles(const Pose & pose) const;

  PlannerSettings settings_;
  // The rectangle is covered by three circles along its length
  double circle_radius_, circle_spacing_;
};

}  // namespace anveshika_navigation

#endif  // ANVESHIKA_NAVIGATION__HYBRID_ASTAR_HPP_
