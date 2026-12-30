// The terrain cost map, prepared for planning.
#ifndef ANVESHIKA_NAVIGATION__PLANNING_MAP_HPP_
#define ANVESHIKA_NAVIGATION__PLANNING_MAP_HPP_

#include <cstdint>
#include <vector>

#include <Eigen/Core>

namespace anveshika_navigation
{

/// Costs as on terrain/cost: 0 (easy) to 99, 100 for no-go, and -1 for unknown.
struct CostGrid
{
  double resolution = 0.1;                             // [m]
  Eigen::Vector2d origin = Eigen::Vector2d::Zero();    // corner of the first cell
  int width = 0;                                       // cells along x
  int height = 0;                                      // cells along y
  std::vector<int8_t> cost;                            // row by row
  // Rise per metre along x and y for each cell, NaN where unknown. Empty if all is unknown
  std::vector<Eigen::Vector2f> gradient;
};

constexpr int8_t NO_GO = 100;
constexpr int8_t UNKNOWN = -1;

class PlanningMap
{
public:
  /// Copies the grid, extended with unknown ground so that the goal is inside.
  PlanningMap(const CostGrid & grid, const Eigen::Vector2d & goal);

  /// Cost at a place. Outside the map it is unknown.
  int8_t cost(const Eigen::Vector2d & place) const;

  /// Rise per metre along x and y; zero where it is unknown.
  Eigen::Vector2d gradient(const Eigen::Vector2d & place) const;

  /// Distance to the nearest no-go ground, or MAX_DISTANCE if that is farther [m].
  double distance(const Eigen::Vector2d & place) const;

  /// The middles of the no-go cells within a distance of a place.
  std::vector<Eigen::Vector2d> no_go_around(const Eigen::Vector2d & place, double distance) const;

  int width() const {return grid_.width;}
  int height() const {return grid_.height;}
  double resolution() const {return grid_.resolution;}
  bool inside(const Eigen::Vector2d & place) const;
  int cell(const Eigen::Vector2d & place) const;
  Eigen::Vector2d middle(int cell) const;

  static constexpr double MAX_DISTANCE = 1.2;

private:
  CostGrid grid_;
  std::vector<float> distance_;
};

}  // namespace anveshika_navigation

#endif  // ANVESHIKA_NAVIGATION__PLANNING_MAP_HPP_
