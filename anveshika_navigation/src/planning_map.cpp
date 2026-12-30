#include "anveshika_navigation/planning_map.hpp"

#include <algorithm>
#include <cmath>

namespace anveshika_navigation
{

constexpr double BORDER = 2.0;  // [m], ground to keep around the goal

PlanningMap::PlanningMap(const CostGrid & grid, const Eigen::Vector2d & goal)
: grid_(grid)
{
  const double resolution = grid.resolution;
  const Eigen::Array2d low = (goal - grid.origin).array() - BORDER;
  const Eigen::Array2d high = low + 2 * BORDER;
  const int left = std::max(0, static_cast<int>(std::ceil(-low.x() / resolution)));
  const int bottom = std::max(0, static_cast<int>(std::ceil(-low.y() / resolution)));
  grid_.width = left + std::max(grid.width, static_cast<int>(std::ceil(high.x() / resolution)));
  grid_.height =
    bottom + std::max(grid.height, static_cast<int>(std::ceil(high.y() / resolution)));
  grid_.origin -= Eigen::Vector2d(left, bottom) * resolution;
  grid_.cost.assign(grid_.width * grid_.height, UNKNOWN);
  for (int row = 0; row < grid.height; ++row) {
    std::copy_n(
      grid.cost.begin() + row * grid.width, grid.width,
      grid_.cost.begin() + (row + bottom) * grid_.width + left);
  }
  if (!grid.gradient.empty()) {
    grid_.gradient.assign(grid_.cost.size(), Eigen::Vector2f::Constant(NAN));
    for (int row = 0; row < grid.height; ++row) {
      std::copy_n(
        grid.gradient.begin() + row * grid.width, grid.width,
        grid_.gradient.begin() + (row + bottom) * grid_.width + left);
    }
  }

  distance_.assign(grid_.cost.size(), MAX_DISTANCE);
  const int reach = static_cast<int>(MAX_DISTANCE / resolution);
  for (int y = 0; y < grid_.height; ++y) {
    for (int x = 0; x < grid_.width; ++x) {
      if (grid_.cost[y * grid_.width + x] < NO_GO) {
        continue;
      }
      for (int ny = std::max(0, y - reach); ny <= std::min(grid_.height - 1, y + reach); ++ny) {
        for (int nx = std::max(0, x - reach); nx <= std::min(grid_.width - 1, x + reach); ++nx) {
          const int squared = (nx - x) * (nx - x) + (ny - y) * (ny - y);
          float & distance = distance_[ny * grid_.width + nx];
          distance = std::min(distance, static_cast<float>(resolution * std::sqrt(squared)));
        }
      }
    }
  }
}

bool PlanningMap::inside(const Eigen::Vector2d & place) const
{
  const Eigen::Vector2d offset = (place - grid_.origin) / grid_.resolution;
  return offset.x() >= 0 && offset.x() < grid_.width && offset.y() >= 0 &&
         offset.y() < grid_.height;
}

int PlanningMap::cell(const Eigen::Vector2d & place) const
{
  const Eigen::Vector2i cell = ((place - grid_.origin) / grid_.resolution).cast<int>();
  return cell.y() * grid_.width + cell.x();
}

Eigen::Vector2d PlanningMap::middle(int cell) const
{
  return grid_.origin +
         Eigen::Vector2d(cell % grid_.width + 0.5, cell / grid_.width + 0.5) * grid_.resolution;
}

int8_t PlanningMap::cost(const Eigen::Vector2d & place) const
{
  return inside(place) ? grid_.cost[cell(place)] : UNKNOWN;
}

Eigen::Vector2d PlanningMap::gradient(const Eigen::Vector2d & place) const
{
  if (grid_.gradient.empty() || !inside(place)) {
    return Eigen::Vector2d::Zero();
  }
  const Eigen::Vector2f & gradient = grid_.gradient[cell(place)];
  if (!gradient.allFinite()) {
    return Eigen::Vector2d::Zero();
  }
  return gradient.cast<double>();
}

std::vector<Eigen::Vector2d> PlanningMap::no_go_around(
  const Eigen::Vector2d & place, double distance) const
{
  std::vector<Eigen::Vector2d> cells;
  for (int cell = 0; cell < grid_.width * grid_.height; ++cell) {
    if (grid_.cost[cell] >= NO_GO && (middle(cell) - place).norm() < distance) {
      cells.push_back(middle(cell));
    }
  }
  return cells;
}

double PlanningMap::distance(const Eigen::Vector2d & place) const
{
  // Between the middles of the four cells around the place
  const Eigen::Vector2d offset =
    (place - grid_.origin) / grid_.resolution - Eigen::Vector2d(0.5, 0.5);
  const int x = static_cast<int>(std::floor(offset.x()));
  const int y = static_cast<int>(std::floor(offset.y()));
  if (x < 0 || x + 1 >= grid_.width || y < 0 || y + 1 >= grid_.height) {
    return MAX_DISTANCE;
  }
  const double fx = offset.x() - x, fy = offset.y() - y;
  const float * row = &distance_[y * grid_.width + x];
  const float * next = row + grid_.width;
  return (1 - fy) * ((1 - fx) * row[0] + fx * row[1]) + fy * ((1 - fx) * next[0] + fx * next[1]);
}

}  // namespace anveshika_navigation
