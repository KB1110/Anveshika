#include "anveshika_terrain/terrain_grid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace anveshika_terrain
{

constexpr double NONE = std::numeric_limits<double>::quiet_NaN();
constexpr double FAR = std::numeric_limits<double>::infinity();
constexpr double APPROACH = 0.6;  // [m], how far in front of hidden ground to look for its level
constexpr double DEGREE = M_PI / 180;

TerrainGrid::TerrainGrid(const TerrainSettings & settings)
: settings_(settings),
  width_(static_cast<int>(std::lround(settings.size / settings.resolution))),
  slope_disc_(disc(settings.slope_radius)),
  detail_disc_(disc(settings.detail_radius)),
  wall_disc_(disc(settings.wall_distance)),
  height_(width_ * width_, NONE),
  ray_(width_ * width_, FAR),
  drop_from_(width_ * width_, NONE)
{
}

std::vector<TerrainGrid::Offset> TerrainGrid::disc(double radius) const
{
  const double cells = radius / settings_.resolution + 1e-6;
  const int n = static_cast<int>(cells);
  std::vector<Offset> offsets;
  for (int y = -n; y <= n; ++y) {
    for (int x = -n; x <= n; ++x) {
      if (x * x + y * y <= cells * cells) {
        offsets.push_back({x, y});
      }
    }
  }
  return offsets;
}

template<typename Visit>
void TerrainGrid::around(int cell, const std::vector<Offset> & offsets, Visit visit) const
{
  const int x = cell % width_, y = cell / width_;
  for (const Offset & offset : offsets) {
    const int nx = x + offset.x, ny = y + offset.y;
    if (nx >= 0 && nx < width_ && ny >= 0 && ny < width_) {
      visit(ny * width_ + nx, offset);
    }
  }
}

std::optional<int> TerrainGrid::cell_at(double x, double y) const
{
  const double column = std::floor(x / settings_.resolution) - corner_.x();
  const double row = std::floor(y / settings_.resolution) - corner_.y();
  if (!(column >= 0 && column < width_ && row >= 0 && row < width_)) {
    return std::nullopt;
  }
  return static_cast<int>(row) * width_ + static_cast<int>(column);
}

Eigen::Vector3d TerrainGrid::surface(int cell) const
{
  const Eigen::Vector2d middle =
    origin() + Eigen::Vector2d(cell % width_ + 0.5, cell / width_ + 0.5) * settings_.resolution;
  return {middle.x(), middle.y(), std::isnan(height_[cell]) ? ray_[cell] : height_[cell]};
}

bool TerrainGrid::is_drop(int cell) const
{
  return std::isnan(height_[cell]) && !std::isnan(drop_from_[cell]);
}

void TerrainGrid::move_to(double x, double y)
{
  const Eigen::Vector2i corner(
    static_cast<int>(std::floor(x / settings_.resolution)) - width_ / 2,
    static_cast<int>(std::floor(y / settings_.resolution)) - width_ / 2);
  const Eigen::Vector2i shift = corner - corner_;
  if (shift.isZero()) {
    return;
  }
  corner_ = corner;
  const int first = std::max(0, -shift.x()), last = std::min(width_, width_ - shift.x());
  for (auto [values, empty] : {
      std::pair(&height_, NONE), std::pair(&ray_, FAR), std::pair(&drop_from_, NONE)})
  {
    std::vector<double> moved(values->size(), empty);
    for (int row = 0; row < width_ && first < last; ++row) {
      const int old_row = row + shift.y();
      if (old_row >= 0 && old_row < width_) {
        const auto source = values->begin() + old_row * width_ + shift.x();
        std::copy(source + first, source + last, moved.begin() + row * width_ + first);
      }
    }
    values->swap(moved);
  }
}

void TerrainGrid::add_standing_ground(const std::vector<Eigen::Vector3d> & points)
{
  for (const Eigen::Vector3d & point : points) {
    const auto cell = cell_at(point.x(), point.y());
    if (cell && std::isnan(height_[*cell])) {
      height_[*cell] = point.z();
    }
  }
}

void TerrainGrid::add_image(const DepthImage & image)
{
  add_heights(image);
  add_rays(image);
}

void TerrainGrid::add_heights(const DepthImage & image)
{
  std::vector<double> total(height_.size(), 0.0);
  std::vector<int> count(height_.size(), 0);
  for (size_t i = 0; i < image.points.size(); ++i) {
    const Eigen::Vector3d & point = image.points[i];
    if (!image.hit[i] || !point.allFinite()) {
      continue;
    }
    if (const auto cell = cell_at(point.x(), point.y())) {
      total[*cell] += point.z();
      ++count[*cell];
    }
  }
  for (size_t cell = 0; cell < height_.size(); ++cell) {
    if (count[cell] > 0) {
      const double seen = total[cell] / count[cell];
      double & height = height_[cell];
      height = std::isnan(height) ? seen : height + settings_.smoothing * (seen - height);
    }
  }
}

void TerrainGrid::add_rays(const DepthImage & image)
{
  const double step = 0.5 * settings_.resolution;
  std::vector<int> passed;
  std::vector<std::pair<int, double>> drops;
  std::vector<double> farthest(image.columns, 0.0);  // that the rows below reached

  // Update the cells between the ground that one row sees and the next row's
  for (int row = image.rows - 1; row >= 0; --row) {
    for (int column = 0; column < image.columns; ++column) {
      const Eigen::Vector3d & point = image.points[row * image.columns + column];
      if (!point.allFinite()) {
        continue;
      }
      const Eigen::Vector3d offset = point - image.camera;
      const double reach = offset.head<2>().norm();
      const double before = farthest[column];
      farthest[column] = std::max(before, reach);
      // Rays going up say nothing useful about the ground
      if (before <= 0 || offset.z() >= 0 || reach - before <= settings_.resolution) {
        continue;
      }

      const double ground = lowest_ground_before(
        image.camera, offset.head<2>() / reach, before);
      const bool drop = std::isfinite(ground) && ground - point.z() > settings_.min_drop;
      const int steps = static_cast<int>((reach - before) / step);
      for (int i = 0; i < steps; ++i) {
        const Eigen::Vector3d over = image.camera + (before + i * step) / reach * offset;
        const auto cell = cell_at(over.x(), over.y());
        if (!cell) {
          continue;
        }
        ray_[*cell] = std::min(ray_[*cell], over.z());
        passed.push_back(*cell);
        if (drop) {
          drops.emplace_back(*cell, ground);
        }
      }
    }
  }

  // The newest image decides, and in it one ray that shows a drop is enough
  for (const int cell : passed) {
    drop_from_[cell] = NONE;
  }
  for (const auto & [cell, ground] : drops) {
    drop_from_[cell] = ground;
  }
}

double TerrainGrid::lowest_ground_before(
  const Eigen::Vector3d & camera, const Eigen::Vector2d & direction, double reach) const
{
  double lowest = FAR;
  const int steps = static_cast<int>(std::ceil(APPROACH / settings_.resolution - 1e-6));
  for (int i = 0; i < steps; ++i) {
    const Eigen::Vector2d place =
      camera.head<2>() + (reach - i * settings_.resolution) * direction;
    const auto cell = cell_at(place.x(), place.y());
    if (cell && !std::isnan(height_[*cell])) {
      lowest = std::min(lowest, height_[*cell]);
    }
  }
  return lowest;
}

Eigen::Vector2d TerrainGrid::gradient(int cell, const std::vector<Offset> & disc) const
{
  if (std::isnan(height_[cell])) {
    return {NONE, NONE};
  }
  int count = 0;
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  Eigen::Matrix3d squares = Eigen::Matrix3d::Zero();
  around(
    cell, disc, [&](int near, const Offset & offset) {
      if (!std::isnan(height_[near])) {
        // Heights relative to the middle, so that no precision is lost
        const Eigen::Vector3d point(
          offset.x * settings_.resolution, offset.y * settings_.resolution,
          height_[near] - height_[cell]);
        ++count;
        sum += point;
        squares += point * point.transpose();
      }
    });
  const Eigen::Vector3d mean = sum / count;
  const Eigen::Matrix3d c = squares / count - mean * mean.transpose();
  const double det = c(0, 0) * c(1, 1) - c(0, 1) * c(0, 1);
  // Too few cells, or all in a line, do not define a plane
  if (count < 6 || det <= 0.1 * std::pow(settings_.resolution, 4)) {
    return {NONE, NONE};
  }
  return {
    (c(1, 1) * c(0, 2) - c(0, 1) * c(1, 2)) / det,
    (c(0, 0) * c(1, 2) - c(0, 1) * c(0, 2)) / det};
}

std::vector<int8_t> TerrainGrid::cost() const
{
  // Part of the way from an easy slope to a no-go one
  const auto part_of = [this](const Eigen::Vector2d & gradient, double most) {
      const double angle = std::atan(gradient.norm()) / DEGREE;
      return (angle - settings_.free_slope) / (most - settings_.free_slope);
    };
  std::vector<int8_t> cost(height_.size(), UNKNOWN);
  for (size_t cell = 0; cell < cost.size(); ++cell) {
    const double wide = part_of(gradient(cell), settings_.max_slope);
    const double detail = part_of(gradient(cell, detail_disc_), settings_.max_detail_slope);
    const double part = std::fmax(wide, detail);  // NaN only if both are
    if (!std::isnan(part)) {
      cost[cell] = part >= 1.0 ? NO_GO : static_cast<int8_t>(std::clamp(part, 0.0, 0.99) * 100);
    }
  }

  // The near side of a ditch is out of sight. Assume it is as steep as the far side, which
  // is seen below the level of the ground in front
  const std::vector<int8_t> seen = cost;
  for (size_t cell = 0; cell < cost.size(); ++cell) {
    if (is_drop(cell)) {
      bool steep = false;
      around(
        cell, wall_disc_, [&](int near, const Offset &) {
          steep = steep || (seen[near] == NO_GO && height_[near] < drop_from_[cell]);
        });
      cost[cell] = steep ? NO_GO : static_cast<int8_t>(settings_.hidden_cost);
    }
  }
  return cost;
}

}  // namespace anveshika_terrain
