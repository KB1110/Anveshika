#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

#include "anveshika_terrain/terrain_grid.hpp"

using anveshika_terrain::DepthImage;
using anveshika_terrain::NO_GO;
using anveshika_terrain::TerrainGrid;
using anveshika_terrain::TerrainSettings;
using anveshika_terrain::UNKNOWN;
using Ground = std::function<double (double x, double y)>;

constexpr double CAMERA_HEIGHT = 0.4;
constexpr double DEGREE = M_PI / 180;

/// What a small depth camera at x sees, looking along +x at the ground.
DepthImage look(const Ground & ground, double x, double reach = 5.0)
{
  DepthImage image;
  image.rows = 62;
  image.columns = 77;
  image.camera = {x, 0.0, ground(x, 0.0) + CAMERA_HEIGHT};
  for (int row = 0; row < image.rows; ++row) {
    for (int column = 0; column < image.columns; ++column) {
      const double tilt = (27 - 0.9 * row) * DEGREE, pan = (-34 + 0.9 * column) * DEGREE;
      const Eigen::Vector3d ray(1.0, std::tan(pan), std::tan(tilt) / std::cos(pan));
      double distance = 0.3;
      Eigen::Vector3d point = image.camera + distance * ray;
      while (distance < reach && point.z() > ground(point.x(), point.y())) {
        distance += 0.02;
        point = image.camera + distance * ray;
      }
      image.points.push_back(point);
      image.hit.push_back(distance < reach);
    }
  }
  return image;
}

TerrainGrid drive(const Ground & ground, double stop)
{
  TerrainSettings settings;
  settings.size = 16.0;
  TerrainGrid grid(settings);
  for (double x = 0.0; x < stop - 1e-6; x += 0.1) {
    grid.move_to(x, 0.0);
    grid.add_image(look(ground, x));
  }
  return grid;
}

/// Highest cost on the rover's path between two places.
int ahead(const TerrainGrid & grid, double x1, double x2)
{
  const auto cost = grid.cost();
  int highest = UNKNOWN;
  for (double x = x1; x < x2; x += 0.05) {
    for (const double y : {-0.2, 0.0, 0.2}) {
      highest = std::max<int>(highest, cost[grid.cell_at(x, y).value()]);
    }
  }
  return highest;
}

int known(const TerrainGrid & grid)
{
  const auto cost = grid.cost();
  return cost.size() - std::count(cost.begin(), cost.end(), UNKNOWN);
}

double flat(double, double) {return 0.0;}

Ground slope(double degrees)
{
  return [=](double x, double) {
           return std::tan(degrees * DEGREE) * std::clamp(x - 2.0, 0.0, 1.5);
         };
}

Ground ditch(double half_width, double depth)
{
  return [=](double x, double) {
           return -depth * std::exp(-std::pow((x - 4.0) / half_width, 4));
         };
}

TEST(TerrainGrid, FlatGroundIsFree)
{
  const TerrainGrid grid = drive(flat, 2.0);
  EXPECT_GT(known(grid), 500);
  for (const int8_t cost : grid.cost()) {
    EXPECT_LE(cost, 0);
  }
}

TEST(TerrainGrid, Slopes)
{
  EXPECT_EQ(ahead(drive(slope(15), 1.2), 2.3, 2.9), 0);
  const int medium = ahead(drive(slope(30), 1.2), 2.3, 2.9);
  EXPECT_GE(medium, 35);
  EXPECT_LE(medium, 65);
  EXPECT_EQ(ahead(drive(slope(45), 1.2), 2.3, 2.9), NO_GO);
}

TEST(TerrainGrid, GradientPointsUphill)
{
  const auto hill = [](double x, double y) {return 0.2 * std::max(x - 1.0, 0.0) - 0.1 * y;};
  const TerrainGrid grid = drive(hill, 0.5);
  const Eigen::Vector2d gradient = grid.gradient(*grid.cell_at(2.05, 0.05));
  EXPECT_NEAR(gradient.x(), 0.2, 0.03);
  EXPECT_NEAR(gradient.y(), -0.1, 0.03);
  EXPECT_TRUE(std::isnan(grid.gradient(*grid.cell_at(-3.0, 0.0)).x()));
}

TEST(TerrainGrid, SteepDitchIsNoGoWellBeforeTheEdge)
{
  // Walls of 54 deg; the edge is at 3.45 m and the front wheels are 0.35 m ahead
  EXPECT_EQ(ahead(drive(ditch(0.55, 0.5), 2.0), 3.3, 3.9), NO_GO);
}

TEST(TerrainGrid, GentleDitchIsExpensiveButPassable)
{
  // Walls of 30 deg
  const int cost = ahead(drive(ditch(0.8, 0.3), 2.5), 3.0, 4.0);
  EXPECT_GE(cost, 80);
  EXPECT_LT(cost, NO_GO);
}

TEST(TerrainGrid, DropWithoutAVisibleFarSide)
{
  const auto cliff = [](double x, double) {return x > 3.0 ? -3.0 : 0.0;};
  EXPECT_GE(ahead(drive(cliff, 1.5), 3.1, 3.5), 80);
}

TEST(TerrainGrid, GroundBehindARockIsNotADrop)
{
  const auto rock = [](double x, double y) {
      return 0.3 * std::exp(-std::pow(std::hypot(x - 2.5, y) / 0.3, 4));
    };
  const TerrainGrid grid = drive(rock, 1.0);
  EXPECT_EQ(ahead(grid, 2.1, 2.5), NO_GO);
  for (int cell = 0; cell < grid.width() * grid.width(); ++cell) {
    EXPECT_FALSE(grid.is_drop(cell));
  }
}

TEST(TerrainGrid, ASmallErrorInHeightIsNotASlope)
{
  TerrainGrid grid = drive(flat, 1.0);
  DepthImage image = look(flat, 1.0);
  image.camera.z() += 0.05;
  for (auto & point : image.points) {
    point.z() += 0.05;
  }
  grid.add_image(image);
  const auto cost = grid.cost();
  EXPECT_LT(*std::max_element(cost.begin(), cost.end()), 20);
}

TEST(TerrainGrid, MovingKeepsWhatIsStillInside)
{
  TerrainGrid grid = drive(ditch(0.55, 0.5), 2.0);
  const int before = ahead(grid, 3.3, 3.9), known_before = known(grid);
  grid.move_to(3.0, 1.0);
  EXPECT_EQ(ahead(grid, 3.3, 3.9), before);
  EXPECT_EQ(known(grid), known_before);
  grid.move_to(100.0, 0.0);
  EXPECT_EQ(known(grid), 0);
}

TEST(TerrainGrid, StandingGroundDoesNotReplaceWhatWasSeen)
{
  TerrainGrid grid = drive(flat, 1.0);
  grid.add_standing_ground({{0.05, 0.05, 0.3}, {2.05, 0.05, 0.3}});
  EXPECT_NEAR(grid.heights()[*grid.cell_at(0.05, 0.05)], 0.3, 0.02);
  EXPECT_NEAR(grid.heights()[*grid.cell_at(2.05, 0.05)], 0.0, 0.02);
}

TEST(TerrainGrid, UnusablePointsAreIgnored)
{
  DepthImage image = look(flat, 0.0);
  for (auto & point : image.points) {
    point.setConstant(NAN);
  }
  TerrainGrid grid;
  grid.add_image(image);
  EXPECT_EQ(known(grid), 0);
}
