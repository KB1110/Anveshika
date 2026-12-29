#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "anveshika_drive/kinematics.hpp"
#include "anveshika_drive/safety_stop.hpp"

using anveshika_drive::SafetySettings;
using anveshika_drive::SafetyStop;
using Eigen::Vector2d;
using Eigen::Vector3d;
using Cells = std::vector<Vector2d>;

const SafetySettings SETTINGS;
const SafetyStop STOP(SETTINGS);
constexpr double FRONT = 0.35, SIDE = 0.235;

/// Cells of a no-go area between x1 and x2, y1 and y2.
Cells area(double x1, double x2, double y1, double y2)
{
  Cells cells;
  for (double x = x1 + 0.05; x < x2; x += 0.1) {
    for (double y = y1 + 0.05; y < y2; y += 0.1) {
      cells.emplace_back(x, y);
    }
  }
  return cells;
}

double distance(const Vector2d & cell)
{
  return std::hypot(
    std::max(std::abs(cell.x()) - FRONT, 0.0), std::max(std::abs(cell.y()) - SIDE, 0.0));
}

/// Drive as drive_node does, and return the least distance there was to any cell.
double drive(const Vector3d & command, const Cells & cells, Vector3d & pose, double seconds = 20)
{
  constexpr double DT = 0.02;
  Vector3d twist = Vector3d::Zero();
  double least = 1e9;
  for (double t = 0; t < seconds; t += DT) {
    const Eigen::Rotation2Dd to_rover(-pose.z());
    Cells seen;
    for (const Vector2d & cell : cells) {
      const Vector2d offset = cell - pose.head<2>();
      if (offset.norm() < STOP.reach(0.5)) {
        seen.push_back(to_rover * offset);
        least = std::min(least, distance(seen.back()));
      }
    }
    const Vector3d change = command * STOP.allowed(command, seen) - twist;
    const double part = std::min(
      {1.0, SETTINGS.linear_accel * DT / std::max(change.head<2>().norm(), 1e-9),
        SETTINGS.angular_accel * DT / std::max(std::abs(change.z()), 1e-9)});
    twist += part * change;
    pose = anveshika_drive::integrate(pose, twist * DT);
  }
  return least;
}

TEST(SafetyStop, FreeGroundDoesNotSlowTheRover)
{
  EXPECT_EQ(STOP.allowed({0.5, 0, 0}, {}), 1.0);
  EXPECT_EQ(STOP.allowed({0.5, 0, 0}, area(2, 3, -1, 1)), 1.0);
  EXPECT_EQ(STOP.allowed({0, 0, 0}, area(0.4, 1, -1, 1)), 1.0);
}

TEST(SafetyStop, StopsBeforeADitchInEveryDirection)
{
  // A ring of no-go ground
  Cells ring;
  for (const Vector2d & cell : area(-3, 3, -3, 3)) {
    if (cell.norm() > 1.5) {
      ring.push_back(cell);
    }
  }
  for (const double speed : {0.02, 0.1, 0.5}) {
    for (int direction = 0; direction < 360; direction += 30) {
      const double a = direction * M_PI / 180;
      Vector3d pose = Vector3d::Zero();
      const double least = drive({speed * cos(a), speed * sin(a), 0}, ring, pose, 2.0 / speed);
      EXPECT_GT(least, SETTINGS.margin - 0.02) << speed << " m/s at " << direction << " deg";
      EXPECT_LT(least, SETTINGS.margin + 0.05) << speed << " m/s at " << direction << " deg";
    }
  }
}

TEST(SafetyStop, StopsOnACurve)
{
  for (const double turn : {0.3, -0.3, 1.0}) {
    Vector3d pose = Vector3d::Zero();
    EXPECT_GT(drive({0.4, 0, turn}, area(1.0, 1.5, -3, 3), pose), SETTINGS.margin - 0.02);
  }
}

TEST(SafetyStop, StopsSpinningBeforeACornerSwingsOverTheEdge)
{
  Vector3d pose = Vector3d::Zero();
  const double least = drive({0, 0, 0.8}, area(-1, 1, 0.5, 1), pose);
  EXPECT_GT(least, SETTINGS.margin - 0.02);
  EXPECT_GT(pose.z(), 0.02);
  EXPECT_LT(pose.z(), 0.6);
}

TEST(SafetyStop, CanAlwaysLeave)
{
  const Cells ahead = area(0.40, 1.0, -1, 1);  // well within the margin
  EXPECT_EQ(STOP.allowed({0.5, 0, 0}, ahead), 0.0);
  EXPECT_EQ(STOP.allowed({0.01, 0, 0}, ahead), 0.0);
  EXPECT_EQ(STOP.allowed({-0.5, 0, 0}, ahead), 1.0);
  EXPECT_EQ(STOP.allowed({0, 0.5, 0}, ahead), 1.0);  // along the edge
}

TEST(SafetyStop, CanDriveAlongTheEdgeAfterStopping)
{
  const Cells ditch = area(1.0, 1.5, -3, 3);
  Vector3d pose = Vector3d::Zero();
  drive({0.5, 0, 0}, ditch, pose);
  EXPECT_GT(drive({0, 0.3, 0}, ditch, pose, 5), SETTINGS.margin - 0.02);
  EXPECT_GT(pose.y(), 1.2);
  EXPECT_GT(drive({0.3, 0.3, 0}, ditch, pose, 5), SETTINGS.margin - 0.02);
}

TEST(SafetyStop, GroundUnderTheRoverBlocksNothing)
{
  const Cells under = area(-0.3, 0.3, -0.2, 0.2);
  EXPECT_EQ(STOP.allowed({0.5, 0, 0}, under), 1.0);
  EXPECT_EQ(STOP.allowed({0, 0, 0.8}, under), 1.0);
}

TEST(SafetyStop, ReachCoversEveryCellThatMatters)
{
  const double reach = STOP.reach(0.5);
  for (double x = 0.6; x < 1.2; x += 0.01) {
    if (STOP.allowed({0.5, 0, 0}, {{x, 0.0}}) < 1.0) {
      EXPECT_LT(x, reach);
    }
  }
}
