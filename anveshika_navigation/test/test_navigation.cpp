#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

#include <Eigen/Geometry>

#include "anveshika_navigation/hybrid_astar.hpp"
#include "anveshika_navigation/path_follower.hpp"
#include "anveshika_navigation/planning_map.hpp"
#include "anveshika_navigation/slip_detector.hpp"

using namespace anveshika_navigation;  // NOLINT
using Eigen::Vector2d;
using Ground = std::function<int (double x, double y)>;

const HybridAStar PLANNER;
const PlannerSettings SETTINGS;

using Height = std::function<double (double x, double y)>;

Eigen::Vector2d gradient(const Height & height, const Vector2d & p)
{
  constexpr double H = 0.05;
  return {(height(p.x() + H, p.y()) - height(p.x() - H, p.y())) / (2 * H),
    (height(p.x(), p.y() + H) - height(p.x(), p.y() - H)) / (2 * H)};
}

/// A map of 16 x 16 m around the origin.
PlanningMap make_map(
  const Ground & ground, const Vector2d & goal, const Height & height = nullptr)
{
  CostGrid grid;
  grid.width = grid.height = 160;
  grid.origin = {-8.0, -8.0};
  for (int row = 0; row < grid.height; ++row) {
    for (int column = 0; column < grid.width; ++column) {
      grid.cost.push_back(ground(-7.95 + 0.1 * column, -7.95 + 0.1 * row));
      if (height) {
        grid.gradient.push_back(
          gradient(height, {-7.95 + 0.1 * column, -7.95 + 0.1 * row}).cast<float>());
      }
    }
  }
  return PlanningMap(grid, goal);
}

/// True distance between the rover's rectangle and the nearest cell of no-go ground.
double room(const Ground & ground, const Pose & pose)
{
  double least = 9.0;
  for (double x = -7.95; x < 8; x += 0.1) {
    for (double y = -7.95; y < 8; y += 0.1) {
      if (std::abs(x - pose.position.x()) < 1.5 && std::abs(y - pose.position.y()) < 1.5 &&
        ground(x, y) == NO_GO)
      {
        const Vector2d offset = Eigen::Rotation2Dd(-pose.yaw) * (Vector2d(x, y) - pose.position);
        least = std::min(
          least, std::hypot(
            std::max(std::abs(offset.x()) - 0.35, 0.0),
            std::max(std::abs(offset.y()) - 0.235, 0.0)));
      }
    }
  }
  return least;
}

/// The rover must be able to drive the path: arcs that are not too tight, or spins.
void expect_drivable(const Path & path)
{
  for (size_t i = 1; i < path.points.size(); ++i) {
    const Pose & a = path.points[i - 1].pose, & b = path.points[i].pose;
    const double turn = wrap(b.yaw - a.yaw);
    const Vector2d moved = b.position - a.position;
    if (path.points[i].motion == Motion::SPIN) {
      EXPECT_NEAR(moved.norm(), 0.0, 1e-9);
      continue;
    }
    EXPECT_LE(std::abs(turn), moved.norm() / SETTINGS.turning_radius + 1e-3);
    const double sign = path.points[i].motion == Motion::REVERSE ? -1.0 : 1.0;
    const Vector2d ahead(std::cos(a.yaw + turn / 2), std::sin(a.yaw + turn / 2));
    EXPECT_NEAR((moved - sign * moved.norm() * ahead).norm(), 0.0, 1e-6);
  }
}

double length(const Path & path)
{
  double sum = 0.0;
  for (size_t i = 1; i < path.points.size(); ++i) {
    sum += (path.points[i].pose.position - path.points[i - 1].pose.position).norm();
  }
  return sum;
}

int count(const Path & path, Motion motion)
{
  return std::count_if(
    path.points.begin() + 1, path.points.end(),
    [&](const PathPoint & point) {return point.motion == motion;});
}

int easy(double, double) {return 0;}

/// A steep ditch across the way, open at y > 2.
int ditch(double x, double y) {return x > 2.5 && x < 3.5 && y < 2.0 ? NO_GO : 0;}

TEST(HybridAStar, StraightAhead)
{
  const auto path = PLANNER.plan(make_map(easy, {5, 0}), {}, {{5, 0}, 0.0});
  ASSERT_TRUE(path);
  expect_drivable(*path);
  EXPECT_NEAR(length(*path), 5.0, 0.2);
  EXPECT_EQ(count(*path, Motion::REVERSE), 0);
}

TEST(HybridAStar, EndsAtTheGoalInItsHeading)
{
  for (const double yaw : {0.0, 1.5, 3.1, -2.0}) {
    for (const Vector2d & goal : {Vector2d(3, 2), Vector2d(-4, 1), Vector2d(0.1, 0.0)}) {
      const auto path = PLANNER.plan(make_map(easy, goal), {}, {goal, yaw});
      ASSERT_TRUE(path);
      expect_drivable(*path);
      EXPECT_LT((path->points.back().pose.position - goal).norm(), SETTINGS.goal_tolerance);
      EXPECT_NEAR(wrap(path->points.back().pose.yaw - yaw), 0.0, 1e-6);
      EXPECT_TRUE(std::isfinite(path->cost));
    }
  }
}

TEST(HybridAStar, GoesAroundADitchAndKeepsItsDistance)
{
  const auto path = PLANNER.plan(make_map(ditch, {6, 0}), {}, {{6, 0}, 0.0});
  ASSERT_TRUE(path);
  expect_drivable(*path);
  EXPECT_LT(length(*path), 9.0);
  for (const PathPoint & point : path->points) {
    EXPECT_GT(room(ditch, point.pose), SETTINGS.margin - 0.02);
  }
}

TEST(HybridAStar, CrossesHardGroundOnlyIfTheDetourIsLong)
{
  for (const double end : {1.5, 7.9}) {
    const auto gentle_ditch = [=](double x, double y) {
        return x > 2.5 && x < 3.5 && y < end && y > -7.9 ? 80 : 0;
      };
    const auto path = PLANNER.plan(make_map(gentle_ditch, {6, 0}), {}, {{6, 0}, 0.0});
    ASSERT_TRUE(path);
    double highest = 0.0;
    for (const PathPoint & point : path->points) {
      highest = std::max(highest, point.pose.position.y());
    }
    if (end < 2.0) {
      EXPECT_GT(highest, 1.5);
    } else {
      EXPECT_LT(highest, 1.0);
    }
  }
}

TEST(HybridAStar, NoPathThroughAClosedRing)
{
  const auto ring = [](double x, double y) {
      const double r = std::hypot(x - 5, y);
      return r > 1.5 && r < 2.0 ? NO_GO : 0;
    };
  EXPECT_FALSE(PLANNER.plan(make_map(ring, {5, 0}), {}, {{5, 0}, 0.0}));
}

TEST(HybridAStar, BacksOutOfADeadEnd)
{
  // Too narrow to spin or turn round in, and seen
  const auto alley = [](double x, double y) {
      return (std::abs(y) > 0.7 && std::abs(y) < 1.0 && x > -1 && x < 2) ||
             (x > 1.2 && x < 1.6 && std::abs(y) < 1.0) ? NO_GO : 0;
    };
  const auto path = PLANNER.plan(make_map(alley, {4, 0}), {}, {{4, 0}, 0.0});
  ASSERT_TRUE(path);
  EXPECT_EQ(path->points[1].motion, Motion::REVERSE);
  for (const PathPoint & point : path->points) {
    EXPECT_GT(room(alley, point.pose), 0.2);
  }
}

TEST(HybridAStar, DoesNotReverseIntoTheUnknown)
{
  const auto seen_ahead = [](double x, double) {return x > -0.5 ? 0 : UNKNOWN;};
  const auto path = PLANNER.plan(make_map(seen_ahead, {-4, 0}), {}, {{-4, 0}, 0.0});
  ASSERT_TRUE(path);
  EXPECT_EQ(count(*path, Motion::REVERSE), 0);
}

TEST(HybridAStar, KeepsAwayFromTheUnseenSideOfARock)
{
  // Only the near face of a rock is seen
  const auto rock = [](double x, double y) {
      if (std::abs(x - 3) < 0.2 && std::abs(y) < 0.6) {
        return static_cast<int>(NO_GO);
      }
      return x > 3 && std::abs(y) < x - 2 ? static_cast<int>(UNKNOWN) : 0;
    };
  const auto path = PLANNER.plan(make_map(rock, {5.5, 0}), {}, {{5.5, 0}, 0.0});
  ASSERT_TRUE(path);
  for (const PathPoint & point : path->points) {
    EXPECT_GT((point.pose.position - Vector2d(3.6, 0)).norm(), 1.0);  // middle of the rock
  }
}

/// Cost as the terrain node makes it from the steepness alone.
Ground cost_of(const Height & height)
{
  return [=](double x, double y) {
           const double slope = std::atan(gradient(height, {x, y}).norm()) * 180 / M_PI;
           return static_cast<int>(std::clamp((slope - 20) / 20, 0.0, 1.0) * 100);
         };
}

double most_side_slope(const Height & height, const Path & path)
{
  double most = 0.0;
  for (const PathPoint & point : path.points) {
    const Vector2d left(-std::sin(point.pose.yaw), std::cos(point.pose.yaw));
    const double side = gradient(height, point.pose.position).dot(left);
    most = std::max(most, std::abs(std::atan(side)) * 180 / M_PI);
  }
  return most;
}

/// A long ridge of 1 m high along x = 3, with sides of this steepness.
Height ridge(double degrees)
{
  return [=](double x, double) {
           return std::max(0.0, 1.0 - std::abs(x - 3) * std::tan(degrees * M_PI / 180));
         };
}

TEST(HybridAStar, CrossesARidgeStraightAndNotAtASlant)
{
  // The goal is to the side, so the shortest way over would be at a slant of 45 deg
  const Height height = ridge(30);
  const auto path =
    PLANNER.plan(make_map(cost_of(height), {6, 5}, height), {}, {{6, 5}, 0.0});
  ASSERT_TRUE(path);
  expect_drivable(*path);
  EXPECT_LE(most_side_slope(height, *path), 25.5);
  double least = 9.0;  // angle between the rover and uphill or downhill on the steep part
  double sum = 0.0;
  int on_slope = 0;
  for (const PathPoint & point : path->points) {
    if (gradient(height, point.pose.position).norm() > 0.5) {
      least = std::min(least, std::abs(std::cos(point.pose.yaw)));
      sum += std::abs(std::sin(point.pose.yaw));
      ++on_slope;
    }
  }
  ASSERT_GT(on_slope, 0);
  EXPECT_LT(sum / on_slope, 0.35);
}

TEST(HybridAStar, LeavesAHillsideInsteadOfDrivingAlongIt)
{
  // The ground leans 19 deg to the side, and is flat from y = 2 on. That is no steeper than
  // the terrain cost allows for free, so only the side slope can make the difference
  const auto height = [](double, double y) {return 0.344 * std::min(y - 2.0, 0.0);};
  const auto map = make_map(cost_of(height), {7, 0}, height);
  PlannerSettings any_side_slope;
  any_side_slope.free_side_slope = 88.0;
  any_side_slope.max_side_slope = 89.0;
  const auto highest = [&](const HybridAStar & planner) {
      const auto path = planner.plan(map, {}, {{7, 0}, 0.0});
      double y = -9.0;
      for (const PathPoint & point : path.value().points) {
        y = std::max(y, point.pose.position.y());
      }
      return y;
    };
  EXPECT_GT(highest(PLANNER), 1.7);
  EXPECT_LT(highest(HybridAStar(any_side_slope)), 0.5);
}

TEST(HybridAStar, TakesTheGentleWayUpIfTheSteepOneIsNotAllowed)
{
  // A step of 1 m: a ramp of 30 deg for y < 2, getting gentler up to 14 deg from y = 4 on
  const auto height = [](double x, double y) {
      const double rise = 0.577 - (0.577 - 0.25) * std::clamp((y - 2) / 2, 0.0, 1.0);
      return std::clamp((x - 2) * rise, 0.0, 1.0);
    };
  const auto map = make_map(cost_of(height), {7.5, 0}, height);
  HybridAStar planner;
  const auto steepest = [&](double max_climb) {
      planner.set_max_climb(max_climb);
      const auto path = planner.plan(map, {}, {{7.5, 0}, 0.0});
      double most = 0.0;
      for (const PathPoint & point : path.value().points) {
        most = std::max(most, planner.climb(map, point.pose, point.motion));
      }
      return most;
    };
  EXPECT_GT(steepest(40), 28.0);
  EXPECT_LE(steepest(25), 25.0);

  // Down is allowed, up again is not
  const Pose top{{7.5, 0}, M_PI};
  EXPECT_TRUE(planner.plan(map, top, {{0, 0}, M_PI}));
  EXPECT_NEAR(planner.climb(map, {{2.8, 0}, M_PI}, Motion::REVERSE), 30.0, 1.0);
  planner.set_max_climb(10);
  EXPECT_TRUE(planner.plan(map, top, {{0, 0}, M_PI}));
  EXPECT_FALSE(planner.plan(map, {}, {{7.5, 0}, 0.0}));
}

TEST(HybridAStar, DoesNotSpinOnASteepSlope)
{
  // Standing on a climb of 30 deg, with the goal behind and to the side
  const auto height = [](double x, double) {return 0.577 * x;};
  const auto path = PLANNER.plan(make_map(cost_of(height), {-3, 1}, height), {}, {{-3, 1}, 0.0});
  ASSERT_TRUE(path);
  EXPECT_LE(most_side_slope(height, *path), 25.5);
  EXPECT_LT(count(*path, Motion::SPIN), 10);
}

TEST(HybridAStar, LeavesASideSlopeThatIsTooSteep)
{
  const auto height = [](double x, double y) {  // 31 deg, and flat from x = 3 on
      return 0.6 * std::clamp(y, -2.0, 2.0) * std::clamp((3.0 - x) / 2, 0.0, 1.0);
    };
  const auto path = PLANNER.plan(make_map(cost_of(height), {4, 0}, height), {}, {{4, 0}, 0.0});
  EXPECT_TRUE(path);
}

TEST(HybridAStar, LeavesAnEdgeItStandsTooCloseTo)
{
  // 0.1 m in front of the wheels
  const Pose start{{2.05, 0.0}, 0.0};
  const auto path = PLANNER.plan(make_map(ditch, {6, 0}), start, {{6, 0}, 0.0});
  ASSERT_TRUE(path);
  const double before = room(ditch, start);
  for (const PathPoint & point : path->points) {
    EXPECT_GT(room(ditch, point.pose), std::min(before, SETTINGS.margin) - 0.02);
  }
  EXPECT_EQ(path->points[1].motion, Motion::REVERSE);
}

TEST(HybridAStar, StartsWithMovesThatTheSafetyStopAllows)
{
  // After a jump of the map there can be no-go cells under the rover and right beside it. The
  // goals are such that it would rather turn or spin first
  const auto ground = [](double x, double y) {
      return x > 0.0 && x < 0.2 && y > -0.4 && y < 0.0 ? 100 : 0;
    };
  const anveshika_drive::SafetyStop safety_stop;
  for (const Vector2d & goal : {Vector2d(4, -3), Vector2d(-1, -4), Vector2d(-4, 1)}) {
    const auto path = PLANNER.plan(make_map(ground, goal), {}, {goal, 0.0});
    ASSERT_TRUE(path);
    for (size_t i = 0; i < 6; ++i) {
      const Pose & a = path->points[i].pose, & b = path->points[i + 1].pose;
      const Eigen::Rotation2Dd to_rover(-a.yaw);
      std::vector<Vector2d> cells;
      for (double x = 0.05; x < 0.2; x += 0.1) {
        for (double y = -0.35; y < 0.0; y += 0.1) {
          cells.push_back(to_rover * (Vector2d(x, y) - a.position));
        }
      }
      const Vector2d moved = to_rover * (b.position - a.position);
      const double turn = wrap(b.yaw - a.yaw);
      const double speed = moved.norm() > 1e-6 ? std::copysign(0.3, moved.x()) : 0.0;
      const double rate =
        speed == 0.0 ? std::copysign(0.6, turn) : turn / moved.norm() * std::abs(speed);
      EXPECT_GT(safety_stop.allowed({speed, 0.0, rate}, cells), 0.5) << goal << " " << i;
    }
  }
}

TEST(HybridAStar, GoalsOutsideTheMapAndOnNoGoGround)
{
  const auto far = make_map(easy, {14, 3});
  EXPECT_TRUE(PLANNER.plan(far, {}, {{14, 3}, 0.0}));

  const auto map = make_map(ditch, {3, 1.8});
  const auto place = PLANNER.nearest_free(map, {3, 1.8}, 1.0);
  ASSERT_TRUE(place);
  EXPECT_LT((*place - Vector2d(3, 1.8)).norm(), 1.0);
  EXPECT_FALSE(PLANNER.nearest_free(map, {3, -4}, 0.5));
}

TEST(HybridAStar, CostTellsWhenAPathGetsBlocked)
{
  const auto open = make_map(easy, {6, 0});
  const auto path = PLANNER.plan(open, {}, {{6, 0}, 0.0});
  ASSERT_TRUE(path);
  EXPECT_NEAR(PLANNER.cost(open, path->points), path->cost, 1e-9);
  EXPECT_FALSE(std::isfinite(PLANNER.cost(make_map(ditch, {6, 0}), path->points)));
}

/// Follow a path with a rover whose speed and turning lag behind, and are a bit off.
double follow(const Path & path, Pose & pose)
{
  PathFollower follower;
  follower.follow(path.points);
  Command actual;
  double farthest = 0.0;
  constexpr double DT = 0.02;
  for (int i = 0; i < 10000 && follower.state() == PathFollower::State::FOLLOWING; ++i) {
    const Command command = follower.update(pose);
    EXPECT_LE(std::abs(command.linear), 0.3);
    EXPECT_LE(std::abs(command.angular), 0.6 + 1e-9);
    actual.linear += (command.linear - actual.linear) * DT / 0.2;
    actual.angular += (0.9 * command.angular - actual.angular) * DT / 0.2;
    const double middle = pose.yaw + actual.angular * DT / 2;
    pose.position += actual.linear * DT * Vector2d(std::cos(middle), std::sin(middle));
    pose.yaw = wrap(pose.yaw + actual.angular * DT);
    double away = 9.0;
    for (const PathPoint & point : path.points) {
      away = std::min(away, (point.pose.position - pose.position).norm());
    }
    farthest = std::max(farthest, away);
  }
  EXPECT_EQ(follower.state(), PathFollower::State::FINISHED);
  return farthest;
}

TEST(SlipDetector, TellsSlippingFromDriving)
{
  for (const double grip : {1.0, 0.7, 0.3, 0.0}) {
    SlipDetector detector;
    bool slipped = false;
    for (int i = 0; i < 500; ++i) {  // 3 m at the wheels, with a position that jumps about
      const double jump = i % 20 < 10 ? 0.05 : -0.05;
      slipped = detector.update({0.006 * i * grip + jump, 0.0}, 0.006) || slipped;
    }
    EXPECT_EQ(slipped, grip < 0.5) << grip;
  }
}

TEST(GripDetector, WaitsForMoreThanAMoment)
{
  const auto slips = [](double grip, double bad_for) {
      GripDetector detector;
      bool slipped = false;
      for (double rolled = 0.0; rolled < 3.0; rolled += 0.003) {
        const bool bad = std::fmod(rolled, 1.0) < bad_for;
        slipped = detector.update(bad ? grip : 1.0, 0.003) || slipped;
      }
      return slipped;
    };
  EXPECT_TRUE(slips(0.1, 0.35));
  EXPECT_FALSE(slips(0.1, 0.25));
  EXPECT_FALSE(slips(0.6, 1.0));
}

TEST(SlipDetector, TellsStuckBelowACrestFromCrossingIt)
{
  const auto slips = [](double blind_for, bool nose_up) {
      BlindClimbDetector detector;
      bool slipped = false;
      for (double rolled = 0.0; rolled < 3.0; rolled += 0.006) {
        const bool blind = rolled > 1.0 && rolled < 1.0 + blind_for;
        slipped = detector.update(blind, nose_up, 0.006) || slipped;
      }
      return slipped;
    };
  EXPECT_FALSE(slips(0.9, true));
  EXPECT_TRUE(slips(1.5, true));
  EXPECT_FALSE(slips(1.5, false));  // blind on the level, for another reason
}

TEST(PathFollower, StaysOnThePathAndEndsAtTheGoal)
{
  for (const Vector2d & goal : {Vector2d(6, 0), Vector2d(-5, 2), Vector2d(1, -3)}) {
    const auto path = PLANNER.plan(make_map(ditch, goal), {}, {goal, 2.0});
    ASSERT_TRUE(path);
    Pose pose;
    EXPECT_LT(follow(*path, pose), 0.08);
    EXPECT_LT((pose.position - goal).norm(), 0.25);
    EXPECT_NEAR(wrap(pose.yaw - 2.0), 0.0, 0.1);
  }
}

TEST(PathFollower, FollowsReverseAndLongSpins)
{
  Path path;
  path.points.push_back({{}, Motion::REVERSE});
  for (int i = 1; i <= 20; ++i) {
    path.points.push_back({{{-0.08 * i, 0.0}, 0.0}, Motion::REVERSE});
  }
  for (int i = 1; i <= 16; ++i) {  // 240 deg
    path.points.push_back({{{-1.6, 0.0}, wrap(i * M_PI / 12)}, Motion::SPIN});
  }
  Pose pose;
  EXPECT_LT(follow(path, pose), 0.08);
  EXPECT_NEAR(pose.position.x(), -1.6, 0.1);
  EXPECT_NEAR(wrap(pose.yaw - 4 * M_PI / 3), 0.0, 0.1);
}

TEST(PathFollower, NoticesThatItIsOffThePath)
{
  const auto path = PLANNER.plan(make_map(easy, {5, 0}), {}, {{5, 0}, 0.0});
  ASSERT_TRUE(path);
  PathFollower follower;
  follower.follow(path->points);
  const Command command = follower.update({{1.0, 0.6}, 0.0});
  EXPECT_EQ(follower.state(), PathFollower::State::OFF_PATH);
  EXPECT_EQ(command.linear, 0.0);
}
