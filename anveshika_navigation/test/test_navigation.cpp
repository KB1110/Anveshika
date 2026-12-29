#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

#include <Eigen/Geometry>

#include "anveshika_navigation/hybrid_astar.hpp"
#include "anveshika_navigation/path_follower.hpp"
#include "anveshika_navigation/planning_map.hpp"

using namespace anveshika_navigation;  // NOLINT
using Eigen::Vector2d;
using Ground = std::function<int (double x, double y)>;

const HybridAStar PLANNER;
const PlannerSettings SETTINGS;

/// A map of 16 x 16 m around the origin.
PlanningMap make_map(const Ground & ground, const Vector2d & goal)
{
  CostGrid grid;
  grid.width = grid.height = 160;
  grid.origin = {-8.0, -8.0};
  for (int row = 0; row < grid.height; ++row) {
    for (int column = 0; column < grid.width; ++column) {
      grid.cost.push_back(ground(-7.95 + 0.1 * column, -7.95 + 0.1 * row));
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
