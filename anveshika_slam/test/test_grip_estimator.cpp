#include <gtest/gtest.h>

#include <random>

#include "../src/grip_estimator.hpp"

using anveshika_slam::GripEstimator;

namespace
{
/// Wheels at 50 Hz, a noisy camera at 20 Hz whose results come 0.15 s late.
struct Drive
{
  GripEstimator estimator;
  std::mt19937 random{1};
  std::normal_distribution<double> noise{0.0, 0.04};
  int step = 0;

  /// Returns the lowest and highest grip on the way.
  std::pair<double, double> run(
    double seconds, double wheels, double grip, bool sees = true, double angle = 0.0)
  {
    const Eigen::Vector2d ahead(std::cos(angle), std::sin(angle));
    std::pair<double, double> range(1.0, 0.0);
    for (const int end = step + std::lround(seconds * 100); step < end; ++step) {
      const double now = step * 0.01;
      if (step % 2 == 0) {
        estimator.add_wheels(now, wheels * ahead);
      }
      if (sees && step % 5 == 0) {
        estimator.add_camera(
          now - 0.15, wheels * grip * ahead + Eigen::Vector2d(noise(random), noise(random)));
      }
      range.first = std::min(range.first, estimator.grip());
      range.second = std::max(range.second, estimator.grip());
    }
    return range;
  }
};
}  // namespace

TEST(GripEstimator, LeavesGoodWheelsAlone)
{
  Drive drive;
  EXPECT_GT(drive.run(30.0, 0.15, 0.95).first, 0.6);
  EXPECT_EQ(drive.estimator.grip(), 1.0);
  Drive sideways;
  sideways.run(5.0, 0.15, 0.95, true, 1.2);
  EXPECT_EQ(sideways.estimator.grip(), 1.0);
}

TEST(GripEstimator, NoticesSlippingSoonAndItsEnd)
{
  for (const double wheels : {0.15, -0.15}) {
    Drive drive;
    drive.run(5.0, wheels, 0.95);
    drive.run(2.0, wheels, 0.1);
    EXPECT_LT(drive.run(3.0, wheels, 0.1).second, 0.45);
    drive.run(3.0, wheels, 0.95);
    EXPECT_EQ(drive.estimator.grip(), 1.0);
  }
}

TEST(GripEstimator, RemembersWhileTheCameraIsBlind)
{
  Drive drive;
  drive.run(5.0, 0.15, 0.95);
  EXPECT_EQ(drive.run(10.0, 0.15, 0.95, false).first, 1.0);
  drive.run(4.0, 0.15, 0.2);
  EXPECT_LT(drive.run(10.0, 0.15, 0.2, false).second, 0.5);
  // Backing off downhill
  drive.run(0.3, -0.15, 1.0, false);
  EXPECT_EQ(drive.estimator.grip(), 1.0);
}

TEST(GripEstimator, ForgetsWhileStanding)
{
  Drive drive;
  drive.run(5.0, 0.15, 0.1);
  EXPECT_LT(drive.estimator.grip(), 0.5);
  drive.run(2.0, 0.0, 1.0);
  EXPECT_EQ(drive.estimator.grip(), 1.0);
}
