#include <gtest/gtest.h>

#include <cmath>

#include "anveshika_arm/planner.hpp"

using namespace anveshika_arm;  // NOLINT
using Eigen::Vector3d;

namespace
{
constexpr double DEG = M_PI / 180.0;
constexpr double GROUND = -0.275;  // [m], in base_link

ArmModel make_model()
{
  ArmModel model;
  model.lower << -90 * DEG, -70 * DEG, 0.0, -90 * DEG, -90 * DEG;
  model.upper << 90 * DEG, 110 * DEG, 165 * DEG, 90 * DEG, 90 * DEG;
  return model;
}
const ArmModel MODEL = make_model();

const Boxes ROVER{
  {Vector3d(-0.19, -0.16, -0.07), Vector3d(0.18, 0.16, 0.11)},
  {Vector3d(0.15, -0.05, 0.11), Vector3d(0.20, 0.05, 0.145)},
  {Vector3d(0.13, 0.12, -0.28), Vector3d(0.37, 0.31, -0.05)},
  {Vector3d(0.13, -0.31, -0.28), Vector3d(0.37, -0.12, -0.05)}};

Planner make_planner()
{
  PlannerSettings settings;
  settings.stowed << 0.0, -65 * DEG, 155 * DEG, 90 * DEG, 0.0;
  return {MODEL, ROVER, settings};
}
const Planner PLANNER = make_planner();

Cylinder standing(double x, double y) {return {{x, y, GROUND + 0.1}, Vector3d::UnitZ(), 0.025, 0.2};}
Cylinder lying(double x, double y, double yaw)
{
  return {{x, y, GROUND + 0.025}, {std::cos(yaw), std::sin(yaw), 0.0}, 0.025, 0.2};
}

double finger_height(const Posture & p) {return std::min(p.tip.z(), p.grasp.z());}

/// Checks what every motion must do, and returns where it ends.
Angles check(const Motion & motion, Angles from)
{
  for (const auto & step : motion) {
    EXPECT_LT((step.at(0.0) - from).cwiseAbs().maxCoeff(), 1e-6) << step.stage;
    for (double time = 0.0; time < step.duration + 0.02; time += 0.02) {
      const Angles now = step.at(time);
      EXPECT_TRUE(MODEL.within_limits(now));
      EXPECT_LT((now - from).cwiseAbs().maxCoeff(), 1.3 * 0.02) << step.stage;  // [rad/s] * [s]
      const Posture p = posture(MODEL, now);
      EXPECT_GT(finger_height(p), GROUND + 0.009);
      for (const auto & box : ROVER) {
        EXPECT_GT(box.exteriorDistance(p.elbow), 0.03);
        EXPECT_GT(box.exteriorDistance(p.wrist), 0.03);
        EXPECT_GT(box.exteriorDistance(p.tip), 0.03);
      }
      from = now;
    }
  }
  return from;
}
}  // namespace

TEST(Kinematics, ReachesWhereItShould)
{
  EXPECT_NEAR(posture(MODEL, Angles::Zero()).tip.z(), 0.21 + 0.30 + 0.30 + 0.15, 1e-9);
  int reached = 0;
  for (double x = 0.3; x < 0.8; x += 0.1) {
    for (double y = -0.3; y < 0.31; y += 0.15) {
      for (double z = -0.25; z < 0.2; z += 0.1) {
        for (double tilt = 90 * DEG; tilt < 181 * DEG; tilt += 30 * DEG) {
          const Vector3d target(x, y, z);
          const Vector3d ahead = Vector3d(x - 0.09, y, 0.0).normalized();
          const Vector3d closing(-ahead.y(), ahead.x(), 0.0);
          const auto angles = reach_ahead(MODEL, target, tilt);
          if (!angles) {
            continue;
          }
          ++reached;
          const Posture p = posture(MODEL, *angles);
          EXPECT_LT((p.grasp - target).norm(), 1e-9);
          EXPECT_NEAR(std::acos(p.approach().z()), tilt, 1e-6);
          EXPECT_NEAR(std::abs(p.closing().dot(closing)), 1.0, 1e-9);
          EXPECT_GE(p.elbow.z(), std::min(p.shoulder.z(), p.wrist.z()));
        }
      }
    }
  }
  EXPECT_GT(reached, 100);
  EXPECT_FALSE(reach_ahead(MODEL, {1.2, 0.0, 0.0}, 90 * DEG));
}

TEST(Kinematics, WristAnglesFit)
{
  // The claw is where posture() says for any angles of the wrist
  for (double roll = -80 * DEG; roll < 81 * DEG; roll += 40 * DEG) {
    for (double pitch = -60 * DEG; pitch < 61 * DEG; pitch += 30 * DEG) {
      const Vector3d target(0.5, 0.1, 0.0);
      const auto angles = reach(MODEL, target, roll, pitch);
      ASSERT_TRUE(angles);
      EXPECT_LT((posture(MODEL, *angles).grasp - target).norm(), 1e-9);
    }
  }
}

void picks_up(const Cylinder & sample)
{
  SCOPED_TRACE(::testing::Message() << sample.centre.transpose() << ", " <<
    sample.axis.transpose());
  const auto pick = PLANNER.pick(PLANNER.stowed(), sample);
  ASSERT_TRUE(pick);
  check(pick->motion, PLANNER.stowed());
  bool closed = false;
  for (const auto & step : pick->motion) {
    if (step.path.size() > 1) {
      continue;
    }
    // Where the claw closes, it is around the sample, and the fingers close across it
    closed = true;
    const Posture p = posture(MODEL, step.path[0]);
    const Vector3d off = p.grasp - sample.centre;
    EXPECT_LT((off - off.dot(sample.axis) * sample.axis).norm(), 0.016);
    EXPECT_LT(std::abs(off.dot(sample.axis)), 0.08);
    EXPECT_LT(std::abs(p.closing().dot(sample.axis)), 0.06);
    EXPECT_LT(std::abs(p.approach().dot(sample.axis)), 0.81);
  }
  EXPECT_TRUE(closed);
}

TEST(Planner, PicksUpStandingSamples)
{
  for (const auto & sample : {standing(0.55, 0.0), standing(0.5, 0.2), standing(0.62, -0.1)}) {
    picks_up(sample);
  }
}

TEST(Planner, PicksUpSamplesThatLean)
{
  // As on a slope of 12 degrees to any side
  for (double side = 0.0; side < 2 * M_PI; side += M_PI_4) {
    auto sample = standing(0.55, 0.0);
    sample.axis =
      Vector3d(std::sin(12 * DEG) * std::cos(side), std::sin(12 * DEG) * std::sin(side),
        std::cos(12 * DEG));
    picks_up(sample);
  }
}

TEST(Planner, PicksUpLyingSamplesHoweverTheyPoint)
{
  for (double yaw = 0.0; yaw < 180.0; yaw += 15.0) {
    for (const double x : {0.44, 0.46}) {
      picks_up(lying(x, 0.0, yaw * DEG));
    }
  }
}

TEST(Planner, RefusesWhatItCannotReach)
{
  EXPECT_FALSE(PLANNER.pick(PLANNER.stowed(), standing(1.0, 0.0)));
  EXPECT_FALSE(PLANNER.pick(PLANNER.stowed(), standing(-0.5, 0.0)));
  EXPECT_FALSE(PLANNER.pick(PLANNER.stowed(), standing(0.25, 0.22)));  // where the wheel is
  EXPECT_FALSE(PLANNER.place(PLANNER.stowed(), {}, {1.2, 0.0, GROUND + 0.3}, 0.3, 0.3));
}

TEST(Planner, DropsIntoTheContainer)
{
  for (const auto & sample : {standing(0.55, 0.0), standing(0.5, 0.15), lying(0.46, 0.0, 0.0),
      lying(0.46, 0.0, 45 * DEG), lying(0.46, 0.0, 90 * DEG)})
  {
    const auto pick = PLANNER.pick(PLANNER.stowed(), sample);
    ASSERT_TRUE(pick);
    const Angles carrying = pick->motion.back().path.back();
    for (const double x : {0.60, 0.65, 0.70}) {
      for (const double y : {-0.1, 0.0, 0.1}) {
        SCOPED_TRACE(::testing::Message() << x << ", " << y);
        const Vector3d rim(x, y, GROUND + 0.3);
        const auto place = PLANNER.place(carrying, pick->held, rim, 0.3, 0.3);
        ASSERT_TRUE(place);
        const Angles end = check(*place, carrying);
        EXPECT_LT((end - PLANNER.stowed()).norm(), 1e-6);
        // Where it opens, the whole sample is over the opening
        for (const auto & step : *place) {
          if (step.stage != "Dropping") {
            continue;
          }
          const Posture p = posture(MODEL, step.path[0]);
          for (const double end_of_it : {-0.1, 0.1}) {
            const Vector3d point = p.grasp + p.hand *
              (pick->held.sample.centre + end_of_it * pick->held.sample.axis);
            EXPECT_LT((point - rim).head<2>().norm(), 0.12);
            EXPECT_GT(point.z(), rim.z() + 0.03);
          }
        }
      }
    }
  }
}

TEST(Planner, StowsFromAnywhereItGets)
{
  const auto pick = PLANNER.pick(PLANNER.stowed(), standing(0.5, 0.2));
  ASSERT_TRUE(pick);
  for (const auto & step : pick->motion) {
    for (size_t i = 0; i < step.path.size(); i += 5) {
      EXPECT_TRUE(PLANNER.stow(step.path[i], {})) << step.stage << " " << i;
    }
  }
}
