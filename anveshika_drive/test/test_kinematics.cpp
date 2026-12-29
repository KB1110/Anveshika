#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "anveshika_drive/kinematics.hpp"

using anveshika_drive::DriveKinematics;
using anveshika_drive::Mode;
using anveshika_drive::WheelCommands;
using Eigen::Array4d;
using Eigen::Vector3d;

const DriveKinematics K(0.50, 0.37, M_PI / 4, 2.0);
const std::vector<Array4d> STARTS{
  Array4d::Zero(), Array4d::Constant(1.2), Array4d(0.9, -0.9, -0.9, 0.9)};
enum { FL, BL, FR, BR };

struct Result
{
  Vector3d shaped;
  Array4d angles, speeds;
};

template<typename A, typename B>
void expect_near(const A & a, const B & b, double tolerance = 1e-7)
{
  EXPECT_LE((a - b).cwiseAbs().maxCoeff(), tolerance) << a << "\nis not\n" << b;
}

Result command(Mode mode, const Vector3d & twist, const Array4d & start = STARTS[0])
{
  const Vector3d shaped = K.shape(mode, K.is_spin(mode, twist), twist);
  const WheelCommands wheels = K.wheel_commands(mode, shaped, start);
  EXPECT_LE(wheels.angles.abs().maxCoeff(), M_PI / 2);
  // The wheels must add up to the motion that was asked for
  expect_near(K.body_motion(mode, wheels.angles, wheels.speeds), shaped, 1e-5);
  return {shaped, wheels.angles, wheels.speeds};
}

int sign(double value) {return (value > 0) - (value < 0);}

TEST(Kinematics, DifferentialKeepsTheWheelsStraight)
{
  for (const Array4d & start : STARTS) {
    const Result r = command(Mode::DIFFERENTIAL, {0.2, 0.3, 0.5}, start);
    expect_near(r.shaped, Vector3d(0.2, 0, 0.5));
    EXPECT_TRUE(r.angles.isZero(0.0));
    EXPECT_EQ(r.speeds[FL], r.speeds[BL]);
    EXPECT_EQ(r.speeds[FR], r.speeds[BR]);
    EXPECT_LT(r.speeds[FL], r.speeds[FR]);
  }
}

TEST(Kinematics, AckermannTurnsFrontAndBackOpposite)
{
  for (const Array4d & start : STARTS) {
    for (const double vx : {0.3, -0.3}) {
      for (const double wz : {0.4, -0.4, 5.0}) {
        const Result r = command(Mode::ACKERMANN, {vx, 0.2, wz}, start);
        EXPECT_EQ(r.shaped.y(), 0);
        EXPECT_NEAR(r.angles[FL], -r.angles[BL], 1e-9);
        EXPECT_NEAR(r.angles[FR], -r.angles[BR], 1e-9);
        EXPECT_EQ(sign(r.angles[FL]), sign(vx * wz));
        EXPECT_EQ(sign(r.angles[FR]), sign(vx * wz));
        EXPECT_LE(r.angles.abs().maxCoeff(), M_PI / 4 + 1e-9);
        for (const double speed : r.speeds) {
          EXPECT_EQ(sign(speed), sign(vx));
        }
      }
    }
  }
}

TEST(Kinematics, OmniKeepsTheWheelsParallelAndDoesNotRotate)
{
  for (const Array4d & start : STARTS) {
    for (int direction = 0; direction < 360; direction += 15) {
      const double a = direction * M_PI / 180;
      const Result r = command(Mode::OMNI, {0.3 * cos(a), 0.3 * sin(a), 0.7}, start);
      EXPECT_EQ(r.shaped.z(), 0);
      expect_near(r.angles, Array4d::Constant(r.angles[0]));
      expect_near(r.speeds, Array4d::Constant(r.speeds[0]));
    }
  }
}

TEST(Kinematics, SpinningInPlaceIsTheSameXInAckermannAndOmni)
{
  for (const double wz : {0.8, -0.8}) {
    const Result ackermann = command(Mode::ACKERMANN, {0, 0, wz});
    const Result omni = command(Mode::OMNI, {0, 0, wz});
    expect_near(ackermann.angles, omni.angles);
    expect_near(ackermann.speeds, omni.speeds);
    const double x = std::atan2(0.25, 0.185);
    expect_near(ackermann.angles, Array4d(-x, x, x, -x));
  }
}

TEST(Kinematics, ReversingInOmniDoesNotTurnTheWheels)
{
  const Result r = command(Mode::OMNI, {-0.3, 0, 0});
  expect_near(r.angles, Array4d::Zero(), 1e-9);
  expect_near(r.speeds, Array4d::Constant(-0.3));
}

TEST(Kinematics, StoppingHoldsTheAngles)
{
  const WheelCommands wheels = K.wheel_commands(Mode::OMNI, Vector3d::Zero(), STARTS[2]);
  expect_near(wheels.angles, STARTS[2]);
  EXPECT_TRUE(wheels.speeds.isZero(0.0));
}

TEST(Kinematics, LimitScalesTheWholeTwist)
{
  for (const Mode mode : {Mode::DIFFERENTIAL, Mode::ACKERMANN, Mode::OMNI}) {
    const Vector3d twist = K.shape(mode, false, {1.0, 0.5, 2.0});
    const Vector3d limited = K.limit(mode, twist, 0.5);
    const WheelCommands wheels = K.wheel_commands(mode, limited, Array4d::Zero());
    EXPECT_NEAR(wheels.speeds.abs().maxCoeff(), 0.5, 1e-9);
    expect_near(limited * twist.x(), twist * limited.x());
    expect_near(K.limit(mode, Vector3d::Zero(), 0.5), Vector3d::Zero());
  }
}

TEST(Kinematics, IntegratingAFullCircleReturnsToTheStart)
{
  Vector3d pose = Vector3d::Zero();
  for (int i = 0; i < 1000; ++i) {
    pose = anveshika_drive::integrate(pose, {0.001, 0.0, 2 * M_PI / 1000});
  }
  expect_near(pose, Vector3d::Zero(), 1e-6);
}

TEST(Kinematics, ModeNames)
{
  for (const Mode mode : {Mode::DIFFERENTIAL, Mode::ACKERMANN, Mode::OMNI}) {
    EXPECT_EQ(anveshika_drive::mode_from_name(anveshika_drive::to_name(mode)), mode);
  }
  EXPECT_FALSE(anveshika_drive::mode_from_name("sideways"));
}
