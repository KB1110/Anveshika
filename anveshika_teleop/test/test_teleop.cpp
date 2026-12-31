#include <gtest/gtest.h>

#include <cmath>

#include "anveshika_teleop/driving.hpp"
#include "anveshika_teleop/keys.hpp"

using namespace anveshika_teleop;  // NOLINT
using anveshika_drive::DriveKinematics;
using Eigen::Vector3d;

namespace
{
constexpr double DEG = M_PI / 180;
const RoverSettings ROVER;
const DriveKinematics KINEMATICS(
  ROVER.wheelbase, ROVER.track, ROVER.max_ackermann_steer * DEG, ROVER.skid_factor);

Driving press(const std::string & keys)
{
  Driving driving;
  for (const char key : keys) {
    EXPECT_TRUE(driving.press(key)) << key;
  }
  return driving;
}

/// What the drive node makes of it.
anveshika_drive::WheelCommands wheels(const Driving & driving)
{
  const Vector3d twist = driving.twist();
  const bool spin = KINEMATICS.is_spin(driving.mode(), twist);
  const Vector3d shaped = KINEMATICS.shape(driving.mode(), spin, twist);
  EXPECT_LT((shaped - twist).norm(), 1e-9) << "the mode cannot do " << twist.transpose();
  return KINEMATICS.wheel_commands(driving.mode(), shaped, Eigen::Array4d::Zero());
}

void expect_twist(const std::string & keys, double x, double y, double turn)
{
  const Vector3d twist = press(keys).twist();
  EXPECT_LT((twist - Vector3d(x, y, turn)).norm(), 2e-4) << keys << ": " << twist.transpose();
}
}  // namespace

TEST(Keys, UpperAndLowerCaseAreTheSame)
{
  KeyReader reader;
  EXPECT_EQ(reader.read("wasdqeikjlbnmx"), reader.read("WASDQEIKJLBNMX"));
  EXPECT_EQ(reader.read("WaX"), "wax");
}

TEST(Keys, NumpadWorksWithAndWithoutNumLock)
{
  KeyReader reader;
  EXPECT_EQ(reader.read("0123456789/*-+"), "0123456789/*-+");
  EXPECT_EQ(
    reader.read("\x1b[2~\x1b[F\x1b[B\x1b[6~\x1b[D\x1b[E\x1b[C\x1b[H\x1b[A\x1b[5~"), "0123456789");
  EXPECT_EQ(reader.read("\x1bOH\x1bOF\x1b[1~\x1b[4~"), "7171");
}

TEST(Keys, SequencesNeverDriveTheRover)
{
  KeyReader reader;
  // An arrow is not an a or d, also if it arrives in parts
  EXPECT_EQ(reader.read("\x1b"), "");
  EXPECT_EQ(reader.read("["), "");
  EXPECT_EQ(reader.read("D"), "4");
  EXPECT_EQ(reader.read("\x1b[3~\x1b[1;5Q\x1bOS\x1b[200~"), "");
  // Stopping works right after Escape
  EXPECT_EQ(reader.read("\x1bx"), "x");
  EXPECT_EQ(reader.read("\r\n \t\x7f\xc3\xa4"), "");
}

TEST(Keys, NoticesTheTerminalsAnswer)
{
  KeyReader reader;
  EXPECT_EQ(reader.read("w\x1b[0nx"), std::string("w") + ANSWER + "x");
}

TEST(Driving, StandsUntilAKeyAndAfterX)
{
  EXPECT_FALSE(Driving().moves());
  for (const char key : std::string("wasdqe")) {
    Driving driving = press(std::string(1, key));
    EXPECT_TRUE(driving.moves());
    driving.press('x');
    EXPECT_FALSE(driving.moves());
    EXPECT_LT(driving.twist().norm(), 2e-4);
  }
  EXPECT_FALSE(Driving().press('5'));
  EXPECT_FALSE(Driving().press('z'));
}

TEST(Driving, GoesTheRightWayInEachMode)
{
  expect_twist("w", 0.1, 0.0, 0.0);
  expect_twist("s", -0.1, 0.0, 0.0);
  expect_twist("nw", 0.1, 0.0, 0.0);
  expect_twist("na", 0.0, 0.1, 0.0);
  expect_twist("nd", 0.0, -0.1, 0.0);
  expect_twist("ns", -0.1, 0.0, 0.0);
  expect_twist("mw", 0.1, 0.0, 0.0);
  for (const std::string mode : {"b", "m"}) {
    for (const char key : {'a', 'd', 'q', 'e'}) {
      const Vector3d twist = press(mode + key).twist();
      const bool left = key == 'a' || key == 'q', in_place = key == 'q' || key == 'e';
      EXPECT_GT(left ? twist.z() : -twist.z(), 0.1) << mode << key;
      EXPECT_NEAR(twist.x(), in_place ? 0.0 : 0.1, 1e-9);
    }
  }
}

TEST(Driving, SteersTheWheelsInStepsOf5Degrees)
{
  // Also while the rover stands. Order: front left, back left, front right, back right
  EXPECT_NEAR(wheels(press("j")).angles[0], 5 * DEG, 1e-6);
  EXPECT_NEAR(wheels(press("jjj")).angles[0], 15 * DEG, 1e-6);
  EXPECT_NEAR(wheels(press("jjj")).angles[1], -15 * DEG, 1e-6);
  EXPECT_NEAR(wheels(press("llw")).angles[2], -10 * DEG, 1e-6);
  EXPECT_NEAR(wheels(press("jjjs")).angles[0], 15 * DEG, 1e-6);
  EXPECT_NEAR(wheels(press("jjll")).angles[0], 0.0, 1e-6);
  for (int i = 0; i < 4; ++i) {
    EXPECT_NEAR(wheels(press("njj")).angles[i], 10 * DEG, 1e-6);
    EXPECT_NEAR(wheels(press("nlw")).angles[i], -5 * DEG, 1e-6);
    EXPECT_NEAR(wheels(press("mjj")).angles[i], 0.0, 1e-9);
  }
  EXPECT_LT(wheels(press("jjj")).speeds.abs().maxCoeff(), 2e-4);
}

TEST(Driving, StaysWithinTheSteeringRange)
{
  EXPECT_EQ(press(std::string(40, 'j')).steer(), 45);
  EXPECT_EQ(press(std::string(40, 'l')).steer(), -45);
  EXPECT_EQ(press("n" + std::string(40, 'j')).steer(), 90);
  // From left, which is all the way to the left, back to straight ahead
  EXPECT_EQ(press("al").steer(), 40);
  EXPECT_TRUE(press("al").moves());
  EXPECT_EQ(press("ndj").steer(), -85);
}

TEST(Driving, ChangesSpeedWithinTheLimits)
{
  EXPECT_NEAR(press("wi").twist().x(), 0.12, 1e-9);
  EXPECT_NEAR(press("wk").twist().x(), 0.08, 1e-9);
  EXPECT_NEAR(press("w" + std::string(40, 'i')).twist().x(), 0.18, 1e-9);
  EXPECT_NEAR(press("w" + std::string(40, 'k')).twist().x(), 0.02, 1e-9);
}

TEST(Driving, ChangingTheModeStopsAndStraightens)
{
  const Driving driving = press("jjwn");
  EXPECT_EQ(driving.mode(), Mode::OMNI);
  EXPECT_FALSE(driving.moves());
  EXPECT_EQ(driving.steer(), 0);
}
