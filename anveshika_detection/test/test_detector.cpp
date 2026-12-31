#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "anveshika_detection/detector.hpp"

using namespace anveshika_detection;  // NOLINT
using Eigen::Vector3d;

namespace
{
constexpr double DEG = M_PI / 180.0;

struct Thing
{
  Vector3d centre, axis;
  double radius, length;
  cv::Vec3b colour;
  bool open = false;  // hollow, without a top
};

/// What the rover's camera sees of some cylinders on level ground, with noisy depth.
Picture draw(const std::vector<Thing> & things, double noise = 0.1, double tilt = 20 * DEG)
{
  Picture picture;
  picture.colour.create(1080, 1920, CV_8UC3);
  picture.depth.create(1080, 1920, CV_32F);
  picture.focal_x = picture.focal_y = 960 / std::tan(69.4 / 2 * DEG);
  picture.centre_x = 959.5;
  picture.centre_y = 539.5;
  Eigen::Matrix3d level;  // right, down and forward, in the rover's frame
  level << 0, 0, 1, -1, 0, 0, 0, -1, 0;
  picture.camera = Eigen::Translation3d(0.17, 0.03, 0.39) *
    Eigen::AngleAxisd(tilt, Vector3d::UnitY()) * Eigen::Quaterniond(level);
  std::mt19937 random(1);
  std::normal_distribution<float> error(0.0f, noise);
  const Vector3d eye = picture.camera.translation();
  for (int row = 0; row < 1080; ++row) {
    for (int column = 0; column < 1920; ++column) {
      const Vector3d ray = picture.camera.linear() * picture.ray(column, row);
      double nearest = ray.z() < 0.0 ? -eye.z() / ray.z() : 1e9;
      cv::Vec3b colour(90, 110, 130);
      const auto hit = [&](double t, const Thing & thing) {
          if (t > 0.0 && t < nearest) {
            nearest = t;
            colour = thing.colour;
          }
        };
      for (const auto & thing : things) {
        const Vector3d from = eye - thing.centre;
        const Vector3d d = ray - ray.dot(thing.axis) * thing.axis;
        const Vector3d o = from - from.dot(thing.axis) * thing.axis;
        const double a = d.squaredNorm(), b = d.dot(o);
        const double c = o.squaredNorm() - thing.radius * thing.radius;
        const double root = b * b - a * c;
        if (root > 0.0) {
          for (const double sign : {-1.0, 1.0}) {
            const double t = (-b + sign * std::sqrt(root)) / a;
            if (std::abs((from + t * ray).dot(thing.axis)) < thing.length / 2) {
              hit(t, thing);
            }
          }
        }
        for (const double end : {-0.5, 0.5}) {
          if (end > 0.0 && thing.open) {
            continue;
          }
          const double t = (end * thing.length - from.dot(thing.axis)) / ray.dot(thing.axis);
          const Vector3d at = from + t * ray;
          if ((at - at.dot(thing.axis) * thing.axis).norm() < thing.radius) {
            hit(t, thing);
          }
        }
      }
      picture.colour.at<cv::Vec3b>(row, column) = colour;
      picture.depth.at<float>(row, column) =
        nearest < 6.0 ? static_cast<float>(nearest) + error(random) : INFINITY;
    }
  }
  return picture;
}

Thing standing(double x, double y)
{
  return {{x, y, 0.1}, Vector3d::UnitZ(), 0.025, 0.2, {30, 20, 200}};
}
Thing lying(double x, double y, double yaw)
{
  return {{x, y, 0.025}, {std::cos(yaw), std::sin(yaw), 0}, 0.025, 0.2, {30, 20, 200}};
}
Thing container(double x, double y)
{
  return {{x, y, 0.15}, Vector3d::UnitZ(), 0.15, 0.3, {180, 40, 20}, true};
}

const Detector DETECTOR;
}  // namespace

TEST(Detector, MeasuresSamplesNearby)
{
  std::vector<Thing> things{standing(0.75, 0.0), standing(0.9, 0.3), standing(1.2, -0.4)};
  for (const double yaw : {0.0, 30.0, 60.0, 90.0, 120.0, 150.0}) {
    things.push_back(lying(0.8, 0.0, yaw * DEG));
    things.push_back(lying(1.0, -0.2, yaw * DEG));
  }
  for (const auto & thing : things) {
    SCOPED_TRACE(::testing::Message() << thing.centre.transpose() << ", axis " <<
      thing.axis.transpose());
    const auto found = DETECTOR.samples(draw({thing}).shrink(3));
    ASSERT_EQ(found.size(), 1u);
    EXPECT_LT((found[0].centre - thing.centre).norm(), 0.01);
    EXPECT_GT(std::abs(found[0].axis.dot(thing.axis)), std::cos(7 * DEG));
  }
}

TEST(Detector, FindsSamplesFarAway)
{
  for (const auto & thing : {standing(3.5, 0.8), lying(3.0, -0.5, 1.5), lying(3.0, 0.0, 0.0)}) {
    SCOPED_TRACE(::testing::Message() << thing.centre.transpose());
    const auto found = DETECTOR.samples(draw({thing}).shrink(3));
    ASSERT_EQ(found.size(), 1u);
    EXPECT_LT((found[0].centre - thing.centre).norm(), 0.1);
  }
}

TEST(Detector, MeasuresTheContainer)
{
  for (const auto & thing :
    {container(0.75, 0.0), container(1.2, 0.3), container(2.0, -0.5), container(4.0, 1.0)})
  {
    SCOPED_TRACE(::testing::Message() << thing.centre.transpose());
    const auto found = DETECTOR.container(draw({thing}).shrink(3));
    ASSERT_TRUE(found);
    EXPECT_LT(
      (found->centre - thing.centre).norm(), 0.015 * std::max(1.0, thing.centre.x()));
  }
}

TEST(Detector, IgnoresOtherThings)
{
  // The colours, but not the shapes
  Thing pipe = standing(1.2, 0.0);
  pipe.length = 0.6;
  pipe.centre.z() = 0.3;
  Thing ball = standing(1.2, 0.0);
  ball.radius = 0.1;
  Thing cup = container(1.2, 0.0);
  cup.radius = 0.05;
  cup.length = 0.1;
  cup.centre.z() = 0.05;
  EXPECT_TRUE(DETECTOR.samples(draw({pipe}).shrink(3)).empty());
  EXPECT_TRUE(DETECTOR.samples(draw({ball}).shrink(3)).empty());
  EXPECT_FALSE(DETECTOR.container(draw({cup}).shrink(3)));
  // Neither is there
  const auto empty = draw({}).shrink(3);
  EXPECT_TRUE(DETECTOR.samples(empty).empty());
  EXPECT_FALSE(DETECTOR.container(empty));
  // Not all of it is visible
  EXPECT_TRUE(DETECTOR.samples(draw({lying(0.6, 0.0, 0.0)}).shrink(3)).empty());
}

TEST(Detector, TellsSamplesAndContainerApart)
{
  const auto picture =
    draw({standing(1.0, 0.3), lying(1.1, -0.3, 1.0), container(1.6, 0.0)}).shrink(3);
  EXPECT_EQ(DETECTOR.samples(picture).size(), 2u);
  const auto found = DETECTOR.container(picture);
  ASSERT_TRUE(found);
  EXPECT_LT((found->centre - Vector3d(1.6, 0.0, 0.15)).norm(), 0.03);
}
