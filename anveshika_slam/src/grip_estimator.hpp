// How well the wheels grip, from comparing their speed with the camera's.
#ifndef GRIP_ESTIMATOR_HPP_
#define GRIP_ESTIMATOR_HPP_

#include <algorithm>
#include <cmath>
#include <deque>
#include <optional>
#include <utility>

#include <Eigen/Core>

namespace anveshika_slam
{

/// Speeds are along the rover's x and y [m/s], times in [s].
class GripEstimator
{
public:
  void add_wheels(double time, const Eigen::Vector2d & speed)
  {
    if (!wheels_.empty() && time < wheels_.back().first) {  // the simulation was restarted
      *this = GripEstimator();
    }
    wheels_.emplace_back(time, speed);
    while (time - wheels_.front().first > HISTORY) {
      wheels_.pop_front();
    }
    if (speed.norm() < STANDING) {
      if (!standing_since_) {
        standing_since_ = time;
      } else if (time - *standing_since_ > FORGET_AFTER) {
        forget();
      }
      return;
    }
    standing_since_.reset();
    if (speed.dot(direction_) <= 0.0) {  // backing off downhill, the wheels grip again
      forget();
    }
    direction_ = speed.normalized();
  }

  /// The camera's estimate arrives later than the wheels', so give the time of the picture.
  void add_camera(double time, const Eigen::Vector2d & speed)
  {
    const double dt = camera_time_ ? std::clamp(time - *camera_time_, 0.0, LONGEST_STEP) : 0.0;
    camera_time_ = time;
    const auto wheels = std::find_if(
      wheels_.rbegin(), wheels_.rend(), [time](const auto & w) {return w.first <= time;});
    if (wheels == wheels_.rend() || wheels->second.norm() < STANDING ||
      wheels->second.dot(direction_) <= 0.0)
    {
      return;
    }
    const double keep = std::exp(-dt / MEMORY);
    rolled_ = keep * rolled_ + dt * wheels->second.norm();
    moved_ = keep * moved_ + dt * speed.dot(wheels->second.normalized());
    if (rolled_ > LEAST_ROLLED) {
      const double grip = std::clamp(moved_ / rolled_, 0.0, 1.0);
      grip_ = grip > GOOD_GRIP ? 1.0 : grip;
    }
  }

  /// The part of the wheels' speed that moves the rover: 1 without slipping. While the camera
  /// does not see the ground, this stays as it was.
  double grip() const {return grip_;}

private:
  static constexpr double HISTORY = 2.0;        // [s]
  static constexpr double STANDING = 0.03;      // [m/s], slower than this is standing still
  static constexpr double FORGET_AFTER = 1.0;   // [s] of standing still
  static constexpr double LONGEST_STEP = 0.2;   // [s]
  static constexpr double MEMORY = 0.7;         // [s], evens out the camera's noise
  static constexpr double LEAST_ROLLED = 0.05;  // [m], before judging
  static constexpr double GOOD_GRIP = 0.75;     // the camera is not exact enough to correct less

  void forget()
  {
    rolled_ = moved_ = 0.0;
    grip_ = 1.0;
  }

  std::deque<std::pair<double, Eigen::Vector2d>> wheels_;
  std::optional<double> camera_time_, standing_since_;
  Eigen::Vector2d direction_ = Eigen::Vector2d::Zero();
  double rolled_ = 0.0, moved_ = 0.0;  // lately [m]
  double grip_ = 1.0;
};

}  // namespace anveshika_slam

#endif  // GRIP_ESTIMATOR_HPP_
