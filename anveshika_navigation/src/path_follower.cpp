#include "anveshika_navigation/path_follower.hpp"

#include <algorithm>
#include <cmath>

namespace anveshika_navigation
{

constexpr double CLOSE_ENOUGH = 0.03;        // [m]
constexpr double SPUN_ENOUGH = 0.05;         // [rad]
constexpr double MIN_SPEED = 0.05;           // [m/s]
constexpr double MIN_TURN_SPEED = 0.15;      // [rad/s]
constexpr double SPIN_GAIN = 2.0;            // [1/s]

namespace
{

Eigen::Vector2d heading(double yaw) {return {std::cos(yaw), std::sin(yaw)};}

}  // namespace

PathFollower::PathFollower(const FollowerSettings & settings)
: settings_(settings)
{
}

void PathFollower::follow(const std::vector<PathPoint> & points)
{
  points_ = points;
  next_ = 1;
  state_ = State::FOLLOWING;
  start_part();
}

void PathFollower::start_part()
{
  if (next_ >= points_.size()) {
    state_ = State::FINISHED;
    return;
  }
  end_ = next_;
  while (end_ + 1 < points_.size() && points_[end_ + 1].motion == points_[next_].motion) {
    ++end_;
  }
}

std::optional<Motion> PathFollower::motion() const
{
  if (state_ != State::FOLLOWING) {
    return std::nullopt;
  }
  return points_[next_].motion;
}

std::vector<PathPoint> PathFollower::remaining(const Pose & pose) const
{
  std::vector<PathPoint> rest;
  if (state_ == State::FOLLOWING) {
    rest.push_back({pose, points_[next_].motion});
    // In a spin, only its end matters
    const size_t from = points_[next_].motion == Motion::SPIN ? end_ : next_;
    rest.insert(rest.end(), points_.begin() + from, points_.end());
  }
  return rest;
}

Command PathFollower::update(const Pose & pose)
{
  Command command;
  while (state_ == State::FOLLOWING) {
    const bool busy = points_[next_].motion == Motion::SPIN ?
      spin(pose, command) : drive(pose, command);
    if (busy) {
      return command;
    }
    if (state_ == State::FOLLOWING) {
      next_ = end_ + 1;
      start_part();
    }
  }
  return Command();
}

bool PathFollower::spin(const Pose & pose, Command & command) const
{
  const double left = wrap(points_[end_].pose.yaw - pose.yaw);
  // A spin of more than half a turn is followed point by point at first
  double turn = 0.0;
  for (size_t i = next_; i <= end_; ++i) {
    turn += wrap(points_[i].pose.yaw - points_[i - 1].pose.yaw);
  }
  if (std::abs(left) < SPUN_ENOUGH) {
    return false;
  }
  const double speed =
    std::clamp(SPIN_GAIN * std::abs(left), MIN_TURN_SPEED, settings_.turn_speed);
  const bool long_way = std::abs(turn) > M_PI && turn * left < 0;
  command = {0.0, std::copysign(speed, long_way ? turn : left)};
  return true;
}

bool PathFollower::drive(const Pose & pose, Command & command)
{
  const double direction = points_[next_].motion == Motion::REVERSE ? -1.0 : 1.0;
  const auto away = [&](size_t i) {return (points_[i].pose.position - pose.position).norm();};
  while (next_ < end_ && away(next_ + 1) <= away(next_)) {
    ++next_;
  }
  if (away(next_) > settings_.max_deviation) {
    state_ = State::OFF_PATH;
    return false;
  }

  // How far it is to the end of this part, along the path
  const Pose & end = points_[end_].pose;
  const Eigen::Vector2d onward = direction * heading(end.yaw);
  double left = (points_[next_].pose.position - pose.position).dot(
    direction * heading(points_[next_].pose.yaw));
  for (size_t i = next_; i < end_; ++i) {
    left += (points_[i + 1].pose.position - points_[i].pose.position).norm();
  }
  if (left < CLOSE_ENOUGH) {
    return false;
  }

  // Aim at a point some way ahead, beyond the end if need be
  Eigen::Vector2d target = end.position +
    std::max(0.0, settings_.lookahead - away(end_)) * onward;
  for (size_t i = next_; i <= end_; ++i) {
    if (away(i) >= settings_.lookahead) {
      target = points_[i].pose.position;
      break;
    }
  }
  const Eigen::Vector2d offset = target - pose.position;
  const double sideways =
    offset.dot(Eigen::Vector2d(-std::sin(pose.yaw), std::cos(pose.yaw)));
  const double tightest = 1.0 / settings_.turning_radius;
  const double curvature = std::clamp(2 * sideways / offset.squaredNorm(), -tightest, tightest);

  double speed = std::min(settings_.speed, std::sqrt(2 * settings_.accel * left));
  if (std::abs(curvature) > 1e-6) {
    speed = std::min(speed, settings_.turn_speed / std::abs(curvature));
  }
  speed = std::max(speed, MIN_SPEED);
  command = {direction * speed, direction * speed * curvature};
  return true;
}

}  // namespace anveshika_navigation
