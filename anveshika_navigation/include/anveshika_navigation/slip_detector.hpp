// Notices when the wheels turn but the rover hardly moves.
#ifndef ANVESHIKA_NAVIGATION__SLIP_DETECTOR_HPP_
#define ANVESHIKA_NAVIGATION__SLIP_DETECTOR_HPP_

#include <algorithm>
#include <optional>

#include <Eigen/Core>

namespace anveshika_navigation
{

class SlipDetector
{
public:
  /// Slipping is moving less than a part of the distance [m] that the wheels rolled.
  explicit SlipDetector(double distance = 0.9, double part = 0.5)
  : distance_(distance), part_(part) {}

  void reset() {start_.reset();}

  /// Call for every new position on the map, with the distance that the wheels rolled since
  /// the last call. Reset it when the rover changes direction.
  bool update(const Eigen::Vector2d & position, double rolled)
  {
    if (!start_) {
      start_ = position;
      rolled_ = 0.0;
      return false;
    }
    rolled_ += rolled;
    if (rolled_ < distance_) {
      return false;
    }
    const bool slipping = (position - *start_).norm() < part_ * rolled_;
    start_ = position;
    rolled_ = 0.0;
    return slipping;
  }

private:
  double distance_, part_;
  std::optional<Eigen::Vector2d> start_;
  double rolled_ = 0.0;
};

/// Notices slipping from the wheels' grip, which comes from comparing them with the camera. The
/// quickest way, but it needs the camera to see the ground when the slipping starts.
class GripDetector
{
public:
  /// Slipping is having less grip than this for a distance [m] that the wheels rolled.
  explicit GripDetector(double distance = 0.3, double part = 0.5)
  : distance_(distance), part_(part) {}

  void reset() {rolled_ = 0.0;}

  /// Call with the distance that the wheels rolled since the last call.
  bool update(double grip, double rolled)
  {
    rolled_ = std::max(rolled_ + (grip < part_ ? rolled : -rolled), 0.0);
    return rolled_ > distance_;
  }

private:
  double distance_, part_;
  double rolled_ = 0.0;  // with bad grip
};

/// Notices slipping on a climb where the camera sees no ground. SLAM only has the wheels to go
/// by there, so it follows them even when they slip.
///
/// With the nose up, the camera loses the ground only shortly before a crest. A rover that
/// really moves is over it soon, and its nose comes down.
class BlindClimbDetector
{
public:
  explicit BlindClimbDetector(double distance = 1.2)
  : distance_(distance) {}

  void reset() {rolled_ = 0.0;}

  /// Call with the distance that the wheels rolled forwards since the last call.
  bool update(bool blind, bool nose_up, double rolled)
  {
    rolled_ = blind && nose_up ? rolled_ + rolled : 0.0;
    return rolled_ > distance_;
  }

private:
  double distance_;
  double rolled_ = 0.0;
};

}  // namespace anveshika_navigation

#endif  // ANVESHIKA_NAVIGATION__SLIP_DETECTOR_HPP_
