// Turns a path into velocity commands.
#ifndef ANVESHIKA_NAVIGATION__PATH_FOLLOWER_HPP_
#define ANVESHIKA_NAVIGATION__PATH_FOLLOWER_HPP_

#include <optional>
#include <vector>

#include "anveshika_navigation/hybrid_astar.hpp"

namespace anveshika_navigation
{

struct FollowerSettings
{
  double speed = 0.3;            // [m/s]
  double turn_speed = 0.6;       // [rad/s]
  double accel = 0.5;            // for slowing down before the end [m/s^2]
  double lookahead = 0.35;       // [m]
  double turning_radius = 0.45;  // the tightest that the rover can drive [m]
  double max_deviation = 0.35;   // from the path [m]
};

struct Command
{
  double linear = 0.0;   // [m/s]
  double angular = 0.0;  // [rad/s]
};

/// Follows the parts of a path one by one: each is driven forwards, backwards or is a spin.
class PathFollower
{
public:
  enum class State { FOLLOWING, FINISHED, OFF_PATH };

  explicit PathFollower(const FollowerSettings & settings = FollowerSettings());

  void follow(const std::vector<PathPoint> & points);

  /// The command for a pose. Zero unless the state is FOLLOWING afterwards.
  Command update(const Pose & pose);

  State state() const {return state_;}

  /// The rest of the path, starting from a pose.
  std::vector<PathPoint> remaining(const Pose & pose) const;

  /// The motion that the rover is busy with.
  std::optional<Motion> motion() const;

private:
  bool drive(const Pose & pose, Command & command);
  bool spin(const Pose & pose, Command & command) const;
  void start_part();

  FollowerSettings settings_;
  std::vector<PathPoint> points_;
  size_t next_ = 0;  // point that is being driven to
  size_t end_ = 0;   // last point of this part
  State state_ = State::FINISHED;
};

}  // namespace anveshika_navigation

#endif  // ANVESHIKA_NAVIGATION__PATH_FOLLOWER_HPP_
