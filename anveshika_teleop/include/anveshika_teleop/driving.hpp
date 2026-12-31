// What the driving keys do.
#ifndef ANVESHIKA_TELEOP__DRIVING_HPP_
#define ANVESHIKA_TELEOP__DRIVING_HPP_

#include <string>

#include <Eigen/Dense>

#include "anveshika_drive/kinematics.hpp"

namespace anveshika_teleop
{

using anveshika_drive::Mode;

/// As in anveshika_drive/config/drive.yaml.
struct RoverSettings
{
  double wheelbase = 0.50;        // [m]
  double track = 0.37;            // [m]
  double max_ackermann_steer = 45.0;  // [deg]
  double skid_factor = 3.0;
  double max_wheel_speed = 0.18;  // [m/s]
};

class Driving
{
public:
  explicit Driving(const RoverSettings & settings = RoverSettings())
  : rover_(settings) {}

  /// w a s d q e: drive until x. i k: speed. j l: steer. b n m: mode. Returns false for others.
  bool press(char key);

  /// Stops, and points the wheels ahead for the next drive.
  void set_mode(Mode mode);
  void stop() {motion_ = Motion::NONE;}

  /// (vx, vy, wz). While the rover stands, a crawl that is too slow to notice, but which turns
  /// the wheels to where they are steered.
  Eigen::Vector3d twist() const;

  Mode mode() const {return mode_;}
  bool moves() const {return motion_ != Motion::NONE;}
  double speed() const {return speed_ / 100.0;}  // [m/s]
  int steer() const {return steer_;}             // [deg], left is positive
  std::string describe() const;

private:
  enum class Motion { NONE, FORWARD, LEFT, RIGHT, REVERSE, SPIN_LEFT, SPIN_RIGHT };

  void steer_by(int change);
  /// How far the wheels turn in this mode [deg].
  int max_steer() const;

  RoverSettings rover_;
  Mode mode_ = Mode::ACKERMANN;
  Motion motion_ = Motion::NONE;
  int speed_ = 10;  // [cm/s]
  int steer_ = 0;   // of the front inner wheel in ackermann, of all wheels in omni [deg]
};

}  // namespace anveshika_teleop

#endif  // ANVESHIKA_TELEOP__DRIVING_HPP_
