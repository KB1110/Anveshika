// Turns the camera's separate sightings into one position that can be trusted.
#ifndef ANVESHIKA_MISSION__TARGET_HPP_
#define ANVESHIKA_MISSION__TARGET_HPP_

#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

#include <Eigen/Core>

namespace anveshika_mission
{

/// A sample or a container.
struct Target
{
  Eigen::Vector3d centre = Eigen::Vector3d::Zero();
  Eigen::Vector3d axis = Eigen::Vector3d::UnitZ();  // along its length
  double diameter = 0.0;  // [m]
  double length = 0.0;    // [m]

  bool stands() const {return std::abs(axis.z()) > 0.7;}
};

/// The average of the sightings within radius of each other. If they show several things, it is
/// the one nearest to a place. Empty if there are fewer than least sightings of it.
std::optional<Target> average(
  const std::vector<Target> & sightings, const Eigen::Vector3d & place, double radius,
  size_t least);

/// Those within a distance of a place.
std::vector<Target> near(
  const std::vector<Target> & sightings, const Eigen::Vector3d & place, double distance);

}  // namespace anveshika_mission

#endif  // ANVESHIKA_MISSION__TARGET_HPP_
