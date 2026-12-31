#include "anveshika_mission/target.hpp"

#include <algorithm>
#include <utility>

namespace anveshika_mission
{

namespace
{

double median(std::vector<double> values)
{
  const auto middle = values.begin() + values.size() / 2;
  std::nth_element(values.begin(), middle, values.end());
  return *middle;
}

template<typename Get>
double median(const std::vector<Target> & targets, Get get)
{
  std::vector<double> values;
  for (const Target & target : targets) {
    values.push_back(get(target));
  }
  return median(std::move(values));
}

}  // namespace

std::vector<Target> near(
  const std::vector<Target> & sightings, const Eigen::Vector3d & place, double distance)
{
  std::vector<Target> found;
  for (const Target & sighting : sightings) {
    if ((sighting.centre - place).norm() < distance) {
      found.push_back(sighting);
    }
  }
  return found;
}

std::optional<Target> average(
  const std::vector<Target> & sightings, const Eigen::Vector3d & place, double radius,
  size_t least)
{
  std::vector<Target> best;
  double nearest = INFINITY;
  for (const Target & sighting : sightings) {
    const auto group = near(sightings, sighting.centre, radius);
    const double away = (sighting.centre - place).norm();
    if (group.size() >= std::max<size_t>(least, 1) && away < nearest) {
      nearest = away;
      best = group;
    }
  }
  if (best.empty()) {
    return std::nullopt;
  }

  Target target;
  for (int i = 0; i < 3; ++i) {
    target.centre[i] = median(best, [i](const Target & t) {return t.centre[i];});
  }
  target.diameter = median(best, [](const Target & t) {return t.diameter;});
  target.length = median(best, [](const Target & t) {return t.length;});
  // An axis and its opposite mean the same
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  for (const Target & sighting : best) {
    sum += sighting.axis.dot(best.front().axis) < 0.0 ? -sighting.axis : sighting.axis;
  }
  target.axis = sum.normalized();
  return target;
}

}  // namespace anveshika_mission
