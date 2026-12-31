#include "anveshika_arm/planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace anveshika_arm
{

using Eigen::Vector3d;

namespace
{
constexpr double DEG = M_PI / 180.0;
constexpr double UPPER_ARM_RADIUS = 0.028;  // [m]
constexpr double FOREARM_RADIUS = 0.025;    // [m]
constexpr double HAND_RADIUS = 0.040;       // [m]
constexpr double FINGER_LENGTH = 0.095;     // [m]
constexpr double FINGER_OFFSET = 0.040;     // [m], from the hand's middle to a finger's outside
constexpr double SPACING = 0.02;            // [m], between the points that are checked
constexpr double ANGLE_SPACING = 2 * DEG;   // between the angles that are checked
constexpr double MAX_PULL_BACK = 0.015;     // [m], holding the sample nearer to the fingertips
// Of the fingertips above the ground, at least [m]. Rough ground is not as level as the sample that
// lies on it, and the claw cannot close if the tips dig in
constexpr double TIP_HEIGHT = 0.010;
constexpr double LEAST_TILT = 80 * DEG;      // of the hand, from straight up
constexpr double NOTHING_BELOW = -10.0;     // [m]

Cylinder in_rover(const Held & held, const Posture & p)
{
  Cylinder c = held.sample;
  c.centre = p.grasp + p.hand * c.centre;
  c.axis = p.hand * c.axis;
  return c;
}

/// Half the height of a cylinder as it lies.
double half_height(const Cylinder & c)
{
  const double upright = std::min(std::abs(c.axis.z()), 1.0);
  return upright * c.length / 2 + std::sqrt(1 - upright * upright) * c.radius;
}

/// Where a finger starts, and its tip. side is 1 or -1, claw as in arm.xacro.
std::pair<Vector3d, Vector3d> finger(const Posture & p, double side, double claw)
{
  const Vector3d start =
    p.tip - FINGER_LENGTH * p.approach() + side * FINGER_OFFSET * p.closing();
  return {start, start + FINGER_LENGTH *
    (std::cos(claw) * p.approach() + side * std::sin(claw) * p.closing())};
}

/// The lowest that a fingertip gets while the claw closes from an angle.
double lowest_tip(const Posture & p, double claw)
{
  double lowest = INFINITY;
  for (const double side : {-1.0, 1.0}) {
    for (const double angle : {claw, claw / 2, 0.0}) {
      lowest = std::min(lowest, finger(p, side, angle).second.z());
    }
  }
  return lowest;
}

std::vector<Angles> between(const Angles & from, const Angles & to)
{
  const int count = 1 + std::ceil((to - from).cwiseAbs().maxCoeff() / ANGLE_SPACING);
  std::vector<Angles> path;
  for (int i = 0; i <= count; ++i) {
    path.push_back(from + (to - from) * i / count);
  }
  return path;
}
}  // namespace

Angles Step::at(double time) const
{
  const double part =
    duration > 0.0 ? 0.5 - 0.5 * std::cos(M_PI * std::clamp(time / duration, 0.0, 1.0)) : 1.0;
  const double index = part * (path.size() - 1);
  const size_t before = std::min<size_t>(index, path.size() - 1);
  const size_t after = std::min(before + 1, path.size() - 1);
  return path[before] + (path[after] - path[before]) * (index - before);
}

Planner::Planner(const ArmModel & model, const Boxes & rover, const PlannerSettings & settings)
: model_(model), rover_(rover), settings_(settings) {}

bool Planner::is_clear(const Angles & angles, const Surroundings & around) const
{
  if (!model_.within_limits(angles)) {
    return false;
  }
  const Posture p = posture(model_, angles);
  const auto clear = [&](const Vector3d & point, double radius) {
      radius += settings_.clearance;
      const auto away = [&](const Eigen::AlignedBox3d & box) {
          return box.exteriorDistance(point) > radius;
        };
      return point.z() - around.ground > radius &&
             std::all_of(rover_.begin(), rover_.end(), away) &&
             std::all_of(around.boxes.begin(), around.boxes.end(), away);
    };
  const auto line_clear = [&](const Vector3d & from, const Vector3d & to, double radius) {
      const int count = 1 + std::ceil((to - from).norm() / SPACING);
      for (int i = 0; i <= count; ++i) {
        if (!clear(from + (to - from) * i / count, radius)) {
          return false;
        }
      }
      return true;
    };
  const Vector3d knuckles = p.tip - p.approach() * FINGER_LENGTH;
  if (!line_clear(p.shoulder, p.elbow, UPPER_ARM_RADIUS) ||
    !line_clear(p.elbow, p.wrist, FOREARM_RADIUS) || !line_clear(p.wrist, knuckles, HAND_RADIUS))
  {
    return false;
  }
  for (const double side : {-1.0, 1.0}) {
    const auto [start, tip] = finger(p, side, around.claw);
    // The fingertips go nearer to the ground than anything else
    if (!line_clear(start, tip, TIP_HEIGHT - settings_.clearance - 0.001)) {
      return false;
    }
  }
  if (around.held) {
    const Cylinder sample = in_rover(*around.held, p);
    const Vector3d half = sample.axis * sample.length / 2;
    if (sample.centre.z() - half_height(sample) - around.ground < -0.001) {
      return false;
    }
    const auto away = [&](const Eigen::AlignedBox3d & box) {
        for (double at = -1.0; at < 1.01; at += 0.2) {
          if (box.exteriorDistance(sample.centre + at * half) <
            sample.radius + settings_.clearance)
          {
            return false;
          }
        }
        return true;
      };
    return std::all_of(rover_.begin(), rover_.end(), away) &&
           std::all_of(around.boxes.begin(), around.boxes.end(), away);
  }
  return true;
}

bool Planner::is_clear(
  const Angles & angles, const std::optional<Held> & held, double claw) const
{
  return is_clear(angles, Surroundings{NOTHING_BELOW, {}, held ? &*held : nullptr, claw});
}

bool Planner::is_clear(const std::vector<Angles> & path, const Surroundings & around) const
{
  return std::all_of(
    path.begin(), path.end(), [&](const Angles & a) {return is_clear(a, around);});
}

Step Planner::step(
  const std::string & stage, std::vector<Angles> path, double claw, double distance) const
{
  Angles turned = Angles::Zero();
  for (size_t i = 1; i < path.size(); ++i) {
    turned += (path[i] - path[i - 1]).cwiseAbs();
  }
  // Step::at() is faster than the mean halfway
  const double duration = M_PI_2 *
    std::max(turned.maxCoeff() / settings_.joint_speed, distance / settings_.hand_speed);
  return {stage, std::move(path), claw, duration};
}

std::optional<std::vector<Step>> Planner::move(
  const std::string & stage, const Angles & from, const Angles & to, double claw,
  const Surroundings & around) const
{
  const auto direct = between(from, to);
  if (is_clear(direct, around)) {
    return std::vector<Step>{step(stage, direct, claw, 0.0)};
  }
  for (const double base : {to[BASE], from[BASE]}) {
    for (const double roll : {to[WRIST_ROLL], from[WRIST_ROLL]}) {
      for (const double shoulder : {-60.0, -30.0, 0.0}) {
        for (const double elbow : {60.0, 90.0, 120.0}) {
          Angles raised;
          raised << base, shoulder * DEG, elbow * DEG, roll,
            (100.0 - shoulder - elbow) * std::cos(roll) * DEG;
          const auto first = between(from, raised), second = between(raised, to);
          if (is_clear(first, around) && is_clear(second, around)) {
            return std::vector<Step>{
              step(stage, first, claw, 0.0), step(stage, second, claw, 0.0)};
          }
        }
      }
    }
  }
  return std::nullopt;
}

std::optional<std::vector<Angles>> Planner::straight(
  const Vector3d & from, const Vector3d & to, const Vector3d & axis, const Hold & hold,
  double former_roll) const
{
  const int count = 1 + std::ceil((to - from).norm() / 0.01);
  std::vector<Angles> path;
  for (int i = 0; i <= count; ++i) {
    const auto angles =
      reach_across(model_, from + (to - from) * i / count, axis, hold, former_roll);
    if (!angles) {
      return std::nullopt;
    }
    // The hand must not flip over on the way
    if (!path.empty() && (*angles - path.back()).cwiseAbs().maxCoeff() > 0.5) {
      return std::nullopt;
    }
    path.push_back(*angles);
    former_roll = (*angles)[WRIST_ROLL];
  }
  return path;
}

std::optional<PickPlan> Planner::pick(const Angles & from, const Cylinder & sample) const
{
  std::vector<Hold> holds;
  for (double tilt = LEAST_TILT; tilt < 180.5 * DEG; tilt += 5 * DEG) {
    holds.push_back({Hold::TILT, tilt});
  }
  for (double pitch = -50 * DEG; pitch < 50.5 * DEG; pitch += 10 * DEG) {
    holds.push_back({Hold::PITCH, pitch});
  }
  struct Grasp
  {
    double cost, tilt, along;
    Hold hold;
  };
  std::vector<Grasp> grasps;
  for (const Hold & hold : holds) {
    for (const double along : {0.0, 0.03, -0.03, 0.06, -0.06}) {
      if (std::abs(along) > sample.length / 2 - 0.03) {
        continue;
      }
      const auto angles =
        reach_across(model_, sample.centre + along * sample.axis, sample.axis, hold);
      if (!angles) {
        continue;
      }
      const Vector3d approach = posture(model_, *angles).approach();
      const double tilt = std::acos(std::clamp(approach.z(), -1.0, 1.0));
      const double across = approach.cross(sample.axis).norm();
      if (across < 0.6 || tilt < LEAST_TILT - 1e-3) {  // from the sample's end, or from below
        continue;
      }
      // Best is across the sample and at its middle, and from above if it is all the same
      grasps.push_back(
        {(1 - across) + 3 * std::abs(along) + 0.05 * (M_PI - tilt), tilt, along, hold});
    }
  }
  std::stable_sort(
    grasps.begin(), grasps.end(), [](const auto & a, const auto & b) {return a.cost < b.cost;});

  const double ground = sample.centre.z() - half_height(sample);
  for (const auto & grasp : grasps) {
    Vector3d at = sample.centre + grasp.along * sample.axis;
    auto grasping = reach_across(model_, at, sample.axis, grasp.hold);
    Vector3d ahead_of_it = posture(model_, *grasping).approach();
    // Keep the fingertips off the ground
    const double low =
      ground + TIP_HEIGHT - lowest_tip(posture(model_, *grasping), settings_.claw_open);
    if (low > 0.0) {
      const double back = ahead_of_it.z() < -0.1 ? low / -ahead_of_it.z() : 1.0;
      if (back > MAX_PULL_BACK) {
        continue;
      }
      at -= back * ahead_of_it;
      grasping = reach_across(model_, at, sample.axis, grasp.hold);
      if (!grasping) {
        continue;
      }
      ahead_of_it = posture(model_, *grasping).approach();
    }
    // Backwards from the sample, so that it ends there with the wrist as it was found above
    const Vector3d before = at - settings_.approach * ahead_of_it;
    const double roll = (*grasping)[WRIST_ROLL];
    auto approach = straight(at, before, sample.axis, grasp.hold, roll);
    const auto lift = straight(
      at, at + settings_.lift * Vector3d::UnitZ(), sample.axis, grasp.hold, roll);
    if (!approach || !lift) {
      continue;
    }
    std::reverse(approach->begin(), approach->end());
    Surroundings around{ground, {}, nullptr, settings_.claw_open};
    if (!is_clear(*approach, around)) {
      continue;
    }
    // On the way there, the sample itself is in the way as well
    Surroundings on_the_way = around;
    const Vector3d half = sample.axis.cwiseAbs() * sample.length / 2 +
      Vector3d::Constant(sample.radius);
    on_the_way.boxes.emplace_back(sample.centre - half, sample.centre + half);
    const auto there = move(
      "Moving to the sample", from, approach->front(), settings_.claw_open, on_the_way);
    if (!there) {
      continue;
    }

    PickPlan result;
    const Posture p = posture(model_, approach->back());
    result.held.tilt = grasp.tilt;
    result.held.sample = sample;
    result.held.sample.centre = p.hand.transpose() * (sample.centre - p.grasp);
    result.held.sample.axis = p.hand.transpose() * sample.axis;
    around.held = &result.held;
    around.claw = 0.0;
    if (!is_clear(*lift, around)) {
      continue;
    }
    std::optional<std::vector<Step>> home;
    for (const double roll : {settings_.stowed[WRIST_ROLL], 0.0, -settings_.stowed[WRIST_ROLL]}) {
      Angles carrying = settings_.stowed;
      carrying[WRIST_ROLL] = roll;
      home = move("Stowing", lift->back(), carrying, settings_.claw_closed, around);
      if (home) {
        break;
      }
    }
    if (!home) {
      continue;
    }
    auto & motion = result.motion;
    motion = *there;
    motion.push_back(
      step("Approaching the sample", *approach, settings_.claw_open, settings_.approach));
    motion.push_back(
      {"Closing the claw", {approach->back()}, settings_.claw_closed, settings_.claw_time});
    motion.push_back(step("Lifting", *lift, settings_.claw_closed, settings_.lift));
    motion.insert(motion.end(), home->begin(), home->end());
    return result;
  }
  return std::nullopt;
}

std::optional<Motion> Planner::place(
  const Angles & from, const std::optional<Held> & held, const Vector3d & rim, double diameter,
  double height) const
{
  const Vector3d target = rim - model_.shoulder;
  const Vector3d ahead = Vector3d(target.x(), target.y(), 0.0).normalized();
  const Vector3d closing(-ahead.y(), ahead.x(), 0.0);
  const Vector3d half(diameter / 2, diameter / 2, 0.0);
  Surroundings around{rim.z() - height, {}, held ? &*held : nullptr, 0.0};
  around.boxes.emplace_back(rim - half - Vector3d(0, 0, height), rim + half);

  // Best is with the hand as it was when it picked up the sample
  std::vector<double> tilts;
  for (double tilt = LEAST_TILT; tilt < 180.5 * DEG; tilt += 5 * DEG) {
    tilts.push_back(tilt);
  }
  const double best = held ? held->tilt : 135 * DEG;
  std::stable_sort(
    tilts.begin(), tilts.end(),
    [best](double a, double b) {return std::abs(a - best) < std::abs(b - best);});
  for (const double tilt : tilts) {
    Posture p;
    p.hand.col(2) = std::sin(tilt) * ahead + std::cos(tilt) * Vector3d::UnitZ();
    p.hand.col(1) = closing;
    p.hand.col(0) = closing.cross(p.hand.col(2));
    // Put the sample's middle over the container's, and its lowest point above the rim
    p.grasp = rim;
    double low = (p.hand.col(2) * (model_.tip - model_.grasp)).z();
    if (held) {
      const Cylinder sample = in_rover(*held, p);
      p.grasp -= Vector3d(sample.centre.x() - rim.x(), sample.centre.y() - rim.y(), 0.0);
      low = std::min(low, sample.centre.z() - half_height(sample) - rim.z());
    }
    p.grasp.z() += settings_.drop_height - low;
    const auto above = reach_ahead(model_, p.grasp, tilt);
    if (!above) {
      continue;
    }
    const auto there =
      move("Moving over the container", from, *above, settings_.claw_closed, around);
    Surroundings empty = around;
    empty.held = nullptr;
    empty.claw = settings_.claw_open;
    const auto home =
      move("Stowing", *above, settings_.stowed, settings_.claw_open, empty);
    if (!there || !home) {
      continue;
    }
    Motion motion = *there;
    motion.push_back({"Dropping", {*above}, settings_.claw_open, settings_.claw_time});
    motion.insert(motion.end(), home->begin(), home->end());
    motion.push_back(
      {"Closing the claw", {settings_.stowed}, settings_.claw_closed, settings_.claw_time});
    return motion;
  }
  return std::nullopt;
}

std::optional<Motion> Planner::stow(const Angles & from, const std::optional<Held> & held) const
{
  const Surroundings around{NOTHING_BELOW, {}, held ? &*held : nullptr, 0.0};
  return move("Stowing", from, settings_.stowed, settings_.claw_closed, around);
}

}  // namespace anveshika_arm
