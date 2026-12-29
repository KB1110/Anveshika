#include "anveshika_navigation/hybrid_astar.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <utility>

namespace anveshika_navigation
{

constexpr double FAR = std::numeric_limits<double>::infinity();
constexpr int HEADINGS = 36;
constexpr int SAMPLES = 3;          // poses that are checked along each step of the search
constexpr double STEP = 0.24;       // [m]
constexpr double SPIN_STEP = M_PI / 12;
constexpr double ESCAPE = 1.0;      // [m], how far a start too close to no-go ground may matter
constexpr double ESCAPE_FACTOR = 5.0;  // makes such ground expensive
constexpr double SLACK = 0.03;      // [m], accepted loss of clearance: maps change a little

double wrap(double angle)
{
  return angle - 2 * M_PI * std::floor((angle + M_PI) / (2 * M_PI));
}

namespace
{

/// Drive along an arc, or spin if the distance is zero.
Pose move(const Pose & from, double distance, double turn)
{
  const double middle = from.yaw + turn / 2;
  return {from.position + distance * Eigen::Vector2d(std::cos(middle), std::sin(middle)),
    wrap(from.yaw + turn)};
}

struct Primitive
{
  Motion motion;
  double distance, turn;  // per sample
};

struct Node
{
  Pose pose;
  Primitive reached_by;
  double cost;
  bool clear;  // has had the full margin
  int parent;
};

}  // namespace

HybridAStar::HybridAStar(const PlannerSettings & settings)
: settings_(settings),
  circle_radius_(std::hypot(settings.length / 6, settings.width / 2)),
  circle_spacing_(settings.length / 3)
{
}

std::array<Eigen::Vector2d, 3> HybridAStar::circles(const Pose & pose) const
{
  const Eigen::Vector2d ahead =
    circle_spacing_ * Eigen::Vector2d(std::cos(pose.yaw), std::sin(pose.yaw));
  return {pose.position, pose.position + ahead, pose.position - ahead};
}

double HybridAStar::clearance(const PlanningMap & map, const Pose & pose) const
{
  double least = FAR;
  for (const Eigen::Vector2d & circle : circles(pose)) {
    least = std::min(least, map.distance(circle));
  }
  return least - circle_radius_;
}

double HybridAStar::ground_factor(const PlanningMap & map, const Eigen::Vector2d & place) const
{
  double cost = map.cost(place);
  if (cost < 0) {
    // Unseen ground next to a rock or ditch is probably more of the same
    const double suspicion = std::max(0.0, 1.0 - map.distance(place) / settings_.unknown_reach);
    cost = settings_.unknown_cost + suspicion * (NO_GO - settings_.unknown_cost);
  }
  return 1.0 + settings_.terrain_weight / 100 * cost;
}

double HybridAStar::closeness(double clearance) const
{
  return clearance < settings_.margin ? ESCAPE_FACTOR :
         1.0 + std::max(0.0, 1.0 - (clearance - settings_.margin) / settings_.comfort);
}

double HybridAStar::step_cost(
  const PlanningMap & map, const Pose & from, const Pose & to, Motion motion,
  double clearance) const
{
  if (motion == Motion::SPIN) {
    return settings_.spin_cost * std::abs(wrap(to.yaw - from.yaw)) * closeness(clearance);
  }
  double ground = 0.0;
  for (const Eigen::Vector2d & circle : circles(to)) {
    if (motion == Motion::REVERSE && map.cost(circle) == UNKNOWN) {
      return FAR;
    }
    ground += ground_factor(map, circle) / 3;
  }
  return (to.position - from.position).norm() * ground * closeness(clearance) *
         (motion == Motion::REVERSE ? settings_.reverse_factor : 1.0);
}

std::vector<float> HybridAStar::cost_to_go(
  const PlanningMap & map, const Eigen::Vector2d & goal, const Eigen::Vector2d & start) const
{
  // Dijkstra from the goal, for a rover without a heading
  const int width = map.width(), size = width * map.height();
  std::vector<float> factor(size), cost(size, FAR);
  for (int cell = 0; cell < size; ++cell) {
    const Eigen::Vector2d place = map.middle(cell);
    const double clearance = map.distance(place) - circle_radius_;
    const bool allowed =
      clearance >= settings_.margin - SLACK || (place - start).norm() < ESCAPE;
    factor[cell] = allowed ? ground_factor(map, place) * closeness(clearance) : FAR;
  }
  using Entry = std::pair<float, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
  cost[map.cell(goal)] = 0.0f;
  open.emplace(0.0f, map.cell(goal));
  while (!open.empty()) {
    const auto [reached, cell] = open.top();
    open.pop();
    if (reached > cost[cell]) {
      continue;
    }
    const int x = cell % width, y = cell / width;
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        const int nx = x + dx, ny = y + dy;
        if (nx < 0 || nx >= width || ny < 0 || ny >= map.height()) {
          continue;
        }
        const int next = ny * width + nx;
        const float length = map.resolution() * std::hypot(dx, dy);
        const float through = reached + length * (factor[cell] + factor[next]) / 2;
        if (through < cost[next]) {
          cost[next] = through;
          open.emplace(through, next);
        }
      }
    }
  }
  return cost;
}

std::optional<Path> HybridAStar::plan(
  const PlanningMap & map, const Pose & start, const Pose & goal,
  std::optional<Motion> current) const
{
  if (!map.inside(start.position) || !map.inside(goal.position)) {
    return std::nullopt;
  }
  const std::vector<float> to_go = cost_to_go(map, goal.position, start.position);
  if (!std::isfinite(to_go[map.cell(start.position)])) {
    return std::nullopt;
  }

  std::vector<Primitive> primitives;
  for (const double curvature : {0.0, 0.4, -0.4, 1.0, -1.0}) {
    const double turn = curvature / settings_.turning_radius * STEP / SAMPLES;
    primitives.push_back({Motion::FORWARD, STEP / SAMPLES, turn});
    primitives.push_back({Motion::REVERSE, -STEP / SAMPLES, -turn});
  }
  primitives.push_back({Motion::SPIN, 0.0, SPIN_STEP / SAMPLES});
  primitives.push_back({Motion::SPIN, 0.0, -SPIN_STEP / SAMPLES});

  const auto state = [&](const Pose & pose) {
      const double heading = (wrap(pose.yaw) + M_PI) / (2 * M_PI) * HEADINGS;
      return static_cast<size_t>(map.cell(pose.position)) * HEADINGS +
             std::min(static_cast<int>(heading), HEADINGS - 1);
    };
  std::vector<float> best(static_cast<size_t>(map.width()) * map.height() * HEADINGS, FAR);
  std::vector<Node> nodes;
  using Entry = std::pair<double, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;

  // A start that is too close to no-go ground must not get closer until it is clear: the
  // drive node's safety stop would not allow that
  const double start_clearance = clearance(map, start);
  const double least = std::min(settings_.margin - SLACK, start_clearance);
  nodes.push_back(
    {start, {current.value_or(Motion::FORWARD), 0.0, 0.0}, 0.0,
      start_clearance >= settings_.margin, -1});
  best[state(start)] = 0.0f;
  open.emplace(0.0, 0);

  int found = -1;
  for (int expansions = 0; !open.empty() && expansions < settings_.max_expansions; ++expansions) {
    const int index = open.top().second;
    open.pop();
    const Node node = nodes[index];
    if (node.cost > best[state(node.pose)] + 1e-4) {
      continue;
    }
    if ((node.pose.position - goal.position).norm() < settings_.goal_tolerance) {
      found = index;
      break;
    }
    for (const Primitive & primitive : primitives) {
      const bool first = index == 0 && !current;
      double cost = node.cost;
      if (primitive.motion != node.reached_by.motion && !first) {
        cost += settings_.switch_cost;
      }
      Pose pose = node.pose;
      bool clear = node.clear;
      for (int i = 0; i < SAMPLES && std::isfinite(cost); ++i) {
        const Pose next = move(pose, primitive.distance, primitive.turn);
        const double room = map.inside(next.position) ? clearance(map, next) : -FAR;
        if (room < (clear ? settings_.margin : least)) {
          cost = FAR;
          break;
        }
        clear = clear || room >= settings_.margin;
        cost += step_cost(map, pose, next, primitive.motion, room);
        pose = next;
      }
      if (!std::isfinite(cost)) {
        continue;
      }
      const float remaining = to_go[map.cell(pose.position)];
      float & known = best[state(pose)];
      if (std::isfinite(remaining) && cost < known - 1e-4) {
        known = cost;
        nodes.push_back({pose, primitive, cost, clear, index});
        open.emplace(cost + remaining, nodes.size() - 1);
      }
    }
  }
  if (found < 0) {
    return std::nullopt;
  }

  std::vector<Primitive> steps;
  for (int index = found; index > 0; index = nodes[index].parent) {
    steps.push_back(nodes[index].reached_by);
  }
  Path path;
  path.points.push_back({start, nodes[0].reached_by.motion});
  for (auto step = steps.rbegin(); step != steps.rend(); ++step) {
    for (int i = 0; i < SAMPLES; ++i) {
      const Pose next = move(path.points.back().pose, step->distance, step->turn);
      path.points.push_back({next, step->motion});
    }
  }
  const auto end = spin(map, path.points.back().pose, goal.yaw, least);
  path.points.insert(path.points.end(), end.begin(), end.end());
  path.cost = cost(map, path.points);
  return path;
}

std::vector<PathPoint> HybridAStar::spin(
  const PlanningMap & map, const Pose & from, double yaw, double least_clearance) const
{
  const double turn = wrap(yaw - from.yaw);
  // The short way round, or else the long way
  for (const double total : {turn, turn - std::copysign(2 * M_PI, turn)}) {
    const int count = std::max(1, static_cast<int>(std::ceil(std::abs(total) / SPIN_STEP)));
    std::vector<PathPoint> points;
    double room = FAR;
    for (int i = 1; i <= count; ++i) {
      points.push_back({move(from, 0.0, total * i / count), Motion::SPIN});
      room = std::min(room, clearance(map, points.back().pose));
    }
    if (room >= least_clearance) {
      return points;
    }
  }
  return {};
}

double HybridAStar::cost(const PlanningMap & map, const std::vector<PathPoint> & points) const
{
  if (points.empty()) {
    return 0.0;
  }
  const double margin = settings_.margin - SLACK;
  const double start_clearance = clearance(map, points.front().pose);
  const double least = std::min(margin, start_clearance - SLACK);
  bool clear = start_clearance >= margin;
  double total = 0.0;
  for (size_t i = 1; i < points.size(); ++i) {
    const double room = clearance(map, points[i].pose);
    if (room < (clear ? margin : least)) {
      return FAR;
    }
    clear = clear || room >= margin;
    total += step_cost(map, points[i - 1].pose, points[i].pose, points[i].motion, room);
    if (i > 1 && points[i].motion != points[i - 1].motion) {
      total += settings_.switch_cost;
    }
  }
  return total;
}

std::optional<Eigen::Vector2d> HybridAStar::nearest_free(
  const PlanningMap & map, const Eigen::Vector2d & goal, double distance) const
{
  // Room for the rover in at least one heading
  const double needed = circle_radius_ + settings_.margin;
  if (map.distance(goal) >= needed) {
    return goal;
  }
  std::optional<Eigen::Vector2d> nearest;
  for (int cell = 0; cell < map.width() * map.height(); ++cell) {
    const Eigen::Vector2d place = map.middle(cell);
    const double away = (place - goal).norm();
    if (away < distance && map.distance(place) >= needed) {
      distance = away;
      nearest = place;
    }
  }
  return nearest;
}

}  // namespace anveshika_navigation
