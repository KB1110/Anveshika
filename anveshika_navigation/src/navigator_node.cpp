// Drives to a goal pose over the terrain map: plans with hybrid A*, follows the path, and
// plans again as the camera sees more of the ground.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "anveshika_navigation/hybrid_astar.hpp"
#include "anveshika_navigation/path_follower.hpp"
#include "anveshika_navigation/planning_map.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace anveshika_navigation
{

constexpr double PROGRESS_DISTANCE = 0.05;  // [m], less than this is standing still
constexpr double PROGRESS_ANGLE = 0.1;      // [rad]
constexpr double MAX_HEADING_ERROR = 0.2;   // [rad]
constexpr int MAX_FAILURES = 10;            // in a row, before giving up

Pose to_pose(const Eigen::Isometry3d & transform)
{
  const Eigen::Vector3d ahead = transform.linear().col(0);
  return {transform.translation().head<2>(), std::atan2(ahead.y(), ahead.x())};
}

class Navigator : public rclcpp::Node
{
public:
  Navigator()
  : Node("navigator"),
    planner_(declare_planner_settings()),
    follower_(declare_follower_settings()),
    plan_period_(declare_parameter("plan_period", 1.0)),
    better_(declare_parameter("better", 0.8)),
    stuck_time_(declare_parameter("stuck_time", 8.0)),
    goal_shift_(declare_parameter("goal_shift", 1.0)),
    max_goal_distance_(declare_parameter("max_goal_distance", 30.0)),
    tf_(get_clock()),
    tf_listener_(tf_)
  {
    command_publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    mode_publisher_ = create_publisher<std_msgs::msg::String>("drive_mode", 10);
    path_publisher_ =
      create_publisher<nav_msgs::msg::Path>("plan", rclcpp::QoS(1).transient_local());
    goal_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "goal_pose", 1, [this](const geometry_msgs::msg::PoseStamped & msg) {on_goal(msg);});
    terrain_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "terrain/cost", rclcpp::QoS(1).transient_local(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {terrain_ = msg;});
    odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      "odom", 1, [this](const nav_msgs::msg::Odometry & msg) {on_odometry(msg);});
    cancel_service_ = create_service<std_srvs::srv::Trigger>(
      "~/cancel",
      [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        response->success = goal_.has_value();
        response->message = goal_ ? "Cancelled" : "There was no goal";
        finish("Cancelled");
      });
  }

private:
  PlannerSettings declare_planner_settings()
  {
    PlannerSettings s;
    s.length = declare_parameter("footprint_length", s.length);
    s.width = declare_parameter("footprint_width", s.width);
    s.margin = declare_parameter("margin", s.margin);
    s.comfort = declare_parameter("comfort", s.comfort);
    s.turning_radius = declare_parameter("turning_radius", s.turning_radius);
    s.terrain_weight = declare_parameter("terrain_weight", s.terrain_weight);
    s.unknown_cost = declare_parameter("unknown_cost", s.unknown_cost);
    s.unknown_reach = declare_parameter("unknown_reach", s.unknown_reach);
    s.reverse_factor = declare_parameter("reverse_factor", s.reverse_factor);
    s.spin_cost = declare_parameter("spin_cost", s.spin_cost);
    s.switch_cost = declare_parameter("switch_cost", s.switch_cost);
    s.goal_tolerance = declare_parameter("goal_tolerance", s.goal_tolerance);
    return s;
  }

  FollowerSettings declare_follower_settings()
  {
    FollowerSettings s;
    s.speed = declare_parameter("speed", s.speed);
    s.turn_speed = declare_parameter("turn_speed", s.turn_speed);
    s.lookahead = declare_parameter("lookahead", s.lookahead);
    return s;
  }

  void on_goal(const geometry_msgs::msg::PoseStamped & msg)
  {
    if (!terrain_) {
      RCLCPP_ERROR(get_logger(), "No terrain map yet: start SLAM in 3D mode first");
      return;
    }
    Eigen::Isometry3d pose;
    tf2::fromMsg(msg.pose, pose);
    if (!pose.matrix().allFinite()) {
      RCLCPP_ERROR(get_logger(), "The goal is not a valid pose");
      return;
    }
    const auto to_map = transform(terrain_->header.frame_id, msg.header.frame_id);
    if (!to_map) {
      RCLCPP_ERROR(get_logger(), "Do not know where the goal's frame is");
      return;
    }
    goal_ = to_pose(*to_map * pose);
    follower_.follow({});
    has_path_ = false;
    failures_ = times_stuck_ = 0;
    planned_at_.reset();
    progress_at_.reset();
    RCLCPP_INFO(
      get_logger(), "New goal: %.1f, %.1f", goal_->position.x(), goal_->position.y());
    std_msgs::msg::String mode;
    mode.data = "ackermann";
    mode_publisher_->publish(mode);
  }

  /// Odometry sets the pace, so this works the same on simulated and real time.
  void on_odometry(const nav_msgs::msg::Odometry & msg)
  {
    if (!goal_) {
      return;
    }
    const auto to_map = transform(terrain_->header.frame_id, msg.header.frame_id);
    if (!to_map) {
      return;
    }
    Eigen::Isometry3d odom;
    tf2::fromMsg(msg.pose.pose, odom);
    const Pose pose = to_pose(*to_map * odom);
    const rclcpp::Time now(msg.header.stamp);

    if (!planned_at_ || now < *planned_at_ ||
      (now - *planned_at_).seconds() >= plan_period_ ||
      follower_.state() == PathFollower::State::OFF_PATH)
    {
      planned_at_ = now;
      make_plan(pose);
      if (!goal_) {
        return;
      }
    }
    const Command command = follower_.update(pose);
    if (follower_.state() == PathFollower::State::FINISHED && has_path_) {
      finish(
        std::abs(wrap(pose.yaw - goal_->yaw)) < MAX_HEADING_ERROR ? "Reached the goal" :
        "Reached the goal, but there is no room to turn to its heading");
      return;
    }
    watch_progress(pose, now);
    if (goal_) {
      publish(command);
    }
  }

  void make_plan(const Pose & pose)
  {
    if ((goal_->position - pose.position).norm() > max_goal_distance_) {
      finish("Giving up: the goal is too far away");
      return;
    }
    const PlanningMap map(to_grid(*terrain_), goal_->position);
    const double cost_now = has_path_ && follower_.state() == PathFollower::State::FOLLOWING ?
      planner_.cost(map, follower_.remaining(pose)) : INFINITY;

    Pose goal = *goal_;
    std::optional<Path> path;
    if (const auto place = planner_.nearest_free(map, goal.position, goal_shift_)) {
      goal.position = *place;
      const auto start = std::chrono::steady_clock::now();
      path = planner_.plan(map, pose, goal, follower_.motion());
      const std::chrono::duration<double> took = std::chrono::steady_clock::now() - start;
      RCLCPP_DEBUG(get_logger(), "Planning took %.3f s", took.count());
    }
    if (path && (path->cost < better_ * cost_now || !std::isfinite(cost_now))) {
      if (!has_path_) {
        RCLCPP_INFO(get_logger(), "Found a path");
      } else if (!std::isfinite(cost_now)) {
        RCLCPP_INFO(get_logger(), "The path was blocked, taking another one");
      }
      has_path_ = true;
      failures_ = 0;
      follower_.follow(path->points);
      publish(path->points);
    } else if (!std::isfinite(cost_now)) {
      // Stand still. The map may still change
      has_path_ = false;
      follower_.follow({});
      if (++failures_ >= MAX_FAILURES) {
        finish("Giving up: there is no safe path to the goal");
      }
    }
  }

  /// Plan again if the rover does not get anywhere, and give up if that does not help.
  void watch_progress(const Pose & pose, const rclcpp::Time & now)
  {
    if (!progress_at_ || now < *progress_at_ || !has_path_ ||
      (pose.position - progress_pose_.position).norm() > PROGRESS_DISTANCE ||
      std::abs(wrap(pose.yaw - progress_pose_.yaw)) > PROGRESS_ANGLE)
    {
      if (progress_at_ && has_path_ &&
        (pose.position - stuck_pose_.position).norm() > 10 * PROGRESS_DISTANCE)
      {
        times_stuck_ = 0;
      }
      progress_at_ = now;
      progress_pose_ = pose;
    } else if ((now - *progress_at_).seconds() > stuck_time_) {
      progress_at_ = now;
      stuck_pose_ = pose;
      if (++times_stuck_ >= 3) {
        finish("Giving up: stuck");
        return;
      }
      RCLCPP_WARN(get_logger(), "Not getting anywhere, planning again");
      has_path_ = false;
      follower_.follow({});
      planned_at_.reset();
    }
  }

  void finish(const std::string & reason)
  {
    if (!goal_) {
      return;
    }
    RCLCPP_INFO(get_logger(), "%s", reason.c_str());
    goal_.reset();
    has_path_ = false;
    times_stuck_ = 0;
    publish(Command());
    publish(std::vector<PathPoint>());
  }

  std::optional<Eigen::Isometry3d> transform(const std::string & to, const std::string & from)
  {
    try {
      return tf2::transformToEigen(tf_.lookupTransform(to, from, tf2::TimePointZero));
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
      return std::nullopt;
    }
  }

  static CostGrid to_grid(const nav_msgs::msg::OccupancyGrid & msg)
  {
    CostGrid grid;
    grid.resolution = msg.info.resolution;
    grid.origin = {msg.info.origin.position.x, msg.info.origin.position.y};
    grid.width = msg.info.width;
    grid.height = msg.info.height;
    grid.cost = msg.data;
    return grid;
  }

  void publish(const Command & command)
  {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = command.linear;
    msg.angular.z = command.angular;
    command_publisher_->publish(msg);
  }

  void publish(const std::vector<PathPoint> & points)
  {
    nav_msgs::msg::Path msg;
    msg.header.frame_id = terrain_->header.frame_id;
    msg.header.stamp = terrain_->header.stamp;
    for (const PathPoint & point : points) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = msg.header;
      pose.pose.position.x = point.pose.position.x();
      pose.pose.position.y = point.pose.position.y();
      pose.pose.orientation.z = std::sin(point.pose.yaw / 2);
      pose.pose.orientation.w = std::cos(point.pose.yaw / 2);
      msg.poses.push_back(pose);
    }
    path_publisher_->publish(msg);
  }

  const HybridAStar planner_;
  PathFollower follower_;
  const double plan_period_, better_, stuck_time_, goal_shift_, max_goal_distance_;

  std::optional<Pose> goal_;  // while driving to it
  bool has_path_ = false;
  int failures_ = 0;          // to find a path, in a row
  std::optional<rclcpp::Time> planned_at_;
  std::optional<rclcpp::Time> progress_at_;
  Pose progress_pose_, stuck_pose_;
  int times_stuck_ = 0;

  nav_msgs::msg::OccupancyGrid::ConstSharedPtr terrain_;
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_subscription_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr terrain_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_service_;
};

}  // namespace anveshika_navigation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<anveshika_navigation::Navigator>());
  rclcpp::shutdown();
}
