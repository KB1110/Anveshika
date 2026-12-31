// Drives to a goal pose over the terrain map: plans with hybrid A*, follows the path, and
// plans again as the camera sees more of the ground.
//
// Takes goals on the goal_pose topic, or as the ~/drive_to action, which tells how it went.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

#include "anveshika_interfaces/action/drive_to.hpp"
#include "anveshika_navigation/hybrid_astar.hpp"
#include "anveshika_navigation/path_follower.hpp"
#include "anveshika_navigation/planning_map.hpp"
#include "anveshika_navigation/slip_detector.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "message_filters/subscriber.h"
#include "message_filters/time_synchronizer.h"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/float64.hpp"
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
constexpr double SLIP_AHEAD = 0.45;          // [m], from the rover to the middle of ground that
constexpr double SLIP_RADIUS = 0.25;         // [m]  it slips on, and the size of that
constexpr double CLIMB_RESERVE = 8.0;        // [deg], to stay below a climb that failed. The
                                             // wheels slip a lot before they stop gripping
constexpr double NOSE_UP = 0.2;              // [m/m]
constexpr double MAX_CAMERA_SILENCE = 0.5;   // [s], longer than this and it is blind
constexpr double LEAST_CLIMB = 12.0;         // [deg], slipping below this is not due to the slope
constexpr int MAX_TIMES_STUCK = 6;           // on the way to one goal, before giving up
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
    min_saving_(declare_parameter("min_saving", 0.5)),
    stuck_time_(declare_parameter("stuck_time", 4.0)),
    goal_shift_(declare_parameter("goal_shift", 1.0)),
    max_goal_distance_(declare_parameter("max_goal_distance", 30.0)),
    slip_detector_(
      declare_parameter("slip_distance", 0.9), declare_parameter("slip_part", 0.5)),
    grip_detector_(
      declare_parameter("grip_distance", 0.3), get_parameter("slip_part").as_double()),
    blind_climb_detector_(declare_parameter("blind_distance", 1.2)),
    terrain_synchronizer_(cost_subscription_, slope_subscription_, 5),
    tf_(get_clock()),
    tf_listener_(tf_)
  {
    command_publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    mode_publisher_ = create_publisher<std_msgs::msg::String>("drive_mode", 10);
    path_publisher_ =
      create_publisher<nav_msgs::msg::Path>("plan", rclcpp::QoS(1).transient_local());
    goal_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "goal_pose", 1, [this](const geometry_msgs::msg::PoseStamped & msg) {on_goal(msg);});
    drive_to_server_ = rclcpp_action::create_server<DriveTo>(
      this, "~/drive_to",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const DriveTo::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<DriveToHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<DriveToHandle> handle) {
        if (on_goal(handle->get_goal()->goal)) {
          drive_to_ = handle;
        } else {
          const auto result = std::make_shared<DriveTo::Result>();
          result->message = "The goal is not valid, or there is no map yet";
          handle->abort(result);
        }
      });
    const auto latched = rclcpp::QoS(1).transient_local().get_rmw_qos_profile();
    cost_subscription_.subscribe(this, "terrain/cost", latched);
    slope_subscription_.subscribe(this, "terrain/slope", latched);
    terrain_synchronizer_.registerCallback(
      std::bind(
        &Navigator::on_terrain, this, std::placeholders::_1, std::placeholders::_2));
    odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      "odom", 1, [this](const nav_msgs::msg::Odometry & msg) {on_odometry(msg);});
    camera_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      "visual_odom", 1,
      [this](const nav_msgs::msg::Odometry & msg) {camera_at_ = msg.header.stamp;});
    grip_subscription_ = create_subscription<std_msgs::msg::Float64>(
      "wheel_grip", 1, [this](const std_msgs::msg::Float64 & msg) {grip_ = msg.data;});
    cancel_service_ = create_service<std_srvs::srv::Trigger>(
      "~/cancel",
      [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        response->success = goal_.has_value();
        response->message = goal_ ? "Cancelled" : "There was no goal";
        finish(false, "Cancelled");
      });
  }

private:
  using DriveTo = anveshika_interfaces::action::DriveTo;
  using DriveToHandle = rclcpp_action::ServerGoalHandle<DriveTo>;

  PlannerSettings declare_planner_settings()
  {
    PlannerSettings s;
    s.length = declare_parameter("footprint_length", s.length);
    s.width = declare_parameter("footprint_width", s.width);
    s.margin = declare_parameter("margin", s.margin);
    s.safety_margin = declare_parameter("safety_margin", s.safety_margin);
    s.comfort = declare_parameter("comfort", s.comfort);
    s.turning_radius = declare_parameter("turning_radius", s.turning_radius);
    s.terrain_weight = declare_parameter("terrain_weight", s.terrain_weight);
    s.unknown_cost = declare_parameter("unknown_cost", s.unknown_cost);
    s.unknown_reach = declare_parameter("unknown_reach", s.unknown_reach);
    s.free_side_slope = declare_parameter("free_side_slope", s.free_side_slope);
    s.max_side_slope = declare_parameter("max_side_slope", s.max_side_slope);
    s.max_climb = declare_parameter("max_climb", s.max_climb);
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

  void on_terrain(
    const nav_msgs::msg::OccupancyGrid::ConstSharedPtr & cost,
    const sensor_msgs::msg::Image::ConstSharedPtr & slope)
  {
    if (slope->encoding != "32FC2" ||
      slope->data.size() != cost->data.size() * sizeof(Eigen::Vector2f))
    {
      RCLCPP_ERROR_ONCE(get_logger(), "terrain/slope does not fit terrain/cost");
      return;
    }
    terrain_ = cost;
    slope_ = slope;
  }

  bool on_goal(const geometry_msgs::msg::PoseStamped & msg)
  {
    if (!terrain_) {
      RCLCPP_ERROR(get_logger(), "No terrain map yet: start SLAM in 3D mode first");
      return false;
    }
    Eigen::Isometry3d pose;
    tf2::fromMsg(msg.pose, pose);
    if (!pose.matrix().allFinite()) {
      RCLCPP_ERROR(get_logger(), "The goal is not a valid pose");
      return false;
    }
    const auto to_map = transform(terrain_->header.frame_id, msg.header.frame_id);
    if (!to_map) {
      RCLCPP_ERROR(get_logger(), "Do not know where the goal's frame is");
      return false;
    }
    report(false, "Replaced by another goal");
    goal_ = to_pose(*to_map * pose);
    follower_.follow({});
    has_path_ = false;
    failures_ = times_stuck_ = 0;
    impassable_.clear();
    reset_slip();
    planned_at_.reset();
    progress_at_.reset();
    RCLCPP_INFO(
      get_logger(), "New goal: %.1f, %.1f", goal_->position.x(), goal_->position.y());
    std_msgs::msg::String mode;
    mode.data = "ackermann";
    mode_publisher_->publish(mode);
    return true;
  }

  /// Odometry sets the pace, so this works the same on simulated and real time.
  void on_odometry(const nav_msgs::msg::Odometry & msg)
  {
    if (!goal_) {
      return;
    }
    if (drive_to_ && drive_to_->is_canceling()) {
      finish(false, "Cancelled");
      return;
    }
    const auto to_map = transform(terrain_->header.frame_id, msg.header.frame_id);
    if (!to_map) {
      return;
    }
    Eigen::Isometry3d odom;
    tf2::fromMsg(msg.pose.pose, odom);
    const Eigen::Isometry3d rover = *to_map * odom;
    const Pose pose = to_pose(rover);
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
        true, std::abs(wrap(pose.yaw - goal_->yaw)) < MAX_HEADING_ERROR ? "Reached the goal" :
        "Reached the goal, but there is no room to turn to its heading");
      return;
    }
    watch_progress(pose, rover.linear(), msg);
    if (goal_) {
      publish(has_path_ ? command : Command());
      if (drive_to_) {
        const auto feedback = std::make_shared<DriveTo::Feedback>();
        feedback->distance = (goal_->position - pose.position).norm();
        drive_to_->publish_feedback(feedback);
      }
    }
  }

  void make_plan(const Pose & pose)
  {
    if ((goal_->position - pose.position).norm() > max_goal_distance_) {
      finish(false, "Giving up: the goal is too far away");
      return;
    }
    planner_.set_max_climb(get_parameter("max_climb").as_double());
    const PlanningMap map(terrain_grid(), goal_->position);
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
    if (path && (path->cost < cost_now - min_saving_ || !std::isfinite(cost_now))) {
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
        finish(false, "Giving up: there is no safe path to the goal");
      }
    }
  }

  /// Plan again if the rover does not get anywhere, and give up if that does not help.
  void watch_progress(
    const Pose & pose, const Eigen::Matrix3d & rotation, const nav_msgs::msg::Odometry & odom)
  {
    const rclcpp::Time now(odom.header.stamp);
    const auto motion = follower_.motion();
    const double dt = odom_at_ ? (now - *odom_at_).seconds() : 0.0;
    odom_at_ = now;
    if (motion != slip_motion_ || !motion || *motion == Motion::SPIN || dt < 0.0) {
      slip_motion_ = motion;
      reset_slip();
    } else {
      const double rolled = std::abs(odom.twist.twist.linear.x) * dt;
      const double rise = (*motion == Motion::REVERSE ? -1.0 : 1.0) * rotation(2, 0);
      const bool blind = camera_at_ && (now - *camera_at_).seconds() > MAX_CAMERA_SILENCE;
      const bool slips = slip_detector_.update(pose.position, rolled);
      const bool slips_blind =
        blind_climb_detector_.update(blind, *motion == Motion::FORWARD && rise > NOSE_UP, rolled);
      const bool no_grip = grip_detector_.update(grip_, rolled);
      if (slips || slips_blind || no_grip) {
        on_slip(pose, *motion, rise > 0.0 ? std::acos(std::min(rotation(2, 2), 1.0)) : 0.0);
        return;
      }
    }

    if (!progress_at_ || now < *progress_at_ || !has_path_ ||
      (pose.position - progress_pose_.position).norm() > PROGRESS_DISTANCE ||
      std::abs(wrap(pose.yaw - progress_pose_.yaw)) > PROGRESS_ANGLE)
    {
      progress_at_ = now;
      progress_pose_ = pose;
    } else if ((now - *progress_at_).seconds() > stuck_time_) {
      RCLCPP_WARN(get_logger(), "Not getting anywhere, planning again");
      start_afresh();
    }
  }

  /// The wheels turn but the rover hardly moves: do not try this place again, nor climbs that
  /// are nearly as steep as this one [rad].
  void on_slip(const Pose & pose, Motion motion, double climb)
  {
    const Eigen::Vector2d ahead(std::cos(pose.yaw), std::sin(pose.yaw));
    impassable_.push_back(
      pose.position + (motion == Motion::REVERSE ? -1.0 : 1.0) * SLIP_AHEAD * ahead);
    climb *= 180 / M_PI;
    const double limit = climb - CLIMB_RESERVE;
    if (limit >= LEAST_CLIMB && limit < get_parameter("max_climb").as_double()) {
      RCLCPP_WARN(
        get_logger(), "The wheels slip on a climb of %.0f deg: no more climbs above %.0f deg",
        climb, limit);
      set_parameter(rclcpp::Parameter("max_climb", limit));
    } else {
      RCLCPP_WARN(get_logger(), "The wheels slip: avoiding this place");
    }
    start_afresh();
  }

  void start_afresh()
  {
    if (++times_stuck_ >= MAX_TIMES_STUCK) {
      finish(false, "Giving up: stuck");
      return;
    }
    has_path_ = false;
    follower_.follow({});
    reset_slip();
    planned_at_.reset();
    progress_at_.reset();
  }

  void reset_slip()
  {
    slip_detector_.reset();
    grip_detector_.reset();
    blind_climb_detector_.reset();
  }

  /// Tell whoever asked for the goal by the action how it went.
  void report(bool success, const std::string & message)
  {
    const auto handle = std::exchange(drive_to_, nullptr);
    if (!handle) {
      return;
    }
    const auto result = std::make_shared<DriveTo::Result>();
    result->success = success;
    result->message = message;
    if (handle->is_canceling()) {
      handle->canceled(result);
    } else if (success) {
      handle->succeed(result);
    } else {
      handle->abort(result);
    }
  }

  void finish(bool success, const std::string & reason)
  {
    if (!goal_) {
      return;
    }
    RCLCPP_INFO(get_logger(), "%s", reason.c_str());
    goal_.reset();
    has_path_ = false;
    publish(Command());
    publish(std::vector<PathPoint>());
    report(success, reason);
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

  CostGrid terrain_grid() const
  {
    const nav_msgs::msg::OccupancyGrid & msg = *terrain_;
    CostGrid grid;
    grid.resolution = msg.info.resolution;
    grid.origin = {msg.info.origin.position.x, msg.info.origin.position.y};
    grid.width = msg.info.width;
    grid.height = msg.info.height;
    grid.cost = msg.data;
    const auto * slope = reinterpret_cast<const float *>(slope_->data.data());
    for (size_t cell = 0; cell < msg.data.size(); ++cell) {
      grid.gradient.emplace_back(slope[2 * cell], slope[2 * cell + 1]);
    }
    for (const Eigen::Vector2d & place : impassable_) {
      for (int row = 0; row < grid.height; ++row) {
        for (int column = 0; column < grid.width; ++column) {
          const Eigen::Vector2d middle =
            grid.origin + Eigen::Vector2d(column + 0.5, row + 0.5) * grid.resolution;
          if ((middle - place).norm() < SLIP_RADIUS) {
            grid.cost[row * grid.width + column] = NO_GO;
          }
        }
      }
    }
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

  HybridAStar planner_;
  PathFollower follower_;
  const double plan_period_, min_saving_, stuck_time_, goal_shift_, max_goal_distance_;

  std::optional<Pose> goal_;  // while driving to it
  bool has_path_ = false;
  int failures_ = 0;          // to find a path, in a row
  std::optional<rclcpp::Time> planned_at_;
  std::optional<rclcpp::Time> progress_at_;
  Pose progress_pose_;
  SlipDetector slip_detector_;
  GripDetector grip_detector_;
  BlindClimbDetector blind_climb_detector_;
  double grip_ = 1.0;  // the part of the wheels' speed that moves the rover
  std::optional<Motion> slip_motion_;
  std::optional<rclcpp::Time> odom_at_;
  std::optional<rclcpp::Time> camera_at_;    // when visual odometry last worked
  int times_stuck_ = 0;                      // on the way to this goal
  std::vector<Eigen::Vector2d> impassable_;  // places where the wheels slipped, for this goal

  // The last terrain map, both parts from the same moment
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr terrain_;
  sensor_msgs::msg::Image::ConstSharedPtr slope_;
  message_filters::Subscriber<nav_msgs::msg::OccupancyGrid> cost_subscription_;
  message_filters::Subscriber<sensor_msgs::msg::Image> slope_subscription_;
  message_filters::TimeSynchronizer<nav_msgs::msg::OccupancyGrid, sensor_msgs::msg::Image>
  terrain_synchronizer_;

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr grip_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr camera_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_service_;
  rclcpp_action::Server<DriveTo>::SharedPtr drive_to_server_;
  std::shared_ptr<DriveToHandle> drive_to_;  // while driving to a goal from the action
};

}  // namespace anveshika_navigation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<anveshika_navigation::Navigator>());
  rclcpp::shutdown();
}
