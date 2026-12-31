// Fetches samples and drops them into the container: drives to each site, searches with the
// camera, drives up, and uses the arm.
//
// Services: ~/start and ~/stop. Publishes what it is doing on mission/mode.
//
// The mission runs in a thread of its own, one mode after the other. Odometry sets its pace, so
// it works the same on simulated and real time.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

#include "anveshika_interfaces/action/drive_to.hpp"
#include "anveshika_interfaces/action/pick.hpp"
#include "anveshika_interfaces/action/place.hpp"
#include "anveshika_interfaces/msg/cylinder.hpp"
#include "anveshika_mission/mission.hpp"
#include "anveshika_mission/target.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace anveshika_mission
{

using anveshika_interfaces::action::DriveTo;
using anveshika_interfaces::action::Pick;
using anveshika_interfaces::action::Place;
using anveshika_interfaces::msg::Cylinder;
using std_srvs::srv::Trigger;

constexpr char BASE_FRAME[] = "base_footprint";
constexpr double HISTORY = 5.0;         // [s], to keep odometry and sightings for
constexpr double SETTLE_TIME = 0.5;     // [s], after stopping, before looking
constexpr double LOOK_TIME = 2.0;       // [s]
constexpr size_t LEAST_SIGHTINGS = 4;   // of about 10 in that time
constexpr double SAME_PLACE = 0.3;      // [m], sightings this near to each other are of one thing
constexpr double SEARCH_TURN = M_PI / 4;  // [rad], less than the camera's view of 69 degrees
constexpr double MAX_BEARING = 0.1;     // [rad], turn on the spot beyond this
constexpr double TURNING_RADIUS = 0.6;  // [m]
constexpr double STALL_TIME = 4.0;      // [s], without getting anywhere
constexpr double BACK_OFF = 1.15;       // [m], from the container, to have room to turn

enum class Thing { SAMPLE, CONTAINER };

/// Ends the mission from anywhere in it.
struct Stopped : std::exception {};

class MissionNode : public rclcpp::Node
{
public:
  MissionNode()
  : Node("mission"),
    sample_sites_(sites("sample_sites")),
    container_site_(site("container_site")),
    exit_site_(site("exit_site")),
    search_radius_(declare_parameter("search_radius", 1.5)),
    tries_(declare_parameter("tries", 3)),
    standoff_(declare_parameter("standoff", 1.2)),
    sample_look_(declare_parameter("sample_look", 0.80)),
    container_look_(declare_parameter("container_look", 0.95)),
    pick_standing_(declare_parameter("pick_standing", 0.55)),
    pick_lying_(declare_parameter("pick_lying", 0.46)),
    drop_(declare_parameter("drop", 0.64)),
    approach_speed_(declare_parameter("approach_speed", 0.10)),
    turn_speed_(declare_parameter("turn_speed", 0.4)),
    tf_(get_clock()),
    tf_listener_(tf_)
  {
    command_publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    drive_mode_publisher_ = create_publisher<std_msgs::msg::String>("drive_mode", 10);
    target_publisher_ = create_publisher<geometry_msgs::msg::PointStamped>("drive_target", 10);
    mode_publisher_ = create_publisher<std_msgs::msg::String>(
      "mission/mode", rclcpp::QoS(1).transient_local());
    odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      "odometry/filtered", 10,
      [this](const nav_msgs::msg::Odometry & msg) {on_odometry(msg);});
    sample_subscription_ = create_subscription<Cylinder>(
      "detection/sample", 10,
      [this](const Cylinder & msg) {on_sighting(Thing::SAMPLE, msg);});
    container_subscription_ = create_subscription<Cylinder>(
      "detection/container", 10,
      [this](const Cylinder & msg) {on_sighting(Thing::CONTAINER, msg);});
    drive_client_ = rclcpp_action::create_client<DriveTo>(this, "navigator/drive_to");
    pick_client_ = rclcpp_action::create_client<Pick>(this, "arm/pick");
    place_client_ = rclcpp_action::create_client<Place>(this, "arm/place");
    release_client_ = create_client<Trigger>("arm/release");
    start_service_ = create_service<Trigger>(
      "~/start", [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        response->success = start();
        response->message = response->success ? "Started" : "The mission is running already";
      });
    stop_service_ = create_service<Trigger>(
      "~/stop", [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        response->success = running_;
        response->message = running_ ? "Stopping" : "The mission is not running";
        stop_ = true;
      });
    publish_mode("waiting");
    RCLCPP_INFO(get_logger(), "Ready. To start: ros2 service call /mission/start "
      "std_srvs/srv/Trigger");
  }

  ~MissionNode() override
  {
    stop_ = true;
    if (thread_.joinable()) {
      thread_.join();
    }
  }

private:
  // ---- Settings

  std::vector<Eigen::Vector2d> sites(const std::string & name)
  {
    const auto numbers = declare_parameter(name, std::vector<double>());
    if (numbers.size() % 2 != 0) {
      throw std::invalid_argument(name + " needs an x and a y for each site");
    }
    std::vector<Eigen::Vector2d> places;
    for (size_t i = 0; i < numbers.size(); i += 2) {
      places.emplace_back(numbers[i], numbers[i + 1]);
    }
    return places;
  }

  Eigen::Vector2d site(const std::string & name)
  {
    const auto places = sites(name);
    if (places.size() != 1) {
      throw std::invalid_argument(name + " needs an x and a y");
    }
    return places.front();
  }

  // ---- What arrives from the other nodes

  void on_odometry(const nav_msgs::msg::Odometry & msg)
  {
    Eigen::Isometry3d pose;
    tf2::fromMsg(msg.pose.pose, pose);
    const rclcpp::Time stamp(msg.header.stamp);
    {
      const std::lock_guard lock(mutex_);
      if (!poses_.empty() && stamp < poses_.back().first) {
        poses_.clear();  // the simulation has started again
        sightings_.clear();
      }
      poses_.emplace_back(stamp, pose);
      while ((stamp - poses_.front().first).seconds() > HISTORY) {
        poses_.pop_front();
      }
      while (!sightings_.empty() && (stamp - sightings_.front().stamp).seconds() > HISTORY) {
        sightings_.pop_front();
      }
    }
    moved_.notify_all();
  }

  /// Keep it in the odometry's frame, in which it does not move.
  void on_sighting(Thing thing, const Cylinder & msg)
  {
    const std::lock_guard lock(mutex_);
    const rclcpp::Time stamp(msg.header.stamp);
    const auto pose = std::min_element(
      poses_.begin(), poses_.end(), [&](const auto & a, const auto & b) {
        return std::abs((a.first - stamp).seconds()) < std::abs((b.first - stamp).seconds());
      });
    if (pose == poses_.end() || std::abs((pose->first - stamp).seconds()) > 0.2) {
      return;
    }
    Eigen::Isometry3d seen;
    tf2::fromMsg(msg.pose, seen);
    seen = pose->second * seen;
    sightings_.push_back(
      {thing, stamp, {seen.translation(), seen.linear().col(2), msg.diameter, msg.length}});
  }

  rclcpp::Time now()
  {
    const std::lock_guard lock(mutex_);
    return poses_.back().first;
  }

  /// The rover's pose in the odometry's frame.
  Eigen::Isometry3d rover()
  {
    const std::lock_guard lock(mutex_);
    return poses_.back().second;
  }

  Eigen::Vector3d to_rover(const Eigen::Vector3d & place) {return rover().inverse() * place;}

  double yaw()
  {
    const Eigen::Vector3d ahead = rover().linear().col(0);
    return std::atan2(ahead.y(), ahead.x());
  }

  std::vector<Target> seen(Thing thing, const rclcpp::Time & since)
  {
    const std::lock_guard lock(mutex_);
    std::vector<Target> found;
    for (const auto & sighting : sightings_) {
      if (sighting.thing == thing && sighting.stamp >= since) {
        found.push_back(sighting.target);
      }
    }
    return found;
  }

  // ---- The thread of the mission

  bool start()
  {
    if (running_) {
      return false;
    }
    if (thread_.joinable()) {
      thread_.join();
    }
    stop_ = false;
    running_ = true;
    thread_ = std::thread([this]() {
          try {
            run();
          } catch (const Stopped &) {
            RCLCPP_INFO(get_logger(), "Stopped");
            publish_mode("stopped");
          }
          command(0.0, 0.0);
          running_ = false;
        });
    return true;
  }

  void run()
  {
    tick();  // until there is odometry
    std_msgs::msg::String drive_mode;
    drive_mode.data = "ackermann";
    drive_mode_publisher_->publish(drive_mode);
    Mission mission(sample_sites_.size(), tries_);
    while (mission.mode() != Mode::FINISHED) {
      RCLCPP_INFO(
        get_logger(), "Round %d: %s",
        std::min<int>(mission.round() + 1, sample_sites_.size()), name(mission.mode()));
      publish_mode(name(mission.mode()));
      const bool success = carry_out(mission);
      command(0.0, 0.0);
      if (!success) {
        RCLCPP_WARN(get_logger(), "Failed: %s", name(mission.mode()));
      }
      mission.next(success);
    }
    RCLCPP_INFO(
      get_logger(), "Finished: dropped %d of %zu samples into the container", mission.dropped(),
      sample_sites_.size());
    publish_mode(name(Mode::FINISHED));
  }

  bool carry_out(const Mission & mission)
  {
    switch (mission.mode()) {
      case Mode::GO_TO_SAMPLE_SITE:
        return go_to_site(sample_sites_[mission.round()], Thing::SAMPLE);
      case Mode::SEARCH_SAMPLE:
        return search(sample_sites_[mission.round()], Thing::SAMPLE);
      case Mode::GO_TO_SAMPLE:
        return go_to_target(Thing::SAMPLE);
      case Mode::PICK:
        return pick();
      case Mode::GO_TO_CONTAINER_SITE:
        return go_to_site(container_site_, Thing::CONTAINER);
      case Mode::SEARCH_CONTAINER:
        return search(container_site_, Thing::CONTAINER);
      case Mode::GO_TO_CONTAINER:
        return go_to_target(Thing::CONTAINER);
      case Mode::DROP:
        return drop();
      case Mode::GO_TO_EXIT:
        return navigate(exit_site_, std::nullopt);
      case Mode::FINISHED:
        break;
    }
    return true;
  }

  /// Wait for the next odometry.
  void tick()
  {
    std::unique_lock lock(mutex_);
    const auto last = poses_.empty() ? std::nullopt : std::optional(poses_.back().first);
    const auto news = [&]() {
        return stop_ || !rclcpp::ok() || (!poses_.empty() && poses_.back().first != last);
      };
    while (!moved_.wait_for(lock, std::chrono::milliseconds(200), news)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Waiting for odometry/filtered: is SLAM running in 3D "
        "mode?");
    }
    if (stop_ || !rclcpp::ok()) {
      throw Stopped();
    }
  }

  void wait(double seconds)
  {
    const auto start = now();
    while ((now() - start).seconds() < seconds) {
      tick();
    }
  }

  /// Empty if there is no such server or it does not take the goal. Cancels the goal as soon as
  /// enough() is true.
  template<typename Action>
  std::optional<typename Action::Result> call(
    const typename rclcpp_action::Client<Action>::SharedPtr & client,
    const typename Action::Goal & goal, const std::function<bool()> & enough = nullptr)
  {
    if (!client->wait_for_action_server(std::chrono::seconds(5))) {
      RCLCPP_ERROR(get_logger(), "The navigator or the arm's node does not run");
      return std::nullopt;
    }
    const auto sent = client->async_send_goal(goal);
    try {
      wait_for(sent);
      const auto handle = sent.get();
      if (!handle) {
        return std::nullopt;
      }
      const auto result = client->async_get_result(handle);
      bool cancelled = false;
      while (result.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
        tick();
        if (!cancelled && enough && enough()) {
          client->async_cancel_goal(handle);
          cancelled = true;
        }
      }
      return *result.get().result;
    } catch (const Stopped &) {
      if (rclcpp::ok()) {
        client->async_cancel_all_goals();
      }
      throw;
    }
  }

  template<typename Future>
  void wait_for(const Future & future)
  {
    while (future.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      tick();
    }
  }

  // ---- Driving

  void command(double linear, double angular)
  {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = linear;
    msg.angular.z = angular;
    command_publisher_->publish(msg);
  }

  /// Tell the drive node's safety stop that the rover gets this close on purpose.
  void publish_target()
  {
    const Eigen::Vector3d place = to_rover(target_.centre);
    geometry_msgs::msg::PointStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = BASE_FRAME;
    msg.point = tf2::toMsg(place);
    target_publisher_->publish(msg);
  }

  std::optional<Eigen::Isometry3d> rover_on_map()
  {
    try {
      return tf2::transformToEigen(tf_.lookupTransform("map", BASE_FRAME, tf2::TimePointZero));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN(get_logger(), "%s", e.what());
      return std::nullopt;
    }
  }

  /// Let the navigator drive to a place on the map, ending with a heading if there is one, or
  /// until the camera sees something.
  bool navigate(
    const Eigen::Vector2d & place, std::optional<double> heading,
    std::optional<Thing> look_for = std::nullopt)
  {
    const auto pose = rover_on_map();
    if (!pose) {
      return false;
    }
    if (!heading) {
      const Eigen::Vector2d way = place - pose->translation().head<2>();
      heading = std::atan2(way.y(), way.x());
    }
    DriveTo::Goal goal;
    goal.goal.header.frame_id = "map";
    goal.goal.pose.position.x = place.x();
    goal.goal.pose.position.y = place.y();
    goal.goal.pose.orientation.z = std::sin(*heading / 2);
    goal.goal.pose.orientation.w = std::cos(*heading / 2);
    bool found = false;
    const auto result = call<DriveTo>(
      drive_client_, goal, [&]() {
        found = look_for && spot(*look_for, now() - rclcpp::Duration::from_seconds(1.5));
        return found;
      });
    return found || (result && result->success);
  }

  /// Drive straight, or back if the distance is negative.
  bool drive_straight(double distance)
  {
    const Eigen::Isometry3d start = rover();
    const auto left = [&]() {return distance - (start.inverse() * rover().translation()).x();};
    return drive_until(
      [&]() {
        const double way = left();
        // Stop when it is there, or just beyond
        if (way * (distance < 0.0 ? -1.0 : 1.0) < 0.004) {
          return std::optional<double>();
        }
        command(std::copysign(speed(std::abs(way)), distance), 0.0);
        return std::optional<double>(std::abs(way));
      });
  }

  /// Turn on the spot [rad].
  bool turn(double angle)
  {
    double left = angle, last = yaw();
    return drive_until(
      [&]() {
        left -= std::remainder(yaw() - last, 2 * M_PI);
        last = yaw();
        if (std::abs(left) < 0.02) {
          return std::optional<double>();
        }
        command(0.0, std::copysign(std::clamp(1.5 * std::abs(left), 0.1, turn_speed_), left));
        return std::optional<double>(0.3 * std::abs(left));
      });
  }

  /// Drive up to the target until it is this far ahead of the middle of the rover.
  bool close_in(double distance)
  {
    return face_target() && drive_until(
      [&]() {
        const Eigen::Vector3d target = to_rover(target_.centre);
        const double way = target.x() - distance;
        if (way < 0.004) {
          return std::optional<double>();
        }
        publish_target();
        const double linear = speed(way), limit = linear / TURNING_RADIUS;
        const double bearing = std::atan2(target.y(), target.x());
        command(linear, std::clamp(1.5 * bearing, -limit, limit));
        return std::optional<double>(way);
      });
  }

  bool face_target()
  {
    const Eigen::Vector3d target = to_rover(target_.centre);
    const double bearing = std::atan2(target.y(), target.x());
    return std::abs(bearing) < MAX_BEARING || turn(bearing);
  }

  double speed(double way) const {return std::clamp(way, 0.04, approach_speed_);}

  /// step commands the wheels and returns how far it still is [m], or nothing at the end.
  /// Gives up if that does not get less.
  bool drive_until(const std::function<std::optional<double>()> & step)
  {
    double least = INFINITY;
    auto progress_at = now();
    while (const auto left = step()) {
      if (*left < least - 0.01) {
        least = *left;
        progress_at = now();
      } else if ((now() - progress_at).seconds() > STALL_TIME) {
        command(0.0, 0.0);
        RCLCPP_WARN(get_logger(), "Not getting any closer, %.2f m are left", *left);
        return false;
      }
      tick();
    }
    command(0.0, 0.0);
    return true;
  }

  // ---- Looking

  /// The nearest thing of this kind that the camera has seen several times.
  std::optional<Target> spot(Thing thing, const rclcpp::Time & since)
  {
    return average(seen(thing, since), rover().translation(), SAME_PLACE, LEAST_SIGHTINGS);
  }

  /// Stand still and look, only near a place if there is one.
  std::optional<Target> look(
    Thing thing, const std::optional<Eigen::Vector3d> & place = std::nullopt,
    double radius = 0.5)
  {
    command(0.0, 0.0);
    wait(SETTLE_TIME);
    const auto since = now();
    wait(LOOK_TIME);
    auto sightings = seen(thing, since);
    if (place) {
      sightings = near(sightings, *place, radius);
    }
    return average(
      sightings, place.value_or(rover().translation()), SAME_PLACE, LEAST_SIGHTINGS);
  }

  /// Look in all directions.
  bool look_around(Thing thing)
  {
    const int directions = std::lround(2 * M_PI / SEARCH_TURN);
    for (int i = 0; i < directions; ++i) {
      if (const auto found = look(thing)) {
        target_ = *found;
        const Eigen::Vector3d place = to_rover(target_.centre);
        RCLCPP_INFO(
          get_logger(), "Found it %.2f m ahead and %.2f m to the left", place.x(), place.y());
        return true;
      }
      if (i + 1 < directions && !turn(SEARCH_TURN)) {
        break;  // no room to turn here
      }
    }
    return false;
  }

  // ---- The modes

  /// Stops before the site, as a sample that lies there is too low for the terrain map.
  bool go_to_site(const Eigen::Vector2d & site, Thing thing)
  {
    const auto pose = rover_on_map();
    if (!pose) {
      return false;
    }
    const Eigen::Vector2d way = site - pose->translation().head<2>();
    const double distance = std::max(way.norm(), 1e-3);
    const Eigen::Vector2d place =
      site - way / distance * std::min(standoff_, distance);
    return navigate(place, std::atan2(way.y(), way.x()), thing);
  }

  bool search(const Eigen::Vector2d & site, Thing thing)
  {
    if (look_around(thing)) {
      return true;
    }
    for (int i = 0; i < 4; ++i) {
      const Eigen::Vector2d place = site + search_radius_ *
        Eigen::Vector2d(std::cos(i * M_PI_2), std::sin(i * M_PI_2));
      if (navigate(place, std::nullopt, thing) && look_around(thing)) {
        return true;
      }
    }
    return false;
  }

  /// Ends with the target where the arm can reach it.
  bool go_to_target(Thing thing)
  {
    const bool sample = thing == Thing::SAMPLE;
    for (const double side : {0.0, M_PI / 3, -M_PI / 3}) {
      if (!go_to_standoff(side)) {
        continue;
      }
      // Measure it from here, and once more from as near as the camera sees all of it
      bool seen = face_target() && measure(thing);
      seen = seen && close_in(sample ? sample_look_ : container_look_) && measure(thing);
      if (seen && close_in(reach(thing))) {
        return true;
      }
      make_room(standoff_);
    }
    return false;
  }

  double reach(Thing thing) const
  {
    return thing == Thing::CONTAINER ? drop_ : target_.stands() ? pick_standing_ : pick_lying_;
  }

  /// To the standoff distance from the target, on the side where the rover is now or turned
  /// from there by an angle.
  bool go_to_standoff(double side)
  {
    const Eigen::Vector3d target = to_rover(target_.centre);
    const double distance = target.head<2>().norm();
    if (side == 0.0 && distance < standoff_ + 0.2) {
      return distance > sample_look_ || make_room(standoff_);
    }
    const auto pose = rover_on_map();
    if (!pose) {
      return false;
    }
    const Eigen::Vector2d place = (*pose * target).head<2>();
    const Eigen::Vector2d towards = Eigen::Rotation2Dd(side) *
      (place - pose->translation().head<2>()).normalized();
    return navigate(place - standoff_ * towards, std::atan2(towards.y(), towards.x()));
  }

  bool measure(Thing thing)
  {
    const auto found = look(thing, target_.centre);
    if (!found) {
      RCLCPP_WARN(get_logger(), "It is not where it was");
      return false;
    }
    target_ = *found;
    return true;
  }

  /// Back off until the target is this far ahead.
  bool make_room(double distance)
  {
    const double way = to_rover(target_.centre).x() - distance;
    return way > -0.01 || drive_straight(way);
  }

  bool pick()
  {
    const bool picked = use_arm(
      [this]() {
        const Eigen::Isometry3d to_rover = rover().inverse();
        Pick::Goal goal;
        goal.sample.header.frame_id = BASE_FRAME;
        goal.sample.pose.position = tf2::toMsg(Eigen::Vector3d(to_rover * target_.centre));
        // The shortest turn from z to the axis, whose upper end counts
        Eigen::Vector3d axis = to_rover.linear() * target_.axis;
        axis *= axis.z() < 0.0 ? -1.0 : 1.0;
        goal.sample.pose.orientation = tf2::toMsg(
          Eigen::Quaterniond(1.0 + axis.z(), -axis.y(), axis.x(), 0.0).normalized());
        goal.diameter = target_.diameter;
        goal.length = target_.length;
        return call<Pick>(pick_client_, goal);
      });
    // The arm cannot feel whether it holds the sample, so look whether it is still there
    make_room(sample_look_ + 0.1);
    if (!picked) {
      return false;
    }
    if (look(Thing::SAMPLE, target_.centre, SAME_PLACE)) {
      RCLCPP_WARN(get_logger(), "The sample is still there");
      release();
      return false;
    }
    return true;
  }

  bool drop()
  {
    const bool dropped = use_arm(
      [this]() {
        Place::Goal goal;
        goal.rim.header.frame_id = BASE_FRAME;
        goal.rim.point = tf2::toMsg(
          to_rover(target_.centre + target_.length / 2 * target_.axis));
        goal.diameter = target_.diameter;
        goal.height = target_.length;
        return call<Place>(place_client_, goal);
      });
    make_room(BACK_OFF);
    return dropped;
  }

  /// On uneven ground the arm may not reach as usual, so also try it from 2 cm farther away, 2 cm
  /// nearer and 5 cm farther away.
  template<typename Call>
  bool use_arm(const Call & call_arm)
  {
    for (const double way : {0.0, -0.02, 0.04, -0.07}) {
      publish_target();
      if (way != 0.0 && !drive_straight(way)) {
        return false;
      }
      const auto result = call_arm();
      if (result && result->success) {
        return true;
      }
      RCLCPP_WARN(
        get_logger(), "The arm says: %s", result ? result->message.c_str() : "nothing");
    }
    return false;
  }

  void release()
  {
    if (!release_client_->wait_for_service(std::chrono::seconds(5))) {
      RCLCPP_ERROR(get_logger(), "The arm's node does not run");
      return;
    }
    const auto answer = release_client_->async_send_request(std::make_shared<Trigger::Request>());
    wait_for(answer.future);
    wait(3.0);  // until the claw has opened and closed
  }

  void publish_mode(const std::string & mode)
  {
    std_msgs::msg::String msg;
    msg.data = mode;
    mode_publisher_->publish(msg);
  }

  struct Sighting
  {
    Thing thing;
    rclcpp::Time stamp;
    Target target;
  };

  const std::vector<Eigen::Vector2d> sample_sites_;
  const Eigen::Vector2d container_site_, exit_site_;
  const double search_radius_;
  const int tries_;
  const double standoff_, sample_look_, container_look_, pick_standing_, pick_lying_, drop_;
  const double approach_speed_, turn_speed_;

  std::mutex mutex_;  // for the next two
  std::deque<std::pair<rclcpp::Time, Eigen::Isometry3d>> poses_;  // in the odometry's frame
  std::deque<Sighting> sightings_;
  std::condition_variable moved_;

  // Only used by the mission's thread
  Target target_;  // in the odometry's frame

  std::atomic<bool> running_{false}, stop_{false};

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr drive_mode_publisher_, mode_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr target_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<Cylinder>::SharedPtr sample_subscription_, container_subscription_;
  rclcpp_action::Client<DriveTo>::SharedPtr drive_client_;
  rclcpp_action::Client<Pick>::SharedPtr pick_client_;
  rclcpp_action::Client<Place>::SharedPtr place_client_;
  rclcpp::Client<Trigger>::SharedPtr release_client_;
  rclcpp::Service<Trigger>::SharedPtr start_service_, stop_service_;
  std::thread thread_;
};

}  // namespace anveshika_mission

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<anveshika_mission::MissionNode>());
  rclcpp::shutdown();
}
