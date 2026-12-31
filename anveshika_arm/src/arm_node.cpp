// Picks up samples with the arm, and drops them into a container.
//
// The arm's servos do not report where they are, so this follows the planned motion by the clock
// and cannot tell whether the claw holds anything.
//
// Actions: ~/pick and ~/place. Services: ~/stow, which also stops what the arm is doing, and
// ~/release, which opens and closes the claw where it is, for when it missed the sample.
// Topic: ~/jog moves the arm by hand, and also stops what it is doing.
// Publishes a joint angle [rad] for each servo: arm/<joint> and arm/claw.
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "anveshika_arm/planner.hpp"
#include "anveshika_interfaces/action/pick.hpp"
#include "anveshika_interfaces/action/place.hpp"
#include "anveshika_interfaces/msg/arm_jog.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace anveshika_arm
{

using anveshika_interfaces::action::Pick;
using anveshika_interfaces::action::Place;
using anveshika_interfaces::msg::ArmJog;
using std_msgs::msg::Float64;

constexpr double PERIOD = 0.02;    // [s]
// How far ahead of the arm its target by hand may be [rad], so that it stops soon after the key
constexpr double JOG_LEAD = 0.09;

class ArmNode : public rclcpp::Node
{
public:
  ArmNode()
  : Node("arm"),
    settle_time_(declare_parameter("settle_time", 0.5)),
    jog_speed_(declare_parameter("jog_speed", 0.5)),
    tf_(get_clock()),
    tf_listener_(tf_)
  {
    read_settings();
    for (int i = 0; i < JOINT_COUNT; ++i) {
      joint_publishers_[i] = create_publisher<Float64>(std::string("arm/") + JOINT_NAMES[i], 10);
    }
    claw_publisher_ = create_publisher<Float64>("arm/claw", 10);
    description_subscription_ = create_subscription<std_msgs::msg::String>(
      "robot_description", rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::String & msg) {on_description(msg.data);});

    jog_subscription_ = create_subscription<ArmJog>(
      "~/jog", 10, [this](const ArmJog & msg) {on_jog(msg);});
    pick_server_ = serve<Pick>(
      "~/pick", [this](const Pick::Goal & goal) {return start_pick(goal);});
    place_server_ = serve<Place>(
      "~/place", [this](const Place::Goal & goal) {return start_place(goal);});
    stow_service_ = create_service<std_srvs::srv::Trigger>(
      "~/stow", [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        finish(false, "Stopped to stow the arm");
        response->message = planner_ ? start(planner_->stow(angles_, held_)) : NOT_READY;
        response->success = response->message.empty();
      });
    release_service_ = create_service<std_srvs::srv::Trigger>(
      "~/release", [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        response->success = motion_.empty();
        response->message = motion_.empty() ? start_release() : "The arm is busy";
      });
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(PERIOD), [this]() {on_timer();});
  }

private:
  static constexpr const char * NOT_READY = "The rover's description has not arrived yet";

  void read_settings()
  {
    auto & s = settings_;
    const auto stowed =
      declare_parameter("stowed", std::vector<double>{0.0, -65.0, 155.0, 90.0, 0.0});
    if (stowed.size() != JOINT_COUNT) {
      throw std::invalid_argument("stowed needs 5 angles");
    }
    s.stowed = Angles(stowed.data()) * M_PI / 180.0;
    s.claw_open = declare_parameter("claw_open", s.claw_open);
    s.claw_closed = declare_parameter("claw_closed", s.claw_closed);
    s.claw_time = declare_parameter("claw_time", s.claw_time);
    s.joint_speed = declare_parameter("joint_speed", s.joint_speed);
    s.hand_speed = declare_parameter("hand_speed", s.hand_speed);
    for (const char * name : {"body", "camera", "left_wheel", "right_wheel"}) {
      const auto box = declare_parameter(name, std::vector<double>());
      if (box.empty()) {
        continue;
      }
      if (box.size() != 6) {
        throw std::invalid_argument(std::string(name) + " needs 6 numbers");
      }
      rover_.emplace_back(Eigen::Vector3d(box.data()), Eigen::Vector3d(box.data() + 3));
    }
    angles_ = s.stowed;
    claw_ = s.claw_closed;
  }

  void on_description(const std::string & urdf)
  {
    try {
      planner_.emplace(ArmModel::from_urdf(urdf), rover_, settings_);
    } catch (const std::runtime_error & e) {
      RCLCPP_ERROR(get_logger(), "%s", e.what());
    }
  }

  /// start returns what is wrong, or nothing if the arm has started to move.
  template<typename Action>
  typename rclcpp_action::Server<Action>::SharedPtr serve(
    const std::string & name, std::function<std::string(const typename Action::Goal &)> start)
  {
    using Handle = rclcpp_action::ServerGoalHandle<Action>;
    return rclcpp_action::create_server<Action>(
      this, name,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const typename Action::Goal>) {
        return motion_.empty() ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE :
               rclcpp_action::GoalResponse::REJECT;
      },
      [](const std::shared_ptr<Handle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this, start](const std::shared_ptr<Handle> handle) {
        const auto result = std::make_shared<typename Action::Result>();
        // Another goal can arrive between accepting this one and getting here
        result->message = motion_.empty() ? start(*handle->get_goal()) : "The arm is busy";
        if (!result->message.empty()) {
          RCLCPP_WARN(get_logger(), "%s", result->message.c_str());
          handle->abort(result);
          return;
        }
        finish_goal_ = [handle, result](bool success, const std::string & message) {
          result->success = success;
          result->message = message;
          if (handle->is_canceling()) {
            handle->canceled(result);
          } else if (success) {
            handle->succeed(result);
          } else {
            handle->abort(result);
          }
        };
        is_cancelled_ = [handle]() {return handle->is_canceling();};
        report_ = [handle](const std::string & stage) {
          const auto feedback = std::make_shared<typename Action::Feedback>();
          feedback->stage = stage;
          handle->publish_feedback(feedback);
        };
      });
  }

  std::string start_pick(const Pick::Goal & goal)
  {
    if (!planner_) {
      return NOT_READY;
    }
    if (held_) {
      return "The claw already holds a sample";
    }
    const auto to_base = transform(goal.sample.header.frame_id);
    if (!to_base) {
      return "Do not know where the sample's frame is";
    }
    if (!(goal.diameter > 0.0 && goal.length > 0.0)) {
      return "The sample has no size";
    }
    Eigen::Isometry3d pose;
    tf2::fromMsg(goal.sample.pose, pose);
    pose = *to_base * pose;
    if (!pose.matrix().allFinite()) {
      return "The sample's pose is not valid";
    }
    const Eigen::Vector3d at = pose.translation();
    RCLCPP_INFO(
      get_logger(), "Picking up a sample at %.2f, %.2f, %.2f", at.x(), at.y(), at.z());
    auto plan = planner_->pick(
      angles_, {at, pose.linear().col(2).normalized(), goal.diameter / 2, goal.length});
    if (!plan) {
      return "Cannot reach the sample";
    }
    next_held_ = plan->held;
    return start(std::move(plan->motion));
  }

  std::string start_place(const Place::Goal & goal)
  {
    if (!planner_) {
      return NOT_READY;
    }
    const auto to_base = transform(goal.rim.header.frame_id);
    if (!to_base) {
      return "Do not know where the container's frame is";
    }
    Eigen::Vector3d rim;
    tf2::fromMsg(goal.rim.point, rim);
    rim = *to_base * rim;
    if (!rim.allFinite() || !(goal.diameter > 0.0 && goal.height > 0.0)) {
      return "The container's position or size is not valid";
    }
    RCLCPP_INFO(
      get_logger(), "Dropping into a container at %.2f, %.2f, %.2f", rim.x(), rim.y(), rim.z());
    auto plan = planner_->place(angles_, held_, rim, goal.diameter, goal.height);
    if (!plan) {
      return "Cannot reach the container";
    }
    next_held_.reset();
    return start(std::move(plan));
  }

  std::string start_release()
  {
    next_held_.reset();
    const std::vector<Angles> here{angles_};
    return start(
      Motion{
        {"Opening the claw", here, settings_.claw_open, settings_.claw_time},
        {"Closing the claw", here, settings_.claw_closed, settings_.claw_time}});
  }

  void on_jog(const ArmJog & msg)
  {
    const Angles change(msg.joints.data());
    if (!planner_ || !change.allFinite() || !std::isfinite(msg.claw)) {
      return;
    }
    finish(false, "Stopped by hand");
    if (change.isZero(0.0) && msg.claw == 0.0) {
      jog_target_.reset();
      return;
    }
    if (msg.claw != 0.0) {
      claw_ = std::clamp(claw_ + msg.claw, settings_.claw_closed, settings_.claw_open);
      if (msg.claw > 0.0) {
        held_.reset();
        next_held_.reset();
      }
    }
    const ArmModel & model = planner_->model();
    Angles target = jog_target_.value_or(angles_) + change;
    target = target.cwiseMax(angles_ - Angles::Constant(JOG_LEAD))
      .cwiseMin(angles_ + Angles::Constant(JOG_LEAD));
    target = target.cwiseMax(model.lower).cwiseMin(model.upper);
    // If it touches the rover already, let it get away
    if (planner_->is_clear(angles_, held_, claw_) && !planner_->is_clear(target, held_, claw_)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000, "The arm would hit the rover there");
      return;
    }
    jog_target_ = target;
  }

  void follow_jog()
  {
    const double most = jog_speed_ * PERIOD;
    const Angles left = *jog_target_ - angles_;
    angles_ += left.cwiseMax(Angles::Constant(-most)).cwiseMin(Angles::Constant(most));
    if (left.cwiseAbs().maxCoeff() <= most) {
      jog_target_.reset();
    }
  }

  std::optional<Eigen::Isometry3d> transform(const std::string & frame) const
  {
    try {
      return tf2::transformToEigen(tf_.lookupTransform("base_link", frame, tf2::TimePointZero));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN(get_logger(), "%s", e.what());
      return std::nullopt;
    }
  }

  std::string start(std::optional<Motion> motion)
  {
    if (!motion) {
      return "Found no clear way for the arm";
    }
    jog_target_.reset();
    motion_ = std::move(*motion);
    index_ = 0;
    step_started_.reset();
    return "";
  }

  void on_timer()
  {
    if (!motion_.empty()) {
      if (is_cancelled_ && is_cancelled_()) {
        finish(false, "Cancelled");
      } else {
        follow(now());
      }
    } else if (jog_target_) {
      follow_jog();
    }
    for (int i = 0; i < JOINT_COUNT; ++i) {
      publish(*joint_publishers_[i], angles_[i]);
    }
    publish(*claw_publisher_, claw_);
  }

  void follow(const rclcpp::Time & time)
  {
    if (!step_started_ || time < *step_started_) {
      begin_step(time);
    }
    double since = (time - *step_started_).seconds();
    const bool last = index_ + 1 == motion_.size();
    if (since > motion_[index_].duration + (last ? settle_time_ : 0.0)) {
      angles_ = motion_[index_].path.back();
      // The claw has opened or closed around the sample
      if (motion_[index_].path.size() == 1) {
        held_ = next_held_;
      }
      if (last) {
        finish(true, "Done");
        return;
      }
      ++index_;
      begin_step(time);
      since = 0.0;
    }
    angles_ = motion_[index_].at(since);
  }

  void begin_step(const rclcpp::Time & time)
  {
    step_started_ = time;
    claw_ = motion_[index_].claw;
    RCLCPP_INFO(get_logger(), "%s", motion_[index_].stage.c_str());
    if (report_) {
      report_(motion_[index_].stage);
    }
  }

  /// The arm stays where it is.
  void finish(bool success, const std::string & message)
  {
    motion_.clear();
    next_held_ = held_;
    is_cancelled_ = nullptr;
    report_ = nullptr;
    if (finish_goal_) {
      std::exchange(finish_goal_, nullptr)(success, message);
      RCLCPP_INFO(get_logger(), "%s", message.c_str());
    }
  }

  static void publish(rclcpp::Publisher<Float64> & publisher, double value)
  {
    Float64 msg;
    msg.data = value;
    publisher.publish(msg);
  }

  PlannerSettings settings_;
  Boxes rover_;
  const double settle_time_, jog_speed_;  // [s], [rad/s]
  std::optional<Planner> planner_;

  Angles angles_;  // sent to the servos
  double claw_;
  std::optional<Held> held_, next_held_;
  Motion motion_;  // empty while the arm rests
  std::optional<Angles> jog_target_;  // while it is moved by hand
  size_t index_ = 0;
  std::optional<rclcpp::Time> step_started_;
  std::function<void(bool, const std::string &)> finish_goal_;
  std::function<bool()> is_cancelled_;
  std::function<void(const std::string &)> report_;

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener tf_listener_;
  std::array<rclcpp::Publisher<Float64>::SharedPtr, JOINT_COUNT> joint_publishers_;
  rclcpp::Publisher<Float64>::SharedPtr claw_publisher_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_subscription_;
  rclcpp::Subscription<ArmJog>::SharedPtr jog_subscription_;
  rclcpp_action::Server<Pick>::SharedPtr pick_server_;
  rclcpp_action::Server<Place>::SharedPtr place_server_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stow_service_, release_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace anveshika_arm

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<anveshika_arm::ArmNode>());
  rclcpp::shutdown();
}
