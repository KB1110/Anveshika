// Drives the rover and moves its arm from the keyboard:
//
//   ros2 run anveshika_teleop teleop
//
// The rover keeps driving until x is pressed. So that it does not drive on when the connection to
// the keyboard breaks, this keeps asking the terminal for an answer, and stops without one. In
// tmux or screen on the rover that does not work, as those answer by themselves.
//
// Keys that drive or move the arm end a mission first.
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "anveshika_interfaces/msg/arm_jog.hpp"
#include "anveshika_teleop/driving.hpp"
#include "anveshika_teleop/keys.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace anveshika_teleop
{

using anveshika_interfaces::msg::ArmJog;
using std_srvs::srv::Trigger;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;  // NOLINT

constexpr auto PERIOD = 50ms;
constexpr auto ASK_PERIOD = 250ms;
constexpr auto ANSWER_TIMEOUT = 1000ms;
constexpr auto STEER_TIME = 1500ms;        // for the wheels to turn while the rover stands
constexpr double ARM_STEP = 2 * M_PI / 180;  // [rad], per key press
constexpr double CLAW_STEP = 0.05;           // [rad]

constexpr char HELP[] =
  "\n"
  "  Drive   w a s d   forward, left, reverse, right, until x\n"
  "          q e       turn in place, left and right\n"
  "          x         STOP everything\n"
  "          i k       faster, slower\n"
  "          j l       steer the wheels 5 degrees left, right\n"
  "          b n m     ackermann, omni, differential mode\n"
  "\n"
  "  Arm, on the numpad:\n"
  "          /  wrist turns left     *  wrist turns right    -  claw closes\n"
  "          7  wrist up             8  shoulder forward     9  elbow opens\n"
  "          4  base left            5  stop the arm         6  base right      +  claw opens\n"
  "          1  wrist down           2  shoulder back        3  elbow folds\n"
  "          0  fold up the arm by itself\n"
  "\n"
  "  Ctrl+C to quit\n\n";

/// Makes the terminal hand over each key at once, until this is destroyed.
class RawTerminal
{
public:
  RawTerminal()
  {
    if (tcgetattr(STDIN_FILENO, &before_) != 0) {
      throw std::runtime_error("Needs a terminal: start it with ros2 run, not ros2 launch");
    }
    termios raw = before_;
    raw.c_lflag &= ~(ICANON | ECHO);
    tcsetattr(STDIN_FILENO, TCSANOW, &raw);
  }

  ~RawTerminal()
  {
    usleep(200'000);  // for the last answer, so that it does not end up in the shell
    tcsetattr(STDIN_FILENO, TCSAFLUSH, &before_);
    std::printf("\n");
  }

  static std::string read()
  {
    std::string bytes;
    pollfd input{STDIN_FILENO, POLLIN, 0};
    char buffer[256];
    while (poll(&input, 1, 0) > 0 && (input.revents & POLLIN)) {
      const ssize_t count = ::read(STDIN_FILENO, buffer, sizeof(buffer));
      if (count <= 0) {
        break;
      }
      bytes.append(buffer, count);
    }
    return bytes;
  }

private:
  termios before_;
};

class Teleop : public rclcpp::Node
{
public:
  Teleop()
  : Node("teleop")
  {
    command_publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    mode_publisher_ = create_publisher<std_msgs::msg::String>("drive_mode", 10);
    arm_publisher_ = create_publisher<ArmJog>("arm/jog", 10);
    mission_client_ = create_client<Trigger>("mission/stop");
    navigator_client_ = create_client<Trigger>("navigator/cancel");
    stow_client_ = create_client<Trigger>("arm/stow");
    // Others can change the mode as well
    mode_subscription_ = create_subscription<std_msgs::msg::String>(
      "drive_mode/active", rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::String & msg) {
        const auto mode = anveshika_drive::mode_from_name(msg.data);
        if (mode && *mode != driving_.mode()) {
          driving_.set_mode(*mode);
        }
      });
  }

  /// Ask the drive node for the rover's measures, and start.
  void start()
  {
    rclcpp::SyncParametersClient client(this, "drive");
    if (client.wait_for_service(2s)) {
      RoverSettings s;
      const auto values = client.get_parameters(
        {"wheelbase", "track", "max_ackermann_steer", "skid_factor", "max_wheel_speed"}, 2s);
      if (values.size() == 5) {
        s.wheelbase = values[0].as_double();
        s.track = values[1].as_double();
        s.max_ackermann_steer = values[2].as_double();
        s.skid_factor = values[3].as_double();
        s.max_wheel_speed = values[4].as_double();
        driving_ = Driving(s);
      }
    } else {
      note_ = "The drive node does not run yet";
    }
    std::fputs(HELP, stdout);
    timer_ = create_wall_timer(PERIOD, [this]() {on_timer();});
  }

private:
  void on_timer()
  {
    const auto now = Clock::now();
    if (now - asked_at_ > ASK_PERIOD) {
      asked_at_ = now;
      std::fputs(ASK, stdout);
      std::fflush(stdout);
    }
    const std::string keys = reader_.read(RawTerminal::read());
    // Keys that were held up by a bad connection come too late, except for stopping
    const bool late = now - answered_at_ >= ANSWER_TIMEOUT;
    if (keys.find(ANSWER) != std::string::npos) {
      answered_at_ = now;
    }
    const bool connected = now - answered_at_ < ANSWER_TIMEOUT;
    for (const char key : keys) {
      if (key != ANSWER && (!late || key == 'x')) {
        on_key(key, now);
      }
    }
    if (!connected && driving_.moves()) {
      driving_.stop();
      note_ = "STOPPED: no answer from the terminal";
    }

    // Quiet while nothing is pressed, so that the navigator can drive
    const bool steers = now < steer_until_;
    if (driving_.moves() || steers) {
      publish(driving_.twist());
      publishing_ = true;
    } else if (publishing_) {
      publish(Eigen::Vector3d::Zero());
      publishing_ = false;
    }
    show();
  }

  void on_key(char key, Clock::time_point now)
  {
    if (driving_.press(key)) {
      note_.clear();
      if (key == 'i' || key == 'k') {
        return;
      }
      take_over(key == 'x');
      const bool changes_mode = key == 'b' || key == 'n' || key == 'm';
      const bool steers = key == 'j' || key == 'l';
      steer_until_ = steers || changes_mode ? now + STEER_TIME : Clock::time_point();
      if (key == 'x') {
        publish(Eigen::Vector3d::Zero());
        arm_publisher_->publish(ArmJog());
      } else if (changes_mode) {
        std_msgs::msg::String mode;
        mode.data = to_name(driving_.mode());
        mode_publisher_->publish(mode);
      } else if (steers && driving_.mode() == Mode::DIFFERENTIAL) {
        note_ = "The wheels stay straight in differential mode";
      }
    } else {
      on_arm_key(key);
    }
  }

  void on_arm_key(char key)
  {
    constexpr int BASE = 0, SHOULDER = 1, ELBOW = 2, ROLL = 3, PITCH = 4;
    static const std::map<char, std::pair<int, int>> JOINTS{
      {'4', {BASE, 1}}, {'6', {BASE, -1}}, {'8', {SHOULDER, 1}}, {'2', {SHOULDER, -1}},
      {'3', {ELBOW, 1}}, {'9', {ELBOW, -1}}, {'*', {ROLL, 1}}, {'/', {ROLL, -1}},
      {'1', {PITCH, 1}}, {'7', {PITCH, -1}}};
    ArmJog jog;
    if (const auto joint = JOINTS.find(key); joint != JOINTS.end()) {
      jog.joints[joint->second.first] = joint->second.second * ARM_STEP;
    } else if (key == '+' || key == '-') {
      jog.claw = key == '+' ? CLAW_STEP : -CLAW_STEP;
    } else if (key != '5' && key != '0') {
      return;
    }
    if (arm_publisher_->get_subscription_count() == 0) {
      note_ = "The arm's node does not run";
      return;
    }
    note_.clear();
    call(mission_client_);
    if (key != '0') {
      arm_publisher_->publish(jog);
      return;
    }
    if (stow_client_->service_is_ready()) {
      note_ = "Folding up the arm";
      stow_client_->async_send_request(
        std::make_shared<Trigger::Request>(), [this](rclcpp::Client<Trigger>::SharedFuture answer) {
          if (!answer.get()->success) {
            note_ = answer.get()->message;
          }
        });
    }
  }

  /// End a mission, and the navigator's way to a goal.
  void take_over(bool at_once)
  {
    const auto now = Clock::now();
    if (at_once || now - took_over_at_ > 500ms) {
      took_over_at_ = now;
      call(mission_client_);
      call(navigator_client_);
    }
  }

  static void call(const rclcpp::Client<Trigger>::SharedPtr & client)
  {
    if (client->service_is_ready()) {
      client->async_send_request(
        std::make_shared<Trigger::Request>(), [](rclcpp::Client<Trigger>::SharedFuture) {});
    }
  }

  void publish(const Eigen::Vector3d & twist)
  {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = twist.x();
    msg.linear.y = twist.y();
    msg.angular.z = twist.z();
    command_publisher_->publish(msg);
  }

  void show()
  {
    char line[160];
    std::snprintf(
      line, sizeof(line), "%s | %.2f m/s | steering %d deg %s| %s%s%s",
      to_name(driving_.mode()).c_str(), driving_.speed(), std::abs(driving_.steer()),
      driving_.steer() > 0 ? "left " : driving_.steer() < 0 ? "right " : "",
      driving_.describe().c_str(), note_.empty() ? "" : " | ", note_.c_str());
    if (shown_ != line) {
      shown_ = line;
      std::printf("\r\x1b[K  %s", line);
      std::fflush(stdout);
    }
  }

  RawTerminal terminal_;
  KeyReader reader_;
  Driving driving_;
  std::string note_, shown_;
  bool publishing_ = false;
  Clock::time_point asked_at_, answered_at_, steer_until_, took_over_at_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_publisher_;
  rclcpp::Publisher<ArmJog>::SharedPtr arm_publisher_;
  rclcpp::Client<Trigger>::SharedPtr mission_client_, navigator_client_, stow_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace anveshika_teleop

int main(int argc, char ** argv)
{
  // When this ends, the drive node stops the rover, as no more commands arrive
  rclcpp::init(argc, argv);
  try {
    const auto node = std::make_shared<anveshika_teleop::Teleop>();
    node->start();
    rclcpp::spin(node);
  } catch (const std::runtime_error & e) {
    std::fprintf(stderr, "%s\n", e.what());
    return 1;
  }
  rclcpp::shutdown();
}
