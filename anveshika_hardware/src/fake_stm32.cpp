// Stands in for the STM32 when the rover is not there: runs the firmware's control code with
// simple simulated motors, on a pretend serial port. The rover stands level and does not turn.
//
//   ros2 run anveshika_hardware fake_stm32 /tmp/stm32
//   ros2 run anveshika_hardware stm32_node --ros-args -p port:=/tmp/stm32
//
// Options, to try out faults:
//   --block <wheel>   this wheel (0 to 3) cannot turn
//   --damage <part>   this part of the bytes, in both directions, arrives wrong
//   --low-battery     the first battery is nearly empty
#include <fcntl.h>
#include <stdlib.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
#include <thread>

#include "anveshika_hardware/arm_control.hpp"
#include "anveshika_hardware/protocol.hpp"
#include "anveshika_hardware/wheel_control.hpp"

using namespace anveshika_hardware;  // NOLINT
using Clock = std::chrono::steady_clock;

struct Motor
{
  static constexpr float TOP_SPEED = 2.3f;    // [rad/s]
  static constexpr float DEAD_BAND = 50.0f;   // of the motor controller [us]
  static constexpr float FRICTION = 0.05f;    // part of full power needed to turn at all
  static constexpr float RESPONSE = 0.15f;    // [s]

  /// Advance by dt [s] with this pulse to the motor controller [us].
  void step(float pulse, float dt)
  {
    const float power = beyond(pulse - 1500.0f, DEAD_BAND) / (500.0f - DEAD_BAND);
    const float effective = beyond(power, FRICTION);
    speed += (effective * TOP_SPEED - speed) * dt / RESPONSE;
    if (blocked) {
      speed = 0.0f;
    }
    rolled += speed * dt;
  }

  /// The part of a value that is beyond a limit on either side of zero.
  static float beyond(float value, float limit)
  {
    return std::copysign(std::max(std::abs(value) - limit, 0.0f), value);
  }

  float speed = 0.0f;
  double rolled = 0.0;
  bool blocked = false;
};

int main(int argc, char ** argv)
{
  std::string link;
  Motor motors[WHEEL_COUNT];
  double damage = 0.0;
  float voltages[2] = {12.4f, 12.0f};
  for (int i = 1; i < argc; ++i) {
    const std::string argument = argv[i];
    if (argument == "--ros-args") {
      break;
    } else if (argument == "--block" && i + 1 < argc) {
      motors[std::clamp(std::atoi(argv[++i]), 0, WHEEL_COUNT - 1)].blocked = true;
    } else if (argument == "--damage" && i + 1 < argc) {
      damage = std::atof(argv[++i]);
    } else if (argument == "--low-battery") {
      voltages[0] = 10.6f;
    } else if (argument[0] != '-') {
      link = argument;
    } else {
      std::fprintf(stderr, "Unknown option %s\n", argv[i]);
      return 1;
    }
  }
  if (link.empty()) {
    std::fprintf(stderr, "Usage: fake_stm32 <port to create> [options]\n");
    return 1;
  }

  const int port = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (port < 0 || grantpt(port) != 0 || unlockpt(port) != 0) {
    std::perror("Cannot create a serial port");
    return 1;
  }
  const std::string name = ptsname(port);
  // Kept open, so that reading does not fail while the node is not running
  const int other_end = open(name.c_str(), O_RDWR | O_NOCTTY);
  termios settings{};
  tcgetattr(other_end, &settings);
  cfmakeraw(&settings);
  tcsetattr(other_end, TCSANOW, &settings);
  // Replace only a link left by an earlier run
  char target[64];
  if (readlink(link.c_str(), target, sizeof(target)) > 0) {
    unlink(link.c_str());
  }
  if (symlink(name.c_str(), link.c_str()) != 0) {
    std::perror(("Cannot create " + link).c_str());
    return 1;
  }
  std::printf("Pretending to be the STM32 on %s\n", link.c_str());
  std::fflush(stdout);

  std::mt19937 random(1);
  std::uniform_real_distribution<double> chance;
  const auto maybe_damage = [&](uint8_t & byte) {
      if (damage > 0.0 && chance(random) < damage) {
        byte ^= 1 << random() % 8;
      }
    };
  const auto send = [&](const auto & message) {
      uint8_t frame[MAX_FRAME];
      const size_t size = write_frame(message, frame);
      std::for_each(frame, frame + size, maybe_damage);
      if (write(port, frame, size) < 0) {
        // Nobody reads it. The real one does not notice that either
      }
    };

  WheelControl control{ControlSettings{}};
  ArmControl arm{ArmSettings{}};
  BatteryGauge gauges[2] = {{10.5f, 12.6f}, {10.5f, 12.6f}};
  FrameReader reader;
  constexpr auto STEP = std::chrono::milliseconds(10);
  constexpr float DT = 0.01f;
  const auto start = Clock::now();
  auto next = start;
  for (uint32_t count = 0; ; ++count) {
    next += STEP;
    std::this_thread::sleep_until(next);
    const auto passed = Clock::now() - start;
    const uint32_t time =
      std::chrono::duration_cast<std::chrono::microseconds>(passed).count();
    // Separately, as they wrap around at different times
    const uint32_t milliseconds =
      std::chrono::duration_cast<std::chrono::milliseconds>(passed).count();

    uint8_t bytes[256];
    const ssize_t received = read(port, bytes, sizeof(bytes));
    for (ssize_t i = 0; i < received; ++i) {
      maybe_damage(bytes[i]);
      Command command;
      ArmCommand arm_command;
      if (!reader.read(bytes[i])) {
        continue;
      }
      if (reader.get(command)) {
        control.on_command(command, milliseconds);
      } else if (reader.get(arm_command)) {
        arm.on_command(arm_command, milliseconds);
      }
    }

    float speeds[WHEEL_COUNT];
    for (int i = 0; i < WHEEL_COUNT; ++i) {
      motors[i].step(drive_pulse(control.throttle()[i], 1500.0f, 500.0f, 50.0f), DT);
      speeds[i] = motors[i].speed;
    }
    control.step(speeds, DT, milliseconds);
    arm.step(DT, milliseconds);

    Imu imu{};
    imu.time = time;
    imu.accel[2] = 981;
    imu.mag[0] = 480;
    imu.quaternion[0] = 16384;
    imu.calibration = 0xFF;
    send(imu);
    if (count % 2 == 0) {
      State state{};
      state.time = time;
      state.flags = control.flags() | arm.flags();
      std::copy(std::begin(arm.angle()), std::end(arm.angle()), state.arm);
      for (int i = 0; i < WHEEL_COUNT; ++i) {
        state.rolled[i] = static_cast<int32_t>(std::lround(motors[i].rolled / ROLLED_UNIT));
        state.speed[i] = speeds[i];
        state.throttle[i] = control.throttle()[i];
        state.steer[i] = control.steer()[i];
      }
      send(state);
    }
    if (count % 50 == 0) {
      Batteries batteries{};
      for (int i = 0; i < 2; ++i) {
        gauges[i].update(voltages[i]);
        batteries.voltage[i] = gauges[i].voltage();
        batteries.level[i] = gauges[i].level();
        batteries.swap |= gauges[i].swap() << i;
      }
      batteries.current = 1.5f;
      send(batteries);
    }
  }
}
