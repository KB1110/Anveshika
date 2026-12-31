// Firmware of the rover's STM32: drives the wheels and moves the arm as the Jetson commands, and
// reports the wheel encoders, IMU and batteries. What to do is decided in wheel_control.hpp and
// arm_control.hpp, how the rover is wired is in board.hpp.
#include <Arduino.h>
#include <IWatchdog.h>

#include "anveshika_hardware/arm_control.hpp"
#include "anveshika_hardware/protocol.hpp"
#include "anveshika_hardware/wheel_control.hpp"
#include "board.hpp"
#include "devices.hpp"

using namespace anveshika_hardware;  // NOLINT

namespace
{
constexpr uint32_t PERIOD = 10000;     // [us]
constexpr float SPEED_SMOOTHING = 0.3f;  // part of each new reading that counts
constexpr int RETRY = 100;             // periods between tries to start a chip

Uart jetson(board::JETSON_RX, board::JETSON_TX);
FrameReader reader;
WheelControl control{ControlSettings{}};
ArmControl arm{ArmSettings{}};
PwmDriver pwm;
Bno055 bno055;
Encoder encoders[WHEEL_COUNT];
BatteryGauge gauges[2] = {
  {board::BATTERY_EMPTY, board::BATTERY_FULL}, {board::BATTERY_EMPTY, board::BATTERY_FULL}};
float speed[WHEEL_COUNT];
bool pwm_works = false, imu_works = false;
uint32_t next_period, count = 0;

template<typename Message>
void send(const Message & message)
{
  uint8_t frame[MAX_FRAME];
  const size_t size = write_frame(message, frame);
  // Rather skip a message than wait and be late with the wheels
  if (jetson.availableForWrite() >= static_cast<int>(size)) {
    jetson.write(frame, size);
  }
}

float read_volts(uint32_t pin) {return analogRead(pin) * 3.3f / 4095;}

void send_pulses()
{
  float pulses[PwmDriver::CHANNEL_COUNT]{};
  for (int i = 0; i < WHEEL_COUNT; ++i) {
    const float steer = board::STEER_CENTRE[i] +
      board::STEER_DIRECTION[i] * board::STEER_SCALE * control.steer()[i];
    pulses[board::STEER_CHANNEL[i]] = constrain(steer, board::STEER_MIN, board::STEER_MAX);
    pulses[board::DRIVE_CHANNEL[i]] = drive_pulse(
      board::DRIVE_DIRECTION[i] * control.throttle()[i],
      board::DRIVE_STOP, board::DRIVE_RANGE, board::DRIVE_DEAD_BAND);
  }
  for (int i = 0; i < ARM_COUNT && arm.started(); ++i) {
    pulses[board::ARM_CHANNEL[i]] = servo_pulse(
      arm.angle()[i], board::ARM_ZERO[i], board::ARM_SCALE[i], board::ARM_MIN, board::ARM_MAX);
  }
  if (!pwm_works && count % RETRY == 0) {
    start_i2c();
    pwm_works = pwm.start();
  }
  if (pwm_works) {
    pwm_works = pwm.write(pulses);
  }
  digitalWrite(board::PWM_OFF, pwm_works ? LOW : HIGH);
}

void send_imu()
{
  if (!imu_works && count % RETRY == RETRY / 2) {
    imu_works = bno055.start();
  }
  Imu imu;
  imu.time = micros();
  if (imu_works) {
    imu_works = bno055.read(imu);
  }
  if (imu_works) {
    send(imu);
  }
}

void send_state()
{
  State state;
  state.time = micros();
  for (int i = 0; i < WHEEL_COUNT; ++i) {
    state.rolled[i] = encoders[i].rolled();
    state.speed[i] = speed[i];
    state.throttle[i] = control.throttle()[i];
    state.steer[i] = control.steer()[i];
  }
  memcpy(state.arm, arm.angle(), sizeof(state.arm));
  state.flags = control.flags() | arm.flags() | (pwm_works ? 0 : State::NO_MOTOR_DRIVER) |
    (imu_works ? 0 : State::NO_IMU);
  send(state);
}

void send_batteries()
{
  Batteries batteries{};
  for (int i = 0; i < 2; ++i) {
    gauges[i].update(read_volts(board::BATTERY_VOLTAGE[i]) * board::VOLTAGE_SCALE);
    batteries.voltage[i] = gauges[i].voltage();
    batteries.level[i] = gauges[i].level();
    batteries.swap |= gauges[i].swap() << i;
  }
  batteries.current =
    (read_volts(board::CURRENT) - board::CURRENT_ZERO) * board::CURRENT_SCALE;
  batteries.in_use = digitalRead(board::BATTERY_IN_USE) == HIGH;
  send(batteries);
}
}  // namespace

void setup()
{
  digitalWrite(board::PWM_OFF, HIGH);
  pinMode(board::PWM_OFF, OUTPUT);
  pinMode(board::BATTERY_IN_USE, INPUT_PULLDOWN);
  pinMode(LED_BUILTIN, OUTPUT);
  analogReadResolution(12);
  jetson.begin(BAUD);
  for (int i = 0; i < WHEEL_COUNT; ++i) {
    encoders[i].start(board::ENCODERS[i], board::ENCODER_DIRECTION[i]);
  }
  start_i2c();
  // Restart if the loop ever hangs [us]
  IWatchdog.begin(1000000);
  next_period = micros();
}

void loop()
{
  while (jetson.available()) {
    Command command;
    ArmCommand arm_command;
    if (!reader.read(jetson.read())) {
      continue;
    }
    if (reader.get(command)) {
      control.on_command(command, millis());
    } else if (reader.get(arm_command)) {
      arm.on_command(arm_command, millis());
    }
  }
  if (static_cast<int32_t>(micros() - next_period) < 0) {
    return;
  }
  next_period += PERIOD;
  if (static_cast<int32_t>(micros() - next_period) > 0) {
    next_period = micros() + PERIOD;  // far behind, so do not try to catch up
  }
  IWatchdog.reload();

  static uint32_t last = micros();
  const uint32_t now = micros();
  const float dt = (now - last) * 1e-6f;
  last = now;
  if (dt <= 0.0f) {
    return;
  }
  for (int i = 0; i < WHEEL_COUNT; ++i) {
    speed[i] += SPEED_SMOOTHING * (encoders[i].turned() / dt - speed[i]);
  }
  control.step(speed, dt, millis());
  arm.step(dt, millis());
  send_pulses();
  send_imu();
  if (count % 2 == 0) {
    send_state();
  }
  if (count % 50 == 1) {
    send_batteries();
  }
  // Blinks slowly while waiting for the Jetson, quickly while driving
  digitalWrite(LED_BUILTIN, count / (control.flags() & State::NO_COMMAND ? 50 : 10) % 2);
  ++count;
}
