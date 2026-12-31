// How this rover is wired, and its motors, servos, encoders and batteries.
// The board is an STM32F411 Black Pill with a 25 MHz crystal (printed on it). For 8 MHz, build
// with -D ARDUINO_BLACKPILL_F411CE_8M
#ifndef BOARD_HPP_
#define BOARD_HPP_

#include <Arduino.h>

#include "anveshika_hardware/wheel_control.hpp"

namespace board
{

// All lists are in this order: front left, back left, front right, back right.
// Note that the PWM channels of the old drive.py go front left, front right, back left, ...
using anveshika_hardware::WHEEL_COUNT;

// --- Jetson: its pin 8 (TX) to RX here, its pin 10 (RX) to TX here, and ground to ground ---
constexpr uint32_t JETSON_TX = PA2, JETSON_RX = PA3;

// --- I2C: PWM driver and IMU ---
constexpr uint32_t I2C_SCL = PB8, I2C_SDA = PB9;
constexpr uint8_t PWM_ADDRESS = 0x40;  // PCA9685 with no address jumpers soldered
// The PCA9685's own clock [Hz], which differs by a few percent from chip to chip. All
// pulses are off by as much, and 3% is enough to miss the motors' stop. If a pulse that should
// be 1500 us measures 1450, multiply this by 1450 / 1500
constexpr float PWM_CLOCK = 25e6f;
constexpr uint8_t IMU_ADDRESS = 0x28;  // 0x29 if the BNO055's ADR pin is high

// The PCA9685's OE pin, with a pull-up resistor (10k) to 3.3 V. It cuts the motor signals when
// the STM32 is off or restarting. Without that wire they would keep their last speed
constexpr uint32_t PWM_OFF = PB12;

// --- Steering servos ---
constexpr uint8_t STEER_CHANNEL[WHEEL_COUNT] = {0, 2, 1, 3};
constexpr float STEER_CENTRE[WHEEL_COUNT] = {1500, 1500, 1500, 1500};    // [us]
constexpr float STEER_SCALE = 2000.0f / 3.14159265f;  // [us/rad]: 2000 us for 180 degrees
constexpr float STEER_DIRECTION[WHEEL_COUNT] = {1, 1, 1, 1};  // 1 or -1
constexpr float STEER_MIN = 500, STEER_MAX = 2500;    // [us]

// --- Drive motors ---
// Above 1500 us is forward, below is backward
constexpr uint8_t DRIVE_CHANNEL[WHEEL_COUNT] = {4, 6, 5, 7};
constexpr float DRIVE_STOP = 1500;       // [us]
constexpr float DRIVE_RANGE = 500;       // [us]: 1000 to 2000
// Pulses this close to 1500 also mean stop [us]. Rather too small than too large: the speed
// control makes up for the rest, but too large makes the wheels start with a jerk
constexpr float DRIVE_DEAD_BAND = 50;
constexpr float DRIVE_DIRECTION[WHEEL_COUNT] = {1, 1, 1, 1};  // 1 or -1

// --- Arm: base, shoulder, elbow, wrist roll, wrist pitch, claw ---
// Channels and angles from the old arm.py, where 500 to 2500 us were 0 to 180 degrees. Only the
// shoulder's servo is turned by 20 degrees on its shaft since then, to reach the ground: the upper
// arm is upright at 110 degrees instead of 90, and leans forward to 20 degrees below level at 0
using anveshika_hardware::ARM_COUNT;
constexpr uint8_t ARM_CHANNEL[ARM_COUNT] = {8, 9, 10, 11, 12, 13};
// The pulse where a joint is at 0 in arm.xacro: ahead, upright, straight. For the claw: just
// touching a sample. It was open at 50 degrees (0.55 rad here) and closed at 130 (-0.2 rad)
constexpr float ARM_ZERO[ARM_COUNT] = {1500, 1722, 500, 1500, 1500, 1707};  // [us]
// Negative if a longer pulse turns the joint the negative way: shoulder back, hand up, claw shut
constexpr float ARM_SCALE[ARM_COUNT] = {  // [us/rad]
  STEER_SCALE, -STEER_SCALE, STEER_SCALE, STEER_SCALE, -STEER_SCALE, -1185};
constexpr float ARM_MIN = 500, ARM_MAX = 2500;  // [us]

// --- Wheel encoders: A and B outputs, each pair on one timer ---
// Power them with 5 V, not more: their outputs go up to their supply, and these pins take 5 V
struct EncoderPins
{
  TIM_TypeDef * timer;
  PinName a, b;
  uint32_t function;  // connects the pins to that timer
};
const EncoderPins ENCODERS[WHEEL_COUNT] = {
  {TIM3, PA_6, PA_7, GPIO_AF2_TIM3},
  {TIM4, PB_6, PB_7, GPIO_AF2_TIM4},
  {TIM1, PA_8, PA_9, GPIO_AF1_TIM1},
  {TIM2, PA_15, PB_3, GPIO_AF1_TIM2},
};
constexpr float ENCODER_DIRECTION[WHEEL_COUNT] = {1, 1, 1, 1};  // 1 or -1
// For one turn of the wheel. The OE-28 encoder sits on the motor side of the gearbox and gives 7
// pulses a turn, counted at both edges of both outputs. The gear ratio is that of the Orange
// 22 rpm Johnson motor: 18000 rpm before the gearbox
constexpr float COUNTS_PER_TURN = 4 * 7 * 810;

// --- Batteries ---
constexpr uint32_t BATTERY_VOLTAGE[2] = {PA4, PA5};
constexpr float VOLTAGE_SCALE = 11.0f;     // of the voltage dividers, e.g. 100k and 10k
constexpr uint32_t CURRENT = PB0;
// These are for an ACS758-050B on 3.3 V. Its zero and scale go with its supply. On 5 V it
// can put out more than the 3.3 V this pin takes, and needs a divider. At 5 V, mV per A: 050B 40,
// 100B 20, 150B 13.3, 200B 10, zero at half the supply. 050U 60, 100U 40, 150U 26.6, 200U 20,
// zero at 0.12 x the supply
constexpr float CURRENT_ZERO = 3.3f / 2;                       // [V]
constexpr float CURRENT_SCALE = 1 / (0.040f * 3.3f / 5.0f);    // [A/V]
constexpr uint32_t BATTERY_IN_USE = PB13;  // high means battery 2
constexpr float BATTERY_EMPTY = 10.5f, BATTERY_FULL = 12.6f;  // [V], 3S LiPo: 3.5 to 4.2 V per cell

}  // namespace board

#endif  // BOARD_HPP_
