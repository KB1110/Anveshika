// The chips and pins around the STM32.
#ifndef DEVICES_HPP_
#define DEVICES_HPP_

#include <Arduino.h>
#include <Wire.h>

#include "anveshika_hardware/protocol.hpp"
#include "board.hpp"

/// Write bytes to an I2C chip, starting at one of its registers. False if it does not answer.
inline bool write_registers(uint8_t address, uint8_t first, const uint8_t * data, size_t size)
{
  Wire.beginTransmission(address);
  Wire.write(first);
  Wire.write(data, size);
  return Wire.endTransmission() == 0;
}

inline bool write_register(uint8_t address, uint8_t place, uint8_t value)
{
  return write_registers(address, place, &value, 1);
}

inline bool read_registers(uint8_t address, uint8_t first, uint8_t * data, size_t size)
{
  Wire.beginTransmission(address);
  Wire.write(first);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(address, size) != size) {
    return false;
  }
  for (size_t i = 0; i < size; ++i) {
    data[i] = Wire.read();
  }
  return true;
}

inline void start_i2c()
{
  // A chip that was interrupted while sending can hold the data line down. Clock it free
  pinMode(board::I2C_SDA, INPUT_PULLUP);
  pinMode(board::I2C_SCL, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9; ++i) {
    digitalWrite(board::I2C_SCL, LOW);
    delayMicroseconds(5);
    digitalWrite(board::I2C_SCL, HIGH);
    delayMicroseconds(5);
  }
  Wire.setSCL(board::I2C_SCL);
  Wire.setSDA(board::I2C_SDA);
  Wire.begin();
  Wire.setClock(400000);
}

/// PCA9685: makes the pulses for the servos and motor controllers.
class PwmDriver
{
public:
  /// Set it up with its outputs off.
  bool start()
  {
    using board::PWM_ADDRESS;
    const uint8_t all_off[] = {0, 0, 0, 0x10};
    const bool answered = write_register(PWM_ADDRESS, MODE1, SLEEP | AUTO_INCREMENT) &&
      write_registers(PWM_ADDRESS, ALL_OUTPUTS, all_off, sizeof(all_off)) &&
      write_register(PWM_ADDRESS, PRESCALE, DIVIDER - 1) &&
      write_register(PWM_ADDRESS, MODE1, AUTO_INCREMENT);
    delayMicroseconds(500);  // until its oscillator runs
    return answered;
  }

  static constexpr int CHANNEL_COUNT = 16;

  /// Set the pulse lengths of all channels [us], 0 for none.
  bool write(const float (& pulses)[CHANNEL_COUNT])
  {
    // In parts of four channels, to fit the I2C buffer
    for (int first = 0; first < CHANNEL_COUNT; first += 4) {
      uint8_t data[16];
      for (int i = 0; i < 4; ++i) {
        const float pulse = pulses[first + i];
        const uint16_t end =
          pulse > 0.0f ? lroundf(pulse * 1e-6f * board::PWM_CLOCK / DIVIDER) : ALWAYS_OFF;
        data[4 * i] = data[4 * i + 1] = 0;
        data[4 * i + 2] = end & 0xFF;
        data[4 * i + 3] = end >> 8;
      }
      if (!write_registers(board::PWM_ADDRESS, OUTPUT_0 + 4 * first, data, sizeof(data))) {
        return false;
      }
    }
    return true;
  }

private:
  // 4096 steps of the divided clock make one period, 50 times a second
  static constexpr uint8_t DIVIDER = board::PWM_CLOCK / (4096 * 50) + 0.5f;
  static constexpr uint8_t MODE1 = 0x00, OUTPUT_0 = 0x06, ALL_OUTPUTS = 0xFA, PRESCALE = 0xFE;
  static constexpr uint16_t ALWAYS_OFF = 0x1000;
  static constexpr uint8_t SLEEP = 0x10, AUTO_INCREMENT = 0x20;
};

/// BNO055, combining its sensors into an orientation by itself (NDOF mode).
class Bno055
{
public:
  bool start()
  {
    using board::IMU_ADDRESS;
    uint8_t id = 0;
    if (!read_registers(IMU_ADDRESS, CHIP_ID, &id, 1) || id != 0xA0) {
      return false;
    }
    if (!write_register(IMU_ADDRESS, MODE, CONFIGURE)) {
      return false;
    }
    delay(25);
    const bool answered = write_register(IMU_ADDRESS, UNITS, 0) &&  // m/s^2, deg/s, deg
      write_register(IMU_ADDRESS, TRIGGER, 0x80) &&                 // use the board's crystal
      write_register(IMU_ADDRESS, MODE, NDOF);
    delay(10);
    return answered;
  }

  bool read(anveshika_hardware::Imu & imu)
  {
    // Acceleration, magnetic field, turning speed, Euler angles, quaternion: 16 bits each
    int16_t data[16];
    if (!read_registers(
        board::IMU_ADDRESS, ACCELERATION, reinterpret_cast<uint8_t *>(data), sizeof(data)) ||
      !read_registers(board::IMU_ADDRESS, CALIBRATION, &imu.calibration, 1))
    {
      return false;
    }
    memcpy(imu.accel, data, 6);
    memcpy(imu.mag, data + 3, 6);
    memcpy(imu.gyro, data + 6, 6);
    memcpy(imu.quaternion, data + 12, 8);
    return true;
  }

private:
  static constexpr uint8_t CHIP_ID = 0x00, ACCELERATION = 0x08, CALIBRATION = 0x35;
  static constexpr uint8_t UNITS = 0x3B, MODE = 0x3D, TRIGGER = 0x3F;
  static constexpr uint8_t CONFIGURE = 0x00, NDOF = 0x0C;
};

/// Counts a wheel's turning with a timer, so no pulse is missed.
class Encoder
{
public:
  void start(const board::EncoderPins & pins, float direction)
  {
    pins_ = pins;
    direction_ = direction;
    for (const PinName pin : {pins.a, pins.b}) {
      GPIO_InitTypeDef gpio{};
      gpio.Pin = STM_GPIO_PIN(pin);
      gpio.Mode = GPIO_MODE_AF_PP;
      gpio.Pull = GPIO_NOPULL;  // the pins only take the encoders' 5 V without pull-ups
      gpio.Alternate = pins.function;
      HAL_GPIO_Init(set_GPIO_Port_Clock(STM_PORT(pin)), &gpio);
    }
    timer_.Instance = pins.timer;
    enableTimerClock(pins.timer);
    timer_.Init.Period = 0xFFFF;
    TIM_Encoder_InitTypeDef encoder{};
    encoder.EncoderMode = TIM_ENCODERMODE_TI12;
    encoder.IC1Polarity = encoder.IC2Polarity = TIM_ICPOLARITY_RISING;
    encoder.IC1Selection = encoder.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    encoder.IC1Prescaler = encoder.IC2Prescaler = TIM_ICPSC_DIV1;
    encoder.IC1Filter = encoder.IC2Filter = 6;  // ignore very short spikes
    HAL_TIM_Encoder_Init(&timer_, &encoder);
    HAL_TIM_Encoder_Start(&timer_, TIM_CHANNEL_ALL);
  }

  /// How far the wheel turned since the last call [rad].
  float turned()
  {
    const uint16_t count = pins_.timer->CNT;
    const int16_t change = count - count_;
    count_ = count;
    total_ += change;
    return angle(change);
  }

  /// Total angle [ROLLED_UNIT], wrapping around.
  int32_t rolled() const
  {
    const double units = 2 * PI / board::COUNTS_PER_TURN / anveshika_hardware::ROLLED_UNIT;
    return static_cast<int32_t>(static_cast<uint32_t>(
      static_cast<int64_t>(direction_ * units * total_)));
  }

private:
  float angle(int32_t counts) const
  {
    return direction_ * counts * static_cast<float>(2 * PI) / board::COUNTS_PER_TURN;
  }

  board::EncoderPins pins_;
  TIM_HandleTypeDef timer_{};
  float direction_ = 1.0f;
  uint16_t count_ = 0;
  int64_t total_ = 0;
};

#endif  // DEVICES_HPP_
