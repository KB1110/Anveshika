// The messages between the Jetson and the STM32. Used by the firmware too, so plain C++ only.
//
// Each message is sent as: type (1 byte), contents, CRC-16 of both (low byte first). That is
// encoded with COBS, which removes every zero byte, and followed by one zero. So a zero always
// marks the end of a message, and the reader is back in step after any damaged one.
// Numbers are little-endian, as both processors store them.
//
// Wheel order: front left, back left, front right, back right, as in anveshika_drive.
// Arm order: base, shoulder, elbow, wrist roll, wrist pitch, claw, with the angles of arm.xacro.
#ifndef ANVESHIKA_HARDWARE__PROTOCOL_HPP_
#define ANVESHIKA_HARDWARE__PROTOCOL_HPP_

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace anveshika_hardware
{

constexpr uint32_t BAUD = 230400;
constexpr int WHEEL_COUNT = 4;
constexpr int ARM_COUNT = 6;
constexpr float ROLLED_UNIT = 1e-4f;  // [rad]

#pragma pack(push, 1)

/// Jetson to STM32, 50 times a second. The STM32 stops the wheels when these stop coming.
struct Command
{
  static constexpr uint8_t TYPE = 1;
  float speed[WHEEL_COUNT];  // [rad/s], positive is forwards
  float steer[WHEEL_COUNT];  // [rad], positive is to the left
};

/// Jetson to STM32, 50 times a second. The arm holds still when these stop coming.
struct ArmCommand
{
  static constexpr uint8_t TYPE = 5;
  float angle[ARM_COUNT];  // [rad]
};

/// STM32 to Jetson, 50 times a second.
struct State
{
  static constexpr uint8_t TYPE = 2;
  enum Flags : uint8_t
  {
    NO_COMMAND = 1,       // stopped, because no commands arrive
    STALLED = 2,          // stopped, because a wheel did not turn at high throttle
    NO_MOTOR_DRIVER = 4,  // the PWM driver does not answer
    NO_IMU = 8,           // the IMU does not answer
    ARM_OFF = 16,         // the arm's servos get no pulses, as no command for them has come yet
  };
  uint32_t time;               // since the STM32 started [us]; wraps around
  int32_t rolled[WHEEL_COUNT];  // total angle [ROLLED_UNIT]; wraps around
  float speed[WHEEL_COUNT];     // measured [rad/s]
  float throttle[WHEEL_COUNT];  // -1 to 1
  float steer[WHEEL_COUNT];     // what the servos are told now, not measured [rad]
  float arm[ARM_COUNT];         // the same for the arm [rad]
  uint8_t flags;
};

/// STM32 to Jetson, 100 times a second, in the BNO055's own units and axes.
struct Imu
{
  static constexpr uint8_t TYPE = 3;
  static constexpr float ACCEL_UNIT = 0.01f;            // [m/s^2]
  static constexpr float MAG_UNIT = 1e-6f / 16;         // [T]
  static constexpr float GYRO_UNIT = 0.0174532925f / 16;  // [rad/s]
  static constexpr float QUATERNION_UNIT = 1.0f / 16384;
  uint32_t time;          // [us], as in State
  int16_t accel[3];       // includes gravity
  int16_t mag[3];
  int16_t gyro[3];
  int16_t quaternion[4];  // w, x, y, z
  uint8_t calibration;    // 2 bits each, 3 is best: system, gyro, accel, mag
};

/// STM32 to Jetson, twice a second.
struct Batteries
{
  static constexpr uint8_t TYPE = 4;
  float voltage[2];  // [V]
  float level[2];    // 0 to 1
  float current;     // drawn from the battery in use [A]
  uint8_t in_use;    // 0 or 1
  uint8_t swap;      // bit 0: swap the first battery, bit 1: the second
};

#pragma pack(pop)

constexpr size_t MAX_CONTENTS = sizeof(State);  // the largest message
constexpr size_t MAX_RAW = 1 + MAX_CONTENTS + 2;
constexpr size_t MAX_FRAME = MAX_RAW + 2;
static_assert(sizeof(Command) <= MAX_CONTENTS && sizeof(Imu) <= MAX_CONTENTS, "too large");
static_assert(sizeof(ArmCommand) <= MAX_CONTENTS && sizeof(Batteries) <= MAX_CONTENTS && MAX_RAW < 254, "too large");

/// CRC-16/CCITT-FALSE
inline uint16_t crc16(const uint8_t * data, size_t size)
{
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < size; ++i) {
    crc ^= static_cast<uint16_t>(data[i] << 8);
    for (int bit = 0; bit < 8; ++bit) {
      crc = static_cast<uint16_t>(crc & 0x8000 ? (crc << 1) ^ 0x1021 : crc << 1);
    }
  }
  return crc;
}

/// Write a message as it goes over the wire. Returns its size, at most MAX_FRAME.
template<typename Message>
size_t write_frame(const Message & message, uint8_t (& frame)[MAX_FRAME])
{
  uint8_t raw[MAX_RAW];
  raw[0] = Message::TYPE;
  memcpy(raw + 1, &message, sizeof(Message));
  size_t size = 1 + sizeof(Message);
  const uint16_t crc = crc16(raw, size);
  raw[size++] = crc & 0xFF;
  raw[size++] = crc >> 8;

  // COBS: each zero is replaced by the distance to the next one
  size_t last_zero = 0;
  for (size_t i = 0; i < size; ++i) {
    if (raw[i] == 0) {
      frame[last_zero] = static_cast<uint8_t>(i + 1 - last_zero);
      last_zero = i + 1;
    } else {
      frame[i + 1] = raw[i];
    }
  }
  frame[last_zero] = static_cast<uint8_t>(size + 1 - last_zero);
  frame[size + 1] = 0;
  return size + 2;
}

/// Finds the messages in a stream of bytes.
class FrameReader
{
public:
  /// Take the next byte. True if it completes an undamaged message.
  bool read(uint8_t byte)
  {
    if (byte != 0) {
      if (size_ < sizeof(raw_)) {
        raw_[size_] = byte;
      }
      ++size_;
      return false;
    }
    const size_t size = size_;
    size_ = 0;
    if (size == 0) {
      return false;
    }
    if (size > sizeof(raw_) || !decode(size)) {
      ++damaged_;
      return false;
    }
    return true;
  }

  /// Copy the message just completed, if it is of this type.
  template<typename Message>
  bool get(Message & message) const
  {
    if (raw_[0] != Message::TYPE || contents_ != sizeof(Message)) {
      return false;
    }
    memcpy(&message, raw_ + 1, sizeof(Message));
    return true;
  }

  uint32_t damaged() const {return damaged_;}

private:
  bool decode(size_t size)
  {
    size_t next_zero = raw_[0];
    for (size_t i = 1; i < size; ++i) {
      if (i == next_zero) {
        next_zero += raw_[i];
        raw_[i - 1] = 0;
      } else {
        raw_[i - 1] = raw_[i];
      }
    }
    if (next_zero != size || size < 4) {
      return false;
    }
    const size_t checked = size - 3;
    contents_ = checked - 1;
    return crc16(raw_, checked) == (raw_[checked] | raw_[checked + 1] << 8);
  }

  uint8_t raw_[MAX_RAW + 1];
  size_t size_ = 0, contents_ = 0;
  uint32_t damaged_ = 0;
};

}  // namespace anveshika_hardware

#endif  // ANVESHIKA_HARDWARE__PROTOCOL_HPP_
