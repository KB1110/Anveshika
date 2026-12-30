#ifndef STM32_CLOCK_HPP_
#define STM32_CLOCK_HPP_

#include <algorithm>
#include <cstdint>
#include <optional>

namespace anveshika_hardware
{

/// Converts times on the STM32's clock to ROS time, which is steadier than using the time of
/// arrival: messages are sometimes read late, never early. So the least delayed ones show how
/// far apart the clocks are.
class Stm32Clock
{
public:
  /// Take the time in a message [us] and when it arrived [ns]. Returns the former in ROS time.
  int64_t update(uint32_t time, int64_t arrival)
  {
    const int64_t step = last_ ? static_cast<int32_t>(time - *last_) : 0;
    restarted_ = !last_ || step < -MAX_STEP_BACK || step > MAX_GAP;
    last_ = time;
    if (restarted_) {
      elapsed_ = 0;
      offset_ = arrival;
      return arrival;
    }
    elapsed_ += step * 1000;
    // The clocks run at slightly different speeds, so let the offset rise slowly as well
    offset_ += std::max<int64_t>(step, 0) * 1000 / MAX_DRIFT;
    const int64_t offset = arrival - elapsed_;
    if (offset < offset_ || offset > offset_ + MAX_DELAY) {
      offset_ = offset;  // the second case: ROS time was set forward
    }
    return elapsed_ + offset_;
  }

  /// Whether the last message was the first one, or the first after the STM32 restarted.
  bool restarted() const {return restarted_;}

private:
  static constexpr int64_t MAX_STEP_BACK = 100'000;       // [us]; messages can cross slightly
  static constexpr int64_t MAX_GAP = 10'000'000;          // [us]
  static constexpr int64_t MAX_DRIFT = 5000;              // 1 in 5000
  static constexpr int64_t MAX_DELAY = 500'000'000;       // [ns]

  std::optional<uint32_t> last_;
  int64_t elapsed_ = 0, offset_ = 0;  // [ns]
  bool restarted_ = false;
};

}  // namespace anveshika_hardware

#endif  // STM32_CLOCK_HPP_
