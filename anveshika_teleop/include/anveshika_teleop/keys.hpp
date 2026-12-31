// Turns what a terminal sends into keys.
#ifndef ANVESHIKA_TELEOP__KEYS_HPP_
#define ANVESHIKA_TELEOP__KEYS_HPP_

#include <string>

namespace anveshika_teleop
{

/// Asks the terminal for a sign of life. It answers with what KeyReader turns into ANSWER.
constexpr char ASK[] = "\x1b[5n";
constexpr char ANSWER = '\x06';

class KeyReader
{
public:
  /// The keys in these bytes: letters in lower case, and the numpad's keys as digits, whether Num
  /// Lock is on or not. Keys that send several bytes may arrive in parts.
  std::string read(const std::string & bytes);

private:
  enum class State { PLAIN, ESCAPE, SEQUENCE, SHORT_SEQUENCE };
  State state_ = State::PLAIN;
  std::string parameters_;
};

}  // namespace anveshika_teleop

#endif  // ANVESHIKA_TELEOP__KEYS_HPP_
