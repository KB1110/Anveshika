#include "anveshika_teleop/keys.hpp"

#include <cctype>

namespace anveshika_teleop
{

namespace
{
/// Without Num Lock, the numpad sends arrows, Home, End and so on. 0 if it is none of these.
char numpad_key(const std::string & parameters, char last)
{
  if (last == 'n' && parameters == "0") {
    return ANSWER;
  }
  if (last == '~') {
    return parameters == "1" ? '7' : parameters == "2" ? '0' : parameters == "4" ? '1' :
           parameters == "5" ? '9' : parameters == "6" ? '3' : 0;
  }
  switch (last) {
    case 'A': return '8';
    case 'B': return '2';
    case 'C': return '6';
    case 'D': return '4';
    case 'E': return '5';
    case 'F': return '1';
    case 'H': return '7';
    default: return 0;
  }
}
}  // namespace

std::string KeyReader::read(const std::string & bytes)
{
  std::string keys;
  for (const char byte : bytes) {
    if (byte == '\x1b') {
      state_ = State::ESCAPE;
      continue;
    }
    if (state_ == State::ESCAPE && (byte == '[' || byte == 'O')) {
      state_ = byte == '[' ? State::SEQUENCE : State::SHORT_SEQUENCE;
      parameters_.clear();
      continue;
    }
    const bool in_sequence = state_ == State::SEQUENCE || state_ == State::SHORT_SEQUENCE;
    if (state_ == State::SEQUENCE && byte >= ' ' && byte < '@') {
      parameters_ += byte;
      continue;
    }
    state_ = State::PLAIN;
    const char key = in_sequence ? numpad_key(parameters_, byte) :
      byte > ' ' && byte < '\x7f' ? std::tolower(static_cast<unsigned char>(byte)) : 0;
    if (key) {
      keys += key;
    }
  }
  return keys;
}

}  // namespace anveshika_teleop
