#include "serial_port.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>

#include "anveshika_hardware/protocol.hpp"

namespace anveshika_hardware
{

static_assert(BAUD == 230400, "change the B230400 below as well");

bool SerialPort::open(const std::string & path)
{
  close();
  file_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (file_ < 0) {
    return false;
  }
  termios settings{};
  if (tcgetattr(file_, &settings) != 0) {
    const int error = errno;
    close();
    errno = error;
    return false;
  }
  cfmakeraw(&settings);
  settings.c_cflag |= CLOCAL | CREAD;
  settings.c_cflag &= ~(CSTOPB | CRTSCTS);
  settings.c_cc[VMIN] = 0;
  settings.c_cc[VTIME] = 0;
  cfsetspeed(&settings, B230400);
  if (tcsetattr(file_, TCSANOW, &settings) != 0) {
    const int error = errno;
    close();
    errno = error;
    return false;
  }
  tcflush(file_, TCIOFLUSH);
  return true;
}

void SerialPort::close()
{
  if (file_ >= 0) {
    ::close(file_);
    file_ = -1;
  }
}

size_t SerialPort::read(uint8_t * data, size_t size)
{
  if (file_ < 0) {
    return 0;
  }
  const ssize_t count = ::read(file_, data, size);
  if (count < 0) {
    if (errno != EAGAIN && errno != EINTR) {
      close();
    }
    return 0;
  }
  return count;
}

bool SerialPort::write(const uint8_t * data, size_t size)
{
  return file_ >= 0 && ::write(file_, data, size) == static_cast<ssize_t>(size);
}

}  // namespace anveshika_hardware
