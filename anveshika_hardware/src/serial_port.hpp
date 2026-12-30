#ifndef SERIAL_PORT_HPP_
#define SERIAL_PORT_HPP_

#include <cstddef>
#include <cstdint>
#include <string>

namespace anveshika_hardware
{

/// A serial port, without waiting in any call.
class SerialPort
{
public:
  SerialPort() = default;
  ~SerialPort() {close();}
  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  /// Open at protocol.hpp's BAUD. If that fails, returns false and errno says why.
  bool open(const std::string & path);
  void close();
  bool is_open() const {return file_ >= 0;}

  /// Read what has arrived, up to size bytes. Closes the port if it is gone.
  size_t read(uint8_t * data, size_t size);
  /// Write everything, or return false.
  bool write(const uint8_t * data, size_t size);

private:
  int file_ = -1;
};

}  // namespace anveshika_hardware

#endif  // SERIAL_PORT_HPP_
