#pragma once

#include <string>

namespace ip_hardware
{

class SerialPort
{
public:
  SerialPort() = default;
  ~SerialPort();
  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  void open(const std::string & device, int baud_rate);
  void close();
  void resetBoard();

  void writeLine(const std::string & line);
  // false when no full line arrived within the timeout
  bool readLine(std::string & line, int timeout_ms);

private:
  bool takeBufferedLine(std::string & line);

  int fd_ = -1;
  std::string buffer_;
};

}  // namespace ip_hardware
