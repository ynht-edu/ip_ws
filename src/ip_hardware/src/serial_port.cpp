#include "ip_hardware/serial_port.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <stdexcept>
#include <thread>

namespace ip_hardware
{

namespace
{

speed_t toSpeed(int baud_rate)
{
  switch (baud_rate) {
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
  }
  throw std::invalid_argument("Unsupported baud rate: " + std::to_string(baud_rate));
}

std::runtime_error systemError(const std::string & action)
{
  return std::runtime_error(action + ": " + std::strerror(errno));
}

}  // namespace

SerialPort::~SerialPort()
{
  close();
}

void SerialPort::open(const std::string & device, int baud_rate)
{
  const speed_t speed = toSpeed(baud_rate);

  close();
  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    throw systemError("Cannot open " + device);
  }

  termios settings{};
  if (tcgetattr(fd_, &settings) != 0) {
    throw systemError("Cannot read settings of " + device);
  }
  cfmakeraw(&settings);
  settings.c_cflag |= CLOCAL | CREAD;
  settings.c_cflag &= ~(CSTOPB | CRTSCTS);
  cfsetispeed(&settings, speed);
  cfsetospeed(&settings, speed);
  if (tcsetattr(fd_, TCSANOW, &settings) != 0) {
    throw systemError("Cannot configure " + device);
  }
}

void SerialPort::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  buffer_.clear();
}

// RTS drives EN and DTR drives IO0 on ESP32 dev boards.
// DTR has to be released first, otherwise the board boots into download mode.
void SerialPort::resetBoard()
{
  int dtr = TIOCM_DTR;
  int rts = TIOCM_RTS;
  ioctl(fd_, TIOCMBIC, &dtr);
  ioctl(fd_, TIOCMBIS, &rts);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  tcflush(fd_, TCIOFLUSH);
  buffer_.clear();
  ioctl(fd_, TIOCMBIC, &rts);
}

void SerialPort::writeLine(const std::string & line)
{
  const std::string data = line + "\n";
  const ssize_t written = ::write(fd_, data.data(), data.size());
  if (written != static_cast<ssize_t>(data.size())) {
    throw systemError("Serial write failed");
  }
}

bool SerialPort::readLine(std::string & line, int timeout_ms)
{
  using Clock = std::chrono::steady_clock;
  const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);

  while (!takeBufferedLine(line)) {
    const auto remaining =
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count();
    if (remaining <= 0) {
      return false;
    }

    pollfd request{fd_, POLLIN, 0};
    const int ready = ::poll(&request, 1, static_cast<int>(remaining));
    if (ready < 0 && errno != EINTR) {
      throw systemError("Serial poll failed");
    }
    if (ready <= 0) {
      continue;
    }

    char chunk[256];
    const ssize_t received = ::read(fd_, chunk, sizeof(chunk));
    if (received > 0) {
      buffer_.append(chunk, received);
    } else if (received == 0 || (errno != EAGAIN && errno != EINTR)) {
      throw std::runtime_error("Serial port disconnected");
    }
  }
  return true;
}

bool SerialPort::takeBufferedLine(std::string & line)
{
  const size_t end = buffer_.find('\n');
  if (end == std::string::npos) {
    return false;
  }
  line = buffer_.substr(0, end);
  buffer_.erase(0, end + 1);
  if (!line.empty() && line.back() == '\r') {
    line.pop_back();
  }
  return true;
}

}  // namespace ip_hardware
