#include "ip_hardware/protocol.hpp"

#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <cstdio>

namespace ip_hardware
{

std::optional<EncoderSample> parseEncoderSample(const std::string & line)
{
  EncoderSample sample;
  int parsed_length = 0;
  const int fields = std::sscanf(
    line.c_str(), "e,%" SCNu32 ",%" SCNd32 ",%" SCNd32 "%n",
    &sample.board_time_ms, &sample.cart_counts, &sample.pendulum_counts, &parsed_length);
  if (fields != 3 || parsed_length != static_cast<int>(line.size())) {
    return std::nullopt;
  }
  return sample;
}

std::string motorCommand(double duty, int max_pwm, bool brake_on_zero)
{
  const double safe_duty = std::isfinite(duty) ? std::clamp(duty, -1.0, 1.0) : 0.0;
  const int pwm = static_cast<int>(std::lround(safe_duty * max_pwm));
  if (pwm == 0 && brake_on_zero) {
    return "b";
  }
  return "u " + std::to_string(pwm);
}

}  // namespace ip_hardware
