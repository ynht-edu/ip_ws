#pragma once

#include <cstdint>
#include <optional>
#include <string>

namespace ip_hardware
{

struct EncoderSample
{
  uint32_t board_time_ms = 0;
  int32_t cart_counts = 0;
  int32_t pendulum_counts = 0;
};

std::optional<EncoderSample> parseEncoderSample(const std::string & line);
std::string motorCommand(double duty, int max_pwm, bool brake_on_zero);

}  // namespace ip_hardware
