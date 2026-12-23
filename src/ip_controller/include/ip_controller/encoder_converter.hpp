#pragma once

#include <cstdint>

#include "ip_controller/types.hpp"

namespace ip_controller
{

struct EncoderParams
{
  double cart_counts_per_rev = 2400.0;
  double cart_pulley_radius = 0.016;
  bool cart_invert = false;
  double pendulum_counts_per_rev = 4000.0;
  bool pendulum_invert = false;
};

class EncoderConverter
{
public:
  explicit EncoderConverter(const EncoderParams & params);

  // Call with the pendulum hanging still and the cart at rail center.
  void setZero(int32_t cart_counts, int32_t pendulum_counts);
  Measurement convert(int32_t cart_counts, int32_t pendulum_counts) const;

private:
  double cart_meter_per_count_;
  double pendulum_rad_per_count_;
  int32_t cart_zero_ = 0;
  int32_t pendulum_zero_ = 0;
};

}  // namespace ip_controller
