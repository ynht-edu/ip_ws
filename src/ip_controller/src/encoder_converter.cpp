#include "ip_controller/encoder_converter.hpp"

#include <cmath>

namespace ip_controller
{

EncoderConverter::EncoderConverter(const EncoderParams & params)
{
  cart_meter_per_count_ = 2.0 * M_PI * params.cart_pulley_radius / params.cart_counts_per_rev;
  pendulum_rad_per_count_ = 2.0 * M_PI / params.pendulum_counts_per_rev;

  if (params.cart_invert) {
    cart_meter_per_count_ = -cart_meter_per_count_;
  }
  if (params.pendulum_invert) {
    pendulum_rad_per_count_ = -pendulum_rad_per_count_;
  }
}

void EncoderConverter::setZero(int32_t cart_counts, int32_t pendulum_counts)
{
  cart_zero_ = cart_counts;
  pendulum_zero_ = pendulum_counts;
}

Measurement EncoderConverter::convert(int32_t cart_counts, int32_t pendulum_counts) const
{
  Measurement measurement;
  measurement.cart_position = (cart_counts - cart_zero_) * cart_meter_per_count_;
  measurement.pendulum_angle =
    wrapAngle((pendulum_counts - pendulum_zero_) * pendulum_rad_per_count_ + M_PI);
  return measurement;
}

}  // namespace ip_controller
