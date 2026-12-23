#include "ip_controller/reference_shaper.hpp"

#include <algorithm>
#include <cmath>

namespace ip_controller
{

namespace
{
constexpr double kStoppingMargin = 0.8;
}

ReferenceShaper::ReferenceShaper(const ReferenceParams & params, double sample_time)
: params_(params), sample_time_(sample_time)
{
}

void ReferenceShaper::setTarget(double position)
{
  target_ = std::clamp(position, -params_.limit, params_.limit);
}

void ReferenceShaper::reset(double position, double velocity)
{
  reference_.position = position;
  reference_.velocity = std::clamp(velocity, -params_.max_velocity, params_.max_velocity);
  reference_.acceleration = 0.0;
}

const Reference & ReferenceShaper::step()
{
  const double distance = target_ - reference_.position;
  const double stopping_velocity =
    kStoppingMargin * std::sqrt(2.0 * params_.max_acceleration * std::abs(distance));
  const double velocity_limit = std::min(params_.max_velocity, stopping_velocity);
  const double wanted_velocity = std::clamp(
    0.5 * params_.bandwidth * distance, -velocity_limit, velocity_limit);
  reference_.acceleration = std::clamp(
    2.0 * params_.bandwidth * (wanted_velocity - reference_.velocity),
    -params_.max_acceleration, params_.max_acceleration);

  reference_.velocity += reference_.acceleration * sample_time_;
  reference_.position += reference_.velocity * sample_time_;
  return reference_;
}

const Reference & ReferenceShaper::current() const
{
  return reference_;
}

}  // namespace ip_controller
