#include "ip_controller/actuator.hpp"

#include <algorithm>
#include <cmath>

namespace ip_controller
{

namespace
{
constexpr double kMinDuty = 0.002;
}

Actuator::Actuator(const ActuatorParams & params)
: params_(params)
{
}

ActuatorCommand Actuator::fromForce(double force) const
{
  const double deadzone = force >= 0.0 ? params_.deadzone_positive : params_.deadzone_negative;
  const double max_effective_duty = 1.0 - deadzone;
  const double wanted_duty = std::abs(force) / params_.force_per_duty;
  const double effective_duty = std::min(wanted_duty, max_effective_duty);

  ActuatorCommand command;
  command.saturated = wanted_duty > max_effective_duty;
  command.force = std::copysign(effective_duty * params_.force_per_duty, force);
  if (effective_duty > kMinDuty) {
    command.duty = std::copysign(effective_duty + deadzone, force);
  }
  return command;
}

ActuatorCommand Actuator::fromEffort(double effort) const
{
  const double deadzone = effort >= 0.0 ? params_.deadzone_positive : params_.deadzone_negative;
  const double max_force = (1.0 - deadzone) * params_.force_per_duty;
  return fromForce(std::clamp(effort, -1.0, 1.0) * max_force);
}

}  // namespace ip_controller
