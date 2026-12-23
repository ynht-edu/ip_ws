#include "ip_controller/swing_up_controller.hpp"

#include <algorithm>
#include <cmath>

namespace ip_controller
{

namespace
{
constexpr double kRestAngle = 0.03;
constexpr double kRestVelocity = 0.3;
constexpr double kMinEffort = 0.02;
}

SwingUpController::SwingUpController(const SwingUpParams & params)
: params_(params)
{
}

double SwingUpController::energy(const State & state) const
{
  const double kinetic =
    state.pendulum_velocity * state.pendulum_velocity / (2.0 * params_.natural_frequency_sq);
  return kinetic + std::cos(state.pendulum_angle) - 1.0;
}

double SwingUpController::computeEffort(const State & state) const
{
  const double angle_from_hanging = std::abs(wrapAngle(state.pendulum_angle - M_PI));
  const bool is_at_rest =
    angle_from_hanging < kRestAngle && std::abs(state.pendulum_velocity) < kRestVelocity;

  double amount = std::clamp(
    params_.energy_gain * (params_.target_energy - energy(state)), 0.0, 1.0);
  if (is_at_rest) {
    amount = 1.0;
  }

  const double lead_angle = state.pendulum_angle + params_.lead_time * state.pendulum_velocity;
  if (std::abs(wrapAngle(lead_angle - M_PI)) > params_.pump_zone) {
    return 0.0;
  }

  const double direction = std::sin(lead_angle) >= 0.0 ? -1.0 : 1.0;
  const double effort = direction * amount * params_.effort;

  const double stop_position = state.cart_position + state.cart_velocity * params_.stop_time;
  const bool hits_right = effort > 0.0 && stop_position > params_.cart_limit;
  const bool hits_left = effort < 0.0 && stop_position < -params_.cart_limit;
  if (hits_right || hits_left || std::abs(effort) < kMinEffort) {
    return 0.0;
  }
  return effort;
}

}  // namespace ip_controller
