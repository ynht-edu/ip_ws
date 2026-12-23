#include "ip_controller/pendulum_controller.hpp"

#include <cmath>
#include <utility>

namespace ip_controller
{

std::string toString(Mode mode)
{
  switch (mode) {
    case Mode::kIdle: return "idle";
    case Mode::kWaiting: return "waiting";
    case Mode::kBalancing: return "balancing";
    case Mode::kSwingUp: return "swing_up";
  }
  return "unknown";
}

PendulumController::PendulumController(
  const PendulumControllerParams & params, std::unique_ptr<BalanceController> balance)
: params_(params),
  balance_(std::move(balance)),
  swing_up_(params.swing_up),
  actuator_(params.actuator),
  reference_(params.reference, params.sample_time)
{
}

ControlOutput PendulumController::step(const Measurement & measurement)
{
  updateVelocity(measurement);

  const bool is_driving = mode_ == Mode::kBalancing || mode_ == Mode::kSwingUp;
  if (is_driving && std::abs(measurement.cart_position) > params_.safety.cart_limit) {
    stop("cart limit reached");
  }

  switch (mode_) {
    case Mode::kWaiting: return stepWaiting(measurement);
    case Mode::kBalancing: return stepBalancing(measurement);
    case Mode::kSwingUp: return stepSwingUp(measurement);
    case Mode::kIdle: break;
  }
  return ControlOutput();
}

ControlOutput PendulumController::stepWaiting(const Measurement & measurement)
{
  const bool is_upright = std::abs(measurement.pendulum_angle) < params_.safety.engage_angle;
  const bool is_inside = std::abs(measurement.cart_position) < params_.safety.cart_limit;
  if (!is_upright || !is_inside) {
    return ControlOutput();
  }
  engage("engaged by hand");
  return stepBalancing(measurement);
}

ControlOutput PendulumController::stepBalancing(const Measurement & measurement)
{
  if (std::abs(measurement.pendulum_angle) > params_.safety.fall_angle) {
    if (!auto_swing_up_ || swing_up_retries_ >= params_.max_swing_up_retries) {
      stop("pendulum fell");
      return ControlOutput();
    }
    ++swing_up_retries_;
    swing_up_time_ = 0.0;
    mode_ = Mode::kSwingUp;
    status_ = "pendulum fell, swing up retry " + std::to_string(swing_up_retries_);
    return stepSwingUp(measurement);
  }

  const double wanted_force = balance_->computeForce(measurement, reference_.step());
  const ActuatorCommand command = actuator_.fromForce(wanted_force);
  balance_->setAppliedForce(command.force, command.saturated);
  return {true, command.duty, command.force};
}

ControlOutput PendulumController::stepSwingUp(const Measurement & measurement)
{
  swing_up_time_ += params_.sample_time;
  if (swing_up_time_ > params_.swing_up_timeout) {
    stop("swing up timeout");
    return ControlOutput();
  }

  if (canCatch()) {
    engage("caught after swing up");
    return stepBalancing(measurement);
  }

  const double effort = swing_up_.computeEffort(lagCompensatedState());
  const ActuatorCommand command = actuator_.fromEffort(effort);
  return {true, command.duty, command.force};
}

bool PendulumController::canCatch()
{
  if (std::abs(filtered_state_.pendulum_angle) >= params_.catch_gate.angle ||
    std::abs(filtered_state_.pendulum_velocity) >= params_.catch_gate.velocity)
  {
    return false;
  }

  balance_->reset(filtered_state_);
  const Measurement measurement{
    filtered_state_.cart_position, filtered_state_.pendulum_angle};
  return std::abs(balance_->computeForce(measurement, Reference())) < params_.catch_gate.force;
}

void PendulumController::engage(const std::string & reason)
{
  balance_->reset(filtered_state_);
  reference_.reset(filtered_state_.cart_position, filtered_state_.cart_velocity);
  mode_ = Mode::kBalancing;
  status_ = reason;
}

void PendulumController::startBalance()
{
  auto_swing_up_ = false;
  mode_ = Mode::kWaiting;
  status_ = "lift the pendulum upright";
}

bool PendulumController::startSwingUp()
{
  const bool is_centered =
    std::abs(filtered_state_.cart_position) <= params_.swing_up.cart_limit;
  if (!has_measurement_ || !is_centered) {
    return false;
  }
  auto_swing_up_ = true;
  swing_up_retries_ = 0;
  swing_up_time_ = 0.0;
  reference_.setTarget(0.0);
  mode_ = Mode::kSwingUp;
  status_ = "swing up requested";
  return true;
}

void PendulumController::stop(const std::string & reason)
{
  auto_swing_up_ = false;
  mode_ = Mode::kIdle;
  status_ = reason;
}

void PendulumController::resetMeasurement()
{
  has_measurement_ = false;
}

void PendulumController::setReference(double cart_position)
{
  reference_.setTarget(cart_position);
}

const Reference & PendulumController::reference() const
{
  return reference_.current();
}

void PendulumController::updateVelocity(const Measurement & measurement)
{
  if (!has_measurement_) {
    filtered_state_ = {measurement.cart_position, 0.0, measurement.pendulum_angle, 0.0};
    has_measurement_ = true;
    return;
  }

  const double cart_velocity =
    (measurement.cart_position - filtered_state_.cart_position) / params_.sample_time;
  const double pendulum_velocity =
    wrapAngle(measurement.pendulum_angle - filtered_state_.pendulum_angle) / params_.sample_time;

  filtered_state_.cart_velocity +=
    params_.velocity_filter * (cart_velocity - filtered_state_.cart_velocity);
  filtered_state_.pendulum_velocity +=
    params_.velocity_filter * (pendulum_velocity - filtered_state_.pendulum_velocity);
  filtered_state_.cart_position = measurement.cart_position;
  filtered_state_.pendulum_angle = measurement.pendulum_angle;
}

State PendulumController::lagCompensatedState() const
{
  const double filter_lag = params_.sample_time *
    ((1.0 - params_.velocity_filter) / params_.velocity_filter + 0.5);
  const double gravity_acceleration =
    params_.swing_up.natural_frequency_sq * std::sin(filtered_state_.pendulum_angle);

  State state = filtered_state_;
  state.pendulum_velocity += filter_lag * gravity_acceleration;
  return state;
}

Mode PendulumController::mode() const
{
  return mode_;
}

State PendulumController::state() const
{
  return mode_ == Mode::kBalancing ? balance_->estimate() : filtered_state_;
}

double PendulumController::energy() const
{
  return swing_up_.energy(lagCompensatedState());
}

double PendulumController::disturbance() const
{
  return mode_ == Mode::kBalancing ? balance_->disturbance() : 0.0;
}

const std::string & PendulumController::status() const
{
  return status_;
}

}  // namespace ip_controller
