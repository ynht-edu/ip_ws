#include "ip_controller/lqr_controller.hpp"

#include <stdexcept>
#include <utility>

namespace ip_controller
{

namespace
{
constexpr double kGravity = 9.81;
}

LqrController::LqrController(
  const LqrParams & params, std::unique_ptr<StateEstimator> estimator, double sample_time)
: params_(params), estimator_(std::move(estimator)), sample_time_(sample_time)
{
  if (params_.gain.size() != 4) {
    throw std::invalid_argument("lqr.gain needs 4 values");
  }
  if (params_.integral_gain * params_.gain[0] < 0.0) {
    throw std::invalid_argument(
            "lqr.integral_gain needs the same sign as lqr.gain[0], "
            "otherwise it pushes the cart away from the setpoint");
  }
}

void LqrController::reset(const State & state)
{
  estimator_->reset(state);
  state_ = state;
  error_integral_ = 0.0;
}

double LqrController::computeForce(
  const Measurement & measurement, const Reference & reference)
{
  state_ = estimator_->update(measurement);
  position_error_ = reference.position - measurement.cart_position;

  // the pendulum has to lean into the motion while the cart accelerates
  const double lean_angle = reference.acceleration / kGravity;
  const double feedback =
    params_.gain[0] * state_.cart_position +
    params_.gain[1] * (state_.cart_velocity - reference.velocity) +
    params_.gain[2] * (state_.pendulum_angle - lean_angle) +
    params_.gain[3] * state_.pendulum_velocity;
  const double feedforward =
    params_.feedforward.mass * reference.acceleration +
    params_.feedforward.damping * reference.velocity;

  return -feedback + feedforward + params_.reference_gain * reference.position +
         params_.integral_gain * error_integral_ -
         params_.disturbance_cancellation * estimator_->disturbance();
}

void LqrController::setAppliedForce(double force, bool saturated)
{
  estimator_->setAppliedForce(force);
  if (!saturated) {
    error_integral_ += position_error_ * sample_time_;
  }
}

State LqrController::estimate() const
{
  return state_;
}

double LqrController::disturbance() const
{
  return estimator_->disturbance();
}

}  // namespace ip_controller
