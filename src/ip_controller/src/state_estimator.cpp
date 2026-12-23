#include "ip_controller/state_estimator.hpp"

#include <stdexcept>

namespace ip_controller
{

namespace
{

void requireSize(const std::vector<double> & values, size_t size, const std::string & name)
{
  if (values.size() != size) {
    throw std::invalid_argument(
            name + " needs " + std::to_string(size) + " values, got " +
            std::to_string(values.size()));
  }
}

}  // namespace

BackwardDifferenceEstimator::BackwardDifferenceEstimator(double sample_time)
: sample_time_(sample_time)
{
}

void BackwardDifferenceEstimator::reset(const State & state)
{
  previous_.cart_position = state.cart_position - state.cart_velocity * sample_time_;
  previous_.pendulum_angle = state.pendulum_angle - state.pendulum_velocity * sample_time_;
}

State BackwardDifferenceEstimator::update(const Measurement & measurement)
{
  State state;
  state.cart_position = measurement.cart_position;
  state.cart_velocity = (measurement.cart_position - previous_.cart_position) / sample_time_;
  state.pendulum_angle = measurement.pendulum_angle;
  state.pendulum_velocity =
    wrapAngle(measurement.pendulum_angle - previous_.pendulum_angle) / sample_time_;
  previous_ = measurement;
  return state;
}

void BackwardDifferenceEstimator::setAppliedForce(double)
{
}

FullOrderObserver::FullOrderObserver(const FullOrderObserverParams & params)
: params_(params)
{
  requireSize(params_.phi_lc, 16, "estimator.full_order.phi_lc");
  requireSize(params_.l, 8, "estimator.full_order.l");
  requireSize(params_.gamma, 4, "estimator.full_order.gamma");
}

void FullOrderObserver::reset(const State & state)
{
  estimate_ = state;
}

State FullOrderObserver::update(const Measurement & measurement)
{
  measurement_ = measurement;
  return estimate_;
}

void FullOrderObserver::setAppliedForce(double force)
{
  const auto predict = [&](size_t row) {
      const double * phi = &params_.phi_lc[row * 4];
      const double * l = &params_.l[row * 2];
      return phi[0] * estimate_.cart_position + phi[1] * estimate_.cart_velocity +
             phi[2] * estimate_.pendulum_angle + phi[3] * estimate_.pendulum_velocity +
             l[0] * measurement_.cart_position + l[1] * measurement_.pendulum_angle +
             params_.gamma[row] * force;
    };

  State next;
  next.cart_position = predict(0);
  next.cart_velocity = predict(1);
  next.pendulum_angle = predict(2);
  next.pendulum_velocity = predict(3);
  estimate_ = next;
}

ReducedOrderObserver::ReducedOrderObserver(const ReducedOrderObserverParams & params)
: params_(params)
{
  requireSize(params_.f, 4, "estimator.reduced_order.f");
  requireSize(params_.l, 4, "estimator.reduced_order.l");
  requireSize(params_.g, 4, "estimator.reduced_order.g");
  requireSize(params_.h, 2, "estimator.reduced_order.h");
}

void ReducedOrderObserver::reset(const State & state)
{
  cart_velocity_ = state.cart_velocity;
  pendulum_velocity_ = state.pendulum_velocity;
  previous_force_ = 0.0;
  first_update_ = true;
}

State ReducedOrderObserver::update(const Measurement & measurement)
{
  const auto predict = [&](size_t row) {
      const double * f = &params_.f[row * 2];
      const double * l = &params_.l[row * 2];
      const double * g = &params_.g[row * 2];
      return f[0] * cart_velocity_ + f[1] * pendulum_velocity_ +
             l[0] * measurement.cart_position + l[1] * measurement.pendulum_angle +
             g[0] * previous_.cart_position + g[1] * previous_.pendulum_angle +
             params_.h[row] * previous_force_;
    };

  if (!first_update_) {
    const double cart_velocity = predict(0);
    const double pendulum_velocity = predict(1);
    cart_velocity_ = cart_velocity;
    pendulum_velocity_ = pendulum_velocity;
  }
  first_update_ = false;
  previous_ = measurement;

  return {
    measurement.cart_position, cart_velocity_, measurement.pendulum_angle, pendulum_velocity_};
}

void ReducedOrderObserver::setAppliedForce(double force)
{
  previous_force_ = force;
}

DisturbanceObserver::DisturbanceObserver(const DisturbanceObserverParams & params)
: params_(params)
{
  requireSize(params_.phi, 16, "estimator.disturbance.phi");
  requireSize(params_.gamma, 4, "estimator.disturbance.gamma");
  requireSize(params_.l, 10, "estimator.disturbance.l");
}

void DisturbanceObserver::reset(const State & state)
{
  state_ = state;
  disturbance_ = 0.0;
}

State DisturbanceObserver::update(const Measurement & measurement)
{
  const double cart_error = measurement.cart_position - state_.cart_position;
  const double pendulum_error = wrapAngle(measurement.pendulum_angle - state_.pendulum_angle);
  const auto correction = [&](size_t row) {
      return params_.l[row * 2] * cart_error + params_.l[row * 2 + 1] * pendulum_error;
    };

  state_.cart_position += correction(0);
  state_.cart_velocity += correction(1);
  state_.pendulum_angle += correction(2);
  state_.pendulum_velocity += correction(3);
  disturbance_ += correction(4);
  return state_;
}

void DisturbanceObserver::setAppliedForce(double force)
{
  const double total_force = force + disturbance_;
  const auto predict = [&](size_t row) {
      const double * phi = &params_.phi[row * 4];
      return phi[0] * state_.cart_position + phi[1] * state_.cart_velocity +
             phi[2] * state_.pendulum_angle + phi[3] * state_.pendulum_velocity +
             params_.gamma[row] * total_force;
    };

  State next;
  next.cart_position = predict(0);
  next.cart_velocity = predict(1);
  next.pendulum_angle = predict(2);
  next.pendulum_velocity = predict(3);
  state_ = next;
}

double DisturbanceObserver::disturbance() const
{
  return disturbance_;
}

std::unique_ptr<StateEstimator> createStateEstimator(
  const EstimatorParams & params, double sample_time)
{
  if (params.type == "backward_difference") {
    return std::make_unique<BackwardDifferenceEstimator>(sample_time);
  }
  if (params.type == "full_order") {
    return std::make_unique<FullOrderObserver>(params.full_order);
  }
  if (params.type == "reduced_order") {
    return std::make_unique<ReducedOrderObserver>(params.reduced_order);
  }
  if (params.type == "disturbance") {
    return std::make_unique<DisturbanceObserver>(params.disturbance);
  }
  throw std::invalid_argument("Unknown estimator.type: " + params.type);
}

}  // namespace ip_controller
