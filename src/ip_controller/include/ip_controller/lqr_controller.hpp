#pragma once

#include <memory>
#include <vector>

#include "ip_controller/balance_controller.hpp"
#include "ip_controller/state_estimator.hpp"

namespace ip_controller
{

struct FeedforwardParams
{
  double mass = 0.0;                    // kg, cart + pendulum
  double damping = 0.0;                 // N.s/m
};

struct LqrParams
{
  std::vector<double> gain;     // [x, x_dot, theta, theta_dot]
  double reference_gain = 0.0;
  double integral_gain = 0.0;
  double disturbance_cancellation = 1.0;  // 0 ignores the estimate, 1 cancels all of it
  FeedforwardParams feedforward;
};

class LqrController : public BalanceController
{
public:
  LqrController(
    const LqrParams & params, std::unique_ptr<StateEstimator> estimator, double sample_time);

  void reset(const State & state) override;
  double computeForce(const Measurement & measurement, const Reference & reference) override;
  void setAppliedForce(double force, bool saturated) override;
  State estimate() const override;
  double disturbance() const override;

private:
  LqrParams params_;
  std::unique_ptr<StateEstimator> estimator_;
  double sample_time_;
  State state_;
  double position_error_ = 0.0;
  double error_integral_ = 0.0;
};

}  // namespace ip_controller
