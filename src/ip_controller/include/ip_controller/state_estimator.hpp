#pragma once

#include <memory>
#include <string>
#include <vector>

#include "ip_controller/types.hpp"

namespace ip_controller
{

// Matrices are row-major and discrete at the control sample time.
struct FullOrderObserverParams
{
  std::vector<double> phi_lc;   // 4x4, Phi - L C
  std::vector<double> l;        // 4x2
  std::vector<double> gamma;    // 4x1
};

struct ReducedOrderObserverParams
{
  std::vector<double> f;        // 2x2
  std::vector<double> l;        // 2x2, y(k)
  std::vector<double> g;        // 2x2, y(k-1)
  std::vector<double> h;        // 2x1, u(k-1)
};

struct DisturbanceObserverParams
{
  std::vector<double> phi;      // 4x4
  std::vector<double> gamma;    // 4x1
  std::vector<double> l;        // 5x2, last row is the disturbance
};

struct EstimatorParams
{
  std::string type = "reduced_order";
  FullOrderObserverParams full_order;
  ReducedOrderObserverParams reduced_order;
  DisturbanceObserverParams disturbance;
};

class StateEstimator
{
public:
  virtual ~StateEstimator() = default;

  virtual void reset(const State & state) = 0;
  virtual State update(const Measurement & measurement) = 0;
  virtual void setAppliedForce(double force) = 0;
  // force in N that acts on the cart besides the commanded one
  virtual double disturbance() const {return 0.0;}
};

class BackwardDifferenceEstimator : public StateEstimator
{
public:
  explicit BackwardDifferenceEstimator(double sample_time);

  void reset(const State & state) override;
  State update(const Measurement & measurement) override;
  void setAppliedForce(double force) override;

private:
  double sample_time_;
  Measurement previous_;
};

class FullOrderObserver : public StateEstimator
{
public:
  explicit FullOrderObserver(const FullOrderObserverParams & params);

  void reset(const State & state) override;
  State update(const Measurement & measurement) override;
  void setAppliedForce(double force) override;

private:
  FullOrderObserverParams params_;
  State estimate_;
  Measurement measurement_;
};

class ReducedOrderObserver : public StateEstimator
{
public:
  explicit ReducedOrderObserver(const ReducedOrderObserverParams & params);

  void reset(const State & state) override;
  State update(const Measurement & measurement) override;
  void setAppliedForce(double force) override;

private:
  ReducedOrderObserverParams params_;
  double cart_velocity_ = 0.0;
  double pendulum_velocity_ = 0.0;
  Measurement previous_;
  double previous_force_ = 0.0;
  bool first_update_ = true;
};

class DisturbanceObserver : public StateEstimator
{
public:
  explicit DisturbanceObserver(const DisturbanceObserverParams & params);

  void reset(const State & state) override;
  State update(const Measurement & measurement) override;
  void setAppliedForce(double force) override;
  double disturbance() const override;

private:
  DisturbanceObserverParams params_;
  State state_;
  double disturbance_ = 0.0;
};

std::unique_ptr<StateEstimator> createStateEstimator(
  const EstimatorParams & params, double sample_time);

}  // namespace ip_controller
