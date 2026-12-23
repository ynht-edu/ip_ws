#pragma once

#include "ip_controller/types.hpp"

namespace ip_controller
{

struct ReferenceParams
{
  double limit = 0.05;                  // m
  double max_velocity = 0.10;           // m/s
  double max_acceleration = 0.10;       // m/s^2
  double bandwidth = 8.0;               // rad/s
};

// Turns setpoint jumps into a smooth position, velocity and acceleration.
class ReferenceShaper
{
public:
  ReferenceShaper(const ReferenceParams & params, double sample_time);

  void setTarget(double position);
  void reset(double position, double velocity);
  const Reference & step();
  const Reference & current() const;

private:
  ReferenceParams params_;
  double sample_time_;
  double target_ = 0.0;
  Reference reference_;
};

}  // namespace ip_controller
