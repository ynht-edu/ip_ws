#pragma once

namespace ip_controller
{

struct ActuatorParams
{
  double force_per_duty = 3.394;
  double deadzone_positive = 0.51;
  double deadzone_negative = 0.51;
};

struct ActuatorCommand
{
  double duty = 0.0;
  double force = 0.0;
  bool saturated = false;
};

class Actuator
{
public:
  explicit Actuator(const ActuatorParams & params);

  ActuatorCommand fromForce(double force) const;
  // effort is -1..1 over the usable range above the deadzone
  ActuatorCommand fromEffort(double effort) const;

private:
  ActuatorParams params_;
};

}  // namespace ip_controller
