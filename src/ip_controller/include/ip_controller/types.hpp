#pragma once

namespace ip_controller
{

struct Measurement
{
  double cart_position = 0.0;
  double pendulum_angle = 0.0;
};

struct State
{
  double cart_position = 0.0;
  double cart_velocity = 0.0;
  double pendulum_angle = 0.0;
  double pendulum_velocity = 0.0;
};

struct Reference
{
  double position = 0.0;
  double velocity = 0.0;
  double acceleration = 0.0;
};

double wrapAngle(double angle);

}  // namespace ip_controller
