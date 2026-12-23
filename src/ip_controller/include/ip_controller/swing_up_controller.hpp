#pragma once

#include "ip_controller/types.hpp"

namespace ip_controller
{

struct SwingUpParams
{
  double effort = 1.0;                  // 0..1 of the range above the deadzone
  double lead_time = 0.05;              // s
  double pump_zone = 1.92;              // rad from hanging
  double cart_limit = 0.06;             // m
  double stop_time = 0.06;              // s
  double target_energy = 0.10;          // 0 upright at rest, -2 hanging at rest
  double energy_gain = 6.0;
  double natural_frequency_sq = 45.24;  // m g l / J, 1/s^2
};

class SwingUpController
{
public:
  explicit SwingUpController(const SwingUpParams & params);

  // returns effort -1..1, 0 means brake
  double computeEffort(const State & state) const;
  double energy(const State & state) const;

private:
  SwingUpParams params_;
};

}  // namespace ip_controller
