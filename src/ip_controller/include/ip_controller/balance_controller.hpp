#pragma once

#include "ip_controller/types.hpp"

namespace ip_controller
{

class BalanceController
{
public:
  virtual ~BalanceController() = default;

  virtual void reset(const State & state) = 0;
  // returns the wanted cart force in N
  virtual double computeForce(const Measurement & measurement, const Reference & reference) = 0;
  // called right after computeForce with what the motor can really give
  virtual void setAppliedForce(double force, bool saturated) = 0;
  virtual State estimate() const = 0;
  virtual double disturbance() const {return 0.0;}
};

}  // namespace ip_controller
