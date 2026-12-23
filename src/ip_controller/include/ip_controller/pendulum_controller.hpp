#pragma once

#include <memory>
#include <string>

#include "ip_controller/actuator.hpp"
#include "ip_controller/balance_controller.hpp"
#include "ip_controller/reference_shaper.hpp"
#include "ip_controller/swing_up_controller.hpp"
#include "ip_controller/types.hpp"

namespace ip_controller
{

struct SafetyParams
{
  double cart_limit = 0.10;             // m
  double engage_angle = 0.0873;         // rad
  double fall_angle = 0.4363;           // rad
};

struct CatchParams
{
  double angle = 0.2618;                // rad
  double velocity = 3.0;                // rad/s
  double force = 3.0;                   // N
};

struct PendulumControllerParams
{
  double sample_time = 0.01;
  double velocity_filter = 0.5;         // 0..1, 1 is no filter
  double swing_up_timeout = 30.0;       // s
  int max_swing_up_retries = 10;
  SafetyParams safety;
  ReferenceParams reference;
  CatchParams catch_gate;
  SwingUpParams swing_up;
  ActuatorParams actuator;
};

enum class Mode { kIdle, kWaiting, kBalancing, kSwingUp };

std::string toString(Mode mode);

struct ControlOutput
{
  bool motor_enabled = false;           // false lets the cart roll freely
  double duty = 0.0;                    // 0 while enabled means brake
  double force = 0.0;
};

class PendulumController
{
public:
  PendulumController(
    const PendulumControllerParams & params, std::unique_ptr<BalanceController> balance);

  ControlOutput step(const Measurement & measurement);

  void startBalance();
  bool startSwingUp();
  void stop(const std::string & reason);
  void resetMeasurement();
  void setReference(double cart_position);

  Mode mode() const;
  State state() const;
  const Reference & reference() const;
  double energy() const;
  double disturbance() const;
  // why the last mode change happened
  const std::string & status() const;

private:
  void updateVelocity(const Measurement & measurement);
  State lagCompensatedState() const;
  bool canCatch();
  void engage(const std::string & reason);

  ControlOutput stepWaiting(const Measurement & measurement);
  ControlOutput stepBalancing(const Measurement & measurement);
  ControlOutput stepSwingUp(const Measurement & measurement);

  PendulumControllerParams params_;
  std::unique_ptr<BalanceController> balance_;
  SwingUpController swing_up_;
  Actuator actuator_;
  ReferenceShaper reference_;

  Mode mode_ = Mode::kIdle;
  std::string status_ = "idle";
  bool auto_swing_up_ = false;
  int swing_up_retries_ = 0;
  double swing_up_time_ = 0.0;

  State filtered_state_;
  bool has_measurement_ = false;
};

}  // namespace ip_controller
