#include "ip_sim/plant_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <sstream>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>

namespace ip_sim
{

namespace
{

constexpr double kTimeTolerance = 1e-6;

sdf::ElementConstPtr childElement(const sdf::ElementConstPtr & parent, const std::string & name)
{
  if (!parent || !parent->HasElement(name)) {
    return nullptr;
  }
  return parent->FindElement(name);
}

template<typename T>
T readParam(const sdf::ElementConstPtr & parent, const std::string & name, const T & default_value)
{
  if (!parent || !parent->HasElement(name)) {
    return default_value;
  }
  return parent->Get<T>(name, default_value).first;
}

std::vector<double> readList(const sdf::ElementConstPtr & parent, const std::string & name)
{
  std::istringstream stream(readParam<std::string>(parent, name, ""));
  std::vector<double> values;
  double value = 0.0;
  while (stream >> value) {
    values.push_back(value);
  }
  return values;
}

EncoderParams readEncoder(const sdf::ElementConstPtr & element, const std::string & default_topic)
{
  EncoderParams encoder;
  encoder.topic = readParam<std::string>(element, "topic", default_topic);
  encoder.counts_per_rev = readParam<double>(element, "counts_per_rev", encoder.counts_per_rev);
  encoder.invert = readParam<bool>(element, "invert", encoder.invert);
  return encoder;
}

LimitSwitchParams readLimitSwitch(
  const sdf::ElementConstPtr & element, const std::string & default_topic,
  double default_position)
{
  LimitSwitchParams limit_switch;
  limit_switch.topic = readParam<std::string>(element, "topic", default_topic);
  limit_switch.position = readParam<double>(element, "position", default_position);
  return limit_switch;
}

double toSeconds(const std::chrono::steady_clock::duration & time)
{
  return std::chrono::duration<double>(time).count();
}

double firstValue(const std::optional<std::vector<double>> & values)
{
  if (!values || values->empty()) {
    return 0.0;
  }
  return values->front();
}

}  // namespace

void PlantSystem::Configure(
  const gz::sim::Entity & entity,
  const std::shared_ptr<const sdf::Element> & sdf,
  gz::sim::EntityComponentManager & ecm,
  gz::sim::EventManager &)
{
  model_ = gz::sim::Model(entity);
  if (!model_.Valid(ecm)) {
    gzerr << "[ip_sim] PlantSystem must be attached to a model.\n";
    return;
  }

  loadParameters(sdf);

  cart_joint_ = gz::sim::Joint(model_.JointByName(ecm, cart_joint_name_));
  pendulum_joint_ = gz::sim::Joint(model_.JointByName(ecm, pendulum_joint_name_));
  if (!cart_joint_.Valid(ecm) || !pendulum_joint_.Valid(ecm)) {
    gzerr << "[ip_sim] Joints [" << cart_joint_name_ << "] or [" << pendulum_joint_name_
          << "] not found.\n";
    return;
  }

  cart_joint_.EnablePositionCheck(ecm, true);
  cart_joint_.EnableVelocityCheck(ecm, true);
  pendulum_joint_.EnablePositionCheck(ecm, true);

  advertiseTopics();
  node_.Subscribe(command_topic_, &PlantSystem::onCommand, this);

  configured_ = true;
  gzmsg << "[ip_sim] Plant ready. input_mode: " << input_mode_
        << ", static friction: " << cart_friction_.static_force << " N"
        << ", kinetic friction: " << cart_friction_.kinetic_force << " N\n";
}

void PlantSystem::loadParameters(const sdf::ElementConstPtr & sdf)
{
  cart_joint_name_ = readParam<std::string>(sdf, "cart_joint", "cart_joint");
  pendulum_joint_name_ = readParam<std::string>(sdf, "pendulum_joint", "pendulum_joint");
  command_topic_ = readParam<std::string>(sdf, "command_topic", "/ip/cmd");
  drive_force_topic_ =
    readParam<std::string>(sdf, "drive_force_topic", "/ip/ground_truth/drive_force");

  input_mode_ = readParam<std::string>(sdf, "input_mode", "duty");
  if (input_mode_ != "duty" && input_mode_ != "force" && input_mode_ != "identified") {
    gzwarn << "[ip_sim] Unknown input_mode [" << input_mode_ << "], using duty.\n";
    input_mode_ = "duty";
  }
  command_timeout_ = readParam<double>(sdf, "command_timeout", command_timeout_);
  max_force_ = readParam<double>(sdf, "max_force", max_force_);

  const auto identified = childElement(sdf, "identified");
  identified_.duty = readList(identified, "duty");
  identified_.force = readList(identified, "force");
  identified_.time_constant = readParam<double>(identified, "time_constant", 0.0);
  identified_.brake_damping = readParam<double>(identified, "brake_damping", 0.0);
  const bool has_curve =
    !identified_.duty.empty() && identified_.duty.size() == identified_.force.size();
  if (input_mode_ == "identified" && !has_curve) {
    gzerr << "[ip_sim] identified duty and force need the same number of points.\n";
    identified_.duty = {1.0};
    identified_.force = {0.0};
  }

  const auto driver = childElement(sdf, "driver");
  driver_.supply_voltage = readParam<double>(driver, "supply_voltage", driver_.supply_voltage);
  driver_.voltage_drop = readParam<double>(driver, "voltage_drop", driver_.voltage_drop);
  driver_.deadzone = readParam<double>(driver, "deadzone", driver_.deadzone);

  const auto motor = childElement(sdf, "motor");
  motor_.torque_constant = readParam<double>(motor, "torque_constant", motor_.torque_constant);
  motor_.resistance = readParam<double>(motor, "resistance", motor_.resistance);
  motor_.gear_ratio = readParam<double>(motor, "gear_ratio", motor_.gear_ratio);
  motor_.pulley_radius = readParam<double>(motor, "pulley_radius", motor_.pulley_radius);
  motor_.invert = readParam<bool>(motor, "invert", motor_.invert);

  const auto friction = childElement(sdf, "cart_friction");
  cart_friction_.static_force =
    readParam<double>(friction, "static_force", cart_friction_.static_force);
  cart_friction_.kinetic_force =
    readParam<double>(friction, "kinetic_force", cart_friction_.kinetic_force);
  cart_friction_.stick_velocity =
    readParam<double>(friction, "stick_velocity", cart_friction_.stick_velocity);

  const double sensor_rate = readParam<double>(sdf, "sensor_rate", 500.0);
  sensor_period_ = 1.0 / std::max(sensor_rate, 1.0);

  cart_encoder_ = readEncoder(childElement(sdf, "cart_encoder"), "/ip/sensors/cart_encoder");
  pendulum_encoder_ =
    readEncoder(childElement(sdf, "pendulum_encoder"), "/ip/sensors/pendulum_encoder");

  limit_left_ = readLimitSwitch(
    childElement(sdf, "limit_switch_left"), "/ip/sensors/limit_left", -0.3);
  limit_right_ = readLimitSwitch(
    childElement(sdf, "limit_switch_right"), "/ip/sensors/limit_right", 0.3);

  initial_cart_position_ = readParam<double>(sdf, "initial_cart_position", 0.0);
  initial_pendulum_angle_ = readParam<double>(sdf, "initial_pendulum_angle", 0.0);
}

void PlantSystem::advertiseTopics()
{
  cart_encoder_pub_ = node_.Advertise<gz::msgs::Int32>(cart_encoder_.topic);
  pendulum_encoder_pub_ = node_.Advertise<gz::msgs::Int32>(pendulum_encoder_.topic);
  limit_left_pub_ = node_.Advertise<gz::msgs::Boolean>(limit_left_.topic);
  limit_right_pub_ = node_.Advertise<gz::msgs::Boolean>(limit_right_.topic);
  drive_force_pub_ = node_.Advertise<gz::msgs::Double>(drive_force_topic_);
}

void PlantSystem::onCommand(const gz::msgs::Double & msg)
{
  std::lock_guard<std::mutex> lock(command_mutex_);
  received_command_ = msg.data();
  has_new_command_ = true;
}

void PlantSystem::PreUpdate(
  const gz::sim::UpdateInfo & info,
  gz::sim::EntityComponentManager & ecm)
{
  if (!configured_) {
    return;
  }

  if (needs_initial_state_) {
    moveToInitialState(ecm);
    needs_initial_state_ = false;
  }

  if (info.paused) {
    return;
  }

  const double command = latestCommand(toSeconds(info.simTime));
  is_braking_ = command == 0.0 && isCommandActive(toSeconds(info.simTime));
  const double cart_velocity = firstValue(cart_joint_.Velocity(ecm));

  const double drive_force = input_mode_ == "identified" ?
    identifiedForce(command, cart_velocity, toSeconds(info.dt)) : commandToForce(command);
  drive_force_ = applyBreakaway(drive_force, cart_velocity);
  cart_joint_.SetForce(ecm, {drive_force_});
}

void PlantSystem::PostUpdate(
  const gz::sim::UpdateInfo & info,
  const gz::sim::EntityComponentManager & ecm)
{
  if (!configured_ || info.paused) {
    return;
  }

  const double sim_time = toSeconds(info.simTime);
  if (sim_time < next_publish_time_ - kTimeTolerance) {
    return;
  }
  next_publish_time_ = sim_time + sensor_period_;

  publishSensors(ecm);
}

void PlantSystem::Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &)
{
  std::lock_guard<std::mutex> lock(command_mutex_);
  received_command_ = 0.0;
  has_new_command_ = false;
  active_command_ = 0.0;
  last_command_time_ = 0.0;
  command_received_once_ = false;
  needs_initial_state_ = true;
  next_publish_time_ = 0.0;
  drive_force_ = 0.0;
  motor_force_ = 0.0;
  is_braking_ = false;
}

double PlantSystem::latestCommand(double sim_time)
{
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (has_new_command_) {
      active_command_ = received_command_;
      last_command_time_ = sim_time;
      command_received_once_ = true;
      has_new_command_ = false;
    }
  }

  return isCommandActive(sim_time) ? active_command_ : 0.0;
}

bool PlantSystem::isCommandActive(double sim_time) const
{
  return command_received_once_ && sim_time - last_command_time_ <= command_timeout_;
}

double PlantSystem::commandToForce(double command) const
{
  if (input_mode_ == "force") {
    return std::clamp(command, -max_force_, max_force_);
  }

  const double voltage = dutyToVoltage(std::clamp(command, -1.0, 1.0));
  const double force_per_volt =
    motor_.torque_constant * motor_.gear_ratio / (motor_.resistance * motor_.pulley_radius);
  const double force = force_per_volt * voltage;
  return motor_.invert ? -force : force;
}

double PlantSystem::identifiedForce(double duty, double cart_velocity, double dt)
{
  const double magnitude = std::min(std::abs(duty), 1.0);
  double lower_duty = 0.0;
  double lower_force = 0.0;
  double target_force = identified_.force.back();
  for (size_t i = 0; i < identified_.duty.size(); ++i) {
    if (magnitude <= identified_.duty[i]) {
      const double ratio = (magnitude - lower_duty) / (identified_.duty[i] - lower_duty);
      target_force = lower_force + ratio * (identified_.force[i] - lower_force);
      break;
    }
    lower_duty = identified_.duty[i];
    lower_force = identified_.force[i];
  }
  target_force = std::copysign(target_force, duty);

  motor_force_ += (target_force - motor_force_) * std::min(1.0, dt / std::max(
      identified_.time_constant, dt));

  // An explicit 0 duty shorts the motor on the real driver, a missing command does not.
  if (is_braking_) {
    return motor_force_ - identified_.brake_damping * cart_velocity;
  }
  return motor_force_;
}

double PlantSystem::dutyToVoltage(double duty) const
{
  if (std::abs(duty) < driver_.deadzone) {
    return 0.0;
  }
  const double usable_voltage = std::max(0.0, driver_.supply_voltage - driver_.voltage_drop);
  return duty * usable_voltage;
}

// Physics already holds the cart with the kinetic friction force,
// so while stuck the drive only has to beat the extra (static - kinetic) part.
double PlantSystem::applyBreakaway(double drive_force, double cart_velocity) const
{
  const double extra_static_force = cart_friction_.static_force - cart_friction_.kinetic_force;
  const bool is_stuck = std::abs(cart_velocity) < cart_friction_.stick_velocity;
  if (extra_static_force <= 0.0 || !is_stuck) {
    return drive_force;
  }

  const double remaining = std::max(0.0, std::abs(drive_force) - extra_static_force);
  return std::copysign(remaining, drive_force);
}

int32_t PlantSystem::angleToTicks(double angle, const EncoderParams & encoder) const
{
  const double counts = angle * encoder.counts_per_rev / (2.0 * M_PI);
  const double signed_counts = encoder.invert ? -counts : counts;
  return static_cast<int32_t>(std::floor(signed_counts));
}

void PlantSystem::moveToInitialState(gz::sim::EntityComponentManager & ecm)
{
  cart_joint_.ResetPosition(ecm, {initial_cart_position_});
  cart_joint_.ResetVelocity(ecm, {0.0});
  pendulum_joint_.ResetPosition(ecm, {initial_pendulum_angle_});
  pendulum_joint_.ResetVelocity(ecm, {0.0});
}

void PlantSystem::publishSensors(const gz::sim::EntityComponentManager & ecm)
{
  const double cart_position = firstValue(cart_joint_.Position(ecm));
  const double pendulum_angle = firstValue(pendulum_joint_.Position(ecm));

  const double pulley_angle = (cart_position - initial_cart_position_) / motor_.pulley_radius;
  const double pendulum_travel = pendulum_angle - initial_pendulum_angle_;

  gz::msgs::Int32 cart_ticks;
  cart_ticks.set_data(angleToTicks(pulley_angle, cart_encoder_));
  cart_encoder_pub_.Publish(cart_ticks);

  gz::msgs::Int32 pendulum_ticks;
  pendulum_ticks.set_data(angleToTicks(pendulum_travel, pendulum_encoder_));
  pendulum_encoder_pub_.Publish(pendulum_ticks);

  gz::msgs::Boolean left_pressed;
  left_pressed.set_data(cart_position <= limit_left_.position);
  limit_left_pub_.Publish(left_pressed);

  gz::msgs::Boolean right_pressed;
  right_pressed.set_data(cart_position >= limit_right_.position);
  limit_right_pub_.Publish(right_pressed);

  gz::msgs::Double drive_force;
  drive_force.set_data(drive_force_);
  drive_force_pub_.Publish(drive_force);
}

}  // namespace ip_sim

GZ_ADD_PLUGIN(
  ip_sim::PlantSystem,
  gz::sim::System,
  gz::sim::ISystemConfigure,
  gz::sim::ISystemPreUpdate,
  gz::sim::ISystemPostUpdate,
  gz::sim::ISystemReset)

GZ_ADD_PLUGIN_ALIAS(ip_sim::PlantSystem, "ip_sim::PlantSystem")
