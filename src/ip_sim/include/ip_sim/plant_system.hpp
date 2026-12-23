#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/int32.pb.h>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace ip_sim
{

struct DriverParams
{
  double supply_voltage = 12.0;
  double voltage_drop = 1.5;
  double deadzone = 0.05;
};

struct MotorParams
{
  double torque_constant = 0.02;
  double resistance = 4.0;
  double gear_ratio = 1.0;
  double pulley_radius = 0.015;
  bool invert = false;
};

// Total cart force measured on the rig, linear between the points.
struct IdentifiedMotorParams
{
  std::vector<double> duty;
  std::vector<double> force;
  double time_constant = 0.0;
  double brake_damping = 0.0;
};

struct CartFrictionParams
{
  double static_force = 0.0;
  double kinetic_force = 0.0;
  double stick_velocity = 0.002;
};

struct EncoderParams
{
  std::string topic;
  double counts_per_rev = 2400.0;
  bool invert = false;
};

struct LimitSwitchParams
{
  std::string topic;
  double position = 0.0;
};

class PlantSystem : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemPostUpdate,
  public gz::sim::ISystemReset
{
public:
  void Configure(
    const gz::sim::Entity & entity,
    const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm,
    gz::sim::EventManager & event_manager) override;

  void PreUpdate(
    const gz::sim::UpdateInfo & info,
    gz::sim::EntityComponentManager & ecm) override;

  void PostUpdate(
    const gz::sim::UpdateInfo & info,
    const gz::sim::EntityComponentManager & ecm) override;

  void Reset(
    const gz::sim::UpdateInfo & info,
    gz::sim::EntityComponentManager & ecm) override;

private:
  void loadParameters(const sdf::ElementConstPtr & sdf);
  void advertiseTopics();
  void onCommand(const gz::msgs::Double & msg);

  double latestCommand(double sim_time);
  bool isCommandActive(double sim_time) const;
  double commandToForce(double command) const;
  double identifiedForce(double duty, double cart_velocity, double dt);
  double dutyToVoltage(double duty) const;
  double applyBreakaway(double drive_force, double cart_velocity) const;
  int32_t angleToTicks(double angle, const EncoderParams & encoder) const;
  void moveToInitialState(gz::sim::EntityComponentManager & ecm);
  void publishSensors(const gz::sim::EntityComponentManager & ecm);

  std::string cart_joint_name_;
  std::string pendulum_joint_name_;
  std::string command_topic_;
  std::string drive_force_topic_;
  std::string input_mode_;
  double command_timeout_ = 0.5;
  double max_force_ = 20.0;
  double sensor_period_ = 0.002;
  double initial_cart_position_ = 0.0;
  double initial_pendulum_angle_ = 0.0;

  DriverParams driver_;
  MotorParams motor_;
  IdentifiedMotorParams identified_;
  CartFrictionParams cart_friction_;
  EncoderParams cart_encoder_;
  EncoderParams pendulum_encoder_;
  LimitSwitchParams limit_left_;
  LimitSwitchParams limit_right_;

  gz::sim::Model model_;
  gz::sim::Joint cart_joint_;
  gz::sim::Joint pendulum_joint_;

  gz::transport::Node node_;
  gz::transport::Node::Publisher cart_encoder_pub_;
  gz::transport::Node::Publisher pendulum_encoder_pub_;
  gz::transport::Node::Publisher limit_left_pub_;
  gz::transport::Node::Publisher limit_right_pub_;
  gz::transport::Node::Publisher drive_force_pub_;

  std::mutex command_mutex_;
  double received_command_ = 0.0;
  bool has_new_command_ = false;
  double active_command_ = 0.0;
  double last_command_time_ = 0.0;
  bool command_received_once_ = false;

  bool configured_ = false;
  bool needs_initial_state_ = true;
  double next_publish_time_ = 0.0;
  double drive_force_ = 0.0;
  double motor_force_ = 0.0;
  bool is_braking_ = false;
};

}  // namespace ip_sim
