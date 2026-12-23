#include "ip_controller/controller_node.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <utility>

#include "ip_controller/lqr_controller.hpp"
#include "ip_controller/state_estimator.hpp"

namespace ip_controller
{

namespace
{
constexpr int kSampleWindow = 200;
constexpr double kSampleTimeTolerance = 0.2;
}

ControllerNode::ControllerNode()
: Node("ip_controller")
{
  sensor_timeout_ = declare_parameter("safety.sensor_timeout", sensor_timeout_);

  const PendulumControllerParams params = loadControllerParams();
  sample_time_ = params.sample_time;
  encoder_ = std::make_unique<EncoderConverter>(loadEncoderParams());
  controller_ = std::make_unique<PendulumController>(params, createBalanceController());

  const auto cart_encoder_topic =
    declare_parameter<std::string>("topics.cart_encoder", "/ip/sensors/cart_encoder");
  const auto pendulum_encoder_topic =
    declare_parameter<std::string>("topics.pendulum_encoder", "/ip/sensors/pendulum_encoder");
  const auto duty_topic = declare_parameter<std::string>("topics.duty", "/ip/cmd");

  duty_pub_ = create_publisher<std_msgs::msg::Float64>(duty_topic, 10);
  energy_pub_ = create_publisher<std_msgs::msg::Float64>("/ip/controller/energy", 10);
  disturbance_pub_ = create_publisher<std_msgs::msg::Float64>("/ip/controller/disturbance", 10);
  trajectory_pub_ = create_publisher<std_msgs::msg::Float64>("/ip/controller/trajectory", 10);
  state_pub_ = create_publisher<sensor_msgs::msg::JointState>("/ip/controller/joint_states", 10);
  mode_pub_ = create_publisher<std_msgs::msg::String>(
    "/ip/controller/mode", rclcpp::QoS(1).transient_local());

  cart_encoder_sub_ = create_subscription<std_msgs::msg::Int32>(
    cart_encoder_topic, 10, std::bind(&ControllerNode::onCartEncoder, this, std::placeholders::_1));
  pendulum_encoder_sub_ = create_subscription<std_msgs::msg::Int32>(
    pendulum_encoder_topic, 10,
    std::bind(&ControllerNode::onPendulumEncoder, this, std::placeholders::_1));
  reference_sub_ = create_subscription<std_msgs::msg::Float64>(
    "/ip/controller/reference", 10,
    [this](const std_msgs::msg::Float64 & msg) {
      if (std::isfinite(msg.data)) {
        controller_->setReference(msg.data);
      }
    });

  services_.push_back(
    createTrigger(
      "/ip/controller/balance", [this](Trigger::Response & response) {
        controller_->startBalance();
        response.success = true;
      }));
  services_.push_back(
    createTrigger(
      "/ip/controller/swing_up", [this](Trigger::Response & response) {
        response.success = controller_->startSwingUp();
        if (!response.success) {
          response.message = "move the cart to the rail center first";
        }
      }));
  services_.push_back(
    createTrigger(
      "/ip/controller/stop", [this](Trigger::Response & response) {
        controller_->stop("stop requested");
        response.success = true;
      }));
  services_.push_back(
    createTrigger(
      "/ip/controller/zero", [this](Trigger::Response & response) {
        response.success = controller_->mode() == Mode::kIdle;
        if (response.success) {
          zero_requested_ = true;
        } else {
          response.message = "stop the controller first";
        }
      }));

  watchdog_timer_ = create_wall_timer(
    std::chrono::milliseconds(20), std::bind(&ControllerNode::checkSensorTimeout, this));

  reportModeChange();
}

EncoderParams ControllerNode::loadEncoderParams()
{
  EncoderParams p;
  p.cart_counts_per_rev =
    declare_parameter("encoder.cart.counts_per_rev", p.cart_counts_per_rev);
  p.cart_pulley_radius = declare_parameter("encoder.cart.pulley_radius", p.cart_pulley_radius);
  p.cart_invert = declare_parameter("encoder.cart.invert", p.cart_invert);
  p.pendulum_counts_per_rev =
    declare_parameter("encoder.pendulum.counts_per_rev", p.pendulum_counts_per_rev);
  p.pendulum_invert = declare_parameter("encoder.pendulum.invert", p.pendulum_invert);
  return p;
}

PendulumControllerParams ControllerNode::loadControllerParams()
{
  PendulumControllerParams p;
  p.sample_time = declare_parameter("sample_time", p.sample_time);
  p.velocity_filter = declare_parameter("velocity_filter", p.velocity_filter);

  p.safety.cart_limit = declare_parameter("safety.cart_limit", p.safety.cart_limit);
  p.safety.engage_angle = declare_parameter("safety.engage_angle", p.safety.engage_angle);
  p.safety.fall_angle = declare_parameter("safety.fall_angle", p.safety.fall_angle);

  p.reference.limit = declare_parameter("reference.limit", p.reference.limit);
  p.reference.max_velocity =
    declare_parameter("reference.max_velocity", p.reference.max_velocity);
  p.reference.max_acceleration =
    declare_parameter("reference.max_acceleration", p.reference.max_acceleration);
  p.reference.bandwidth = declare_parameter("reference.bandwidth", p.reference.bandwidth);

  p.actuator.force_per_duty =
    declare_parameter("actuator.force_per_duty", p.actuator.force_per_duty);
  p.actuator.deadzone_positive =
    declare_parameter("actuator.deadzone.positive", p.actuator.deadzone_positive);
  p.actuator.deadzone_negative =
    declare_parameter("actuator.deadzone.negative", p.actuator.deadzone_negative);

  p.swing_up.effort = declare_parameter("swing_up.effort", p.swing_up.effort);
  p.swing_up.lead_time = declare_parameter("swing_up.lead_time", p.swing_up.lead_time);
  p.swing_up.pump_zone = declare_parameter("swing_up.pump_zone", p.swing_up.pump_zone);
  p.swing_up.cart_limit = declare_parameter("swing_up.cart_limit", p.swing_up.cart_limit);
  p.swing_up.stop_time = declare_parameter("swing_up.stop_time", p.swing_up.stop_time);
  p.swing_up.target_energy =
    declare_parameter("swing_up.target_energy", p.swing_up.target_energy);
  p.swing_up.energy_gain = declare_parameter("swing_up.energy_gain", p.swing_up.energy_gain);
  p.swing_up.natural_frequency_sq =
    declare_parameter("swing_up.natural_frequency_sq", p.swing_up.natural_frequency_sq);
  p.swing_up_timeout = declare_parameter("swing_up.timeout", p.swing_up_timeout);
  p.max_swing_up_retries =
    static_cast<int>(declare_parameter("swing_up.max_retries", p.max_swing_up_retries));

  p.catch_gate.angle = declare_parameter("swing_up.catch.angle", p.catch_gate.angle);
  p.catch_gate.velocity = declare_parameter("swing_up.catch.velocity", p.catch_gate.velocity);
  p.catch_gate.force = declare_parameter("swing_up.catch.force", p.catch_gate.force);
  return p;
}

std::unique_ptr<BalanceController> ControllerNode::createBalanceController()
{
  const std::vector<double> empty;
  const auto type = declare_parameter<std::string>("balance.type", "lqr");

  if (type == "lqr") {
    LqrParams lqr;
    lqr.gain = declare_parameter("lqr.gain", empty);
    lqr.reference_gain = declare_parameter("lqr.reference_gain", lqr.reference_gain);
    lqr.integral_gain = declare_parameter("lqr.integral_gain", lqr.integral_gain);
    lqr.disturbance_cancellation =
      declare_parameter("lqr.disturbance_cancellation", lqr.disturbance_cancellation);
    lqr.feedforward.mass = declare_parameter("lqr.feedforward.mass", lqr.feedforward.mass);
    lqr.feedforward.damping =
      declare_parameter("lqr.feedforward.damping", lqr.feedforward.damping);

    EstimatorParams estimator;
    estimator.type = declare_parameter("estimator.type", estimator.type);
    estimator.full_order.phi_lc = declare_parameter("estimator.full_order.phi_lc", empty);
    estimator.full_order.l = declare_parameter("estimator.full_order.l", empty);
    estimator.full_order.gamma = declare_parameter("estimator.full_order.gamma", empty);
    estimator.reduced_order.f = declare_parameter("estimator.reduced_order.f", empty);
    estimator.reduced_order.l = declare_parameter("estimator.reduced_order.l", empty);
    estimator.reduced_order.g = declare_parameter("estimator.reduced_order.g", empty);
    estimator.reduced_order.h = declare_parameter("estimator.reduced_order.h", empty);
    estimator.disturbance.phi = declare_parameter("estimator.disturbance.phi", empty);
    estimator.disturbance.gamma = declare_parameter("estimator.disturbance.gamma", empty);
    estimator.disturbance.l = declare_parameter("estimator.disturbance.l", empty);

    RCLCPP_INFO(get_logger(), "balance: lqr, estimator: %s", estimator.type.c_str());
    return std::make_unique<LqrController>(
      lqr, createStateEstimator(estimator, sample_time_), sample_time_);
  }
  throw std::invalid_argument("Unknown balance.type: " + type);
}

void ControllerNode::onCartEncoder(const std_msgs::msg::Int32 & msg)
{
  cart_counts_ = msg.data;
  stepWhenSampleIsComplete();
}

void ControllerNode::onPendulumEncoder(const std_msgs::msg::Int32 & msg)
{
  pendulum_counts_ = msg.data;
  stepWhenSampleIsComplete();
}

void ControllerNode::stepWhenSampleIsComplete()
{
  if (!cart_counts_ || !pendulum_counts_) {
    return;
  }
  const int32_t cart_counts = *cart_counts_;
  const int32_t pendulum_counts = *pendulum_counts_;
  cart_counts_.reset();
  pendulum_counts_.reset();

  const rclcpp::Time now = this->now();
  last_sample_time_ = now;
  checkSampleTime(now);

  if (zero_requested_) {
    encoder_->setZero(cart_counts, pendulum_counts);
    controller_->resetMeasurement();
    zero_requested_ = false;
    RCLCPP_INFO(get_logger(), "encoders zeroed: this is rail center, pendulum hanging");
  }

  const ControlOutput output = controller_->step(encoder_->convert(cart_counts, pendulum_counts));

  // Silence lets the cart roll freely, a 0 duty brakes it.
  if (output.motor_enabled) {
    publishDuty(output.duty);
  } else if (motor_was_enabled_) {
    publishDuty(0.0);
  }
  motor_was_enabled_ = output.motor_enabled;

  publishState(now, output.force);
  reportModeChange();
}

void ControllerNode::checkSampleTime(const rclcpp::Time & now)
{
  if (!sample_window_start_ || now < *sample_window_start_) {
    sample_window_start_ = now;
    sample_window_count_ = 0;
    return;
  }
  if (++sample_window_count_ < kSampleWindow) {
    return;
  }

  const double measured = (now - *sample_window_start_).seconds() / sample_window_count_;
  if (std::abs(measured - sample_time_) > kSampleTimeTolerance * sample_time_) {
    RCLCPP_WARN(
      get_logger(), "sensors arrive every %.4f s but sample_time is %.4f s", measured,
      sample_time_);
  }
  sample_window_start_ = now;
  sample_window_count_ = 0;
}

void ControllerNode::checkSensorTimeout()
{
  if (controller_->mode() == Mode::kIdle || !last_sample_time_) {
    return;
  }
  if ((now() - *last_sample_time_).seconds() > sensor_timeout_) {
    controller_->stop("sensor timeout");
    publishDuty(0.0);
    motor_was_enabled_ = false;
    reportModeChange();
  }
}

void ControllerNode::publishDuty(double duty)
{
  std_msgs::msg::Float64 msg;
  msg.data = duty;
  duty_pub_->publish(msg);
}

void ControllerNode::publishState(const rclcpp::Time & now, double force)
{
  const State state = controller_->state();

  sensor_msgs::msg::JointState msg;
  msg.header.stamp = now;
  msg.name = {"cart_joint", "pendulum_joint"};
  msg.position = {state.cart_position, state.pendulum_angle};
  msg.velocity = {state.cart_velocity, state.pendulum_velocity};
  msg.effort = {force, 0.0};
  state_pub_->publish(msg);

  std_msgs::msg::Float64 energy;
  energy.data = controller_->energy();
  energy_pub_->publish(energy);

  std_msgs::msg::Float64 disturbance;
  disturbance.data = controller_->disturbance();
  disturbance_pub_->publish(disturbance);

  std_msgs::msg::Float64 trajectory;
  trajectory.data = controller_->reference().position;
  trajectory_pub_->publish(trajectory);
}

void ControllerNode::reportModeChange()
{
  const std::string mode = toString(controller_->mode());
  const std::string status = mode + ": " + controller_->status();
  if (status == reported_status_) {
    return;
  }
  reported_status_ = status;
  RCLCPP_INFO(get_logger(), "%s", status.c_str());

  std_msgs::msg::String msg;
  msg.data = mode;
  mode_pub_->publish(msg);
}

rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr ControllerNode::createTrigger(
  const std::string & name, std::function<void(Trigger::Response &)> callback)
{
  return create_service<Trigger>(
    name,
    [this, callback](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
      callback(*response);
      reportModeChange();
    });
}

}  // namespace ip_controller
