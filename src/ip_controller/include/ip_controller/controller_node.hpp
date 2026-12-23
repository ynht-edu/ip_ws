#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "ip_controller/encoder_converter.hpp"
#include "ip_controller/pendulum_controller.hpp"

namespace ip_controller
{

class ControllerNode : public rclcpp::Node
{
public:
  ControllerNode();

private:
  using Trigger = std_srvs::srv::Trigger;

  EncoderParams loadEncoderParams();
  PendulumControllerParams loadControllerParams();
  std::unique_ptr<BalanceController> createBalanceController();

  void onCartEncoder(const std_msgs::msg::Int32 & msg);
  void onPendulumEncoder(const std_msgs::msg::Int32 & msg);
  void stepWhenSampleIsComplete();
  void checkSampleTime(const rclcpp::Time & now);
  void checkSensorTimeout();

  void publishDuty(double duty);
  void publishState(const rclcpp::Time & now, double force);
  void reportModeChange();

  rclcpp::Service<Trigger>::SharedPtr createTrigger(
    const std::string & name, std::function<void(Trigger::Response &)> callback);

  double sample_time_ = 0.01;
  double sensor_timeout_ = 0.1;

  std::unique_ptr<EncoderConverter> encoder_;
  std::unique_ptr<PendulumController> controller_;

  std::optional<int32_t> cart_counts_;
  std::optional<int32_t> pendulum_counts_;
  bool zero_requested_ = true;
  bool motor_was_enabled_ = false;
  std::string reported_status_;

  std::optional<rclcpp::Time> last_sample_time_;
  std::optional<rclcpp::Time> sample_window_start_;
  int sample_window_count_ = 0;

  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr cart_encoder_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr pendulum_encoder_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr reference_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr duty_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr energy_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr disturbance_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr trajectory_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr state_pub_;
  std::vector<rclcpp::Service<Trigger>::SharedPtr> services_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
};

}  // namespace ip_controller
