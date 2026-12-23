#pragma once

#include <atomic>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int32.hpp>

#include "ip_hardware/protocol.hpp"
#include "ip_hardware/serial_port.hpp"

namespace ip_hardware
{

class HardwareNode : public rclcpp::Node
{
public:
  HardwareNode();
  ~HardwareNode() override;

private:
  void connect();
  void waitForLine(const std::string & expected, double timeout);
  void readLoop();
  void handleLine(const std::string & line);
  void publishSample(const EncoderSample & sample);
  void onDuty(const std_msgs::msg::Float64 & msg);
  void fail(const std::string & reason);

  std::string device_;
  int baud_rate_ = 115200;
  double ready_timeout_ = 5.0;
  double sample_timeout_ = 0.5;
  int max_pwm_ = 255;
  bool brake_on_zero_ = true;

  SerialPort serial_;
  std::thread reader_;
  std::atomic<bool> running_{false};

  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr cart_encoder_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pendulum_encoder_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr duty_sub_;
};

}  // namespace ip_hardware
