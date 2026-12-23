#include "ip_hardware/hardware_node.hpp"

#include <chrono>
#include <exception>
#include <functional>
#include <stdexcept>

namespace ip_hardware
{

HardwareNode::HardwareNode()
: Node("ip_hardware")
{
  device_ = declare_parameter<std::string>("serial.device", "/dev/ttyUSB0");
  baud_rate_ = static_cast<int>(declare_parameter("serial.baud_rate", baud_rate_));
  ready_timeout_ = declare_parameter("serial.ready_timeout", ready_timeout_);
  sample_timeout_ = declare_parameter("serial.sample_timeout", sample_timeout_);
  max_pwm_ = static_cast<int>(declare_parameter("motor.max_pwm", max_pwm_));
  brake_on_zero_ = declare_parameter("motor.brake_on_zero", brake_on_zero_);

  const auto cart_encoder_topic =
    declare_parameter<std::string>("topics.cart_encoder", "/ip/sensors/cart_encoder");
  const auto pendulum_encoder_topic =
    declare_parameter<std::string>("topics.pendulum_encoder", "/ip/sensors/pendulum_encoder");
  const auto duty_topic = declare_parameter<std::string>("topics.duty", "/ip/cmd");

  cart_encoder_pub_ = create_publisher<std_msgs::msg::Int32>(cart_encoder_topic, 10);
  pendulum_encoder_pub_ = create_publisher<std_msgs::msg::Int32>(pendulum_encoder_topic, 10);

  connect();

  duty_sub_ = create_subscription<std_msgs::msg::Float64>(
    duty_topic, 1, std::bind(&HardwareNode::onDuty, this, std::placeholders::_1));
  running_ = true;
  reader_ = std::thread(&HardwareNode::readLoop, this);
}

HardwareNode::~HardwareNode()
{
  running_ = false;
  if (reader_.joinable()) {
    reader_.join();
  }
  try {
    serial_.writeLine("x");
  } catch (const std::exception &) {
    RCLCPP_WARN(get_logger(), "board is gone, its own timeout releases the motor");
  }
}

void HardwareNode::connect()
{
  serial_.open(device_, baud_rate_);
  serial_.resetBoard();
  waitForLine("#READY", ready_timeout_);

  serial_.writeLine("x");
  waitForLine("#STOP", 1.0);
  serial_.writeLine("z");
  waitForLine("#ZERO", 1.0);
  serial_.writeLine("h");
  waitForLine("#HOST", 1.0);
  RCLCPP_INFO(get_logger(), "%s connected, board in host mode", device_.c_str());
}

void HardwareNode::waitForLine(const std::string & expected, double timeout)
{
  using Clock = std::chrono::steady_clock;
  const auto deadline = Clock::now() + std::chrono::duration<double>(timeout);

  std::string line;
  while (Clock::now() < deadline) {
    if (serial_.readLine(line, 50) && line == expected) {
      return;
    }
  }
  throw std::runtime_error("No " + expected + " from the board on " + device_);
}

void HardwareNode::readLoop()
{
  const int timeout_ms = static_cast<int>(sample_timeout_ * 1000.0);
  std::string line;
  try {
    while (running_) {
      if (!serial_.readLine(line, timeout_ms)) {
        throw std::runtime_error("no data from the board");
      }
      handleLine(line);
    }
  } catch (const std::exception & error) {
    fail(error.what());
  }
}

void HardwareNode::handleLine(const std::string & line)
{
  if (const auto sample = parseEncoderSample(line)) {
    publishSample(*sample);
    return;
  }
  // The encoder zero is lost after a reboot, so continuing would drive with a wrong angle.
  if (line == "#READY") {
    throw std::runtime_error("the board rebooted, check its power supply");
  }
  RCLCPP_WARN(get_logger(), "board: %s", line.c_str());
}

void HardwareNode::publishSample(const EncoderSample & sample)
{
  std_msgs::msg::Int32 msg;
  msg.data = sample.cart_counts;
  cart_encoder_pub_->publish(msg);
  msg.data = sample.pendulum_counts;
  pendulum_encoder_pub_->publish(msg);
}

void HardwareNode::onDuty(const std_msgs::msg::Float64 & msg)
{
  if (!running_) {
    return;
  }
  try {
    serial_.writeLine(motorCommand(msg.data, max_pwm_, brake_on_zero_));
  } catch (const std::exception & error) {
    fail(error.what());
  }
}

void HardwareNode::fail(const std::string & reason)
{
  running_ = false;
  RCLCPP_FATAL(get_logger(), "%s", reason.c_str());
  rclcpp::shutdown();
}

}  // namespace ip_hardware
