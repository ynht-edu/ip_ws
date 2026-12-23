#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "ip_controller/controller_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ip_controller::ControllerNode>());
  rclcpp::shutdown();
  return 0;
}
