cmake_minimum_required(VERSION 3.16)
project(ip_hardware)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(hardware_node
  src/hardware_node.cpp
  src/hardware_node_main.cpp
  src/protocol.cpp
  src/serial_port.cpp
)
target_include_directories(hardware_node PRIVATE include)
ament_target_dependencies(hardware_node rclcpp std_msgs)

install(TARGETS hardware_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config firmware launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN ".pio" EXCLUDE
)

ament_package()
