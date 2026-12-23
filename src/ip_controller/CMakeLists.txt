cmake_minimum_required(VERSION 3.16)
project(ip_controller)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_library(ip_control SHARED
  src/actuator.cpp
  src/encoder_converter.cpp
  src/lqr_controller.cpp
  src/pendulum_controller.cpp
  src/reference_shaper.cpp
  src/state_estimator.cpp
  src/swing_up_controller.cpp
  src/types.cpp
)
target_include_directories(ip_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(controller_node
  src/controller_node.cpp
  src/controller_node_main.cpp
)
target_link_libraries(controller_node ip_control)
ament_target_dependencies(controller_node rclcpp sensor_msgs std_msgs std_srvs)

install(TARGETS ip_control
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
)
install(TARGETS controller_node
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS scripts/design_disturbance_observer.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_targets(export_${PROJECT_NAME})
ament_package()
