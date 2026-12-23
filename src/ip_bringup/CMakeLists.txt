cmake_minimum_required(VERSION 3.16)
project(ip_bringup)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/record_run.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
