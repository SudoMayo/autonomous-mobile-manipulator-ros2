cmake_minimum_required(VERSION 3.8)
project(amm_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/cmd_vel_relay.py scripts/startup_detach.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
