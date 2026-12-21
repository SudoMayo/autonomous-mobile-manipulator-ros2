cmake_minimum_required(VERSION 3.8)
project(amm_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/test_moveit.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
