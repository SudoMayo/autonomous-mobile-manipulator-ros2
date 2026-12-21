cmake_minimum_required(VERSION 3.8)
project(amm_perception)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/object_detector.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
