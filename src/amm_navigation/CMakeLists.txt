cmake_minimum_required(VERSION 3.8)
project(amm_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config maps launch rviz scripts
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
