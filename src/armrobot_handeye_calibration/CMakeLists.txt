cmake_minimum_required(VERSION 3.8)
project(armrobot_handeye_calibration)

find_package(ament_cmake REQUIRED)

install(
  PROGRAMS src/handeye_calibration_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME handeye_calibration_node
)

install(
  DIRECTORY launch rviz worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
