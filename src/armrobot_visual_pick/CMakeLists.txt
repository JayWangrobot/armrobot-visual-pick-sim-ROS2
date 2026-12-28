cmake_minimum_required(VERSION 3.8)
project(armrobot_visual_pick)

find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d)
find_package(nlohmann_json REQUIRED)

set(ros_dependencies
  control_msgs cv_bridge gazebo_msgs gazebo_model_attachment_plugin_msgs
  geometry_msgs message_filters moveit_core moveit_msgs moveit_ros_planning_interface
  rclcpp rclcpp_action sensor_msgs shape_msgs std_msgs std_srvs tf2 tf2_eigen tf2_ros trajectory_msgs visualization_msgs
)
foreach(dependency IN LISTS ros_dependencies)
  find_package(${dependency} REQUIRED)
endforeach()

add_executable(visual_pick_node
  src/visual_pick_node.cpp
  src/rgbd_observation.cpp
  src/cube_vision.cpp
  src/pick_motion.cpp
  src/sorting_task.cpp
  src/sorting_control.cpp
)
target_compile_features(visual_pick_node PRIVATE cxx_std_17)
ament_target_dependencies(visual_pick_node ${ros_dependencies})
target_link_libraries(visual_pick_node ${OpenCV_LIBS} nlohmann_json::nlohmann_json)

install(TARGETS visual_pick_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_package()
