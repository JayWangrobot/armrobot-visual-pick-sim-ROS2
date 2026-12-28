cmake_minimum_required(VERSION 3.8)
project(armrobot_bringup)

# bringup 包不编译节点，只安装统一入口 launch；具体节点和配置由依赖包提供。
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(
  DIRECTORY launch rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
