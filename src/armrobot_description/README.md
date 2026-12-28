# armrobot_description

组装 UR5、Robotiq 2F-85 和腕部 RGB-D 相机，提供 Gazebo 世界、ros2_control 配置和 RViz 模型查看入口。

```bash
ros2 launch armrobot_description display.launch.py
ros2 launch armrobot_bringup gazebo_moveit.launch.py scene:=table
```

第一个命令用于独立查看机器人，第二个命令用于运行仿真和规划。

| 文件 | 作用 |
| --- | --- |
| [display.launch.py](launch/display.launch.py) | 展开机器人 Xacro，启动 robot_state_publisher、关节状态发布器与 RViz。可用 `use_gui:=false` 关闭滑块，或用 `launch_rviz:=false` 关闭 RViz |
| [ur5_robotiq.urdf.xacro](urdf/ur5_robotiq.urdf.xacro) | 组装 UR 与夹爪模型，定义相机安装、抓取 TCP、指垫接触和 Gazebo ros2_control |
| [depth_camera.urdf.xacro](urdf/depth_camera.urdf.xacro) | 定义腕部相机、光学帧、640×480 RGB-D 传感器与点云话题 |
| [robotiq_controllers.yaml](config/robotiq_controllers.yaml) | Gazebo 控制器配置，定义 `joint_state_broadcaster`、`arm_controller`、`gripper_controller` |
| [initial_positions.yaml](config/initial_positions.yaml) | Gazebo 启动所用的关节初值，角度单位为弧度 |
| [display.rviz](rviz/display.rviz) | 独立查看机器人模型的 RViz 布局 |
| [table_pick_scene.world](worlds/table_pick_scene.world) | 桌子、红方块、单个收纳盒以及抓取验证用插件 |
| [handeye_calibration.world](worlds/handeye_calibration.world) | 桌子与手眼标定棋盘格 |
| [color_sorting_scene.world](worlds/color_sorting_scene.world) | 桌子、三个颜色的方块、暖色和冷色料盒 |
| [reconstruction_scene.world](worlds/reconstruction_scene.world) | 桌子与 20、50、80 mm 三个台面的阶梯块 |

世界中的 `<pose>` 控制模型摆放，`<geometry>` 设定几何尺寸。平移和尺寸用米，欧拉角用弧度。调整世界几何后同步对应的 [MoveIt 碰撞物](../armrobot_planning_scene/README.md)。修改相机安装后重新求手眼外参。修改分辨率或视场后核对在线 `CameraInfo`，并更新离线标定脚本使用的分辨率和内参。
