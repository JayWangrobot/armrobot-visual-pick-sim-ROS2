# armrobot_debug_ui

用于调试 Gazebo 中 UR5 的基础图形界面。它订阅 `/joint_states` 显示六个关节的实时角度，订阅 `/wrist_depth_camera/camera/image_raw` 显示腕部相机实时画面，并向 `/arm_controller/follow_joint_trajectory` 发送单段关节轨迹。点击“采集当前数据”会将相机画面保存到 `data/image`，将关节角保存到 `data/Joint_angle`。

界面启动文件会自动加载 Gazebo、UR5、夹爪、腕部相机、桌子、收纳盒、红色方块和控制器。
默认不启动 RViz。如果需要同时启动 MoveIt RViz，可以设置 `show_rviz:=true`。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch armrobot_debug_ui debug_ui.launch.py
```

也可以关闭 Gazebo 图形窗口运行：

```bash
ros2 launch armrobot_debug_ui debug_ui.launch.py gazebo_gui:=false
```

输入六个关节角（弧度）和运动时间，点击“发送关节目标”。“填入当前角度”可把当前仿真状态复制到目标输入框。
