# UR5 Gazebo 调试界面

在工作区根目录构建并启动：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select armrobot_description armrobot_planning_scene armrobot_bringup armrobot_visual_pick armrobot_debug_ui
source install/setup.bash
ros2 launch armrobot_debug_ui debug_ui.launch.py
```

## 三色分拣

默认启动分拣场景，同时打开 Gazebo 和 MoveIt RViz。点击 **观察位置**，等六轴角度通过核对后，选择 **分拣红色方块**、**分拣黄色方块**或**分拣蓝色方块**。每次只分拣所选颜色，红、黄进入暖色料盒，蓝色进入冷色料盒。单件入盒后机械臂自动返回观察位，到位后可直接继续其他颜色。**返回 Home** 可在空闲或到达观察位后直接使用。

运动期间分拣按钮锁定，成功入盒的颜色在本轮内保持禁用。重启仿真可复位工件。若夹持或搬运异常导致任务中止，界面会显示失败原因。

## 手眼标定采集

用标定板场景启动：

```bash
ros2 launch armrobot_debug_ui debug_ui.launch.py scene:=handeye
```

在「关节调试」输入六轴角度（弧度）和运动时间，点击发送，或先用「填入当前角度」复制实测值。在「手眼标定采集」查看腕部相机画面，点击采集后保存完整分辨率 PNG 与配对的六轴关节角 TXT。两种文件用同一时间戳命名，仍分别位于 `data/image` 和 `data/Joint_angle`。

原单方块场景可用 `scene:=table`。可用 `gazebo_gui:=false` 关闭 Gazebo 窗口，`show_rviz:=false` 关闭 RViz。

调试界面通过统一的 `load_scene(scene)` 接口加载世界、MoveIt 碰撞物和 RViz。 [场景加载接口](../armrobot_bringup/armrobot_bringup/scenes.py)
