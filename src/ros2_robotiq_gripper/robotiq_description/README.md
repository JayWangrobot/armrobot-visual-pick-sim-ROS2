# robotiq_description

随项目提供的 Robotiq 夹爪描述包。项目的 UR5 模型引用 2F-85 宏、网格和适配板，Gazebo 使用 [项目自己的控制器配置](../../armrobot_description/config/robotiq_controllers.yaml)。上游仓库说明见 [ros2_robotiq_gripper README](../README.md)。

```bash
ros2 launch robotiq_description view_gripper.launch.py
```

| 文件 | 作用 |
| --- | --- |
| [view_gripper.launch.py](launch/view_gripper.launch.py) | 在 RViz 单独查看夹爪模型，默认 2F-85，可用 `model:=绝对路径` 更换 Xacro |
| [robotiq_control.launch.py](launch/robotiq_control.launch.py) | 上游实物控制入口，配置串口并尝试启动夹爪控制和激活控制器。实际运行需要额外的驱动、激活控制器和配置，当前项目入口使用 Gazebo 仿真 |
| [robotiq_2f_85_gripper.urdf.xacro](urdf/robotiq_2f_85_gripper.urdf.xacro) 与 [robotiq_2f_140_gripper.urdf.xacro](urdf/robotiq_2f_140_gripper.urdf.xacro) | 独立加载对应型号的夹爪 |
| [robotiq_2f_85_macro.urdf.xacro](urdf/robotiq_2f_85_macro.urdf.xacro) 与 [robotiq_2f_140_macro.urdf.xacro](urdf/robotiq_2f_140_macro.urdf.xacro) | 供其他机器人描述引用的夹爪结构宏 |
| [robotiq_2f_140.xacro](urdf/robotiq_2f_140.xacro) | 2F-140 模型的关节与连杆定义 |
| [2f_85.ros2_control.xacro](urdf/2f_85.ros2_control.xacro) 与 [2f_140.ros2_control.xacro](urdf/2f_140.ros2_control.xacro) | 分型号定义夹爪控制接口及硬件插件 |
| [ur_to_robotiq_adapter.urdf.xacro](urdf/ur_to_robotiq_adapter.urdf.xacro) | UR 法兰与 Robotiq 之间的适配板 |
| [robotiq_controllers.yaml](config/robotiq_controllers.yaml) 与 [view_urdf.rviz](rviz/view_urdf.rviz) | 上游夹爪控制器配置和独立观察布局 |
