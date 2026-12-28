# armrobot_moveit_config

提供 UR5 与 Robotiq 的 MoveIt 语义模型、逆运动学、规划限制和执行配置。独立规划演示用模拟硬件，Gazebo 联动启动由 [armrobot_bringup](../armrobot_bringup/README.md) 读取本包配置。

```bash
ros2 launch armrobot_moveit_config demo.launch.py
```

| 启动文件 | 作用 |
| --- | --- |
| [demo.launch.py](launch/demo.launch.py) | 启动模拟硬件、状态发布、MoveIt 和 RViz 的完整演示 |
| [move_group.launch.py](launch/move_group.launch.py) | 单独启动 MoveIt 的 `move_group` |
| [moveit_rviz.launch.py](launch/moveit_rviz.launch.py) | 打开带 MotionPlanning 面板的 RViz |
| [rsp.launch.py](launch/rsp.launch.py) | 发布机器人描述和关节 TF |
| [spawn_controllers.launch.py](launch/spawn_controllers.launch.py) | 向已有 controller manager 加载演示控制器 |
| [static_virtual_joint_tfs.launch.py](launch/static_virtual_joint_tfs.launch.py) | 按 SRDF 虚拟关节配置准备静态变换发布 |
| [setup_assistant.launch.py](launch/setup_assistant.launch.py) | 打开 MoveIt Setup Assistant |
| [warehouse_db.launch.py](launch/warehouse_db.launch.py) | 启动可选的 MoveIt 仓库数据库服务，需要对应的 MongoDB 后端 |

| 配置文件 | 作用 |
| --- | --- |
| [ur5_robotiq.srdf](config/ur5_robotiq.srdf) | 定义 `ur5_arm`（`base_link` 到 `tool0`）、夹爪组、命名姿态 `home`、虚拟关节和自碰撞排除关系 |
| [kinematics.yaml](config/kinematics.yaml) | 设置 KDL 逆运动学插件、搜索分辨率和超时 |
| [joint_limits.yaml](config/joint_limits.yaml) | 设置 MoveIt 使用的关节速度、加速度限制和默认缩放 |
| [pilz_cartesian_limits.yaml](config/pilz_cartesian_limits.yaml) | Pilz 规划器所用的笛卡尔限制配置 |
| [gazebo_moveit_controllers.yaml](config/gazebo_moveit_controllers.yaml) | 将 Gazebo 中机械臂与六关节夹爪的轨迹执行映射到 `arm_controller` 和 `gripper_controller` |
| [moveit_controllers.yaml](config/moveit_controllers.yaml) | 独立演示的 MoveIt 控制器映射 |
| [ros2_controllers.yaml](config/ros2_controllers.yaml) | 独立演示的 ros2_control 控制器配置 |
| [ur5_robotiq.urdf.xacro](config/ur5_robotiq.urdf.xacro) | 组合机器人描述与模拟硬件模型 |
| [ur5_robotiq.ros2_control.xacro](config/ur5_robotiq.ros2_control.xacro) | 定义模拟硬件接口 |
| [initial_positions.yaml](config/initial_positions.yaml) | 独立演示的关节初值 |
| [moveit.rviz](config/moveit.rviz) | 独立演示的 RViz 显示布局 |

修改 `home` 时编辑 SRDF。若要同步 Gazebo 的启动姿态，也编辑 [仿真初值配置](../armrobot_description/config/initial_positions.yaml)。修改 Gazebo 控制器名称或关节列表时，同时对齐 [仿真控制器配置](../armrobot_description/config/robotiq_controllers.yaml) 与本包的 Gazebo 执行映射。
