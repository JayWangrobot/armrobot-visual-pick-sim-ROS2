# armrobot_motion

通过 MoveIt 将 UR5 运动到程序内指定的六轴关节角。

| 文件 | 作用 |
| --- | --- |
| [move_to_pose.cpp](src/move_to_pose.cpp) | 定义 `pose1` 到 `pose4`，以当前关节状态为起点，用 `ur5_arm` 规划并执行所选择的目标，报告规划或执行结果 |

先启动 Gazebo 与 MoveIt，在另一个已加载 ROS 和工作区环境的终端执行：

```bash
ros2 run armrobot_motion move_to_pose --ros-args -p use_sim_time:=true
```

修改源码中的 `selected_pose_number` 选择预设姿态，或在 `pose1` 到 `pose4` 中填写以关节名为键的六个弧度值。当前选择 `pose4`。速度缩放、加速度缩放和规划时限分别在 `setMaxVelocityScalingFactor`、`setMaxAccelerationScalingFactor` 和 `setPlanningTime` 设置。重新构建该包后运行。
