# armrobot_bringup

统一启动 Gazebo、UR5 仿真控制器、MoveIt、碰撞场景和 RViz。环境与构建见 [项目 README](../../README.md#环境与依赖)。

```bash
ros2 launch armrobot_bringup gazebo_sim.launch.py scene:=table
ros2 launch armrobot_bringup gazebo_moveit.launch.py scene:=sorting
```

两个命令分别用于独立仿真和联动仿真，按需选一个运行。

| 文件 | 作用 |
| --- | --- |
| [gazebo_sim.launch.py](launch/gazebo_sim.launch.py) | 解析世界文件，展开 Xacro，启动 Gazebo 和 robot_state_publisher，生成机械臂，加载关节状态与轨迹控制器 |
| [gazebo_moveit.launch.py](launch/gazebo_moveit.launch.py) | 调用基础仿真，加载 MoveIt 配置和所选场景碰撞物，按需启动 RViz |
| [scenes.py](armrobot_bringup/scenes.py) | `get_scene(name)` 查询场景配置，`load_scene(name, **launch_arguments)` 供其他 launch 加载整套场景 |
| [__init__.py](armrobot_bringup/__init__.py) | Python 包入口，让其他 launch 可以导入 `armrobot_bringup.scenes` |
| [rviz/](rviz) | `visual_pick.rviz` 用于红方块抓取，`color_sorting.rviz` 用于三色分拣，`handeye_demo.rviz` 用于标定，`reconstruction.rviz` 用于阶梯块与实时点云 |

`scene` 默认取 `table`，可改为 `handeye`、`sorting` 或 `reconstruction`。联动入口可传 `use_rviz:=false`、`load_planning_scene:=false` 和 `rviz_config:=绝对路径`。两个入口均可传 `gazebo_gui:=false`、`world_file:=绝对路径`、`controllers_file` 和 `initial_positions_file`。后两个参数默认使用描述包的 `config/` 下对应的文件名。

基础仿真的 `robot_yaw` 默认约为 −π/2，联动入口将其设为 0，使 Gazebo 基座与 MoveIt 默认的 `world → base_link` 对齐。修改 `robot_x`、`robot_y`、`robot_z` 或 `robot_yaw` 时，也要对齐 MoveIt 的世界到基座变换及任务用到的场景坐标。
