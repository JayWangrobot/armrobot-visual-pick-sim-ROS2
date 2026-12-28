# armrobot_planning_scene

将 Gazebo 世界中的桌面、料盒、标定板、方块或阶梯块添加到 MoveIt Planning Scene，供规划时检查碰撞。联动入口会按场景自动选择节点。

| 文件 | 作用 |
| --- | --- |
| [table_collision_node.cpp](src/table_collision_node.cpp) | 构造桌面抓取碰撞物。根据 `sorting` 或 `reconstruction` 参数切换三色分拣或阶梯块几何 |
| [handeye_collision_node.cpp](src/handeye_collision_node.cpp) | 将标定世界的桌面与棋盘格板加入规划场景 |
| [planning_scene.launch.py](launch/planning_scene.launch.py) | 独立启动默认桌面碰撞节点，便于在已有 MoveIt 中验证物体注册 |

独立调试前先启动 MoveIt，避免重复启动同一个场景的碰撞节点。示例在第一终端启动联动环境，第二终端加载工作区后添加桌面对象。

```bash
ros2 launch armrobot_bringup gazebo_moveit.launch.py scene:=table load_planning_scene:=false
```

```bash
ros2 launch armrobot_planning_scene planning_scene.launch.py
```

节点通过 `/apply_planning_scene` 提交碰撞物。几何按世界坐标填写。移动或改变 SDF 模型大小时，同步修改节点中的位置和尺寸。其他任务通过 `red_cube`、`yellow_cube`、`blue_cube` 等对象 ID 管理抓放过程，改 ID 时同步任务代码。RViz 的 MotionPlanning 可用来核对规划几何与 Gazebo 布局。
