# UR5 视觉抓取、分拣与三维重建

ROS 2 Humble 仿真工作区，使用 UR5、Robotiq 2F-85 和腕部 RGB-D 相机。Gazebo Classic 负责传感器和执行仿真，MoveIt 2 负责机械臂规划与避障，RViz 用于查看模型、规划场景、相机图像与点云。

| 已实现功能 | 当前流程 |
| --- | --- |
| 关节控制 | 通过 MoveIt 执行记录的六轴关节姿态，或在调试界面直接发送仿真关节轨迹 |
| 手眼标定 | 采集棋盘格 PNG 和关节角，离线检测角点、求解 PnP 和 UR5 正运动学，计算眼在手上的外参 |
| 单件视觉抓取 | 观察位采集 RGB-D，OpenCV 估计红方块中心和方向，MoveIt 执行预抓、下降、抬升、入盒和回 Home |
| 三色双料盒分拣 | 红、黄进入暖色盒的两个落点，蓝进入冷色盒。可自动运行整轮，也可在界面逐件触发，单件完成后回观察位 |
| 多视角点云配准 | 采集腕部彩色点云和关节角，离线将各帧转换到 `base_link`，按体素融合并输出彩色 PLY |

## 演示视频

### 单方块视觉抓取与放置

<video controls preload="metadata" src="video/单方块视觉抓取放置.webm" title="单方块视觉抓取与放置"></video>

[打开单方块抓放视频（WebM）](video/单方块视觉抓取放置.webm)

### 三色方块视觉分拣

<video controls preload="metadata" src="video/三色块视觉分拣.webm" title="三色方块视觉分拣"></video>

[打开三色方块分拣视频（WebM）](video/三色块视觉分拣.webm)

## 环境与依赖

推荐 **Ubuntu 22.04、ROS 2 Humble Desktop、系统 Python 3.10、Gazebo Classic 11**。Gazebo、RViz 和 Tk 调试界面需要可用的图形会话。构建使用 C++、CMake、ament 和 colcon。核心依赖包括 MoveIt 2、ros2_control 与轨迹控制器、Gazebo ROS 与 Gazebo ros2_control、Xacro、OpenCV（C++ 和 Python）、cv_bridge、nlohmann-json、NumPy、SciPy 和 Tk。UR 与 Robotiq 的模型包随源码提供。

安装 [ROS 2 Humble Desktop](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 后，在项目根目录用新终端执行。退出当前激活的 Conda/Miniforge 环境，以免其 Python 或共享库进入 ROS 构建环境。构建前仅加载系统 ROS。

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install build-essential cmake python3-colcon-common-extensions \
  python3-rosdep python3-tk ros-humble-gazebo-model-attachment-plugin
# 首次使用 rosdep 时执行一次 sudo rosdep init。
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -y \
  --skip-keys "ament_python parallel_gripper_controller warehouse_ros_mongo"
colcon build --symlink-install --allow-overriding ur_description
source install/setup.bash
```

`ament_python` 包由 colcon 构建。本项目的 Gazebo 夹爪使用六关节轨迹控制器，Humble 仿真流程可跳过上游 Robotiq 声明的 `parallel_gripper_controller`。`warehouse_ros_mongo` 仅用于可选的 MoveIt 仓库功能，使用 `warehouse_db.launch.py` 时需额外准备该后端。Gazebo 固定关节夹持使用 attachment 插件，其消息包也在视觉抓取包的依赖清单中。构建命令显式允许源码中的 `ur_description` 覆盖系统同名包。

项目运行命令默认在工作区根目录执行。每个新运行终端先加载环境：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

## 功能入口

每个带仿真的入口会启动自己的场景。切换入口前先用 `Ctrl+C` 退出上一套仿真。

| 功能 | 命令 | 操作 |
| --- | --- | --- |
| RViz 查看 UR5、夹爪和关节 | `ros2 launch armrobot_description display.launch.py` | 用关节滑块查看模型 |
| MoveIt 模拟硬件规划 | `ros2 launch armrobot_moveit_config demo.launch.py` | 在 RViz 的 MotionPlanning 面板规划和执行 |
| 仅启动 Gazebo 与仿真控制器 | `ros2 launch armrobot_bringup gazebo_sim.launch.py` | 加载桌面世界和机器人 |
| Gazebo、MoveIt 与 RViz 联动 | `ros2 launch armrobot_bringup gazebo_moveit.launch.py` | 默认单红方块场景，可传 `scene:=...` |
| 执行预设关节角 | `ros2 run armrobot_motion move_to_pose --ros-args -p use_sim_time:=true` | 联动就绪后另开终端运行，当前目标为 `pose4` |
| 调试界面与相机预览 | `ros2 launch armrobot_debug_ui debug_ui.launch.py` | 当前默认阶梯块场景，支持关节调试和数据采集 |
| 手眼标定采集 | `ros2 launch armrobot_debug_ui debug_ui.launch.py scene:=handeye` | 移动并停稳，在「相机画面」点击「采集当前图像和关节角」 |
| 查看标定场景 | `ros2 launch armrobot_handeye_calibration handeye_demo.launch.py` | 打开棋盘格世界、MoveIt 和 RViz |
| 离线计算手眼外参 | `ros2 run armrobot_handeye_calibration handeye_calibration_node` | 读取 PNG/TXT，更新数据目录中的标定 JSON |
| 自动抓放红方块 | `ros2 launch armrobot_visual_pick visual_pick.launch.py` | 自动运行一次抓放，结束后回 Home |
| 自动三色分拣 | `ros2 launch armrobot_visual_pick color_sorting.launch.py` | 自动逐件处理，整轮结束后回 Home |
| 手动指定颜色分拣 | `ros2 launch armrobot_debug_ui debug_ui.launch.py scene:=sorting` | 点「观察位置」，到位后点一个颜色，单件完成后回观察位 |
| 查看阶梯块和实时点云 | `ros2 launch armrobot_3d_reconstruction reconstruction.launch.py` | 在 RViz 移动机械臂并观察点云 |
| 采集重建数据 | `ros2 launch armrobot_debug_ui debug_ui.launch.py scene:=reconstruction` | 在不同观察位点击「采集点云和当前关节角」 |
| 离线配准点云 | `/usr/bin/python3 src/armrobot_3d_reconstruction/src/register_pointclouds.py` | 读取 PLY/TXT，输出到重建包根目录 |

## 选择或修改场景

通用仿真入口与调试界面接收同一组场景名。例如：

```bash
ros2 launch armrobot_debug_ui debug_ui.launch.py scene:=sorting
ros2 launch armrobot_bringup gazebo_moveit.launch.py scene:=handeye
```

| 场景名 | 世界文件 | 桌面内容 |
| --- | --- | --- |
| `table` | [table_pick_scene.world](src/armrobot_description/worlds/table_pick_scene.world) | 50 mm 红方块和收纳盒 |
| `handeye` | [handeye_calibration.world](src/armrobot_description/worlds/handeye_calibration.world) | 8×6 方格棋盘格，格边长 25 mm |
| `sorting` | [color_sorting_scene.world](src/armrobot_description/worlds/color_sorting_scene.world) | 红、黄、蓝方块和两个料盒 |
| `reconstruction` | [reconstruction_scene.world](src/armrobot_description/worlds/reconstruction_scene.world) | 台面高 20、50、80 mm 的标准阶梯块 |

- **在 Python launch 中选择场景**：从 `armrobot_bringup.scenes` 导入 `load_scene`，调用 `load_scene("handeye")`。场景名与 world、碰撞节点、RViz 的对应关系统一放在 [scenes.py](src/armrobot_bringup/armrobot_bringup/scenes.py)。要永久调整调试界面的默认值，改 [debug_ui.launch.py](src/armrobot_debug_ui/launch/debug_ui.launch.py) 中 `scene` 的 `default_value`。
- **修改桌面布局**：编辑 [worlds/](src/armrobot_description/worlds) 下对应的 SDF，按同一尺寸和世界坐标更新 [规划场景节点](src/armrobot_planning_scene/README.md)。移动料盒时同时更新抓取任务的料盒几何和释放点。修改后构建涉及的包并重启场景。
- **试用自定义世界**：通用联动入口可传 `world_file:=/绝对路径/custom.world`。碰撞节点和 RViz 仍由 `scene` 选择，可通过 `rviz_config:=/绝对路径/custom.rviz` 替换视图。

## 参数从哪里修改

启动参数在运行时用 `name:=value` 覆盖，传参前可用 `ros2 launch 包名 文件名 --show-args` 查看入口公开的选项。离线标定节点参数写成 `--ros-args -p name:=value`。点云脚本接受普通命令行选项，可用 `--help` 查看。

| 要改什么 | 修改入口 |
| --- | --- |
| 打开或关闭仿真窗口 | `gazebo_gui:=false`。通用联动、抓取、分拣和重建入口用 `use_rviz:=false`，调试界面和标定演示用 `show_rviz:=false` |
| 延迟启动抓取、改外参、切夹持模式 | `start_delay:=15`、`calibration_file:=/绝对路径/result.json`、`simulate_attachment:=false`。默认启用 Gazebo 固定关节辅助，关闭后使用指垫摩擦 |
| 改六轴预设姿态或视觉观察位 | [move_to_pose.cpp](src/armrobot_motion/src/move_to_pose.cpp) 的 `pose1` 至 `pose4` 与 `selected_pose_number`。[pick_motion.cpp](src/armrobot_visual_pick/src/pick_motion.cpp) 的 `observation_joints` 供自动抓取和分拣使用。单位为弧度 |
| 改 Home 或 Gazebo 启动关节角 | [SRDF](src/armrobot_moveit_config/config/ur5_robotiq.srdf) 中的 `home`，以及 [Gazebo initial_positions.yaml](src/armrobot_description/config/initial_positions.yaml) |
| 改规划限制、控制器或执行映射 | [MoveIt 配置包](src/armrobot_moveit_config/README.md) 的关节限制、运动学和 Gazebo 执行映射，以及 [Gazebo 控制器配置](src/armrobot_description/config/robotiq_controllers.yaml) |
| 改颜色、接近路径或入盒位置 | [cube_vision.cpp](src/armrobot_visual_pick/src/cube_vision.cpp) 的颜色分割，[pick_motion.cpp](src/armrobot_visual_pick/src/pick_motion.cpp) 的路径常量及单件料盒，[sorting_task.cpp](src/armrobot_visual_pick/src/sorting_task.cpp) 的分拣路由与落点 |
| 改棋盘规格、相机参数或离线标定数据 | [标定节点](src/armrobot_handeye_calibration/src/handeye_calibration_node.py) 的 `BOARD_SIZE`、`SQUARE_SIZE`、`IMAGE_SIZE`、`CAMERA_MATRIX`、`DISTORTION`，以及 `--ros-args -p data_dir:=/绝对路径/data` |
| 改融合体素、裁剪区域或重建输出 | `--voxel-size`（默认 0.003 m）、`--crop XMIN YMIN ZMIN XMAX YMAX ZMAX`（基座系，米）、`--data`、`--calibration`、`--output` |

源码默认值和安装的模型文件以 [构建步骤](#环境与依赖) 更新。增量构建可在同一条 `colcon build` 命令上追加 `--packages-select 包名...`，再重新加载 `install/setup.bash`。

## 数据怎样流动

- **手眼标定**：调试界面将 PNG 和六轴关节角 TXT 保存到 `src/armrobot_debug_ui/data/{image,Joint_angle}`。标定以 TXT 的 `image_file` 配对。PnP 提供 `T_camera_board`，URDF 正运动学提供 `T_base_flange(q)`，Park 方法计算相机到法兰的 `T_flange_camera`。默认写入 [handeye_calibration_result.json](src/armrobot_debug_ui/data/handeye_calibration_result.json)。现有 30 组样本中 28 组参与，外参与仿真安装值相差约 0.352 mm、0.119°。相机内参与正运动学导出文件见 [标定包](src/armrobot_handeye_calibration/README.md)。
- **视觉抓放**：同步 RGB、深度和在线 `CameraInfo`。OpenCV 分割颜色，使用内参反投影并拟合方块顶面。以图像时间查询法兰 TF，再乘手眼外参得到基座系目标。MoveIt 比较方块的四个等价抓取方向并优先选用局部笛卡尔路径。搬运到固定盒口上方后松爪，使用仿真落点更新碰撞物。
- **三维重建**：调试界面将配对的 PLY/TXT 写入 `src/armrobot_3d_reconstruction/data/{pointcloud,Joint_angle}`。离线脚本使用 `T_base_camera = T_base_flange(q) × T_flange_camera` 统一坐标并融合。现有 [registered_pointcloud.ply](src/armrobot_3d_reconstruction/registered_pointcloud.ply) 由 4 帧融合得到，共 193,360 点。三处台阶中心区域的中值高度约为 20.1、50.1、80.1 mm。

## 手眼标定与点云配准误差

### 手眼标定

![手眼标定误差折线图](docs/误差分析/handeye_errors.png)

30 帧中有 28 帧参与标定。第 12、22 帧未检测到完整棋盘格内角点，折线在对应帧断开。

| 指标 | RMS |
| --- | ---: |
| 棋盘角点重投影误差 | 0.094 px |
| 固定棋盘闭环位置残差 | 0.227 mm |
| 固定棋盘闭环姿态残差 | 0.067° |
| 留一验证位置残差 | 0.248 mm |
| 留一验证姿态残差 | 0.073° |

外参与仿真 URDF 安装值相差 **0.352 mm、0.119°**。对于距相机光心 500 mm 的点，该角度差在最不利方向上可产生约 **1.04 mm** 的位置偏移。

### 点云配准

![点云配准误差折线图](docs/误差分析/pointcloud_errors.png)

4 帧点云经正运动学和手眼外参变换后，以 3 mm 体素融合。下表将融合点云中三个台面中心区域的高度与 SDF 名义值对比。

| 名义高度（mm） | 融合中值高度（mm） | 中值偏差（mm） | 高度 RMS（mm） |
| ---: | ---: | ---: | ---: |
| 20 | 20.092 | +0.092 | 0.166 |
| 50 | 50.102 | +0.102 | 0.161 |
| 80 | 80.102 | +0.102 | 0.102 |

六组帧对的双向最近邻距离合并后，中位数为 **0.955 mm**、RMS 为 **1.437 mm**、P95 为 **1.414 mm**。高度表衡量融合后台面中心的 Z 向误差，帧对统计衡量融合前的三维重合程度。第 3 帧局部覆盖不足，使相关帧对出现较大的最近邻距离。

[完整误差统计与评估方法](docs/误差分析/README.md)

## 排查运行问题

```bash
ros2 control list_controllers
ros2 topic echo /joint_states --once
ros2 run tf2_ros tf2_echo base_link flange
ros2 topic hz /wrist_depth_camera/camera/image_raw
ros2 topic hz /wrist_depth_camera/camera/points
```

关节控制前检查 `joint_state_broadcaster` 和 `arm_controller` 是否为 `active`。相机无画面时先检查 RGB 话题以及 Gazebo 是否暂停。场景资源找不到时，在只加载系统 ROS 的终端下重建相关包，运行时重新加载当前工作区。若构建出现 Miniforge 库冲突或已经删除的前缀路径，使用干净终端，检查 shell 初始化文件中自动激活 Conda 和自动加载旧工作区的语句。

## 功能包索引

| 功能包 | 职责 |
| --- | --- |
| [armrobot_bringup](src/armrobot_bringup/README.md) | 统一场景加载，启动 Gazebo、控制器、MoveIt 和 RViz |
| [armrobot_description](src/armrobot_description/README.md) | 机器人、RGB-D 相机、仿真控制器与四个世界 |
| [armrobot_moveit_config](src/armrobot_moveit_config/README.md) | 规划组、运动学、关节约束、Home 和控制器映射 |
| [armrobot_planning_scene](src/armrobot_planning_scene/README.md) | 向 MoveIt 注册各世界对应的碰撞几何 |
| [armrobot_motion](src/armrobot_motion/README.md) | 通过 MoveIt 执行预设六轴关节姿态 |
| [armrobot_debug_ui](src/armrobot_debug_ui/README.md) | 图形调试、相机预览、标定采集、点云采集和逐件分拣 |
| [armrobot_handeye_calibration](src/armrobot_handeye_calibration/README.md) | 标定演示、离线角点检测、外参求解和校验结果 |
| [armrobot_visual_pick](src/armrobot_visual_pick/README.md) | RGB-D 定位、抓放与分拣任务 |
| [armrobot_3d_reconstruction](src/armrobot_3d_reconstruction/README.md) | 阶梯块演示与离线多视角点云配准 |
| [ur_description](src/Universal_Robots_ROS2_Description/README.md) | 随项目提供的 UR 模型与参数 |
| [robotiq_description](src/ros2_robotiq_gripper/robotiq_description/README.md) | 随项目提供的 Robotiq 夹爪模型与演示 |

项目的阶段目标与开发记录见 [项目学习与开发路线](docs/项目学习与开发路线.md)。
