# 基于ROS2的UR5机械臂视觉抓取仿真

基于 ROS 2 Humble、Gazebo Classic 和 MoveIt 2 的机械臂仿真工作区。项目使用 UR5、Robotiq 2F-85 夹爪和腕部 RGB-D 相机，支持关节控制、相机画面与数据采集、眼在手上标定，以及桌面红方块的视觉定位、抓取和抬升。

当前抓取流程以平放在桌面上的单个 **50 mm 红方块**为目标。已在原始摆放和移位旋转后的两种场景中完成仿真辅助抓取验收。

## 环境与构建

使用 Ubuntu 22.04、ROS 2 Humble 和系统 Python 3.10。构建和运行前若终端处于 Conda 或 Miniforge 环境，先退出该环境。以下命令均在项目根目录执行。

全新环境安装 ROS 2 Humble 后，准备工作区依赖：

```bash
source /opt/ros/humble/setup.bash
sudo apt install python3-colcon-common-extensions python3-rosdep python3-tk \
  ros-humble-gazebo-model-attachment-plugin
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -y \
  --skip-keys "ament_python parallel_gripper_controller"
```

首次使用 rosdep 时先执行一次 `sudo rosdep init`。这里跳过 Humble 上无法解析的两个键。Python 包由 colcon 构建，当前 Gazebo 夹爪使用六关节轨迹控制器。

从只加载系统 ROS 的终端构建，然后加载本工作区：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --allow-overriding ur_description
source install/setup.bash
```

工作区包含自己的 `ur_description`，构建命令显式允许覆盖 Humble 下层安装的同名包。每个新运行终端都需要加载系统 ROS 和 `install/setup.bash`。

## 快速运行视觉抓取

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch armrobot_visual_pick visual_pick.launch.py
```

入口打开 Gazebo 和带 MoveIt 的 RViz。Gazebo 显示桌子、收纳盒和红色方块，RViz 显示碰撞场景、腕部 RGB 图像及视觉定位标记。默认预留 8 秒给窗口加载，随后节点等待控制器和规划场景就绪，执行一轮抓取、入盒和回 Home。想多留一点窗口准备时间可加 `start_delay:=15`。

默认读取 [手眼标定 JSON](src/armrobot_debug_ui/data/handeye_calibration_result.json)。从其他目录启动时，可用 `calibration_file:=绝对路径` 指定文件。重新开始一轮时重启仿真场景，让方块回到桌面。

默认闭合夹爪并验证指垫对位，再用 Gazebo 固定关节保持夹持。到盒口上方后张爪并解除固定关节，确认方块落到盒底，再回 MoveIt 的 `home`。可用 `simulate_attachment:=false` 测试纯摩擦夹持。

## 三色双料盒分拣

运行 `ros2 launch armrobot_visual_pick color_sorting.launch.py` 启动分拣工站。红色和黄色方块进入暖色盒的两个落点，蓝色方块进入冷色盒。原来的 `visual_pick.launch.py` 仍可启动单方块场景。[分拣启动与接口说明](src/armrobot_visual_pick/README.md#三色双料盒分拣)

## 切换仿真场景

`scene` 支持 `table`（单红方块）、`handeye`（标定板）和 `sorting`（三色分拣）。调试界面默认选择 `sorting`，基础仿真入口默认选择 `table`。

```bash
ros2 launch armrobot_debug_ui debug_ui.launch.py scene:=handeye
ros2 launch armrobot_bringup gazebo_moveit.launch.py scene:=sorting
```

在 Python 启动文件里，用 `load_scene("handeye")` 加载场景，只需改这个名称即可切换。接口会配套加载 Gazebo 世界、MoveIt 碰撞物和 RViz。 [场景加载接口](src/armrobot_bringup/armrobot_bringup/scenes.py) · [世界文件](src/armrobot_description/worlds)

## 功能入口

| 用途 | 命令 |
| --- | --- |
| 在 RViz 查看机器人模型和关节 | `ros2 launch armrobot_description display.launch.py` |
| 用 MoveIt FakeSystem 演示规划 | `ros2 launch armrobot_moveit_config demo.launch.py` |
| 在桌面场景中联动 Gazebo 和 MoveIt | `ros2 launch armrobot_bringup gazebo_moveit.launch.py` |
| 打开带 Home、观察位和开始按钮的分拣调试界面 | `ros2 launch armrobot_debug_ui debug_ui.launch.py` |
| 在标定板场景调试关节与采集手眼标定数据 | `ros2 launch armrobot_debug_ui debug_ui.launch.py scene:=handeye` |
| 查看标定板世界、MoveIt 和相机点云 | `ros2 launch armrobot_handeye_calibration handeye_demo.launch.py` |
| 离线计算手眼外参 | `ros2 run armrobot_handeye_calibration handeye_calibration_node` |
| 执行源码中选定的一组关节姿态 | `ros2 run armrobot_motion move_to_pose` |
| 自动执行一次视觉抓取 | `ros2 launch armrobot_visual_pick visual_pick.launch.py` |

`move_to_pose` 在 Gazebo 和 MoveIt 就绪后另开终端运行。姿态保存在 [move_to_pose.cpp](src/armrobot_motion/src/move_to_pose.cpp)，当前选择 `pose4`。视觉抓取独立使用 `pose1` 作为观察位。调试界面通过关节轨迹 Action 直接控制机械臂，手动输入目标时需自行确认路径和碰撞间隙。

## 手眼标定与数据

标定世界使用 **8×6 个方格、7×5 个内角点**的棋盘格，格边长 25 mm。调试界面的采集按钮保存最近收到的 RGB 图像和六轴关节角，两者用同一文件名时间戳配对。采集时让机械臂停稳，关节角单位为弧度。

| 路径 | 内容 |
| --- | --- |
| [data/image](src/armrobot_debug_ui/data/image) | 原分辨率彩色 PNG |
| [data/Joint_angle](src/armrobot_debug_ui/data/Joint_angle) | 六轴关节角 TXT，包含对应的图像文件名 |
| [handeye_calibration_result.json](src/armrobot_debug_ui/data/handeye_calibration_result.json) | 逐帧位姿、手眼外参及校验误差 |
| [角点检测汇总](src/armrobot_handeye_calibration/corner_detection_summary.md) | 已导出的逐帧标注图链接、参与状态和失败原因 |
| [UR5 正运动学 TXT](src/armrobot_handeye_calibration/ur5_forward_kinematics.txt) | URDF 固定关节变换、含六轴关节角的乘积公式及零位矩阵 |

离线节点按 TXT 的 `image_file` 字段配对数据。OpenCV 检测棋盘格并用 PnP 求出每帧标定板到相机的位姿。机械臂法兰位姿由 URDF 正运动学计算，两组位姿交给 Park 方法求出 `T_flange_camera`，即相机光学帧到法兰的刚体变换。节点可以用 `--ros-args -p data_dir:=绝对路径` 读取另一组数据。

现有样本共 30 组，28 组参与标定，2 组未检测到完整角点。标定外参与仿真 URDF 的差异为约 **0.352 mm、0.119°**。

## 视觉抓取流程

1. **观察与同步。** MoveIt 运动到 `pose1`，用连续六轴关节位置判断停稳，再读取时间匹配的 RGB 和深度图。
2. **检测与反投影。** OpenCV 在 HSV 空间分割红色区域，筛掉无效深度，通过相机内参恢复三维表面点。
3. **转换与对齐。** 按图像时间戳查询 `base_link ← flange`，乘手眼变换，将点转换到基座下。用顶面最小外接矩形求方块边方向，结合方块尺寸估计中心。
4. **规划与夹持。** 对四个等价抓取方向尝试局部笛卡尔路径。选择完整、关节无明显跳变且累计关节运动最小的路径，再下降、核对对齐、闭合夹爪并抬升。
5. **入盒与回位。** 搬运优先竖直抬高再水平移至盒口，直线不可用时用 MoveIt 全局避障。松爪后按 Gazebo 落点更新碰撞场景，再回 SRDF 定义的 `home`。

坐标变换按 `p_base = T_base_link_flange(t_image) × T_flange_camera × p_camera` 计算。在线法兰位姿由 `robot_state_publisher` 根据实际关节角发布，手眼外参来自标定文件。两轮仿真验收中，闭合前指间中心与真实方块中心相差约 **0.23 mm**，开合轴与方块边相差在 **0.02°** 以内，方块实际抬升约 **88.6 mm**。

## 工作区结构

| 功能包 | 职责 |
| --- | --- |
| [armrobot_bringup](src/armrobot_bringup) | 基础仿真与 Gazebo、MoveIt、RViz 联动入口 |
| [armrobot_description](src/armrobot_description) | 机器人、夹爪和相机模型，桌面世界及 Gazebo 控制器配置 |
| [armrobot_moveit_config](src/armrobot_moveit_config) | 规划组、运动学求解器、关节约束和执行器映射 |
| [armrobot_planning_scene](src/armrobot_planning_scene) | 桌面抓取与标定世界的碰撞物 |
| [armrobot_motion](src/armrobot_motion) | 通过 MoveIt 执行预设六轴关节姿态 |
| [armrobot_debug_ui](src/armrobot_debug_ui) | 关节控制、相机预览和数据采集 |
| [armrobot_handeye_calibration](src/armrobot_handeye_calibration) | 标定世界、离线求解和标定结果检查 |
| [armrobot_visual_pick](src/armrobot_visual_pick) | OpenCV 定位、抓取抬升、入盒、回 Home 与 Gazebo 验收 |

UR 和 Robotiq 模型依赖随工作区提供，分别位于 `src/Universal_Robots_ROS2_Description` 与 `src/ros2_robotiq_gripper`。详细的 [视觉抓取实现说明](src/armrobot_visual_pick/README.md) 包含关键源码与接口。历史学习笔记见 [项目学习与开发路线](docs/项目学习与开发路线.md)，当前命令以本 README 为准。


