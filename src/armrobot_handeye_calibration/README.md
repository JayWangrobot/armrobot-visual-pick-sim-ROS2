# armrobot_handeye_calibration

提供眼在手上的棋盘格仿真演示和离线标定。求出的 `T_flange_camera` 将相机光学帧中的点变换到法兰帧，供视觉抓取和点云重建使用。

| 文件 | 作用 |
| --- | --- |
| [handeye_demo.launch.py](launch/handeye_demo.launch.py) | 加载 `handeye` 世界、标定板碰撞物、MoveIt 和 RViz。可用 `gazebo_gui:=false`、`show_rviz:=false` 调整窗口 |
| [handeye_calibration_node.py](src/handeye_calibration_node.py) | 按关节 TXT 的 `image_file` 配对 PNG，检测内角点，用 PnP 求标定板到相机的变换，用 URDF 正运动学算法兰位姿，以 Park 方法求外参并按棋盘闭环一致性剔除离群样本 |
| [corner_detection_summary.md](corner_detection_summary.md) | 已保存的角点检测汇总，含逐帧标注图、参与状态和失败原因 |
| [camera_intrinsics.txt](camera_intrinsics.txt) | 相机分辨率、内参与畸变的文本导出 |
| [ur5_forward_kinematics.txt](ur5_forward_kinematics.txt) | UR5 从基座到法兰的固定关节变换、含六轴关节角的乘积公式和零位示例 |

## 采集与求解

在项目根目录加载 ROS 与工作区环境，启动调试界面：

```bash
ros2 launch armrobot_debug_ui debug_ui.launch.py scene:=handeye
```

将腕部相机移动到多个观察位，改变观测角度和距离，使棋盘完整入镜。每次停稳后采集。界面写入 `src/armrobot_debug_ui/data/image` 和 `src/armrobot_debug_ui/data/Joint_angle`。另开已加载环境的终端运行：

```bash
ros2 run armrobot_handeye_calibration handeye_calibration_node
```

可追加 `--ros-args -p data_dir:=/绝对路径/data` 使用另一组样本。节点将结果写到该数据目录下的 `handeye_calibration_result.json`，包括逐帧位姿、角点、剔除信息和闭环误差。当前抓取与重建默认读取 [调试界面数据目录下的结果](../armrobot_debug_ui/data/handeye_calibration_result.json)。本包中的标注图和 Markdown 汇总是已导出的记录，重算节点会更新所选数据目录下的 JSON。

默认棋盘为 8×6 个方格，对应 7×5 个内角点，格边长 0.025 m。改变棋盘规格时同步调整 `BOARD_SIZE` 和 `SQUARE_SIZE`。改变相机后，按采集图像对应的 `CameraInfo` 更新源码内的 `IMAGE_SIZE`、`CAMERA_MATRIX` 和 `DISTORTION`，并重新采集。
