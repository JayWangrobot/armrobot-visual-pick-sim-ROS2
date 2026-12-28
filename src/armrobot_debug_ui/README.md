# armrobot_debug_ui

Tkinter 调试界面，用于查看关节状态和腕部相机、手动运动、采集数据与单件分拣。入口同时启动选中的 Gazebo 场景，默认还打开 MoveIt RViz。

| 文件 | 作用 |
| --- | --- |
| [debug_ui.launch.py](launch/debug_ui.launch.py) | 解析 `scene`，启动 Gazebo 和 MoveIt；分拣场景额外启动交互后端 |
| [armrobot_debug_ui.py](armrobot_debug_ui/armrobot_debug_ui.py) | 订阅关节状态、RGB、点云和分拣状态；实现关节输入、实时画面、采集按钮及 Home、观察位和颜色按钮 |
| [pointcloud_capture.py](armrobot_debug_ui/pointcloud_capture.py) | 读取 PointCloud2 的坐标和颜色，保存二进制 PLY 与匹配的关节 TXT |
| [__init__.py](armrobot_debug_ui/__init__.py) | Python 包入口 |
| [setup.py](setup.py) 和 [setup.cfg](setup.cfg) | 安装 Python 节点、launch 资源并注册 `armrobot_debug_ui` 控制台脚本 |

## 运行与场景选择

在项目根目录加载构建好的工作区，选择一种启动方式：

```bash
ros2 launch armrobot_debug_ui debug_ui.launch.py scene:=sorting
ros2 launch armrobot_debug_ui debug_ui.launch.py scene:=handeye
ros2 launch armrobot_debug_ui debug_ui.launch.py scene:=reconstruction
```

支持 `scene:=table`。省略 `scene` 当前默认 `reconstruction`。修改 [启动文件](launch/debug_ui.launch.py) 中 `scene` 的 `default_value` 可调整默认场景。可以追加 `gazebo_gui:=false` 或 `show_rviz:=false` 关闭相应窗口。

## 关节与分拣操作

「关节调试」可先填入当前角度，再输入六轴目标（弧度）和运动时间（秒），通过 `/arm_controller/follow_joint_trajectory` 发送轨迹。该接口直接下发控制器，运动路径需要在仿真中检查碰撞间隙。相机预览订阅 `/wrist_depth_camera/camera/image_raw`。

分拣场景中点 **观察位置**，到位后选 **分拣红色方块**、**分拣黄色方块** 或 **分拣蓝色方块**。每次只执行所选工件。单件入盒后自动回到观察位，等待下一次选择。**返回 Home** 可在空闲时使用。运行期间按钮锁定，已入盒颜色在本轮保持禁用。重启仿真可复位工件。后端接口见 [视觉抓取包](../armrobot_visual_pick/README.md#三色双料盒分拣)。

## 手眼标定采集

使用 `scene:=handeye`，机械臂停稳后，在「相机画面」点击 **采集当前图像和关节角**。程序将最近收到的原分辨率图像写入 `data/image/`，将六轴角度写入 `data/Joint_angle/`。PNG 和 TXT 共用文件名时间戳，TXT 的 `image_file` 记录图像文件名。求解方法见 [手眼标定包](../armrobot_handeye_calibration/README.md)。

## 三维点云配准采集

使用 `scene:=reconstruction`，从不同视角观察阶梯块并停稳，在「三维点云配准」点击 **采集点云和当前关节角**。点云来自 `/wrist_depth_camera/camera/points`，对应关节角取时间戳最接近的完整六轴反馈。点云距接收超过一秒或两条消息相差超过 50 ms 时拒绝本次采集。

数据写到重建包的 `data/pointcloud/` 和 `data/Joint_angle/`。二进制 PLY 与 TXT 共用文件名时间戳，TXT 包含 PLY 文件名、光学帧、ROS 时间戳和关节弧度值。配准操作见 [三维重建包](../armrobot_3d_reconstruction/README.md)。

采集路径由 `DebugWindow.__init__` 内的 `package_root` 派生。代码优先识别源码目录，识别失败时使用源码中写定的工作区路径。迁移工作区后可用 `--symlink-install` 保持源码路径可解析，或更新该回退路径。
