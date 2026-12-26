# UR5 视觉抓取方案

## 目标与可行性

使用现有 UR5、Robotiq 2F-85、腕部 RGB-D 相机、MoveIt 2 和 Gazebo，完成桌面上单个红色方块的自主定位、抓取和抬升。第一版假设方块静止、平放、边长 50 mm，机械臂到达预设观察姿态后停稳再采集。当前手眼外参在仿真中与 URDF 安装外参相差约 0.352 mm、0.119°，可以作为初版定位的输入。实际定位和抓取精度按后文逐阶段测量。

红色检测给出目标的像素范围，深度给出可见表面的三维点，手眼外参与当前法兰位姿把点变换到基座下。[视觉抓取节点](src/visual_pick_node.cpp)实现一次观察、定位、预抓、接近、闭合和抬升。

- [cube_vision.cpp](src/cube_vision.cpp) 处理红色掩膜、有效深度、反投影和顶面拟合，返回相机光学坐标系下的方块中心与旋转矩阵。输入包括 RGB-D 图像、相机内参与相机系下的顶面平面先验。
- [pick_motion.cpp](src/pick_motion.cpp) 负责到达观察位、MoveIt 规划执行、碰撞场景、夹爪动作和抬升验收。抓取接口接收 `base_link` 下的方块位姿。
- [rgbd_observation.cpp](src/rgbd_observation.cpp) 负责图像同步、停稳判定、TF 查询和手眼坐标转换，并将基座目标发布到 RViz。
- [visual_pick_node.cpp](src/visual_pick_node.cpp) 按顺序调用运动与观测模块，串起观察、定位、目标显示与抓取。

## 启动方式

在项目根目录执行以下命令。入口同时打开 Gazebo 红方块世界和带 MoveIt 的 RViz。RViz 默认显示规划场景、腕部 RGB 画面和视觉定位标记。启动约 8 秒后启动抓取节点，等场景就绪再自动执行一轮。可用 `start_delay:=15` 留出更长的窗口准备时间。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch armrobot_visual_pick visual_pick.launch.py
```

观察位是 `pick_motion.cpp` 中 `observation_joints` 里的六轴关节角，沿用 `pose1`。当前 TCP 按 50 mm 方块的指垫中心建模，夹爪闭合目标为 `0.38 rad`。节点无法在观察位获得有效三维目标时会退出。抓取节点退出后，两个窗口继续显示仿真和规划场景，便于查看最后状态。

仿真入口默认在夹爪闭合且两侧实际指垫通过位置检查后，调用 Gazebo 附着插件保持夹持。可传 `simulate_attachment:=false` 单独调试纯摩擦夹持。成功抬升后保持夹爪闭合，下一轮测试前应重置场景。标定结果默认读取项目中的 JSON，运行目录不同时可用 `calibration_file:=绝对路径`。

每帧法兰位姿由同一 URDF 的六轴正运动学决定。固定关节原点矩阵、含关节角的乘积公式和零位矩阵见 [UR5 正运动学 TXT](../armrobot_handeye_calibration/ur5_forward_kinematics.txt)。节点从 TF 读取图像时刻的位姿。

## 场景与接口

使用 [table_pick_scene.world](../armrobot_description/worlds/table_pick_scene.world)。它包含桌子、收纳盒、50 mm 红方块和用于仿真验收的插件。视觉抓取入口同时传入 `world_file` 与 `planning_scene_type:=table`，让红方块世界配套加载桌子、收纳盒和方块碰撞物。

| 接口 | 用途 |
| --- | --- |
| `/wrist_depth_camera/camera/image_raw` | RGB 图像，定位红方块像素区域 |
| `/wrist_depth_camera/camera/depth/image_raw` | 深度图，提供目标表面的光轴深度 |
| `/wrist_depth_camera/camera/camera_info`、`/wrist_depth_camera/camera/depth/camera_info` | 检查内参、分辨率和光学帧 |
| `/wrist_depth_camera/camera/points` | RViz 调试，或在确认有序、配准后用于直接取三维点 |
| `/joint_states`、`/tf`、`/tf_static` | 查询图像时刻的法兰位姿和机器人关节状态 |
| MoveIt 规划组 `ur5_arm`，末端链 tip 为 `tool0` | 规划和执行机械臂运动 |
| `/gripper_controller/follow_joint_trajectory` | 控制 Robotiq 六个仿真关节 |
| `/verification/get_entity_state` | 仿真中比较方块真值与视觉结果，验收抬升 |
| `/gazebo/attach`、`/gazebo/detach` | 可选的仿真固定关节模式，进行独立验收 |

在红方块世界试启动时，用可靠 QoS 实际收到 `rgb8` 彩色图和 `32FC1` 深度图。两路 `CameraInfo` 发布了相同的内参和 `wrist_depth_camera_optical_frame`。实现定位时仍需用真实图像检查边缘配准与帧间时差。

## 1. 运动到观察位，采集同步数据

从已有 [pose1–pose4](../armrobot_motion/src/move_to_pose.cpp) 中试选一组观察位，在红方块世界通过 MoveIt 验证可达、无碰撞、夹爪和腕部不会遮挡方块。要求试验区域中整个方块具有足够的像素和有效深度。通过验证后，把该组六轴弧度值记录为 `observation_joints`。

轨迹执行成功后检查关节速度或连续关节位置，确认停稳。使用 ROS 仿真时间，从停稳后到达的消息中匹配 RGB 与深度帧，优先使用相同时间戳，必要时用近似同步并记录时差。读取对应的相机内参，以图像时间戳查询 `base_link ← flange` 的 TF。若直接做 FK，则用同一时刻的关节角和同一套 URDF。抓取程序应拒绝超时帧、缺失的 TF 和不同步的观测。

## 2. 检测红色区域并计算三维坐标

1. 将 RGB 图像转换到 HSV，覆盖色相环两端的红色区间。对红色掩膜去噪，按面积、连通性和轮廓形状筛选。保留原图、掩膜和轮廓，便于调整阈值。
2. 核对 RGB 与深度的光学帧、分辨率和内参，并检查边缘是否对齐。只有确认像素配准后，才能用 RGB 掩膜索引深度。若像素未对齐，先用深度内参反投影，再按两相机之间的已知变换投影到 RGB 图像。
3. 在掩膜内部对多个像素取深度，避开边缘混入的桌面点。剔除零值、NaN、无穷值和不合理的离群点。按实际编码换算成米，常见 `32FC1` 是米，`16UC1` 通常是毫米并须核实。区域中值可用于快速调试，最终用有效点集估计方块顶面中心。缺乏足够有效点时重新观察。
4. 对已经配准、去畸变的像素 `(u,v)` 和光轴深度 `Z`，使用同一光学帧的内参反投影：

   ```text
   X = (u - cx) * Z / fx
   Y = (v - cy) * Z / fy
   p_camera = [X, Y, Z, 1]ᵀ
   ```

   光学帧 X 向右、Y 向下、Z 向前，三维坐标以米为单位。若输出带畸变的像素，先按 `CameraInfo` 去畸变。

## 3. 转换到基座并估计方块抓取位姿

从[手眼标定输出](../armrobot_debug_ui/data/handeye_calibration_result.json)读取 `T_flange_camera`。本方案的 `T_A_B` 将 B 下的坐标转换到 A。用图像时刻的法兰位姿左乘外参：

```text
p_base = T_base_link_flange(t_image) @ T_flange_camera @ p_camera
```

这条链应显式使用标定外参。实时 TF 负责提供 `base_link ← flange`，直接查 `base_link ← wrist_depth_camera_optical_frame` 会用 URDF 中的安装外参。可以在 RViz 用 `base_link` 下的 Marker 显示推算点，并用 Gazebo 真值独立验收。方块中心和顶面中心须分别与对应真值比较。

相机看到的是方块表面。节点把已知顶面平面表示成相机系下的法向与高度。视觉模块据此筛出顶面点，在平行于顶面的二维坐标中拟合矩形，再沿法向朝下偏移半个边长（25 mm）得到相机系方块中心。节点用同一个刚体变换将中心和旋转一起转换到基座。若点集大多来自侧面、轮廓被遮挡或顶面高度异常，就调整观察位重新采集。

抓取位置选在方块两侧可夹持高度，夹爪开口朝向与方块一组对边匹配。首版可先用固定放置朝向调试，改变方块朝向后的测试应从基座 XY 平面上的顶面轮廓拟合边方向。正方形有 90° 对称性，可选择 MoveIt 可达且腕部动作较小的等价方向。

## 4. 将 TCP 目标换算为 MoveIt 末端目标

抓取姿态由夹爪两指之间的抓取中心及夹爪朝向共同定义。在 URDF 和 RViz 中核对实际抓取 TCP，可用 `grasp_attachment_link` 作参考，测量它与指尖夹持中心是否重合。根据选定 TCP 和 `tool0` 的固定变换换算目标：

```text
T_base_link_tool0_goal = T_base_link_tcp_goal @ inverse(T_tool0_tcp)
```

观察位可用固定关节角，目标抓取位由视觉结果动态计算。规划前将视觉估计用于更新 Planning Scene 中现有的 `red_cube` ID，保留桌面和收纳盒约束。最终接近阶段仅允许指定指尖与目标接触，按阶段恢复碰撞设置。

## 5. 执行、夹持和验收

| 阶段 | 动作与完成条件 |
| --- | --- |
| 预抓 | 从实际观察位为四个对称朝向尝试局部笛卡尔路径。选择完整、无突变且累计关节运动最小的一条，到达目标上方 90 mm |
| 接近 | 保持夹爪方向，沿竖直方向低速接近；笛卡尔路径完整、碰撞检查和执行均成功才继续 |
| 闭合 | 先检查 TCP 到视觉中心的距离和开合轴角差，再通过夹爪轨迹 action 同时控制六个关节。按左主动、右主动、左内、右内、左指尖、右指尖的次序，目标符号为 `(+q,-q,+q,-q,-q,+q)` |
| 附着 | 读取左右实际指尖的 TF，将碰撞网格中的指垫中心变换到抓取坐标系，检查是否分别处于目标两侧。启用固定关节模式时，检查通过后才附着 `ur5::grasp_attachment_link` 与 `red_cube::link` |
| 抬升 | 同步 MoveIt 的附着物，先竖直抬离桌面，再继续到预抓高度。停留一秒后检查 Gazebo 方块实际升高至少 40 mm，且中心离 TCP 不超过 15 mm |
| 失败处理 | 遇到目标丢失、偏差过大、规划失败、控制超时或方块未抬升时，终止当前流程，报告原因。能安全撤离时先退回预抓位，再重新观察 |

MoveIt 的附着对象用于随动碰撞检查，Gazebo 的附着关节负责仿真物理随动。若后续增加放置，释放物体后需清理两处的附着状态，并按落点更新 MoveIt 中的世界物体。

## 6. 开发顺序与验收

| 阶段 | 实现内容 | 阶段验收 |
| --- | --- | --- |
| A：场景与观察位 | 匹配世界和碰撞场景，记录观察位，确认 RGB、深度、内参和 TF 数据 | 红方块完整可见；连续帧能拿到配准的有效深度 |
| B：只定位 | 红色检测、顶面估计、坐标转换，在 RViz 输出基座坐标 Marker | 在桌面多个位置与 Gazebo 真值对比，记录偏差和重复性。可先以 5 mm 位置误差作为初版调试目标，再按实际夹爪余量收紧 |
| C：只走预抓和接近 | 验证 TCP、夹爪朝向、碰撞物更新和笛卡尔路径 | TCP 对正方块，夹爪和腕部与桌面有间隙，可以按原路径撤回 |
| D：闭合并抬升 | 接入六轴夹爪轨迹、规划附着和抬升验收 | 方块实际离开桌面并保持夹持；覆盖多个方块位置和朝向，记录尝试次数与成功率 |

可以从日志复核视觉坐标、各对称朝向的路径完整度和关节总变化、闭合前的对位误差，以及抬升后实际方块的高度和保持误差。
