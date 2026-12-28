# armrobot_3d_reconstruction

提供阶梯块仿真场景与腕部 RGB-D 多视角点云的离线配准。配准使用采集关节角和手眼外参作为每帧相机位姿。

| 文件 | 作用 |
| --- | --- |
| [reconstruction.launch.py](launch/reconstruction.launch.py) | 加载 `reconstruction` 世界、MoveIt 碰撞物和显示实时点云的 RViz。可传 `gazebo_gui:=false` 或 `use_rviz:=false` |
| [register_pointclouds.py](src/register_pointclouds.py) | 按 TXT 的 `pointcloud_file` 配对数据，验证相机帧与关节单位，展开 URDF 正运动学并转换点云，体素融合后写彩色二进制 PLY |
| [registered_pointcloud.ply](registered_pointcloud.ply) | 现有四帧融合结果，坐标系为 `base_link` |

## 查看和采集

```bash
ros2 launch armrobot_3d_reconstruction reconstruction.launch.py
```

RViz 在 `world` 下显示实时 `/wrist_depth_camera/camera/points`，可通过 MoveIt 改变观察姿态。[世界文件](../armrobot_description/worlds/reconstruction_scene.world) 中的阶梯块底面中心在 `world (0.55, 0, 0) m`，底面大小 180×140 mm，三段台面沿 X 正向升高，名义高度 20、50、80 mm。

要录制新样本，改用 `ros2 launch armrobot_debug_ui debug_ui.launch.py scene:=reconstruction`。移动腕部并停稳，每个视角点击一次 **采集点云和当前关节角**。PLY 和 TXT 分别写到 `data/pointcloud` 和 `data/Joint_angle`。 [采集细节](../armrobot_debug_ui/README.md#三维点云配准采集)

## 离线生成点云

在工作区根目录加载环境后使用系统 Python：

```bash
/usr/bin/python3 src/armrobot_3d_reconstruction/src/register_pointclouds.py
```

脚本用各帧六轴关节角计算 `T_base_flange(q)`，乘以标定文件中的 `T_flange_camera`，再把相机光学帧中的点变换到 `base_link`。最后分别平均每个体素内的坐标和颜色。当前算法是基于位姿的配准与体素融合。

| 参数 | 默认值与用途 |
| --- | --- |
| `--data` | 本包的 `data`，其中包含两类配对输入 |
| `--calibration` | 调试界面数据目录下的 [手眼 JSON](../armrobot_debug_ui/data/handeye_calibration_result.json) |
| `--output` | 本包的 `registered_pointcloud.ply`，可指定新文件以保留已有结果 |
| `--voxel-size` | 0.003 m，融合体素边长 |
| `--crop` | 默认融合全场景。传入基座系下的三个轴最小值和最大值，单位为米 |

例如，将阶梯块所在区域独立导出：

```bash
/usr/bin/python3 src/armrobot_3d_reconstruction/src/register_pointclouds.py \
  --crop 0.44 -0.085 0.008 0.66 0.085 0.10 \
  --output src/armrobot_3d_reconstruction/registered_step_block.ply
```

目前全场景融合结果含 193,360 个点。在三个台面中心区域测得的中值高度约为 20.1、50.1、80.1 mm。
