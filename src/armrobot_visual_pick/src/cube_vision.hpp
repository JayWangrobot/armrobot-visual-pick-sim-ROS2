#pragma once

#include <opencv2/core.hpp>

namespace armrobot_visual_pick
{
// 与 Gazebo 的红方块模型一致，也用于 MoveIt 碰撞盒和 RViz 标记。
inline constexpr double cube_size = 0.05;

struct CubeDetection
{
  // 方块几何中心，单位为米，坐标表达在 base_link 下。
  cv::Point3d center_base;
  // 方块在基座 XY 平面里的一条边相对 +X 的角度，单位为弧度。
  // 正方形对称，转动 90° 后仍对应同一组可用的边。
  double yaw;
};

// 输入已配准的 BGR 彩色图和深度图。深度支持 CV_32FC1（米）和 CV_16UC1（毫米）。
// K 是光学帧内参。本项目传入无畸变图像，t_base_camera 是光学帧到基座的 3×4 刚体变换。
// 算法假设一个 50 mm 红方块平放在基座 Z=0 的桌面上。无法可靠定位时抛出异常。
CubeDetection detect_red_cube(
  const cv::Mat & bgr, const cv::Mat & depth, const cv::Matx33d & camera_matrix,
  const cv::Matx34d & t_base_camera);
}  // namespace armrobot_visual_pick
