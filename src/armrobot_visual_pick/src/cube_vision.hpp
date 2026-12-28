// OpenCV 彩色方块定位的接口。输入已配准的彩色图、深度图、相机内参和顶面平面先验。
// 输出方块中心和旋转矩阵，均以相机光学坐标系表达。深度与位置统一换算为米。

#pragma once

#include <opencv2/core.hpp>

namespace armrobot_visual_pick
{
// 定义标称方块边长，单位为米。
inline constexpr double cube_size = 0.05;

enum class CubeColor {Red, Yellow, Blue};

const char * cube_color_name(CubeColor color);

struct CubeDetection
{
  // 几何中心用米表示。旋转矩阵的列是方块 X、Y、Z 轴在相机光学系下的方向。
  // X、Y 沿顶面边，Z 指向顶面的外侧。正方形的四个相差 90° 的姿态等价。
  // 保存相机光学系下的方块几何中心。
  cv::Point3d center_camera;
  // 保存从方块坐标系到相机光学系的旋转。
  cv::Matx33d rotation_camera_cube;
};

// 输入已配准的 BGR 和深度图，深度支持 CV_32FC1（米）与 CV_16UC1（毫米）。
// 相机内参与无畸变图像对应。顶面用相机系平面表示：up_camera.dot(p) = top_height。
// 调用方提供朝上的单位法向和顶面高度先验，模块始终在相机光学系中计算。
CubeDetection detect_cube(
  const cv::Mat & bgr, const cv::Mat & depth, const cv::Matx33d & camera_matrix,
  const cv::Vec3d & up_camera, double top_height, CubeColor color);
}  // namespace armrobot_visual_pick
