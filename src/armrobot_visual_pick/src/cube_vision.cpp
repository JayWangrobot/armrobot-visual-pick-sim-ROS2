// OpenCV 红方块定位算法。先用彩色图找到目标，再从有效深度恢复三维表面点。
// 在相机光学坐标系下筛选顶面、拟合边方向，并由顶面中心推回 50 mm 方块的几何中心。
// 结果用于构成 T_camera_cube。图像同步和相机到基座的转换由观测模块处理。

#include "cube_vision.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace armrobot_visual_pick
{
namespace
{
// 1. 在 HSV 图像中找主红色轮廓，得到用于读取深度的二值掩膜。
cv::Mat red_cube_mask(const cv::Mat & bgr)
{
  cv::Mat hsv, red_low, red_high, mask;
  cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
  // OpenCV 的 H 取值为 0–179。红色跨越首尾，用两个区间合并。
  // S、V 的下限过滤灰暗区域，阈值沿用当前仿真画面的设定。
  cv::inRange(hsv, cv::Scalar(0, 90, 50), cv::Scalar(10, 255, 255), red_low);
  cv::inRange(hsv, cv::Scalar(170, 90, 50), cv::Scalar(179, 255, 255), red_high);
  cv::bitwise_or(red_low, red_high, mask);

  const auto kernel = cv::getStructuringElement(cv::MORPH_RECT, {3, 3});
  //   // 3×3 开运算去掉零散红色像素，外轮廓用于定位主体区域。
  cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  if (contours.empty()) {
    throw std::runtime_error("画面中没有红色区域");
  }
  // 当前场景只有一个目标，取面积最大的外轮廓。太小或触及画面边缘时，
  // 轮廓不足以确定完整方块的尺寸和朝向。
  const auto largest = std::max_element(contours.begin(), contours.end(),
    [](const auto & left, const auto & right) {
      return cv::contourArea(left) < cv::contourArea(right);
    });
  if (cv::contourArea(*largest) < 100) {
    throw std::runtime_error("红色区域太小");
  }
  const auto bounds = cv::boundingRect(*largest);
  if (bounds.x <= 1 || bounds.y <= 1 ||
    bounds.br().x >= mask.cols - 1 || bounds.br().y >= mask.rows - 1)
  {
    throw std::runtime_error("红方块超出画面边界");
  }

  // 只填充主轮廓，再向内腐蚀一圈，减少方块边缘混入的桌面深度。
  mask.setTo(0);
  cv::drawContours(
    mask, contours, static_cast<int>(largest - contours.begin()), cv::Scalar(255), cv::FILLED);
  cv::erode(mask, mask, kernel);
  return mask;
}

// 2. 过滤无效深度，把掩膜内的有效像素反投影为相机系三维点。
std::vector<cv::Point3d> back_project(
  const cv::Mat & depth, const cv::Mat & mask, const cv::Matx33d & camera_matrix)
{
  //   // 16 位整数深度由毫米换算成米；32 位浮点深度已采用米。
  cv::Mat metres;
  depth.convertTo(metres, CV_64F, depth.type() == CV_16UC1 ? 0.001 : 1.0);

  // 距离范围与仿真相机一致。inRange 会排除 NaN、无穷值和零深度。
  cv::Mat valid_depth, valid_pixels;
  cv::inRange(metres, cv::Scalar(0.05), cv::Scalar(5.0), valid_depth);
  cv::bitwise_and(valid_depth, mask, valid_pixels);
  std::vector<cv::Point> pixels;
  cv::findNonZero(valid_pixels, pixels);
  //   // 像素不足时无法可靠地拟合顶面，报告定位失败，由上层尝试新帧。
  if (pixels.size() < 50) {
    throw std::runtime_error("红色区域的有效深度点不足");
  }

  // undistortPoints 输出归一化成像坐标。内参 K 对应当前 RGB-D 光学帧，
  // 仿真图像无畸变，故传入空畸变参数。输出等价于 ((u-cx)/fx, (v-cy)/fy)。
  cv::Mat pixels_double;
  cv::Mat(pixels).convertTo(pixels_double, CV_64F);
  std::vector<cv::Point2d> normalized;
  cv::undistortPoints(pixels_double, normalized, camera_matrix, cv::noArray());

  // 深度图的值是沿光轴的 Z。把归一化方向乘以对应像素的 Z，
  // 得到相机坐标点 (X, Y, Z)，其中 X 指向画面右侧、Y 指向下方。
  std::vector<cv::Point3d> camera_points;
  camera_points.reserve(pixels.size());
  for (size_t i = 0; i < pixels.size(); ++i) {
    const double z = metres.at<double>(pixels[i]);
    camera_points.emplace_back(normalized[i].x * z, normalized[i].y * z, z);
  }
  return camera_points;
}
}  // namespace

CubeDetection detect_red_cube(
  const cv::Mat & bgr, const cv::Mat & depth, const cv::Matx33d & camera_matrix,
  const cv::Vec3d & up_camera, double top_height)
{
  //   // 彩色像素和深度像素必须一一对应，输入格式错误时立即终止本帧计算。
  if (bgr.empty() || bgr.type() != CV_8UC3 || depth.size() != bgr.size() ||
    (depth.type() != CV_32FC1 && depth.type() != CV_16UC1))
  {
    throw std::runtime_error("彩色图或深度图的尺寸、编码不符合视觉模块要求");
  }
  const auto mask = red_cube_mask(bgr);
  const auto camera_points = back_project(depth, mask, camera_matrix);

  // 3. 在相机光学系下筛选顶面。点积是点在向上方向的投影，
  // 与顶面先验相差 8 mm 内的点用于拟合；侧面和桌面点会被大部分剔除。
  cv::Mat heights, top_mask;
  // 显式构造 N×1 的点矩阵，使输出掩膜的行号与三维点的下标一致。
  cv::transform(cv::Mat(camera_points), heights,
    cv::Matx13d(up_camera[0], up_camera[1], up_camera[2]));
  cv::inRange(heights, cv::Scalar(top_height - 0.008), cv::Scalar(top_height + 0.008), top_mask);
  std::vector<cv::Point> top_indices;
  cv::findNonZero(top_mask, top_indices);
  if (top_indices.size() < 50) {
    throw std::runtime_error("方块顶面的有效深度点不足");
  }

  // 4. 在相机系中建立与顶面平行的两个单位向量，定义矩形拟合的二维坐标。
  // 取投影后长度较大的相机轴，避免该轴与法向平行时精度下降。
  const cv::Vec3d reference = std::abs(up_camera[0]) < std::abs(up_camera[1]) ?
    cv::Vec3d(1, 0, 0) : cv::Vec3d(0, 1, 0);
  const auto x_axis = cv::normalize(reference - up_camera * up_camera.dot(reference));
  const auto y_axis = up_camera.cross(x_axis);
  std::vector<cv::Point2f> top_xy;
  std::vector<double> top_heights;
  top_xy.reserve(top_indices.size());
  top_heights.reserve(top_indices.size());
  for (const auto & index : top_indices) {
    //     // 高度掩膜只有一列，非零像素的行号就是原三维点的下标。
    const auto & p = camera_points[index.y];
    const cv::Vec3d point(p.x, p.y, p.z);
    top_xy.emplace_back(x_axis.dot(point), y_axis.dot(point));
    top_heights.push_back(heights.at<double>(index.y));
  }

  // 5. 最小外接矩形给出顶面中心和边方向。尺寸检查排除轮廓残缺的情况。
  const auto rectangle = cv::minAreaRect(top_xy);
  if (rectangle.size.width <= 0.035 || rectangle.size.width >= 0.065 ||
    rectangle.size.height <= 0.035 || rectangle.size.height >= 0.065)
  {
    throw std::runtime_error("视觉尺寸与 50 mm 方块不匹配");
  }
  cv::Mat sorted_heights;
  cv::sort(cv::Mat(top_heights), sorted_heights, cv::SORT_EVERY_COLUMN | cv::SORT_ASCENDING);
  // 沿法向向下减半边长得到几何中心，沿矩形边构造方块的右手坐标系。
  const double center_height = sorted_heights.at<double>(sorted_heights.rows / 2) - cube_size / 2;
  const auto center = x_axis * rectangle.center.x + y_axis * rectangle.center.y +
    up_camera * center_height;
  //   // OpenCV 返回度数，转换为弧度后由矩形边构造 X 轴，再用叉积得到 Y 轴。
  const double angle = rectangle.angle * CV_PI / 180;
  const auto cube_x = x_axis * std::cos(angle) + y_axis * std::sin(angle);
  const auto cube_y = up_camera.cross(cube_x);
  return {cv::Point3d(center), cv::Matx33d(
    cube_x[0], cube_y[0], up_camera[0],
    cube_x[1], cube_y[1], up_camera[1],
    cube_x[2], cube_y[2], up_camera[2])};
}
}  // namespace armrobot_visual_pick
