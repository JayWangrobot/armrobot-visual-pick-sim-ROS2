#include "cube_vision.hpp"

#include <algorithm>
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
  cv::Mat metres;
  depth.convertTo(metres, CV_64F, depth.type() == CV_16UC1 ? 0.001 : 1.0);

  // 距离范围与仿真相机一致。inRange 会排除 NaN、无穷值和零深度。
  cv::Mat valid_depth, valid_pixels;
  cv::inRange(metres, cv::Scalar(0.05), cv::Scalar(5.0), valid_depth);
  cv::bitwise_and(valid_depth, mask, valid_pixels);
  std::vector<cv::Point> pixels;
  cv::findNonZero(valid_pixels, pixels);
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
  const cv::Matx34d & t_base_camera)
{
  if (bgr.empty() || bgr.type() != CV_8UC3 || depth.size() != bgr.size() ||
    (depth.type() != CV_32FC1 && depth.type() != CV_16UC1))
  {
    throw std::runtime_error("彩色图或深度图的尺寸、编码不符合视觉模块要求");
  }
  const auto mask = red_cube_mask(bgr);
  const auto camera_points = back_project(depth, mask, camera_matrix);

  // 3. 使用图像时刻的外参批量变换三维点。cv::transform 对每个点
  // 执行 p_base = R_base_camera * p_camera + t_base_camera。
  std::vector<cv::Point3d> base_points;
  cv::transform(camera_points, base_points, t_base_camera);

  // 4. 桌面在基座 Z=0，平放方块的顶面约为 Z=0.05 m。
  // 用高度掩膜保留顶面，侧面和桌面点不参与后面的矩形拟合。
  cv::Mat heights, top_mask;
  cv::extractChannel(cv::Mat(base_points), heights, 2);
  cv::inRange(
    heights, cv::Scalar(cube_size - 0.008), cv::Scalar(cube_size + 0.008), top_mask);
  std::vector<cv::Point> top_indices;
  cv::findNonZero(top_mask, top_indices);
  if (top_indices.size() < 50) {
    throw std::runtime_error("方块顶面的有效深度点不足");
  }

  std::vector<cv::Point2f> top_xy;
  std::vector<double> top_heights;
  top_xy.reserve(top_indices.size());
  top_heights.reserve(top_indices.size());
  for (const auto & index : top_indices) {
    // 每个三维点在 heights 中对应一行，掩膜坐标的 y 即原点集下标。
    const auto & point = base_points[index.y];
    top_xy.emplace_back(point.x, point.y);
    top_heights.push_back(point.z);
  }

  // 5. 在基座的水平 XY 平面拟合最小外接矩形，直接得到顶面中心和边方向。
  // 用两边的长度排除尺寸不符或轮廓残缺的检测结果。
  const auto rectangle = cv::minAreaRect(top_xy);
  if (rectangle.size.width <= 0.035 || rectangle.size.width >= 0.065 ||
    rectangle.size.height <= 0.035 || rectangle.size.height >= 0.065)
  {
    throw std::runtime_error("视觉尺寸与 50 mm 方块不匹配");
  }
  // 顶面 Z 用中位数，降低深度噪声影响；沿基座 -Z 减去半边长得到几何中心。
  cv::Mat sorted_heights;
  cv::sort(cv::Mat(top_heights), sorted_heights, cv::SORT_EVERY_COLUMN | cv::SORT_ASCENDING);
  const double z_center = sorted_heights.at<double>(sorted_heights.rows / 2) - cube_size / 2;
  return {{rectangle.center.x, rectangle.center.y, z_center}, rectangle.angle * CV_PI / 180};
}
}  // namespace armrobot_visual_pick
