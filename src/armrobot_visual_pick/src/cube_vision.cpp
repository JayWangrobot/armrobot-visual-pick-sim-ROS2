// OpenCV 彩色方块定位算法。先用彩色图找到目标，再从有效深度恢复三维表面点。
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
// 1. 按工件颜色分割。红色跨越 HSV 色相的首尾，所以需要合并两个区间。
cv::Mat cube_mask(const cv::Mat & bgr, CubeColor color)
{
  cv::Mat hsv, mask;
  cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
  switch (color) {
    case CubeColor::Red: {
      cv::Mat upper_red;
      cv::inRange(hsv, cv::Scalar(0, 90, 50), cv::Scalar(10, 255, 255), mask);
      cv::inRange(hsv, cv::Scalar(170, 90, 50), cv::Scalar(179, 255, 255), upper_red);
      cv::bitwise_or(mask, upper_red, mask);
      break;
    }
    case CubeColor::Yellow:
      cv::inRange(hsv, cv::Scalar(18, 130, 80), cv::Scalar(37, 255, 255), mask);
      break;
    case CubeColor::Blue:
      cv::inRange(hsv, cv::Scalar(95, 125, 55), cv::Scalar(139, 255, 255), mask);
      break;
  }

  // 构造 3×3 矩形形态学核。
  const auto kernel = cv::getStructuringElement(cv::MORPH_RECT, {3, 3});
  // 3×3 开运算去掉零散红色像素，外轮廓用于定位主体区域。
  // 对掩膜做开运算，滤掉孤立噪点。
  cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
  // 准备用于保存轮廓点的容器。
  std::vector<std::vector<cv::Point>> contours;
  // 提取掩膜中的外轮廓。
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  // 检查画面是否至少有一个候选轮廓。
  if (contours.empty()) {
    // 报告当前帧缺少红色目标。
    throw std::runtime_error("画面中没有指定颜色的区域");
  }
  // 当前场景只有一个目标，取面积最大的外轮廓。太小或触及画面边缘时，
  // 轮廓不足以确定完整方块的尺寸和朝向。
  // 按面积找到最可能对应方块的轮廓。
  const auto largest = std::max_element(contours.begin(), contours.end(),
    [](const auto & left, const auto & right) {
      // 比较两个候选轮廓的面积。
      return cv::contourArea(left) < cv::contourArea(right);
    });
  // 排除面积不足 100 像素的轮廓。
  if (cv::contourArea(*largest) < 100) {
    // 报告红色区域过小。
    throw std::runtime_error("目标颜色区域太小");
  }
  // 获取主轮廓的像素边界。
  const auto bounds = cv::boundingRect(*largest);
  // 判断主轮廓是否过于靠近图像边缘。
  if (bounds.x <= 1 || bounds.y <= 1 ||
    bounds.br().x >= mask.cols - 1 || bounds.br().y >= mask.rows - 1)
  {
    // 报告画面可能裁掉了方块。
    throw std::runtime_error("方块超出画面边界");
  }

  // 只填充主轮廓，再向内腐蚀一圈，减少方块边缘混入的桌面深度。
  // 清空掩膜，准备只保留主轮廓。
  mask.setTo(0);
  // 用白色填满主轮廓内部。
  cv::drawContours(
    mask, contours, static_cast<int>(largest - contours.begin()), cv::Scalar(255), cv::FILLED);
  // 腐蚀掩膜，避开深度混合的边缘像素。
  cv::erode(mask, mask, kernel);
  // 返回用于筛选深度的二值掩膜。
  return mask;
}

// 2. 过滤无效深度，把掩膜内的有效像素反投影为相机系三维点。
std::vector<cv::Point3d> back_project(
  const cv::Mat & depth, const cv::Mat & mask, const cv::Matx33d & camera_matrix)
{
  // 16 位整数深度由毫米换算成米；32 位浮点深度已采用米。
  // 准备用米表示的深度矩阵。
  cv::Mat metres;
  // 按输入编码选择深度比例，并统一为双精度。
  depth.convertTo(metres, CV_64F, depth.type() == CV_16UC1 ? 0.001 : 1.0);

  // 距离范围与仿真相机一致。inRange 会排除 NaN、无穷值和零深度。
  // 分别保存有效距离掩膜和目标像素掩膜。
  cv::Mat valid_depth, valid_pixels;
  // 筛选 0.05 至 5 米范围的深度。
  cv::inRange(metres, cv::Scalar(0.05), cv::Scalar(5.0), valid_depth);
  // 只保留目标颜色区域内距离有效的像素。
  cv::bitwise_and(valid_depth, mask, valid_pixels);
  // 准备记录像素坐标。
  std::vector<cv::Point> pixels;
  // 抽取掩膜中所有非零像素的位置。
  cv::findNonZero(valid_pixels, pixels);
  // 像素不足时无法可靠地拟合顶面，报告定位失败，由上层尝试新帧。
  // 检查有效像素数量是否够拟合顶面。
  if (pixels.size() < 50) {
    // 报告本帧的目标深度不足。
    throw std::runtime_error("目标颜色区域的有效深度点不足");
  }

  // undistortPoints 输出归一化成像坐标。内参 K 对应当前 RGB-D 光学帧，
  // 仿真图像无畸变，故传入空畸变参数。输出等价于 ((u-cx)/fx, (v-cy)/fy)。
  // 准备双精度像素数据。
  cv::Mat pixels_double;
  // 将整数像素坐标转换成双精度。
  cv::Mat(pixels).convertTo(pixels_double, CV_64F);
  // 保存按相机内参归一化后的二维坐标。
  std::vector<cv::Point2d> normalized;
  // 用相机内参把像素转换成归一化方向。
  cv::undistortPoints(pixels_double, normalized, camera_matrix, cv::noArray());

  // 深度图的值是沿光轴的 Z。把归一化方向乘以对应像素的 Z，
  // 得到相机坐标点 (X, Y, Z)，其中 X 指向画面右侧、Y 指向下方。
  // 准备接收反投影后的三维点。
  std::vector<cv::Point3d> camera_points;
  // 按有效像素数预留内存。
  camera_points.reserve(pixels.size());
  // 逐个反投影有效的目标像素。
  for (size_t i = 0; i < pixels.size(); ++i) {
    // 读取该像素沿相机光轴的深度。
    const double z = metres.at<double>(pixels[i]);
    // 用深度缩放归一化坐标，得到三维点。
    camera_points.emplace_back(normalized[i].x * z, normalized[i].y * z, z);
  }
  // 返回相机坐标系下的点云。
  return camera_points;
}
}  // namespace

const char * cube_color_name(CubeColor color)
{
  switch (color) {
    case CubeColor::Red: return "red";
    case CubeColor::Yellow: return "yellow";
    case CubeColor::Blue: return "blue";
  }
  throw std::invalid_argument("未知工件颜色");
}

CubeDetection detect_cube(
  const cv::Mat & bgr, const cv::Mat & depth, const cv::Matx33d & camera_matrix,
  const cv::Vec3d & up_camera, double top_height, CubeColor color)
{
  // 彩色像素和深度像素必须一一对应，输入格式错误时立即终止本帧计算。
  // 核对颜色格式、深度格式和两图尺寸。
  if (bgr.empty() || bgr.type() != CV_8UC3 || depth.size() != bgr.size() ||
    (depth.type() != CV_32FC1 && depth.type() != CV_16UC1))
  {
    // 报告输入图像无法配对计算。
    throw std::runtime_error("彩色图或深度图的尺寸、编码不符合视觉模块要求");
  }
  // 找出指定颜色方块的像素区域。
  const auto mask = cube_mask(bgr, color);
  // 将区域内的有效深度投影到三维。
  const auto camera_points = back_project(depth, mask, camera_matrix);

  // 3. 在相机光学系下筛选顶面。点积是点在向上方向的投影，
  // 与顶面先验相差 8 mm 内的点用于拟合；侧面和桌面点会被大部分剔除。
  // 分别保存点的高度投影与顶面掩膜。
  cv::Mat heights, top_mask;
  // 显式构造 N×1 的点矩阵，使输出掩膜的行号与三维点的下标一致。
  // 沿向上方向投影点云，得到每个点的高度。
  cv::transform(cv::Mat(camera_points), heights,
    cv::Matx13d(up_camera[0], up_camera[1], up_camera[2]));
  // 选择在顶面先验上下 8 mm 内的点。
  cv::inRange(heights, cv::Scalar(top_height - 0.008), cv::Scalar(top_height + 0.008), top_mask);
  // 准备保存通过高度筛选的下标。
  std::vector<cv::Point> top_indices;
  // 取出掩膜里所有顶面点的位置。
  cv::findNonZero(top_mask, top_indices);
  // 检查顶面点是否足以拟合矩形。
  if (top_indices.size() < 50) {
    // 报告顶面深度点不足。
    throw std::runtime_error("方块顶面的有效深度点不足");
  }

  // 4. 在相机系中建立与顶面平行的两个单位向量，定义矩形拟合的二维坐标。
  // 取投影后长度较大的相机轴，避免该轴与法向平行时精度下降。
  // 选择与顶面法向夹角较大的参考轴。
  const cv::Vec3d reference = std::abs(up_camera[0]) < std::abs(up_camera[1]) ?
    cv::Vec3d(1, 0, 0) : cv::Vec3d(0, 1, 0);
  // 去掉参考轴沿法向的分量并归一化。
  const auto x_axis = cv::normalize(reference - up_camera * up_camera.dot(reference));
  // 用叉积得到顶面内的另一条轴。
  const auto y_axis = up_camera.cross(x_axis);
  // 保存顶面点在平面内的二维坐标。
  std::vector<cv::Point2f> top_xy;
  // 保存顶面点沿法向的高度。
  std::vector<double> top_heights;
  // 为拟合点预留内存。
  top_xy.reserve(top_indices.size());
  // 为高度样本预留内存。
  top_heights.reserve(top_indices.size());
  // 逐个读取被选中的顶面点。
  for (const auto & index : top_indices) {
    // 高度掩膜只有一列，非零像素的行号就是原三维点的下标。
    // 按掩膜行号取回原始三维点。
    const auto & p = camera_points[index.y];
    // 将点转换成便于做点积的向量。
    const cv::Vec3d point(p.x, p.y, p.z);
    // 对平面两条轴投影，得到二维坐标。
    top_xy.emplace_back(x_axis.dot(point), y_axis.dot(point));
    // 保存当前点的法向高度。
    top_heights.push_back(heights.at<double>(index.y));
  }

  // 5. 最小外接矩形给出顶面中心和边方向。尺寸检查排除轮廓残缺的情况。
  // 拟合包围顶面点的最小面积矩形。
  const auto rectangle = cv::minAreaRect(top_xy);
  // 核对拟合矩形的长宽是否符合方块尺寸。
  if (rectangle.size.width <= 0.035 || rectangle.size.width >= 0.065 ||
    rectangle.size.height <= 0.035 || rectangle.size.height >= 0.065)
  {
    // 拒绝尺寸异常的检测结果。
    throw std::runtime_error("视觉尺寸与 50 mm 方块不匹配");
  }
  // 准备用于读取中位数的高度矩阵。
  cv::Mat sorted_heights;
  // 将高度样本从低到高排序。
  cv::sort(cv::Mat(top_heights), sorted_heights, cv::SORT_EVERY_COLUMN | cv::SORT_ASCENDING);
  // 沿法向向下减半边长得到几何中心，沿矩形边构造方块的右手坐标系。
  // 从顶面高度中位数减半个边长。
  const double center_height = sorted_heights.at<double>(sorted_heights.rows / 2) - cube_size / 2;
  // 合成方块几何中心的三维坐标。
  const auto center = x_axis * rectangle.center.x + y_axis * rectangle.center.y +
    up_camera * center_height;
  // OpenCV 返回度数，转换为弧度后由矩形边构造 X 轴，再用叉积得到 Y 轴。
  // 将 OpenCV 的角度从度换算为弧度。
  const double angle = rectangle.angle * CV_PI / 180;
  // 沿拟合矩形的一条边建立方块 X 轴。
  const auto cube_x = x_axis * std::cos(angle) + y_axis * std::sin(angle);
  // 通过右手叉积建立方块 Y 轴。
  const auto cube_y = up_camera.cross(cube_x);
  // 返回中心和以三条方块轴为列的旋转矩阵。
  return {cv::Point3d(center), cv::Matx33d(
    cube_x[0], cube_y[0], up_camera[0],
    cube_x[1], cube_y[1], up_camera[1],
    cube_x[2], cube_y[2], up_camera[2])};
}
}  // namespace armrobot_visual_pick
