// RGB-D 观测模块的 ROS 实现，负责把传感器消息转换为一次可用于抓取的目标位姿。
// 从关节位置反馈确认停稳，用时间同步的彩色图和深度图进行定位。
// 用图像时刻的法兰 TF 与手眼外参建立相机到基座的变换，再把视觉结果转换到基座。
// T_A_B 表示从 B 到 A。OpenCV 的相机系定位交给 cube_vision.cpp。

#include "rgbd_observation.hpp"

#include "cube_vision.hpp"
#include "pick_motion.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <thread>
#include <utility>

#include <cv_bridge/cv_bridge.h>
#include <nlohmann/json.hpp>
#include <opencv2/core/eigen.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

namespace armrobot_visual_pick
{
using namespace std::chrono_literals;

namespace
{
// flange 连接运行时正运动学与手眼外参。camera 使用 ROS 光学帧的轴约定。
constexpr char flange[] = "flange";
constexpr char camera[] = "wrist_depth_camera_optical_frame";

// 当前步骤失败就结束本轮抓取，避免后续使用无效目标或轨迹。
void require(bool success, const std::string & message)
{
  if (!success) {
    throw std::runtime_error(message);
  }
}

Eigen::Isometry3d read_handeye(const std::string & filename)
{
  // 标定 JSON 中的矩阵把相机光学帧坐标转换到 flange。
  std::ifstream input(filename);
  require(input.good(), "无法读取手眼标定文件 " + filename);
  const auto report = nlohmann::json::parse(input);
  require(report.at("camera_frame") == camera, "手眼外参的相机坐标系不匹配");
  //   // 文件中的方向是 camera → flange，读取时用矩阵行列索引保持原有顺序。
  const auto & values = report.at("T_flange_camera");
  require(values.size() == 4, "手眼外参必须是 4×4 矩阵");
  Eigen::Matrix4d matrix;
  for (int row = 0; row < 4; ++row) {
    require(values.at(row).size() == 4, "手眼外参必须是 4×4 矩阵");
    for (int column = 0; column < 4; ++column) {
      matrix(row, column) = values.at(row).at(column).get<double>();
    }
  }
  // 刚体变换的最后一行是 [0, 0, 0, 1]，旋转须正交且行列式为 +1。
  const Eigen::Matrix3d rotation = matrix.topLeftCorner<3, 3>();
  require(
    matrix.allFinite() && matrix.row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1)) &&
    (rotation.transpose() * rotation).isApprox(Eigen::Matrix3d::Identity(), 1e-5) &&
    std::abs(rotation.determinant() - 1.0) < 1e-5,
    "手眼外参不是有效的刚体变换");
  return Eigen::Isometry3d(matrix);
}
}  // namespace

RgbdObservation::RgbdObservation(const rclcpp::Node::SharedPtr & node)
: node_(node),
  buffer_(node_->get_clock()),
  listener_(buffer_, node_, false),
  flange_camera_(read_handeye(node_->declare_parameter<std::string>(
    "calibration_file", "src/armrobot_debug_ui/data/handeye_calibration_result.json")))
{
  // 主线程可等待 TF，ROS 执行器线程负责把变换写入缓存。
  buffer_.setUsingDedicatedThread(true);
  // 与 Gazebo 图像发布器使用可靠 QoS。同步器最多允许 30 ms 的帧间差。
  const std::string prefix = "/wrist_depth_camera/camera/";
  const auto camera_qos = rclcpp::QoS(5).reliable();
  //   // 同步队列暂存尚未配对的帧，限制最大时间差后才更新两张图的缓存。
  auto policy = SyncPolicy(10);
  policy.setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.03));
  rgb_.subscribe(node_.get(), prefix + "image_raw", camera_qos.get_rmw_qos_profile());
  depth_.subscribe(node_.get(), prefix + "depth/image_raw", camera_qos.get_rmw_qos_profile());
  synchronizer_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(
    static_cast<const SyncPolicy &>(policy), rgb_, depth_);
  synchronizer_->registerCallback(&RgbdObservation::store_frames, this);
  // 单独保存两路 CameraInfo，并在定位前核对坐标系、分辨率和相机模型。
  rgb_info_ = node_->create_subscription<CameraInfo>(prefix + "camera_info", camera_qos,
      [this](CameraInfo::ConstSharedPtr info) {
        std::lock_guard<std::mutex> lock(mutex_);
        frames_.rgb_info = info;
      });
  depth_info_ = node_->create_subscription<CameraInfo>(prefix + "depth/camera_info", camera_qos,
      [this](CameraInfo::ConstSharedPtr info) {
        std::lock_guard<std::mutex> lock(mutex_);
        frames_.depth_info = info;
      });
  //   // 从关节反馈中跟踪六轴位置变化，为观察位采样提供停稳依据。
  joints_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::JointState::ConstSharedPtr state) {
      // Gazebo 的速度反馈在位置保持时仍可能有抖动。
      // 只看 UR5 六轴的位置，并与稳定窗口起点比较，避免慢速漂移被误判为停稳。
      std::map<std::string, double> positions;
      for (size_t i = 0; i < state->name.size() && i < state->position.size(); ++i) {
        if (observation_joints.count(state->name[i]) && std::isfinite(state->position[i])) {
          positions.emplace(state->name[i], state->position[i]);
        }
      }
      if (positions.size() != observation_joints.size()) {
        return;
      }
      //       // 首次采样、反馈中断或任一关节移动超过 0.001 rad 时重新开始计时。
      const auto now = Clock::now();
      std::lock_guard<std::mutex> lock(mutex_);
      if (settling_reference_.empty() || now - last_joint_update_ >= 500ms ||
        std::any_of(positions.begin(), positions.end(), [&](const auto & joint) {
          return std::abs(joint.second - settling_reference_.at(joint.first)) > 0.001;
        }))
      {
        settling_reference_ = std::move(positions);
        last_position_change_ = now;
      }
      last_joint_update_ = now;
    });
  // RViz 可以订阅 ~/target 查看定位结果。节点存活期间，新订阅者可收到最近一次标记。
  marker_ = node_->create_publisher<visualization_msgs::msg::Marker>(
    "~/target", rclcpp::QoS(1).transient_local());
}

void RgbdObservation::store_frames(const Image::ConstSharedPtr & rgb, const Image::ConstSharedPtr & depth)
{
  // 一次写入配对的两张图，避免主线程读到来自不同配对的图像。
  std::lock_guard<std::mutex> lock(mutex_);
  frames_.rgb = rgb;
  frames_.depth = depth;
}

Eigen::Isometry3d RgbdObservation::observe_target()
{
  // 确认停稳后读取最近配对的图像。法兰 TF 由 robot_state_publisher
  // 根据实测关节角执行正运动学后发布，查询时使用 RGB 图像的时间戳。
  // 用单调时间限制整段等待，用 ROS 时间判断图像新旧并查询同一时刻的 TF。
  //   // 12 秒内反复尝试，配对、TF 或检测尚未就绪时可等待下一帧。
  const auto deadline = Clock::now() + 12s;
  const auto after_motion = Clock::now();
  const auto after_stamp = node_->now();
  std::string reason = "未收到新鲜的六轴关节位置反馈";
  std::string detection_error;
  RCLCPP_INFO(node_->get_logger(), "已到观察位，等待关节位置稳定并采集 RGB-D");
  rclcpp::Time last_stamp(0, 0, node_->get_clock()->get_clock_type());
  while (rclcpp::ok() && Clock::now() < deadline) {
    //     // 锁内只复制消息指针，图像处理在锁外进行，回调可以继续接收下一帧。
    Frames sample;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto now = Clock::now();
      if (now - last_joint_update_ >= 500ms) {
        reason = "未收到新鲜的六轴关节位置反馈";
      } else if (now - std::max(after_motion, last_position_change_) >= 500ms) {
        // 到位后观察至少 500 ms，六轴相对窗口起点的变化量均须小于等于 0.001 rad。
        sample = frames_;
        reason = "缺少配对的 RGB-D 图像或相机内参";
      } else {
        reason = "六轴关节位置还未稳定";
      }
    }
    if (sample.rgb && sample.depth && sample.rgb_info && sample.depth_info) {
      const rclcpp::Time stamp(sample.rgb->header.stamp, after_stamp.get_clock_type());
      const rclcpp::Time depth_stamp(sample.depth->header.stamp, after_stamp.get_clock_type());
      // 两张图均需要晚于观察位轨迹执行完成的时间。RGB 图距当前不超过 0.5 秒，
      // last_stamp 确保每个候选时间戳只尝试一次，失败后等下一对图像。
      if (stamp > after_stamp && depth_stamp > after_stamp && stamp > last_stamp &&
        node_->now() - stamp < rclcpp::Duration::from_seconds(0.5))
      {
        last_stamp = stamp;
        try {
          // T_base_camera(t) = T_base_flange(t) * T_flange_camera。
          // 前一项是该图像时刻的正运动学结果，后一项是标定得出的固定外参。
          //           // TF 查询最多等待 200 ms，时间戳始终来自当前 RGB 帧。
          const auto base_flange = buffer_.lookupTransform(base_frame, flange, stamp, 200ms);
          return detect_target(sample, tf2::transformToEigen(base_flange) * flange_camera_);
        } catch (const std::exception & error) {
          detection_error = error.what();
        }
      } else {
        reason = "没有收到观察位到位后采集的新鲜 RGB-D 图像";
      }
    }
    std::this_thread::sleep_for(30ms);
  }
  //   // 超时优先报告最近一次真实检测错误；还未开始检测时报告卡在哪个输入条件。
  throw std::runtime_error(
    "观察位未获得有效红方块定位：" + (detection_error.empty() ? reason : detection_error));
}

// ROS 图像、相机模型和 TF 与独立 OpenCV 处理流程的交接处。
Eigen::Isometry3d RgbdObservation::detect_target(const Frames & sample, const Eigen::Isometry3d & base_camera)
{
  // 当前 Gazebo 相机使用同一个光学帧和针孔模型。只有检查通过，
  // 才允许把 RGB 像素索引直接用于访问深度。
  const auto & info = *sample.rgb_info;
  const auto & depth_info = *sample.depth_info;
  require(sample.rgb->header.frame_id == camera && sample.depth->header.frame_id == camera &&
    info.header.frame_id == camera && depth_info.header.frame_id == camera &&
    sample.rgb->width == sample.depth->width && sample.rgb->height == sample.depth->height &&
    info.width == sample.rgb->width && info.height == sample.rgb->height &&
    depth_info.width == info.width && depth_info.height == info.height &&
    info.k == depth_info.k && info.k[0] > 0 && info.k[4] > 0 &&
    std::all_of(info.d.begin(), info.d.end(), [](double value) {return value == 0.0;}) &&
    std::all_of(depth_info.d.begin(), depth_info.d.end(), [](double value) {return value == 0.0;}),
    "RGB 和深度的光学帧、内参或尺寸不一致");
  //   // 彩色图统一为 BGR8，深度保持原始编码，交给视觉模块判断单位。
  const auto bgr = cv_bridge::toCvShare(sample.rgb, "bgr8");
  const auto depth = cv_bridge::toCvShare(sample.depth);
  const cv::Matx33d camera_matrix(info.k.data());

  // 桌面在基座 Z=0，50 mm 方块的顶面在基座 Z=0.05 m。
  // 将顶面平面方程改写到相机系，只把法向和标量高度交给 OpenCV。
  // 对任意相机系点 p，基座高度是 up.dot(p) + 相机原点的基座 Z。
  const Eigen::Vector3d up = base_camera.linear().row(2).transpose();
  const auto result = armrobot_visual_pick::detect_red_cube(
    bgr->image, depth->image, camera_matrix, cv::Vec3d(up.x(), up.y(), up.z()),
    cube_size - base_camera.translation().z());

  // OpenCV 输出整个 T_camera_cube。节点左乘 T_base_camera 一次，
  // 得到 MoveIt 所需的基座系位姿，中心和旋转同时完成转换。
  Eigen::Isometry3d camera_cube = Eigen::Isometry3d::Identity();
  Eigen::Matrix3d rotation;
  cv::cv2eigen(result.rotation_camera_cube, rotation);
  camera_cube.linear() = rotation;
  camera_cube.translation() = Eigen::Vector3d(
    result.center_camera.x, result.center_camera.y, result.center_camera.z);
  const Eigen::Isometry3d base_cube = base_camera * camera_cube;
  const auto c = camera_cube.translation();
  const auto b = base_cube.translation();
  RCLCPP_INFO(node_->get_logger(),
    "方块中心 camera=(%.4f, %.4f, %.4f) m，base=(%.4f, %.4f, %.4f) m",
    c.x(), c.y(), c.z(), b.x(), b.y(), b.z());
  return base_cube;
}

// RViz 标记与 MoveIt 使用同一个基座系下的位姿。
void RgbdObservation::publish_target(const Eigen::Isometry3d & base_cube)
{
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = base_frame;
  marker.header.stamp = node_->now();
  marker.ns = "visual_pick";
  marker.type = marker.CUBE;
  marker.action = marker.ADD;
  marker.pose = tf2::toMsg(base_cube);
  marker.scale.x = marker.scale.y = marker.scale.z = cube_size;
  marker.color.r = 1.0;
  marker.color.a = 0.5;
  //   // 标记与 MoveIt 使用同一个位姿，便于在 RViz 对照视觉定位和规划目标。
  marker_->publish(marker);
}
}  // namespace armrobot_visual_pick
