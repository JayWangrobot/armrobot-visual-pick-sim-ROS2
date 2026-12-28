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
// 指定手眼标定使用的法兰坐标系。
constexpr char flange[] = "flange";
// 指定接收图像的相机光学坐标系。
constexpr char camera[] = "wrist_depth_camera_optical_frame";

// 当前步骤失败就结束本轮抓取，避免后续使用无效目标或轨迹。
void require(bool success, const std::string & message)
{
  // 检查当前步骤是否通过。
  if (!success) {
    // 将错误交给上层处理。
    throw std::runtime_error(message);
  }
}

// 从标定文件加载相机到法兰的外参。
Eigen::Isometry3d read_handeye(const std::string & filename)
{
  // 标定 JSON 中的矩阵把相机光学帧坐标转换到 flange。
  // 打开手眼标定 JSON 文件。
  std::ifstream input(filename);
  // 读取前检查文件是否可用。
  require(input.good(), "无法读取手眼标定文件 " + filename);
  // 将文件内容解析为 JSON 对象。
  const auto report = nlohmann::json::parse(input);
  // 核对标定使用的相机帧名称。
  require(report.at("camera_frame") == camera, "手眼外参的相机坐标系不匹配");
  // 文件中的方向是 camera → flange，读取时用矩阵行列索引保持原有顺序。
  // 取出相机到法兰的矩阵。
  const auto & values = report.at("T_flange_camera");
  // 检查矩阵是否有四行。
  require(values.size() == 4, "手眼外参必须是 4×4 矩阵");
  // 准备存放齐次变换的数值矩阵。
  Eigen::Matrix4d matrix;
  // 逐行遍历 JSON 中的矩阵。
  for (int row = 0; row < 4; ++row) {
    // 检查该行是否包含四列。
    require(values.at(row).size() == 4, "手眼外参必须是 4×4 矩阵");
    // 逐列读取当前行的元素。
    for (int column = 0; column < 4; ++column) {
      // 把 JSON 数字复制到 Eigen 矩阵。
      matrix(row, column) = values.at(row).at(column).get<double>();
    }
  }
  // 刚体变换的最后一行是 [0, 0, 0, 1]，旋转须正交且行列式为 +1。
  // 提取左上角的 3×3 旋转部分。
  const Eigen::Matrix3d rotation = matrix.topLeftCorner<3, 3>();
  // 检查有限值、齐次末行和旋转矩阵约束。
  require(
    matrix.allFinite() && matrix.row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1)) &&
    (rotation.transpose() * rotation).isApprox(Eigen::Matrix3d::Identity(), 1e-5) &&
    std::abs(rotation.determinant() - 1.0) < 1e-5,
    "手眼外参不是有效的刚体变换");
  // 将通过校验的矩阵作为刚体外参返回。
  return Eigen::Isometry3d(matrix);
}
}  // namespace

// 建立观测模块及其 ROS 资源。
RgbdObservation::RgbdObservation(const rclcpp::Node::SharedPtr & node)
: node_(node),
  // 用节点时钟建立 TF 缓冲区。
  buffer_(node_->get_clock()),
  // 将 TF 监听器接入节点的执行器。
  listener_(buffer_, node_, false),
  // 声明标定文件参数并读入手眼外参。
  flange_camera_(read_handeye(node_->declare_parameter<std::string>(
    "calibration_file", "src/armrobot_debug_ui/data/handeye_calibration_result.json")))
{
  // 主线程可等待 TF，ROS 执行器线程负责把变换写入缓存。
  // 告知 TF 缓冲区会有独立线程处理回调。
  buffer_.setUsingDedicatedThread(true);
  // 与 Gazebo 图像发布器使用可靠 QoS。同步器最多允许 30 ms 的帧间差。
  // 设置腕部相机的话题前缀。
  const std::string prefix = "/wrist_depth_camera/camera/";
  // 使用与相机图像发布端匹配的可靠传输。
  const auto camera_qos = rclcpp::QoS(5).reliable();
  // 同步队列暂存尚未配对的帧，限制最大时间差后才更新两张图的缓存。
  // 配置约十帧的近似同步队列。
  auto policy = SyncPolicy(10);
  // 限制一对图像的时间戳相差不超过 30 ms。
  policy.setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.03));
  // 订阅腕部相机的原始彩色图。
  rgb_.subscribe(node_.get(), prefix + "image_raw", camera_qos.get_rmw_qos_profile());
  // 订阅与彩色图配对的原始深度图。
  depth_.subscribe(node_.get(), prefix + "depth/image_raw", camera_qos.get_rmw_qos_profile());
  // 用两个图像订阅创建近似同步器。
  synchronizer_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(
    static_cast<const SyncPolicy &>(policy), rgb_, depth_);
  // 将配对完成的图像交给缓存回调。
  synchronizer_->registerCallback(&RgbdObservation::store_frames, this);
  // 单独保存两路 CameraInfo，并在定位前核对坐标系、分辨率和相机模型。
  // 订阅彩色相机内参。
  rgb_info_ = node_->create_subscription<CameraInfo>(prefix + "camera_info", camera_qos,
      [this](CameraInfo::ConstSharedPtr info) {
        // 加锁以保护共享相机参数。
        std::lock_guard<std::mutex> lock(mutex_);
        // 保存最近收到的彩色相机参数。
        frames_.rgb_info = info;
      });
  // 订阅深度相机内参。
  depth_info_ = node_->create_subscription<CameraInfo>(prefix + "depth/camera_info", camera_qos,
      [this](CameraInfo::ConstSharedPtr info) {
        // 加锁以保护共享相机参数。
        std::lock_guard<std::mutex> lock(mutex_);
        // 保存最近收到的深度相机参数。
        frames_.depth_info = info;
      });
  // 从关节反馈中跟踪六轴位置变化，为观察位采样提供停稳依据。
  // 使用传感器 QoS 接收关节状态。
  joints_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::JointState::ConstSharedPtr state) {
      // Gazebo 的速度反馈在位置保持时仍可能有抖动。
      // 只看 UR5 六轴的位置，并与稳定窗口起点比较，避免慢速漂移被误判为停稳。
      // 准备存放有效的 UR5 六轴角度。
      std::map<std::string, double> positions;
      // 同时遍历消息中有名称和位置的关节。
      for (size_t i = 0; i < state->name.size() && i < state->position.size(); ++i) {
        // 只接收观察位使用的六轴及有限角度。
        if (observation_joints.count(state->name[i]) && std::isfinite(state->position[i])) {
          // 按关节名保存位置反馈。
          positions.emplace(state->name[i], state->position[i]);
        }
      }
      // 检查这一帧是否覆盖全部六个轴。
      if (positions.size() != observation_joints.size()) {
        // 丢弃不完整的关节反馈。
        return;
      }
      // 首次采样、反馈中断或任一关节移动超过 0.001 rad 时重新开始计时。
      // 读取单调时钟来衡量停稳时间。
      const auto now = Clock::now();
      // 锁住停稳参考值和关节时间戳。
      std::lock_guard<std::mutex> lock(mutex_);
      // 在缺少参考、反馈中断或位置超差时重置窗口。
      if (settling_reference_.empty() || now - last_joint_update_ >= 500ms ||
        std::any_of(positions.begin(), positions.end(), [&](const auto & joint) {
          // 将本次位置与窗口起点的同名关节角比较。
          return std::abs(joint.second - settling_reference_.at(joint.first)) > 0.001;
        }))
      {
        // 用最新位置作为停稳参考。
        settling_reference_ = std::move(positions);
        // 记录新稳定窗口的起始时间。
        last_position_change_ = now;
      }
      // 更新最后一次完整关节反馈的时间。
      last_joint_update_ = now;
    });
  // RViz 可以订阅 ~/target 查看定位结果。节点存活期间，新订阅者可收到最近一次标记。
  // 创建保存最近一帧目标标记的发布器。
  marker_ = node_->create_publisher<visualization_msgs::msg::Marker>(
    "~/target", rclcpp::QoS(1).transient_local());
}

void RgbdObservation::store_frames(const Image::ConstSharedPtr & rgb, const Image::ConstSharedPtr & depth)
{
  // 一次写入配对的两张图，避免主线程读到来自不同配对的图像。
  // 一次加锁保护整对图像。
  std::lock_guard<std::mutex> lock(mutex_);
  // 缓存同步后的彩色图指针。
  frames_.rgb = rgb;
  // 缓存同步后的深度图指针。
  frames_.depth = depth;
}

Eigen::Isometry3d RgbdObservation::observe_target(CubeColor color)
{
  // 确认停稳后读取最近配对的图像。法兰 TF 由 robot_state_publisher
  // 根据实测关节角执行正运动学后发布，查询时使用 RGB 图像的时间戳。
  // 用单调时间限制整段等待，用 ROS 时间判断图像新旧并查询同一时刻的 TF。
  // 12 秒内反复尝试，配对、TF 或检测尚未就绪时可等待下一帧。
  // 设置本轮观测的最晚结束时间。
  const auto deadline = Clock::now() + 12s;
  // 记录开始等待停稳的单调时间。
  const auto after_motion = Clock::now();
  // 记录可接受图像的 ROS 时间下限。
  const auto after_stamp = node_->now();
  // 保存尚未获得定位的输入条件。
  std::string reason = "未收到新鲜的六轴关节位置反馈";
  // 保存最近一次定位异常的原因。
  std::string detection_error;
  // 提示正在等待停稳与采样。
  RCLCPP_INFO(node_->get_logger(), "已到观察位，等待关节位置稳定并采集 RGB-D");
  // 初始化已尝试图像的时间戳。
  rclcpp::Time last_stamp(0, 0, node_->get_clock()->get_clock_type());
  // 在 ROS 运行且未超时时反复取样。
  while (rclcpp::ok() && Clock::now() < deadline) {
    // 锁内只复制消息指针，图像处理在锁外进行，回调可以继续接收下一帧。
    // 准备本轮只读的 RGB-D 快照。
    Frames sample;
    {
      // 加锁读取关节时刻和图像缓存。
      std::lock_guard<std::mutex> lock(mutex_);
      // 获取当前单调时间。
      const auto now = Clock::now();
      // 判断六轴反馈是否已经过期。
      if (now - last_joint_update_ >= 500ms) {
        // 记录阻塞在缺少关节反馈。
        reason = "未收到新鲜的六轴关节位置反馈";
      // 判断到位后是否已持续停稳至少 500 ms。
      } else if (now - std::max(after_motion, last_position_change_) >= 500ms) {
        // 到位后观察至少 500 ms，六轴相对窗口起点的变化量均须小于等于 0.001 rad。
        // 拷贝最新同步样本供锁外处理。
        sample = frames_;
        // 在任一图像或内参缺失时报告输入不完整。
        reason = "缺少配对的 RGB-D 图像或相机内参";
      } else {
        // 记录阻塞在机械臂尚未停稳。
        reason = "六轴关节位置还未稳定";
      }
    }
    // 确认两张图和两份内参都已就绪。
    if (sample.rgb && sample.depth && sample.rgb_info && sample.depth_info) {
      // 读取彩色图的 ROS 时间戳。
      const rclcpp::Time stamp(sample.rgb->header.stamp, after_stamp.get_clock_type());
      // 读取深度图的 ROS 时间戳。
      const rclcpp::Time depth_stamp(sample.depth->header.stamp, after_stamp.get_clock_type());
      // 两张图均需要晚于观察位轨迹执行完成的时间。RGB 图距当前不超过 0.5 秒，
      // last_stamp 确保每个候选时间戳只尝试一次，失败后等下一对图像。
      // 只接受到位后的新鲜图像，并跳过已尝试过的配对。
      if (stamp > after_stamp && depth_stamp > after_stamp && stamp > last_stamp &&
        node_->now() - stamp < rclcpp::Duration::from_seconds(0.5))
      {
        // 标记本次已尝试的彩色帧。
        last_stamp = stamp;
        // 单独捕获此图像的 TF 或定位异常。
        try {
          // T_base_camera(t) = T_base_flange(t) * T_flange_camera。
          // 前一项是该图像时刻的正运动学结果，后一项是标定得出的固定外参。
          // TF 查询最多等待 200 ms，时间戳始终来自当前 RGB 帧。
          // 按彩色图时间查询法兰在基座下的变换。
          const auto base_flange = buffer_.lookupTransform(base_frame, flange, stamp, 200ms);
          // 合成相机外参，检测并返回基座系目标。
          return detect_target(sample, tf2::transformToEigen(base_flange) * flange_camera_, color);
        } catch (const std::exception & error) {
          // 暂存本次定位错误，供超时诊断。
          detection_error = error.what();
        }
      } else {
        // 报告当前图像太旧或已尝试。
        reason = "没有收到观察位到位后采集的新鲜 RGB-D 图像";
      }
    }
    // 短暂等待后再读取回调更新的数据。
    std::this_thread::sleep_for(30ms);
  }
  // 超时优先报告最近一次真实检测错误；还未开始检测时报告卡在哪个输入条件。
  // 抛出本轮观测最具体的失败原因。
  throw ObservationError(
    std::string(cube_color_name(color)) + " 工件定位失败：" + (detection_error.empty() ? reason : detection_error));
}

// ROS 图像、相机模型和 TF 与独立 OpenCV 处理流程的交接处。
Eigen::Isometry3d RgbdObservation::detect_target(const Frames & sample, const Eigen::Isometry3d & base_camera, CubeColor color)
{
  // 当前 Gazebo 相机使用同一个光学帧和针孔模型。只有检查通过，
  // 才允许把 RGB 像素索引直接用于访问深度。
  // 取出彩色相机内参消息。
  const auto & info = *sample.rgb_info;
  // 取出深度相机内参消息。
  const auto & depth_info = *sample.depth_info;
  // 检查光学帧、分辨率、针孔内参和零畸变是否一致。
  require(sample.rgb->header.frame_id == camera && sample.depth->header.frame_id == camera &&
    info.header.frame_id == camera && depth_info.header.frame_id == camera &&
    sample.rgb->width == sample.depth->width && sample.rgb->height == sample.depth->height &&
    info.width == sample.rgb->width && info.height == sample.rgb->height &&
    depth_info.width == info.width && depth_info.height == info.height &&
    info.k == depth_info.k && info.k[0] > 0 && info.k[4] > 0 &&
    std::all_of(info.d.begin(), info.d.end(), [](double value) {return value == 0.0;}) &&
    std::all_of(depth_info.d.begin(), depth_info.d.end(), [](double value) {return value == 0.0;}),
    "RGB 和深度的光学帧、内参或尺寸不一致");
  // 彩色图统一为 BGR8，深度保持原始编码，交给视觉模块判断单位。
  // 将彩色 ROS 消息转换到 BGR8 图像。
  const auto bgr = cv_bridge::toCvShare(sample.rgb, "bgr8");
  // 保留深度消息的原始编码。
  const auto depth = cv_bridge::toCvShare(sample.depth);
  // 将相机内参数组包装为 OpenCV 矩阵。
  const cv::Matx33d camera_matrix(info.k.data());

  // 桌面在基座 Z=0，50 mm 方块的顶面在基座 Z=0.05 m。
  // 将顶面平面方程改写到相机系，只把法向和标量高度交给 OpenCV。
  // 对任意相机系点 p，基座高度是 up.dot(p) + 相机原点的基座 Z。
  // 把基座向上的方向表示在相机坐标系中。
  const Eigen::Vector3d up = base_camera.linear().row(2).transpose();
  // 使用图像、内参和顶面先验检测方块。
  const auto result = armrobot_visual_pick::detect_cube(
    bgr->image, depth->image, camera_matrix, cv::Vec3d(up.x(), up.y(), up.z()),
    cube_size - base_camera.translation().z(), color);

  // OpenCV 输出整个 T_camera_cube。节点左乘 T_base_camera 一次，
  // 得到 MoveIt 所需的基座系位姿，中心和旋转同时完成转换。
  // 建立相机系下的单位齐次变换。
  Eigen::Isometry3d camera_cube = Eigen::Isometry3d::Identity();
  // 准备接收 Eigen 格式的旋转矩阵。
  Eigen::Matrix3d rotation;
  // 将 OpenCV 旋转矩阵转换到 Eigen。
  cv::cv2eigen(result.rotation_camera_cube, rotation);
  // 将方块朝向填入齐次变换。
  camera_cube.linear() = rotation;
  // 将相机系中的方块中心填入平移项。
  camera_cube.translation() = Eigen::Vector3d(
    result.center_camera.x, result.center_camera.y, result.center_camera.z);
  // 把方块中心和朝向一起转换到基座系。
  const Eigen::Isometry3d base_cube = base_camera * camera_cube;
  // 读取待记录的相机系中心坐标。
  const auto c = camera_cube.translation();
  // 读取待记录的基座系中心坐标。
  const auto b = base_cube.translation();
  // 同时记录两套坐标以便核对手眼变换。
  RCLCPP_INFO(node_->get_logger(),
    "方块中心 camera=(%.4f, %.4f, %.4f) m，base=(%.4f, %.4f, %.4f) m",
    c.x(), c.y(), c.z(), b.x(), b.y(), b.z());
  // 将基座系方块位姿交给抓取节点。
  return base_cube;
}

// RViz 标记与 MoveIt 使用同一个基座系下的位姿。
void RgbdObservation::publish_target(const Eigen::Isometry3d & base_cube, CubeColor color)
{
  // 构造用来显示检测结果的 Marker 消息。
  visualization_msgs::msg::Marker marker;
  // 指定标记位置在基座坐标系表达。
  marker.header.frame_id = base_frame;
  // 使用当前 ROS 时间给标记打时间戳。
  marker.header.stamp = node_->now();
  // 为抓取标记设置 RViz 命名空间。
  marker.ns = "visual_pick";
  // 选用立方体样式显示方块。
  marker.type = marker.CUBE;
  // 新增或更新同一个可视化标记。
  marker.action = marker.ADD;
  // 填入视觉计算出的方块位姿。
  marker.pose = tf2::toMsg(base_cube);
  // 将三条边长设为标称方块尺寸。
  marker.scale.x = marker.scale.y = marker.scale.z = cube_size;
  // 标记颜色与当前识别的工件一致。
  marker.color.r = color != CubeColor::Blue ? 1.0 : 0.0;
  marker.color.g = color == CubeColor::Yellow ? 0.85 : 0.0;
  marker.color.b = color == CubeColor::Blue ? 1.0 : 0.0;
  // 让标记半透明，以便查看重叠物体。
  marker.color.a = 0.5;
  // 标记与 MoveIt 使用同一个位姿，便于在 RViz 对照视觉定位和规划目标。
  // 向 RViz 发布目标标记。
  marker_->publish(marker);
}
}  // namespace armrobot_visual_pick
