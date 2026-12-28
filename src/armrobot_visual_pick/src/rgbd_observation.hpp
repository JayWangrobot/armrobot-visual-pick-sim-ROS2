// RGB-D 观测模块的接口，供抓取节点创建和调用。
// observe_target() 等到可用观测后返回 T_base_cube，将方块坐标转换到基座坐标系。
// 模块持有 ROS 订阅、共享 TF 缓存和 RViz 标记发布器，调用方需保持执行器运行。

#pragma once

#include "cube_vision.hpp"

#include <stdexcept>

#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <string>

#include <Eigen/Geometry>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>

namespace armrobot_visual_pick
{
// 连接 ROS 传感器与 OpenCV。执行器持续更新图像和关节缓存，主线程在到达观察位后取样。
class ObservationError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

class RgbdObservation
{
public:
  // 用节点创建观测订阅、TF 和发布器。
  explicit RgbdObservation(const rclcpp::Node::SharedPtr & node);

  // 运动模块和视觉定位共用同一份 TF 缓存。
  tf2_ros::Buffer & tf_buffer() {return buffer_;}

  // 等待停稳和新鲜的 RGB-D 帧，再用手眼外参和图像时刻的法兰 TF 返回 T_base_cube。
  Eigen::Isometry3d observe_target(CubeColor color = CubeColor::Red);

  // 将与 MoveIt 共用的基座目标发布为 RViz 方块标记。
  void publish_target(const Eigen::Isometry3d & base_cube, CubeColor color = CubeColor::Red);

private:
  // 使用不会因 ROS 时钟变化而回跳的时钟。
  using Clock = std::chrono::steady_clock;
  // 简写 ROS 图像消息类型。
  using Image = sensor_msgs::msg::Image;
  // 简写 ROS 相机信息消息类型。
  using CameraInfo = sensor_msgs::msg::CameraInfo;
  // 使用近似时间将彩色帧和深度帧配对。
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<Image, Image>;

  // 缓存最近配对的彩色图、深度图和各自最近收到的相机内参。
  struct Frames
  {
    // 缓存最近一次配对的彩色帧。
    Image::ConstSharedPtr rgb;
    // 缓存同一次配对的深度帧。
    Image::ConstSharedPtr depth;
    // 保存最近收到的彩色相机内参。
    CameraInfo::ConstSharedPtr rgb_info;
    // 保存最近收到的深度相机内参。
    CameraInfo::ConstSharedPtr depth_info;
  };

  // 作为同步回调保存配对图像。
  void store_frames(const Image::ConstSharedPtr & rgb, const Image::ConstSharedPtr & depth);
  // 读取帧内容并计算基座系方块位姿。
  Eigen::Isometry3d detect_target(const Frames & sample, const Eigen::Isometry3d & base_camera, CubeColor color);

  // RGB-D 缓存和关节反馈时刻由回调线程写入、主线程读取，由 mutex_ 保护。
  // 保留创建订阅与记录日志的 ROS 节点。
  rclcpp::Node::SharedPtr node_;
  // 缓存按时间戳查询的 TF 数据。
  tf2_ros::Buffer buffer_;
  // 订阅并维护 TF 缓存。
  tf2_ros::TransformListener listener_;
  // 保存从相机光学系到法兰的手眼外参。
  Eigen::Isometry3d flange_camera_;
  // 保护跨线程读写的观测数据。
  std::mutex mutex_;
  // 合并保存图像和相机参数。
  Frames frames_;
  // 保存稳定窗口起点的六轴位置。
  std::map<std::string, double> settling_reference_;
  // 记录最后一次完整关节反馈的时间。
  Clock::time_point last_joint_update_{};
  // 记录最后一次重置停稳窗口的时间。
  Clock::time_point last_position_change_{};
  // 接收彩色图像以供同步。
  message_filters::Subscriber<Image> rgb_;
  // 接收深度图像以供同步。
  message_filters::Subscriber<Image> depth_;
  // 持有负责 RGB-D 时间配对的同步器。
  std::unique_ptr<message_filters::Synchronizer<SyncPolicy>> synchronizer_;
  // 持有两份相机参数的订阅。
  rclcpp::Subscription<CameraInfo>::SharedPtr rgb_info_, depth_info_;
  // 持有机械臂关节状态的订阅。
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
  // 持有 RViz 目标标记的发布器。
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_;
};
}  // namespace armrobot_visual_pick
