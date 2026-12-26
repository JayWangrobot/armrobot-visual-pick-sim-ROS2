// RGB-D 观测模块的接口，供抓取节点创建和调用。
// observe_target() 等到可用观测后返回 T_base_cube，将方块坐标转换到基座坐标系。
// 模块持有 ROS 订阅、共享 TF 缓存和 RViz 标记发布器，调用方需保持执行器运行。

#pragma once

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
class RgbdObservation
{
public:
  explicit RgbdObservation(const rclcpp::Node::SharedPtr & node);

  // 运动模块和视觉定位共用同一份 TF 缓存。
  tf2_ros::Buffer & tf_buffer() {return buffer_;}

  // 等待停稳和新鲜的 RGB-D 帧，再用手眼外参和图像时刻的法兰 TF 返回 T_base_cube。
  Eigen::Isometry3d observe_target();

  // 将与 MoveIt 共用的基座目标发布为 RViz 方块标记。
  void publish_target(const Eigen::Isometry3d & base_cube);

private:
  using Clock = std::chrono::steady_clock;
  using Image = sensor_msgs::msg::Image;
  using CameraInfo = sensor_msgs::msg::CameraInfo;
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<Image, Image>;

  // 缓存最近配对的彩色图、深度图和各自最近收到的相机内参。
  struct Frames
  {
    Image::ConstSharedPtr rgb;
    Image::ConstSharedPtr depth;
    CameraInfo::ConstSharedPtr rgb_info;
    CameraInfo::ConstSharedPtr depth_info;
  };

  void store_frames(const Image::ConstSharedPtr & rgb, const Image::ConstSharedPtr & depth);
  Eigen::Isometry3d detect_target(const Frames & sample, const Eigen::Isometry3d & base_camera);

  // RGB-D 缓存和关节反馈时刻由回调线程写入、主线程读取，由 mutex_ 保护。
  rclcpp::Node::SharedPtr node_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  Eigen::Isometry3d flange_camera_;
  std::mutex mutex_;
  Frames frames_;
  std::map<std::string, double> settling_reference_;
  Clock::time_point last_joint_update_{};
  Clock::time_point last_position_change_{};
  message_filters::Subscriber<Image> rgb_;
  message_filters::Subscriber<Image> depth_;
  std::unique_ptr<message_filters::Synchronizer<SyncPolicy>> synchronizer_;
  rclcpp::Subscription<CameraInfo>::SharedPtr rgb_info_, depth_info_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_;
};
}  // namespace armrobot_visual_pick
