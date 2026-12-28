// 为调试界面提供分拣位姿命令。调用线程负责运动，ROS 执行器处理服务和状态反馈。
#pragma once

#include <rclcpp/node.hpp>

namespace armrobot_visual_pick
{
class PickMotion;
class RgbdObservation;

void run_sorting_control(rclcpp::Node & node, PickMotion & motion, RgbdObservation & observation);
}  // namespace armrobot_visual_pick
