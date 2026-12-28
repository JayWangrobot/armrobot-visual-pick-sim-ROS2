// 分拣任务层。根据颜色选定料盒，将定位结果交给运动模块执行。
#pragma once

#include <string>
#include <vector>

#include <rclcpp/logger.hpp>

namespace armrobot_visual_pick
{
class PickMotion;
class RgbdObservation;
enum class CubeColor;

const std::vector<std::string> & sorting_scene_objects();
// 从已确认的观察位分拣一个工件，返回是否成功入盒。
bool sort_one(
  PickMotion & motion, RgbdObservation & observation, const rclcpp::Logger & logger,
  CubeColor color);
bool run_sorting(PickMotion & motion, RgbdObservation & observation, const rclcpp::Logger & logger);
}  // namespace armrobot_visual_pick
