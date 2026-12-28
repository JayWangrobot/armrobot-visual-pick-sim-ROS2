// 三色分拣调度。每次到观察位使用新图像定位，成功放置后记录结果。
#include "sorting_task.hpp"

#include "pick_motion.hpp"
#include "rgbd_observation.hpp"

#include <algorithm>
#include <array>
#include <string>

namespace armrobot_visual_pick
{
namespace
{
struct SortingItem
{
  CubeColor color;
  const char * object_id;
  const char * bin_id;
  BinTarget bin;
};

// 两个暖色工件使用不同的 X 坐标，落点相隔 110 mm。
const std::array<SortingItem, 3> items{{
  {CubeColor::Red, "red_cube", "warm_bin",
    {{0.62, 0.24}, {0.115, 0.095}, 0.02, 0.08, {0.565, 0.24}}},
  {CubeColor::Yellow, "yellow_cube", "warm_bin",
    {{0.62, 0.24}, {0.115, 0.095}, 0.02, 0.08, {0.675, 0.24}}},
  {CubeColor::Blue, "blue_cube", "cool_bin",
    {{0.62, -0.24}, {0.115, 0.095}, 0.02, 0.08, {0.585, -0.24}}},
}};

bool place_item(
  PickMotion & motion, RgbdObservation & observation, const rclcpp::Logger & logger,
  const SortingItem & item)
{
  RCLCPP_INFO(logger, "分拣任务：%s → %s", item.object_id, item.bin_id);
  try {
    // 每次从新鲜的 RGB-D 图像定位按钮指定的颜色。
    const auto base_cube = observation.observe_target(item.color);
    observation.publish_target(base_cube, item.color);
    const auto cube = motion.grasp(base_cube, item.object_id);
    motion.move_above_bin(cube.id, item.bin);
    motion.place_in_bin(cube, item.bin);
    RCLCPP_INFO(logger, "已分拣 %s → %s", item.object_id, item.bin_id);
    return true;
  } catch (const ObservationError & error) {
    RCLCPP_WARN(logger, "跳过 %s：%s", item.object_id, error.what());
  } catch (const PregraspUnavailable & error) {
    // 尚未执行预抓或闭合，可以安全跳过。
    RCLCPP_WARN(logger, "跳过 %s：%s", item.object_id, error.what());
  }
  return false;
}
}  // namespace

const std::vector<std::string> & sorting_scene_objects()
{
  static const std::vector<std::string> ids{
    "work_table_top", "warm_bin_bottom", "cool_bin_bottom",
    "red_cube", "yellow_cube", "blue_cube"};
  return ids;
}

bool sort_one(
  PickMotion & motion, RgbdObservation & observation, const rclcpp::Logger & logger,
  CubeColor color)
{
  const auto item = std::find_if(items.begin(), items.end(),
    [color](const SortingItem & candidate) {return candidate.color == color;});
  if (item == items.end()) {
    throw std::invalid_argument("未知分拣颜色");
  }
  return place_item(motion, observation, logger, *item);
}

bool run_sorting(PickMotion & motion, RgbdObservation & observation, const rclcpp::Logger & logger)
{
  size_t placed = 0;
  for (const auto & item : items) {
    motion.move_to_observation();
    try {
      if (place_item(motion, observation, logger, item)) {
        ++placed;
      }
    } catch (const std::exception & error) {
      // 搬运或附着状态未知时终止，避免在夹爪仍持物时进入下一件。
      throw std::runtime_error(
        std::string(item.object_id) + " 分拣中止，已放置 " + std::to_string(placed) +
        " 件：" + error.what());
    }
  }
  motion.move_home();
  RCLCPP_INFO(logger, "分拣结束：成功 %zu/%zu，跳过 %zu，已返回 Home",
    placed, items.size(), items.size() - placed);
  return placed == items.size();
}
}  // namespace armrobot_visual_pick
