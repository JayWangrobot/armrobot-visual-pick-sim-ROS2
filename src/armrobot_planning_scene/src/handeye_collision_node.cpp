#include <array>
#include <chrono>
#include <cmath>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "moveit/planning_scene_interface/planning_scene_interface.h"
#include "moveit_msgs/msg/collision_object.hpp"
#include "rclcpp/rclcpp.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"

using namespace std::chrono_literals;

namespace
{

moveit_msgs::msg::CollisionObject make_box(
  const std::string & id,
  const std::string & frame_id,
  const std::array<double, 3> & size,
  const std::array<double, 3> & center,
  double yaw = 0.0)
{
  moveit_msgs::msg::CollisionObject object;
  object.header.frame_id = frame_id;
  object.id = id;

  shape_msgs::msg::SolidPrimitive box;
  box.type = shape_msgs::msg::SolidPrimitive::BOX;
  box.dimensions = {size[0], size[1], size[2]};

  geometry_msgs::msg::Pose pose;
  pose.position.x = center[0];
  pose.position.y = center[1];
  pose.position.z = center[2];
  pose.orientation.z = std::sin(yaw * 0.5);
  pose.orientation.w = std::cos(yaw * 0.5);

  object.primitives.push_back(box);
  object.primitive_poses.push_back(pose);
  object.operation = moveit_msgs::msg::CollisionObject::ADD;
  return object;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = rclcpp::Node::make_shared("handeye_collision_node");
  const std::string world_frame = "world";
  std::vector<moveit_msgs::msg::CollisionObject> objects;

  // 标定世界中的桌面和四条桌腿，尺寸与 handeye_calibration.world 一致。
  objects.push_back(make_box(
      "handeye_work_table_top", world_frame,
      {1.4, 0.85, 0.05}, {0.55, 0.0, -0.025}));
  objects.push_back(make_box(
      "handeye_work_table_front_left_leg", world_frame,
      {0.05, 0.05, 0.75}, {-0.07, 0.36, -0.375}));
  objects.push_back(make_box(
      "handeye_work_table_front_right_leg", world_frame,
      {0.05, 0.05, 0.75}, {-0.07, -0.36, -0.375}));
  objects.push_back(make_box(
      "handeye_work_table_back_left_leg", world_frame,
      {0.05, 0.05, 0.75}, {1.17, 0.36, -0.375}));
  objects.push_back(make_box(
      "handeye_work_table_back_right_leg", world_frame,
      {0.05, 0.05, 0.75}, {1.17, -0.36, -0.375}));

  // 标定板模型原点为 (0.55, 0, 0.003)，背板尺寸为 0.22 x 0.17 x 0.006。
  // 其中心在 world 中为 z=0.006，黑白方格属于视觉纹理，不单独加入碰撞物。
  objects.push_back(make_box(
      "handeye_calibration_board", world_frame,
      {0.22, 0.17, 0.006}, {0.55, 0.0, 0.006}));

  moveit::planning_interface::PlanningSceneInterface planning_scene_interface;
  constexpr int max_attempts = 30;
  bool applied = false;
  for (int attempt = 1; rclcpp::ok() && attempt <= max_attempts; ++attempt) {
    if (planning_scene_interface.applyCollisionObjects(objects)) {
      applied = true;
      break;
    }
    RCLCPP_WARN(
      node->get_logger(), "提交标定世界碰撞物失败（第 %d/%d 次），1 秒后重试。",
      attempt, max_attempts);
    rclcpp::sleep_for(1s);
  }

  if (applied) {
    RCLCPP_INFO(
      node->get_logger(),
      "已向 MoveIt Planning Scene 添加 %zu 个标定世界碰撞物（桌子和标定板）。",
      objects.size());
    rclcpp::shutdown();
    return 0;
  }

  RCLCPP_ERROR(
    node->get_logger(),
    "无法提交标定世界碰撞物，请确认 move_group 已启动并提供 /apply_planning_scene 服务。");
  rclcpp::shutdown();
  return 1;
}
