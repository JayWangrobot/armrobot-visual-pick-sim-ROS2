#include <chrono>
#include <array>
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

// 为 Gazebo world 中的一个长方体构造 MoveIt 碰撞物。
// pose 使用 frame_id 指定的参考坐标系，尺寸与位置单位均为米。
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
  // SDF 中方块有绕 Z 轴的 yaw；将 yaw 转为四元数，避免碰撞朝向与 Gazebo 不同。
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
  const auto node = rclcpp::Node::make_shared("table_collision_node");

  // MoveIt 的 SRDF 将 world 固定关联到机器人 base_link；Gazebo 默认也将机器人
  // 放在 world 原点，因此桌子在此处以 world 坐标直接描述。若改变机器人基座位置，
  // 需要同时更新 SRDF/TF 与这里的参考关系，不能只改 Gazebo 的 robot_x/y/z。
  const std::string world_frame = "world";

  std::vector<moveit_msgs::msg::CollisionObject> scene_objects;

  // 桌面：world 模型 work_table 位于 (0.55, 0, 0)，桌面 link 在模型坐标下
  // 偏移 (0, 0, -0.025)，所以碰撞盒中心为 (0.55, 0, -0.025)。
  scene_objects.push_back(make_box(
      "work_table_top", world_frame,
      {1.4, 0.85, 0.05}, {0.55, 0.0, -0.025}));

  // 四条桌腿的局部中心分别取自 table_pick_scene.world 中各 link 的 pose，
  // 再加上 work_table 模型的平移 (0.55, 0, 0)，得到 world 坐标下的中心点。
  constexpr double leg_x_size = 0.05;
  constexpr double leg_y_size = 0.05;
  constexpr double leg_z_size = 0.75;
  constexpr double leg_z_center = -0.375;
  scene_objects.push_back(make_box(
      "work_table_front_left_leg", world_frame,
      {leg_x_size, leg_y_size, leg_z_size}, {-0.07, 0.36, leg_z_center}));
  scene_objects.push_back(make_box(
      "work_table_front_right_leg", world_frame,
      {leg_x_size, leg_y_size, leg_z_size}, {-0.07, -0.36, leg_z_center}));
  scene_objects.push_back(make_box(
      "work_table_back_left_leg", world_frame,
      {leg_x_size, leg_y_size, leg_z_size}, {1.17, 0.36, leg_z_center}));
  scene_objects.push_back(make_box(
      "work_table_back_right_leg", world_frame,
      {leg_x_size, leg_y_size, leg_z_size}, {1.17, -0.36, leg_z_center}));

  if (node->declare_parameter("reconstruction", false)) {
    // 三段箱体与 reconstruction_scene.world 的阶梯块一致，底部都接触桌面。
    constexpr std::array<double, 3> heights{0.02, 0.05, 0.08};
    for (std::size_t i = 0; i < heights.size(); ++i) {
      const double x = 0.49 + 0.06 * i;
      const double height = heights[i];
      scene_objects.push_back(make_box("reference_step_" + std::to_string(i + 1), world_frame,
        {0.06, 0.14, height}, {x, 0.0, height / 2}));
    }
  } else if (node->declare_parameter("sorting", false)) {
    // 分拣世界的初始碰撞几何与 color_sorting_scene.world 对应。
    const auto add_bin = [&](const std::string & name, double y) {
      constexpr double x = 0.62;
      scene_objects.push_back(make_box(name + "_bottom", world_frame,
        {0.26, 0.22, 0.02}, {x, y, 0.01}));
      scene_objects.push_back(make_box(name + "_left_wall", world_frame,
        {0.26, 0.015, 0.06}, {x, y + 0.1025, 0.05}));
      scene_objects.push_back(make_box(name + "_right_wall", world_frame,
        {0.26, 0.015, 0.06}, {x, y - 0.1025, 0.05}));
      scene_objects.push_back(make_box(name + "_front_wall", world_frame,
        {0.015, 0.19, 0.06}, {x - 0.1225, y, 0.05}));
      scene_objects.push_back(make_box(name + "_back_wall", world_frame,
        {0.015, 0.19, 0.06}, {x + 0.1225, y, 0.05}));
    };
    add_bin("warm_bin", 0.24);
    add_bin("cool_bin", -0.24);
    constexpr std::array<double, 3> size{0.05, 0.05, 0.05};
    scene_objects.push_back(make_box("red_cube", world_frame, size, {0.41, -0.20, 0.025}, 0.2));
    scene_objects.push_back(make_box("yellow_cube", world_frame, size, {0.32, -0.20, 0.025}, -0.3));
    scene_objects.push_back(make_box("blue_cube", world_frame, size, {0.41, -0.10, 0.025}, 0.4));
  } else {
    // 收纳盒由底板和四块侧板组成，模型原点为 (0.77, 0.24, 0)。每块 link 的
    // SDF 局部 pose 加上模型 pose 后，得到下列 world 中心位置。
    scene_objects.push_back(make_box(
        "storage_bin_bottom", world_frame,
        {0.36, 0.26, 0.03}, {0.77, 0.24, 0.015}));
    scene_objects.push_back(make_box(
        "storage_bin_left_wall", world_frame,
        {0.36, 0.03, 0.25}, {0.77, 0.385, 0.155}));
    scene_objects.push_back(make_box(
        "storage_bin_right_wall", world_frame,
        {0.36, 0.03, 0.25}, {0.77, 0.095, 0.155}));
    scene_objects.push_back(make_box(
        "storage_bin_front_wall", world_frame,
        {0.03, 0.32, 0.25}, {0.575, 0.24, 0.155}));
    scene_objects.push_back(make_box(
        "storage_bin_back_wall", world_frame,
        {0.03, 0.32, 0.25}, {0.965, 0.24, 0.155}));

    // 红色可抓取方块的位置、尺寸和 yaw 直接取自 world 中的模型 pose 与碰撞几何。
    // 该物体加入后是 Planning Scene 中的静态初始快照，Gazebo 中方块运动时不会自动同步。
    constexpr std::array<double, 3> cube_size{0.05, 0.05, 0.05};
    scene_objects.push_back(make_box(
        "red_cube", world_frame, cube_size, {0.41, -0.20, 0.025}, 0.2));
  }

  // Gazebo 启动和 move_group 建立 Planning Scene 服务需要一些时间。短暂重试，
  // 避免 launch 中两个进程并发启动时碰撞物提交早于 /apply_planning_scene 服务。
  // 固定的物体 ID 使 ADD 操作可以安全重试，不会重复叠加同名碰撞物。
  moveit::planning_interface::PlanningSceneInterface planning_scene_interface;
  constexpr int max_attempts = 30;
  bool applied = false;
  for (int attempt = 1; rclcpp::ok() && attempt <= max_attempts; ++attempt) {
    if (planning_scene_interface.applyCollisionObjects(scene_objects)) {
      applied = true;
      break;
    }
    RCLCPP_WARN(
      node->get_logger(), "提交桌面碰撞物失败（第 %d/%d 次），1 秒后重试。",
      attempt, max_attempts);
    rclcpp::sleep_for(1s);
  }

  if (applied) {
    RCLCPP_INFO(
      node->get_logger(),
      "已向 MoveIt Planning Scene 添加 %zu 个场景碰撞物（参考坐标系：%s）。",
      scene_objects.size(), world_frame.c_str());
    rclcpp::shutdown();
    return 0;
  }

  RCLCPP_ERROR(
    node->get_logger(),
    "无法提交桌面碰撞物。请确认 move_group 已启动且提供 /apply_planning_scene 服务。");
  rclcpp::shutdown();
  return 1;
}
