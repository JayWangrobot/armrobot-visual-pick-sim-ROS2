// 观察位运动与视觉抓取的 MoveIt 控制接口。
// move_to_observation() 执行预设关节目标，pick() 接收基座下的方块位姿并执行抓取。
// 调用时 ROS 执行器须持续处理规划、轨迹控制器和仿真服务的回调。

#pragma once

#include <map>
#include <memory>
#include <string>

#include <Eigen/Geometry>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <gazebo_msgs/srv/get_entity_state.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/buffer.h>

namespace collision_detection
{
class AllowedCollisionMatrix;
}

namespace armrobot_visual_pick
{
inline constexpr char base_frame[] = "base_link";
extern const std::map<std::string, double> observation_joints;

// 负责 MoveIt 轨迹、夹爪和 Gazebo 夹持验证。调用期间节点的 ROS 执行器须持续处理回调。
class PickMotion
{
public:
  PickMotion(rclcpp::Node::SharedPtr node, tf2_ros::Buffer & buffer, bool simulate_attachment);

  // 使用预设的六轴关节角到达观察位。成功返回后可采集相机图像。
  void move_to_observation();

  // 输入由相机结果转换得到的方块位姿 T_base_cube，单位为米。
  // 执行预抓、对齐、闭合和抬升。任一步失败时抛出异常，由调用方结束任务。
  void pick(const Eigen::Isometry3d & base_cube);

private:
  using Arm = moveit::planning_interface::MoveGroupInterface;
  using Scene = moveit::planning_interface::PlanningSceneInterface;
  using Gripper = control_msgs::action::FollowJointTrajectory;
  using GetScene = moveit_msgs::srv::GetPlanningScene;
  using GetEntity = gazebo_msgs::srv::GetEntityState;

  struct PickPoses
  {
    // 均为 base_link 下的 tool0 目标位姿。
    Eigen::Isometry3d grasp;
    Eigen::Isometry3d pregrasp;
  };

  void wait_for_scene(Scene & scene);
  PickPoses move_to_pregrasp(const Eigen::Isometry3d & base_cube);
  void grasp_and_lift(
    const Eigen::Isometry3d & base_cube,
    const moveit_msgs::msg::CollisionObject & cube, const PickPoses & poses);
  Eigen::Isometry3d tf(const std::string & target, const std::string & source, const rclcpp::Time & stamp);
  void execute_cartesian(
    const moveit::core::RobotState & start, moveit_msgs::msg::RobotTrajectory & message,
    double velocity, double acceleration);
  void cartesian(const Eigen::Isometry3d & goal);
  void command_gripper(double q);
  moveit_msgs::msg::AllowedCollisionMatrix read_collision_matrix();
  void set_collision_matrix(const moveit_msgs::msg::AllowedCollisionMatrix & matrix);
  void apply_contact_permissions(const collision_detection::AllowedCollisionMatrix & contact);
  Eigen::Vector3d cube_position(const std::string & reference_frame = "ur5::base_link");
  void verify_pad_alignment(
    const Eigen::Vector3d & target, const Eigen::Isometry3d & base_tcp, const rclcpp::Time & stamp);
  void attach_in_gazebo();

  rclcpp::Node::SharedPtr node_;
  tf2_ros::Buffer & buffer_;
  bool simulate_attachment_;
  Arm arm_;
  std::unique_ptr<Scene> scene_;
  rclcpp_action::Client<Gripper>::SharedPtr gripper_;
  rclcpp::Client<GetScene>::SharedPtr get_scene_;
  rclcpp::Client<GetEntity>::SharedPtr get_entity_;
};
}  // namespace armrobot_visual_pick
