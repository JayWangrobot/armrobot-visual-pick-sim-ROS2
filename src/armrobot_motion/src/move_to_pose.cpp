#include <map>
#include <memory>
#include <string>
#include <thread>

#include "moveit/move_group_interface/move_group_interface.h"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  const auto node = std::make_shared<rclcpp::Node>("move_to_pose");

  // pose1 是本次从仿真 /joint_states 记录的六轴关节角，单位为弧度。
  const std::map<std::string, double> pose1 = {
    {"shoulder_pan_joint", -0.6771662089},
    {"shoulder_lift_joint", -1.7915440604},
    {"elbow_joint", 1.7732117851},
    {"wrist_1_joint", -1.5279129456},
    {"wrist_2_joint", -1.5959224558},
    {"wrist_3_joint", -0.5749225688},
  };
  const std::map<std::string, double> pose2 = {
    {"shoulder_pan_joint", -0.3078007990},
    {"shoulder_lift_joint", -1.8158616767},
    {"elbow_joint", 1.7543106060},
    {"wrist_1_joint", -1.4772696240},
    {"wrist_2_joint", -1.5855582997},
    {"wrist_3_joint", -0.2057495588},
  };
  const std::map<std::string, double> pose3 = {
    {"shoulder_pan_joint", -0.9383122161},
    {"shoulder_lift_joint", -1.6483939506},
    {"elbow_joint", 1.6125744823},
    {"wrist_1_joint", -1.5179312449},
    {"wrist_2_joint", -1.6013743050},
    {"wrist_3_joint", -0.8360706558},
  };
  const std::map<std::string, double> pose4 = {
    {"shoulder_pan_joint", 0.2088993466},
    {"shoulder_lift_joint", -1.0827572043},
    {"elbow_joint", 0.3196197496},
    {"wrist_1_joint", -1.1775997073},
    {"wrist_2_joint", -1.6940110707},
    {"wrist_3_joint", 0.2860718446},
  };
  constexpr int selected_pose_number = 4;
  const auto & target_joint_values =
    selected_pose_number == 1 ? pose1 :
    selected_pose_number == 2 ? pose2 :
    selected_pose_number == 3 ? pose3 : pose4;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() { executor.spin(); });

  int result = 1;
  {
    moveit::planning_interface::MoveGroupInterface move_group(node, "ur5_arm");
    move_group.setStartStateToCurrentState();
    move_group.setPlanningTime(10.0);
    move_group.setMaxVelocityScalingFactor(0.1);
    move_group.setMaxAccelerationScalingFactor(0.1);

    RCLCPP_INFO(
      node->get_logger(), "使用已记录的关节姿态 pose%d", selected_pose_number);
    if (!move_group.setJointValueTarget(target_joint_values)) {
      RCLCPP_ERROR(node->get_logger(), "MoveIt 无法接受目标关节角");
    } else {
      moveit::planning_interface::MoveGroupInterface::Plan plan;
      const auto planning_result = move_group.plan(plan);
      if (planning_result != moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_ERROR(node->get_logger(), "MoveIt 未能规划到目标关节角");
      } else {
        RCLCPP_INFO(node->get_logger(), "规划成功，开始执行轨迹");
        const auto execution_result = move_group.execute(plan);
        if (execution_result == moveit::core::MoveItErrorCode::SUCCESS) {
          RCLCPP_INFO(node->get_logger(), "机械臂已到达目标关节角");
          result = 0;
        } else {
          RCLCPP_ERROR(node->get_logger(), "轨迹执行失败");
        }
      }
    }

    move_group.clearPoseTargets();
  }

  executor.cancel();
  spin_thread.join();
  rclcpp::shutdown();
  return result;
}
