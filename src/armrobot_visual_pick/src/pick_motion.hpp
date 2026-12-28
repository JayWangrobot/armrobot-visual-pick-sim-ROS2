// 观察位运动与视觉抓放的 MoveIt 控制接口。
// move_to_observation() 执行预设关节目标，pick() 接收基座下的方块位姿并完成一轮抓放。
// 调用时 ROS 执行器须持续处理规划、轨迹控制器和仿真服务的回调。

#pragma once

#include <map>
#include <memory>
#include <string>
#include <stdexcept>
#include <vector>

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
// 前置声明 MoveIt 的允许碰撞矩阵。
class AllowedCollisionMatrix;
}

namespace armrobot_visual_pick
{
// 统一运动和视觉结果使用的基座坐标系。
inline constexpr char base_frame[] = "base_link";
// 声明预设观察位的六轴关节目标。
extern const std::map<std::string, double> observation_joints;

// 料盒的位置与开口尺寸采用 Gazebo world 坐标，单位为米。
struct BinTarget
{
  Eigen::Vector2d center;
  Eigen::Vector2d half_opening;
  double floor;
  double rim;
  Eigen::Vector2d slot;  // 盒内释放点的 XY，同一盒的工件可以使用不同落点。
};

class PregraspUnavailable : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

// 负责 MoveIt 轨迹、夹爪和 Gazebo 夹持验证。调用期间节点的 ROS 执行器须持续处理回调。
class PickMotion
{
public:
  // 使用节点、共享 TF 和夹持模式建立运动接口。
  PickMotion(rclcpp::Node::SharedPtr node, tf2_ros::Buffer & buffer, bool simulate_attachment,
    const std::vector<std::string> & scene_objects =
    {"work_table_top", "storage_bin_bottom", "red_cube"});

  // 使用预设的六轴关节角到达观察位。成功返回后可采集相机图像。
  void move_to_observation();
  // 比较实测六轴关节角与观察位，用于开始分拣前再次确认。
  bool at_observation();

  // 输入由相机结果转换得到的方块位姿 T_base_cube，单位为米。
  // 执行预抓、闭合、抬升、入盒和回 Home。任一步失败时由调用方报告。
  void pick(const Eigen::Isometry3d & base_cube);

  // 接收视觉位姿和 Gazebo/MoveIt 共用的工件 ID，抓起后返回碰撞物描述。
  moveit_msgs::msg::CollisionObject grasp(
    const Eigen::Isometry3d & base_cube, const std::string & object_id);
  void move_above_bin(const std::string & object_id, const BinTarget & bin);
  void place_in_bin(const moveit_msgs::msg::CollisionObject & cube, const BinTarget & bin);
  void move_home();

private:
  // 简写 MoveIt 机械臂规划与执行接口。
  using Arm = moveit::planning_interface::MoveGroupInterface;
  // 简写 MoveIt 碰撞场景接口。
  using Scene = moveit::planning_interface::PlanningSceneInterface;
  // 简写夹爪轨迹 Action 类型。
  using Gripper = control_msgs::action::FollowJointTrajectory;
  // 简写查询规划场景的服务类型。
  using GetScene = moveit_msgs::srv::GetPlanningScene;
  // 简写读取 Gazebo 实体状态的服务类型。
  using GetEntity = gazebo_msgs::srv::GetEntityState;

  struct PickPoses
  {
    // 均为 base_link 下的 tool0 目标位姿。
    // 保存夹爪下降至方块两侧时的末端位姿。
    Eigen::Isometry3d grasp;
    // 保存抓取位上方的同朝向末端位姿。
    Eigen::Isometry3d pregrasp;
  };

  // 等待规划场景中的初始碰撞物就绪。
  void wait_for_scene(const std::vector<std::string> & scene_objects);
  // 筛选并执行到预抓位的直线路径。
  PickPoses move_to_pregrasp(const Eigen::Isometry3d & base_cube);
  // 低速下降，对准方块后闭合并抬升。
  void grasp_and_lift(
    const Eigen::Isometry3d & base_cube,
    const moveit_msgs::msg::CollisionObject & cube, const PickPoses & poses);
  // 查询给定时刻从源坐标系到目标坐标系的 TF。
  Eigen::Isometry3d tf(const std::string & target, const std::string & source, const rclcpp::Time & stamp);
  // 为笛卡尔轨迹限速并发送给 MoveIt 执行。
  void execute_cartesian(
    const moveit::core::RobotState & start, moveit_msgs::msg::RobotTrajectory & message,
    double velocity, double acceleration);
  // 从当前关节状态计算并执行直线路径。
  void cartesian(const Eigen::Isometry3d & goal);
  // 发送夹爪的开闭角度目标。
  void command_gripper(double q);
  // 读取原始允许碰撞矩阵。
  moveit_msgs::msg::AllowedCollisionMatrix read_collision_matrix();
  // 将指定碰撞矩阵应用到规划场景。
  void set_collision_matrix(const moveit_msgs::msg::AllowedCollisionMatrix & matrix);
  // 把阶段性接触规则提交给 MoveIt。
  void apply_contact_permissions(const collision_detection::AllowedCollisionMatrix & contact);
  // 查询方块相对指定坐标系的真实位姿。
  geometry_msgs::msg::Pose cube_pose(const std::string & object_id, const std::string & reference_frame);
  // 读取方块中心，默认以机器人基座表达。
  Eigen::Vector3d cube_position(const std::string & object_id,
    const std::string & reference_frame = "ur5::base_link");
  // 核对两侧指垫是否分布在方块相对侧面。
  void verify_pad_alignment(
    const Eigen::Vector3d & target, const Eigen::Isometry3d & base_tcp, const rclcpp::Time & stamp);
  // 在对照模式下建立 Gazebo 固定关节。
  void attach_in_gazebo(const std::string & object_id);
  // 在释放时解除 Gazebo 固定关节。
  void detach_in_gazebo(const std::string & object_id);

  // 持有创建服务、Action 和日志的节点。
  rclcpp::Node::SharedPtr node_;
  // 复用观测模块的 TF 缓存。
  tf2_ros::Buffer & buffer_;
  // 记录当前是否启用固定关节辅助。
  bool simulate_attachment_;
  // 管理 UR5 规划组的轨迹。
  Arm arm_;
  // 管理碰撞物和方块附着状态。
  std::unique_ptr<Scene> scene_;
  // 持有发送夹爪轨迹的客户端。
  rclcpp_action::Client<Gripper>::SharedPtr gripper_;
  // 持有读取 MoveIt 碰撞场景的客户端。
  rclcpp::Client<GetScene>::SharedPtr get_scene_;
  // 持有读取 Gazebo 方块真值的客户端。
  rclcpp::Client<GetEntity>::SharedPtr get_entity_;
};
}  // namespace armrobot_visual_pick
