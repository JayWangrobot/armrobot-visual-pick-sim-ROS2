// 机械臂与夹爪的抓取执行。输入是观测模块求得的基座系方块位姿。
// 负责碰撞场景检查、观察位运动、预抓朝向选择、直线接近、闭合与抬升。
// MoveIt 管理轨迹及碰撞物，夹爪 Action 执行开合，Gazebo 服务用于仿真夹持与抬升验收。

#include "pick_motion.hpp"

#include "cube_vision.hpp"

#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

#include <gazebo_model_attachment_plugin_msgs/srv/attach.hpp>
#include <moveit/collision_detection/collision_matrix.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <tf2_eigen/tf2_eigen.hpp>

namespace armrobot_visual_pick
{
// 临时沿用已记录的 pose1。六个目标以关节名对应，单位是弧度。
// 以后确认观察位后直接替换这里的六个数值。
const std::map<std::string, double> observation_joints{
  {"shoulder_pan_joint", -0.6771662089},
  {"shoulder_lift_joint", -1.7915440604},
  {"elbow_joint", 1.7732117851},
  {"wrist_1_joint", -1.5279129456},
  {"wrist_2_joint", -1.5959224558},
  {"wrist_3_joint", -0.5749225688},
};

namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Attach = gazebo_model_attachment_plugin_msgs::srv::Attach;

// tool0 是 MoveIt 的规划末端，TCP 是夹持中心。两者的固定偏移从 TF 获取。
constexpr char tool[] = "tool0";
constexpr char tcp[] = "grasp_attachment_link";
// 与现有 Gazebo 模型和 MoveIt 碰撞物共用 ID。
constexpr char object_id[] = "red_cube";
// 抓取路径参数统一使用米，关节跳变和夹爪开合量使用弧度。
constexpr double pregrasp_height = 0.09;
constexpr double clearance_height = 0.015;
constexpr double cartesian_step = 0.005;
constexpr double minimum_path_fraction = 0.999;
constexpr double max_joint_step = 0.25;
constexpr double gripper_closed_angle = 0.38;
constexpr double pi = 3.14159265358979323846;

// 顺序与 command_gripper() 的六个位置值一一对应。
const std::vector<std::string> finger_joints{
  "robotiq_85_left_knuckle_joint", "robotiq_85_right_knuckle_joint",
  "robotiq_85_left_inner_knuckle_joint", "robotiq_85_right_inner_knuckle_joint",
  "robotiq_85_left_finger_tip_joint", "robotiq_85_right_finger_tip_joint",
};
// 最后接近时允许这两个指尖接触方块，其他连杆仍做碰撞检查。
const std::vector<std::string> touch_links{
  "robotiq_85_left_finger_tip_link", "robotiq_85_right_finger_tip_link",
};

// 当前步骤失败就结束本轮抓取，避免后续使用无效目标或轨迹。
void require(bool success, const std::string & message)
{
  if (!success) {
    throw std::runtime_error(message);
  }
}

// 主线程等待结果，ROS 回调线程负责接收服务和 action 的应答。
template<typename Future>
auto wait_result(Future future, const std::string & operation)
{
  require(future.wait_for(10s) == std::future_status::ready, operation + "超时");
  return future.get();
}

// 分数完整仍可能遇到逆解跳变。按相邻关节位置检查实际发送给控制器的轨迹，
// 禁止突然切换逆解或以跨 ±2π 的方式绕行。
double joint_travel(const moveit_msgs::msg::RobotTrajectory & trajectory)
{
  const auto & points = trajectory.joint_trajectory.points;
  if (points.size() < 2) {
    return std::numeric_limits<double>::infinity();
  }
  double total = 0;
  for (size_t step = 1; step < points.size(); ++step) {
    for (size_t joint = 0; joint < points[step].positions.size(); ++joint) {
      const double delta = std::abs(points[step].positions[joint] - points[step - 1].positions[joint]);
      if (delta > max_joint_step) {
        return std::numeric_limits<double>::infinity();
      }
      total += delta;
    }
  }
  return total;
}
}  // namespace

PickMotion::PickMotion(
  rclcpp::Node::SharedPtr node, tf2_ros::Buffer & buffer, bool simulate_attachment)
: node_(std::move(node)), buffer_(buffer), simulate_attachment_(simulate_attachment),
  arm_(node_, "ur5_arm", nullptr, rclcpp::Duration::from_seconds(20.0)),
  gripper_(rclcpp_action::create_client<Gripper>(node_, "/gripper_controller/follow_joint_trajectory")),
  get_scene_(node_->create_client<GetScene>("/get_planning_scene")),
  get_entity_(node_->create_client<GetEntity>("/verification/get_entity_state"))
{
  // tool0 是 MoveIt 解算的末端。所有笛卡尔目标都相对于 base_link。
  // 常规规划先使用关节速度和加速度上限的 10%，笛卡尔段执行时单独限速。
  require(arm_.setEndEffectorLink(tool), "MoveIt 无法设置 tool0 为末端");
  arm_.setPoseReferenceFrame(base_frame);
  arm_.setPlanningTime(10.0);
  arm_.setMaxVelocityScalingFactor(0.1);
  arm_.setMaxAccelerationScalingFactor(0.1);
  require(arm_.getCurrentState(10.0) != nullptr, "没有收到机械臂当前状态");
  //   // 收到机械臂状态后等待场景服务和初始碰撞物，避免空场景规划。
  require(get_scene_->wait_for_service(10s), "MoveIt 碰撞场景服务未就绪");
  scene_ = std::make_unique<Scene>("", false);
  wait_for_scene(*scene_);
}

void PickMotion::pick(const Eigen::Isometry3d & base_cube)
{
  // 用视觉位姿更新同名碰撞物，桌面和收纳盒继续由启动场景提供。
  moveit_msgs::msg::CollisionObject cube;
  cube.header.frame_id = base_frame;
  cube.id = object_id;
  cube.operation = cube.ADD;
  cube.pose.orientation.w = 1.0;
  //   // 使用 50 mm 立方体作为碰撞几何，形状位姿采用同一份视觉结果。
  shape_msgs::msg::SolidPrimitive box;
  box.type = box.BOX;
  box.dimensions = {cube_size, cube_size, cube_size};
  cube.primitives.push_back(box);
  cube.primitive_poses.push_back(tf2::toMsg(base_cube));
  require(scene_->applyCollisionObject(cube), "无法更新 MoveIt 中的红方块碰撞物");

  //   // 先执行预抓轨迹，再将同一组末端目标用于下降和抬升。
  const auto poses = move_to_pregrasp(base_cube);
  grasp_and_lift(base_cube, cube, poses);
  RCLCPP_INFO(node_->get_logger(), "完成抓取与抬升，夹爪保持闭合");
}

void PickMotion::wait_for_scene(Scene & scene)
{
  // 先确认静态环境已经提交。目标在此之后才用视觉结果覆盖同一 ID。
  const auto deadline = Clock::now() + 10s;
  while (rclcpp::ok() && Clock::now() < deadline) {
    if (scene.getObjects({"work_table_top", "storage_bin_bottom", object_id}).size() == 3) {
      //       // 拒绝上一次仍处于附着状态的场景，避免把同一物体再次当作桌面目标。
      require(scene.getAttachedObjects({object_id}).empty(),
        "红方块仍附着在末端，请重置场景后重试");
      return;
    }
    std::this_thread::sleep_for(200ms);
  }
  throw std::runtime_error("未加载红方块世界对应的 MoveIt 碰撞场景");
}

void PickMotion::move_to_observation()
{
  // 先张开夹爪，再执行 observation_joints 中的关节角。轨迹成功后才开始观察。
  command_gripper(0.0);
  RCLCPP_INFO(node_->get_logger(), "规划到临时观察位 pose1");
  //   // 观察位用关节角目标，从实际反馈的起点进行全局规划。
  arm_.setStartStateToCurrentState();
  require(arm_.setJointValueTarget(observation_joints), "观察关节角超出机器人限制");
  Arm::Plan plan;
  require(arm_.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS, "机械臂规划失败");
  require(arm_.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS, "机械臂执行失败");
}

PickMotion::PickPoses PickMotion::move_to_pregrasp(const Eigen::Isometry3d & base_cube)
{
  // 方块每旋转 90° 都等价，因此为四个夹持方向分别规划局部直线路径。
  // 以实测关节状态为起点做局部逆解，检查相邻路点的关节变化。
  const rclcpp::Time latest(0, 0, node_->get_clock()->get_clock_type());
  const auto tool_tcp = tf(tool, tcp, latest);
  const double yaw = std::atan2(base_cube.linear()(1, 0), base_cube.linear()(0, 0));
  const auto start = arm_.getCurrentState(2.0);
  require(start != nullptr, "无法读取观察位的当前关节状态");

  PickPoses poses{Eigen::Isometry3d::Identity(), Eigen::Isometry3d::Identity()};
  moveit_msgs::msg::RobotTrajectory transfer;
  double best_cost = std::numeric_limits<double>::infinity();
  for (int quarter = 0; quarter < 4; ++quarter) {
    // TCP 的 ±X 轴连接两侧指垫。绕基座 Z 对准视觉方块边，
    // 再翻转 TCP 的 Z 轴朝向桌面，使两个指垫分列于方块对边。
    Eigen::Isometry3d tcp_goal = Eigen::Isometry3d::Identity();
    tcp_goal.linear() = (
      Eigen::AngleAxisd(yaw + quarter * pi / 2, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(pi, Eigen::Vector3d::UnitX())).toRotationMatrix();
    tcp_goal.translation() = base_cube.translation();
    // MoveIt 控制的是 tool0。通过 TCP 安装偏移的逆变换，求出 tool0 的目标。
    const Eigen::Isometry3d tool_grasp = tcp_goal * tool_tcp.inverse();
    //     // 仅将目标沿基座 +Z 提高 90 mm，保持抓取朝向。
    Eigen::Isometry3d tool_pregrasp = tool_grasp;
    tool_pregrasp.translation().z() += pregrasp_height;

    moveit_msgs::msg::RobotTrajectory candidate;
    arm_.setStartState(*start);
    //     // 启用碰撞检查；同时记录路径完成比例和所有关节的累计变化量。
    const double fraction = arm_.computeCartesianPath(
      {tf2::toMsg(tool_pregrasp)}, cartesian_step, 2.0, candidate, true);
    const double cost = joint_travel(candidate);
    RCLCPP_INFO(node_->get_logger(), "预抓候选 %d：路径 %.1f%%，关节总变化 %.3f rad",
      quarter + 1, fraction * 100, cost);
    //     // 只考虑接近完整且无关节跳变的轨迹，再选累计关节变化最小的一条。
    if (fraction >= minimum_path_fraction && cost < best_cost) {
      best_cost = cost;
      poses = {tool_grasp, tool_pregrasp};
      transfer = std::move(candidate);
    }
  }
  require(std::isfinite(best_cost), "没有可达的局部预抓轨迹");
  RCLCPP_INFO(node_->get_logger(), "预抓采用关节总变化 %.3f rad 的路径；方块边角 %.2f°",
    best_cost, yaw * 180 / pi);
  execute_cartesian(*start, transfer, 0.12, 0.12);
  return poses;
}

void PickMotion::grasp_and_lift(
  const Eigen::Isometry3d & base_cube,
  const moveit_msgs::msg::CollisionObject & cube, const PickPoses & poses)
{
  const rclcpp::Time latest(0, 0, node_->get_clock()->get_clock_type());
  const double yaw = std::atan2(base_cube.linear()(1, 0), base_cube.linear()(0, 0));
  // 下降时允许指尖接触目标。桌面、盒子和其余连杆仍参与碰撞检查。
  const auto original_matrix = read_collision_matrix();
  collision_detection::AllowedCollisionMatrix contact(original_matrix);
  for (const auto & link : touch_links) {
    contact.setEntry(object_id, link, true);
  }
  apply_contact_permissions(contact);
  try {
    RCLCPP_INFO(node_->get_logger(), "低速接近并闭合夹爪");
    cartesian(poses.grasp);
    // 用真实关节状态的 TCP 校验中心和开合轴，避免轨迹控制误差
    // 或姿态构造错误时仍执行闭合。正方形的误差按 90° 对称折叠。
    const auto actual_tcp = tf(base_frame, tcp, latest);
    const double center_error = (actual_tcp.translation() - base_cube.translation()).norm();
    // 旋转矩阵第一列是 TCP 的 X 轴在基座中的方向。取其 XY 投影角作为开合方向。
    const double opening_yaw = std::atan2(actual_tcp.linear()(1, 0), actual_tcp.linear()(0, 0));
    const double yaw_error = std::abs(std::remainder(opening_yaw - yaw, pi / 2));
    RCLCPP_INFO(node_->get_logger(), "抓取对齐：中心偏差 %.2f mm，开合轴偏差 %.2f°",
      center_error * 1000, yaw_error * 180 / pi);
    require(center_error < 0.004 && yaw_error < 3 * pi / 180, "夹爪未对正视觉抓取目标");

    // 指垫几何在 q≈0.357 rad 时的开口约为 50 mm。
    // 到 0.38 rad 的空载开口略小于方块，留少量预紧行程。
    //     // 闭合前记录 Gazebo 真实高度，作为后续抬升量的基线。
    const double initial_height = cube_position().z();
    command_gripper(gripper_closed_angle);
    // 附着仅用于在仿真中保持已对正的夹持。先用两侧指垫的实测 TF
    // 检查指垫是否真的到达方块两侧；当前间距太大或夹偏都应退出。
    if (simulate_attachment_) {
      verify_pad_alignment(base_cube.translation(), tf(base_frame, tcp, latest), latest);
    }
    // 规划侧附着用视觉目标在基座下的位姿换算成 TCP 相对位姿。
    // MoveIt 随动几何和 Gazebo 中的物理约束是两个独立接口。
    moveit_msgs::msg::AttachedCollisionObject attached;
    attached.link_name = tcp;
    attached.touch_links = touch_links;
    attached.object = cube;
    attached.object.header.frame_id = tcp;
    // T_tcp_cube = inverse(T_base_tcp_actual) * T_base_cube。
    // 把方块几何从基座系改写到 TCP 系，使 MoveIt 能随末端检查碰撞。
    attached.object.primitive_poses[0] = tf2::toMsg(
      Eigen::Isometry3d(actual_tcp.inverse() * base_cube));
    // MoveIt 附着时会自动移除同 ID 的世界物体。
    require(scene_->applyAttachedCollisionObject(attached), "无法更新 MoveIt 的附着物");

    // 仿真抓取入口启用固定关节来保持夹持，闭合和指垫检查都已完成。
    // 服务失败时尝试撤销 MoveIt 附着并恢复目标在规划场景中的表示。
    if (simulate_attachment_) {
      try {
        attach_in_gazebo();
      } catch (...) {
        attached.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
        scene_->applyAttachedCollisionObject(attached);
        scene_->applyCollisionObject(cube);
        throw;
      }
    }

    // 抬升的第一小段允许方块离开桌面时仍有接触，然后恢复原始碰撞规则。
    contact.setEntry(object_id, "work_table_top", true);
    apply_contact_permissions(contact);
    auto clearance = poses.grasp;
    clearance.translation().z() += clearance_height;
    cartesian(clearance);
    set_collision_matrix(original_matrix);
    cartesian(poses.pregrasp);

    // Gazebo 验收在抬升后等一秒，检查是否实际升高 40 mm 且仍在 TCP 附近。
    std::this_thread::sleep_for(1s);
    const auto lifted_cube = cube_position();
    const double lift = lifted_cube.z() - initial_height;
    // 直接在 Gazebo 的 TCP 链节坐标系下查询方块，避免比较两个不同时刻的位姿。
    const double hold_error = cube_position("ur5::" + std::string(tcp)).norm();
    RCLCPP_INFO(node_->get_logger(), "Gazebo 方块实际升高 %.1f mm，保持后方块距 TCP %.1f mm",
      lift * 1000, hold_error * 1000);
    if (lift < 0.04 || hold_error > 0.015) {
      attached.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
      require(scene_->applyAttachedCollisionObject(attached), "未抬起方块且无法清理规划附着物");
      throw std::runtime_error("末端已抬升，但 Gazebo 中红方块未随夹爪升高");
    }
  } catch (...) {
    // 接近、闭合或抬升异常时也尝试恢复本轮开始前的碰撞矩阵。
    try {
      set_collision_matrix(original_matrix);
    } catch (const std::exception & error) {
      RCLCPP_ERROR(node_->get_logger(), "恢复碰撞矩阵失败：%s", error.what());
    }
    throw;
  }
  set_collision_matrix(original_matrix);
}

// 查 T_target_source，最多等待 200 ms 让指定时间的变换进入缓存。
Eigen::Isometry3d PickMotion::tf(const std::string & target, const std::string & source,
  const rclcpp::Time & stamp)
{
  return tf2::transformToEigen(buffer_.lookupTransform(target, source, stamp, 200ms));
}

void PickMotion::execute_cartesian(
  const moveit::core::RobotState & start,
  moveit_msgs::msg::RobotTrajectory & message, double velocity, double acceleration)
{
  // 笛卡尔插值给出了路点。根据关节限制补齐时间、速度和加速度后才发给控制器。
  robot_trajectory::RobotTrajectory trajectory(arm_.getRobotModel(), "ur5_arm");
  trajectory.setRobotTrajectoryMsg(start, message);
  trajectory_processing::IterativeParabolicTimeParameterization timing;
  require(timing.computeTimeStamps(trajectory, velocity, acceleration), "笛卡尔轨迹限速失败");
  trajectory.getRobotTrajectoryMsg(message);
  require(arm_.execute(message) == moveit::core::MoveItErrorCode::SUCCESS, "执行笛卡尔轨迹失败");
}

void PickMotion::cartesian(const Eigen::Isometry3d & goal)
{
  // 从本段实测起点检查完整、无碰撞、无明显关节跳变的路径，再低速执行。
  const auto state = arm_.getCurrentState(2.0);
  require(state != nullptr, "没有笛卡尔规划所需的当前关节状态");
  arm_.setStartState(*state);
  moveit_msgs::msg::RobotTrajectory message;
  const double fraction = arm_.computeCartesianPath(
    {tf2::toMsg(goal)}, cartesian_step, 2.0, message, true);
  require(fraction >= minimum_path_fraction && std::isfinite(joint_travel(message)),
    "笛卡尔路径不完整或关节跳变");
  execute_cartesian(*state, message, 0.06, 0.08);
}

void PickMotion::command_gripper(double q)
{
  require(gripper_->wait_for_action_server(10s), "夹爪控制器未就绪");
  Gripper::Goal goal;
  goal.trajectory.joint_names = finger_joints;
  trajectory_msgs::msg::JointTrajectoryPoint point;
  // Gazebo 夹爪控制器需要同时接收六个关节目标。
  // q 是左侧主动关节角，其他关节按镜像方向和连杆关系带上正负号。
  // 两指从当前开口运动到目标开口，分配 3 秒完成。
  point.positions = {q, -q, q, -q, -q, q};
  point.time_from_start.sec = 3;
  goal.trajectory.points.push_back(point);
  //   // 先确认控制器接收目标，再等待执行结果，等待超时就请求取消。
  const auto handle = wait_result(gripper_->async_send_goal(goal), "发送夹爪目标");
  require(handle != nullptr, "夹爪拒绝目标");
  const auto future = gripper_->async_get_result(handle);
  if (future.wait_for(10s) != std::future_status::ready) {
    gripper_->async_cancel_goal(handle);
    throw std::runtime_error("等待夹爪执行结果超时，已请求取消");
  }
  // action 的执行状态和控制器的轨迹错误码都成功才继续。
  const auto result = future.get();
  require(result.result != nullptr, "夹爪未返回执行结果");
  require(result.code == rclcpp_action::ResultCode::SUCCEEDED &&
    result.result->error_code == Gripper::Result::SUCCESSFUL,
    "夹爪轨迹执行失败：" + result.result->error_string);
}

// 读取 MoveIt 当前的允许碰撞矩阵，以便任务结束后恢复。
moveit_msgs::msg::AllowedCollisionMatrix PickMotion::read_collision_matrix()
{
  require(get_scene_->wait_for_service(5s), "MoveIt 碰撞场景服务未就绪");
  auto request = std::make_shared<GetScene::Request>();
  request->components.components = moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX;
  return wait_result(get_scene_->async_send_request(request), "读取碰撞矩阵")
    ->scene.allowed_collision_matrix;
}

// 只提交碰撞矩阵的增量更新，保留场景中的其他物体和机器人状态。
void PickMotion::set_collision_matrix(
  const moveit_msgs::msg::AllowedCollisionMatrix & matrix)
{
  moveit_msgs::msg::PlanningScene update;
  update.is_diff = true;
  update.robot_state.is_diff = true;
  update.allowed_collision_matrix = matrix;
  require(scene_->applyPlanningScene(update), "无法设置允许碰撞矩阵");
}

// 把本阶段的接触规则转换成 MoveIt 消息，再提交给规划场景服务。
void PickMotion::apply_contact_permissions(
  const collision_detection::AllowedCollisionMatrix & contact)
{
  moveit_msgs::msg::AllowedCollisionMatrix message;
  contact.getMessage(message);
  set_collision_matrix(message);
}

// 仿真真值只用于检查方块是否抬起，抓取目标来自视觉。
Eigen::Vector3d PickMotion::cube_position(const std::string & reference_frame)
{
  require(get_entity_->wait_for_service(5s), "Gazebo 验证服务未就绪");
  auto request = std::make_shared<GetEntity::Request>();
  request->name = object_id;
  request->reference_frame = reference_frame;
  const auto response = wait_result(get_entity_->async_send_request(request), "读取方块位置");
  require(response->success, "Gazebo 无法查询红方块位置");
  const auto & p = response->state.pose.position;
  return {p.x, p.y, p.z};
}

void PickMotion::verify_pad_alignment(
  const Eigen::Vector3d & target, const Eigen::Isometry3d & base_tcp,
  const rclcpp::Time & stamp)
{
  // 由左右指尖碰撞网格的内侧平面范围得到指垫中心，单位为米。
  const Eigen::Vector3d left_center = tf(base_frame, touch_links[0], stamp) *
    Eigen::Vector3d(-0.025256, -0.000800, 0.032017);
  const Eigen::Vector3d right_center = tf(base_frame, touch_links[1], stamp) *
    Eigen::Vector3d(0.025256, 0.000050, 0.032017);
  //   // 将两个指垫相对目标的偏移旋转到 TCP 轴向，分别比较开合方向和侧向偏差。
  const Eigen::Vector3d left = base_tcp.linear().transpose() * (left_center - target);
  const Eigen::Vector3d right = base_tcp.linear().transpose() * (target - right_center);
  // +X 方向两侧应各离方块中心 25 mm，并且在夹持面的有效范围内。
  constexpr double side_tolerance = 0.004;
  constexpr double center_tolerance = 0.010;
  require(std::abs(left.x() - cube_size / 2) < side_tolerance &&
    left.tail<2>().norm() < center_tolerance &&
    std::abs(right.x() - cube_size / 2) < side_tolerance &&
    right.tail<2>().norm() < center_tolerance,
    "两侧指垫未到达方块的相对侧面，不能建立仿真附着");
  RCLCPP_INFO(node_->get_logger(), "指垫对位通过：指垫间距 %.1f mm，启用 Gazebo 夹持保持",
    (left.x() + right.x()) * 1000);
}

// 可选仿真模式。通过固定关节使方块跟随夹爪的参考链节。
void PickMotion::attach_in_gazebo()
{
  auto client = node_->create_client<Attach>("/gazebo/attach");
  require(client->wait_for_service(5s), "Gazebo 固定关节服务未就绪");
  //   // 通过模型和链节名称建立固定关节。这个服务只改变 Gazebo 的物理约束。
  auto request = std::make_shared<Attach::Request>();
  request->joint_name = "visual_pick_grasp";
  request->model_name_1 = "ur5";
  request->link_name_1 = tcp;
  request->model_name_2 = object_id;
  request->link_name_2 = "link";
  const auto response = wait_result(client->async_send_request(request), "附着仿真方块");
  require(response->success, "Gazebo 无法附着方块：" + response->message);
}
}  // namespace armrobot_visual_pick
