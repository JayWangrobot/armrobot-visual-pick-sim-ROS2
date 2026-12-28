// 机械臂与夹爪的抓取执行。输入是观测模块求得的基座系方块位姿。
// 负责观察位运动、预抓、闭合、抬升、盒口放置与回 Home。
// MoveIt 管理轨迹和碰撞物，夹爪 Action 执行开合，Gazebo 服务管理物理附着并验收抓放。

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
#include <gazebo_model_attachment_plugin_msgs/srv/detach.hpp>
#include <moveit/collision_detection/collision_matrix.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <tf2_eigen/tf2_eigen.hpp>

namespace armrobot_visual_pick
{
// 临时沿用已记录的 pose1。六个目标以关节名对应，单位是弧度。
// 以后确认观察位后直接替换这里的六个数值。
const std::map<std::string, double> observation_joints{
  // 基座回转轴的观察角。
  {"shoulder_pan_joint", -0.6771662089},
  // 肩部抬升轴的观察角。
  {"shoulder_lift_joint", -1.7915440604},
  // 肘部弯曲轴的观察角。
  {"elbow_joint", 1.7732117851},
  // 第一腕轴的观察角。
  {"wrist_1_joint", -1.5279129456},
  // 第二腕轴的观察角。
  {"wrist_2_joint", -1.5959224558},
  // 第三腕轴的观察角。
  {"wrist_3_joint", -0.5749225688},
};

namespace
{
// 使用秒和毫秒的时间字面量。
using namespace std::chrono_literals;
// 用单调时钟衡量本地等待时长。
using Clock = std::chrono::steady_clock;
// 简写 Gazebo 建立固定关节的服务类型。
using Attach = gazebo_model_attachment_plugin_msgs::srv::Attach;
// 简写 Gazebo 移除固定关节的服务类型。
using Detach = gazebo_model_attachment_plugin_msgs::srv::Detach;

// tool0 是 MoveIt 的规划末端，TCP 是夹持中心。两者的固定偏移从 TF 获取。
// 指定 MoveIt 解算用的末端链接。
constexpr char tool[] = "tool0";
// 指定指垫之间的 TCP 链接。
constexpr char tcp[] = "grasp_attachment_link";
// 与现有 Gazebo 模型和 MoveIt 碰撞物共用 ID。
// 统一使用红方块的场景 ID。
constexpr char single_cube_id[] = "red_cube";
// 设置 Gazebo 固定关节的名字。
constexpr char grasp_joint[] = "visual_pick_grasp";
// 指定 Gazebo 中的 UR5 模型名。
constexpr char robot_model[] = "ur5";
// 抓取路径参数统一使用米，关节跳变和夹爪开合量使用弧度。
// 设定预抓位相对抓取位的高度。
constexpr double pregrasp_height = 0.09;
// 设定恢复桌面碰撞检查前的抬升距离。
constexpr double clearance_height = 0.015;
// 设定笛卡尔插值的平移步长。
constexpr double cartesian_step = 0.005;
// 要求笛卡尔规划至少完成 99.9%。
constexpr double minimum_path_fraction = 0.999;
// 限制相邻路点上单个关节的角度差。
constexpr double max_joint_step = 0.25;
// 设置摩擦模式的闭合角度目标。
constexpr double friction_grip_angle = 0.46;
// 设置固定关节对照模式的闭合角度目标。
constexpr double attachment_grip_angle = 0.38;
// 保存圆周率以换算角度和对称朝向。
constexpr double pi = 3.14159265358979323846;

// 单方块演示沿用原收纳盒；分拣任务从外部传入目的料盒和落点。
const BinTarget single_bin{{0.77, 0.24}, {0.18, 0.13}, 0.03, 0.28, {0.665, 0.24}};
// 方块中心高出盒沿 55 mm，给方块下缘留出净空。
constexpr double release_above_rim = 0.055;

// 顺序与 command_gripper() 的六个位置值一一对应。
const std::vector<std::string> finger_joints{
  // 首先放入左右外侧指节。
  "robotiq_85_left_knuckle_joint", "robotiq_85_right_knuckle_joint",
  // 接着放入左右内侧指节。
  "robotiq_85_left_inner_knuckle_joint", "robotiq_85_right_inner_knuckle_joint",
  // 最后放入左右指尖关节。
  "robotiq_85_left_finger_tip_joint", "robotiq_85_right_finger_tip_joint",
};
// 最后接近时允许这两个指尖接触方块，其他连杆仍做碰撞检查。
const std::vector<std::string> touch_links{
  // 列出下降阶段可接触目标的两侧指尖。
  "robotiq_85_left_finger_tip_link", "robotiq_85_right_finger_tip_link",
};

// 当前步骤失败就结束本轮抓取，避免后续使用无效目标或轨迹。
void require(bool success, const std::string & message)
{
  // 检查当前步骤是否成功。
  if (!success) {
    // 用调用方提供的消息报告失败。
    throw std::runtime_error(message);
  }
}

// 主线程等待结果，ROS 回调线程负责接收服务和 action 的应答。
template<typename Future>
auto wait_result(Future future, const std::string & operation)
{
  // 最多等待 10 秒接收异步结果。
  require(future.wait_for(10s) == std::future_status::ready, operation + "超时");
  // 等待成功后取出结果。
  return future.get();
}

// 分数完整仍可能遇到逆解跳变。按相邻关节位置检查实际发送给控制器的轨迹，
// 禁止突然切换逆解或以跨 ±2π 的方式绕行。
double joint_travel(const moveit_msgs::msg::RobotTrajectory & trajectory)
{
  // 访问轨迹中按时间排列的关节路点。
  const auto & points = trajectory.joint_trajectory.points;
  // 检查轨迹是否包含可比较的相邻路点。
  if (points.size() < 2) {
    // 将空轨迹或单点轨迹标为不可用。
    return std::numeric_limits<double>::infinity();
  }
  // 初始化所有关节的累计运动量。
  double total = 0;
  // 从第二个路点起逐段计算角度变化。
  for (size_t step = 1; step < points.size(); ++step) {
    // 遍历当前段涉及的每个关节。
    for (size_t joint = 0; joint < points[step].positions.size(); ++joint) {
      // 直接比较相邻指令角度，以识别跨整圈跳变。
      const double delta = std::abs(points[step].positions[joint] - points[step - 1].positions[joint]);
      // 检查单个关节的变化是否超过上限。
      if (delta > max_joint_step) {
        // 将出现逆解跳变的轨迹标为不可用。
        return std::numeric_limits<double>::infinity();
      }
      // 累加当前关节的角度变化。
      total += delta;
    }
  }
  // 返回整条轨迹的累计关节运动量。
  return total;
}
}  // namespace

PickMotion::PickMotion(
  rclcpp::Node::SharedPtr node, tf2_ros::Buffer & buffer, bool simulate_attachment,
  const std::vector<std::string> & scene_objects)
// 保存 ROS 节点、共享 TF 和夹持模式。
: node_(std::move(node)), buffer_(buffer), simulate_attachment_(simulate_attachment),
  // 接入 UR5 的 MoveIt 规划组。
  arm_(node_, "ur5_arm", nullptr, rclcpp::Duration::from_seconds(20.0)),
  // 创建发送六轴夹爪轨迹的 Action 客户端。
  gripper_(rclcpp_action::create_client<Gripper>(node_, "/gripper_controller/follow_joint_trajectory")),
  // 创建读取 MoveIt 场景的服务客户端。
  get_scene_(node_->create_client<GetScene>("/get_planning_scene")),
  // 创建查询 Gazebo 实测方块状态的客户端。
  get_entity_(node_->create_client<GetEntity>("/verification/get_entity_state"))
{
  // tool0 是 MoveIt 解算的末端。所有笛卡尔目标都相对于 base_link。
  // 常规规划先使用关节速度和加速度上限的 10%，笛卡尔段执行时单独限速。
  // 将 tool0 设为 MoveIt 规划末端。
  require(arm_.setEndEffectorLink(tool), "MoveIt 无法设置 tool0 为末端");
  // 用基座坐标系表达末端目标。
  arm_.setPoseReferenceFrame(base_frame);
  // 给每次常规规划分配最多 10 秒。
  arm_.setPlanningTime(10.0);
  // 将常规轨迹的速度上限缩放至 10%。
  arm_.setMaxVelocityScalingFactor(0.1);
  // 将常规轨迹的加速度上限缩放至 10%。
  arm_.setMaxAccelerationScalingFactor(0.1);
  // 确认可读取机械臂的位置反馈。
  require(arm_.getCurrentState(10.0) != nullptr, "没有收到机械臂当前状态");
  // 收到机械臂状态后等待场景服务和初始碰撞物，避免空场景规划。
  // 确认读取碰撞场景的服务已经就绪。
  require(get_scene_->wait_for_service(10s), "MoveIt 碰撞场景服务未就绪");
  // 建立更新 MoveIt 碰撞场景的接口。
  scene_ = std::make_unique<Scene>("", false);
  // 等待桌面、盒底与方块的初始碰撞物。
  wait_for_scene(scene_objects);
}

// 调度一轮抓取和放置动作。
void PickMotion::pick(const Eigen::Isometry3d & base_cube)
{
  const auto cube = grasp(base_cube, single_cube_id);
  move_above_bin(cube.id, single_bin);
  place_in_bin(cube, single_bin);
  move_home();
  RCLCPP_INFO(node_->get_logger(), "完成抓取、入盒和回 Home");
}

moveit_msgs::msg::CollisionObject PickMotion::grasp(
  const Eigen::Isometry3d & base_cube, const std::string & object_id)
{
  // 用视觉位姿更新同名碰撞物，桌面和收纳盒继续由启动场景提供。
  // 准备将视觉方块同步到规划场景。
  moveit_msgs::msg::CollisionObject cube;
  // 指定碰撞物位姿在基座坐标系表达。
  cube.header.frame_id = base_frame;
  // 使用同名 ID 覆盖场景中的旧方块。
  cube.id = object_id;
  // 将更新操作设为添加或替换。
  cube.operation = cube.ADD;
  // 将碰撞物外层位姿设为单位旋转。
  cube.pose.orientation.w = 1.0;
  // 使用 50 mm 立方体作为碰撞几何，形状位姿采用同一份视觉结果。
  // 创建方块的基本碰撞几何。
  shape_msgs::msg::SolidPrimitive box;
  // 将几何类型设成长方体。
  box.type = box.BOX;
  // 将三个边长都设为标称方块尺寸。
  box.dimensions = {cube_size, cube_size, cube_size};
  // 将碰撞形状加入方块消息。
  cube.primitives.push_back(box);
  // 为形状设置视觉求得的位姿。
  cube.primitive_poses.push_back(tf2::toMsg(base_cube));
  // 同步更新 MoveIt 中的方块碰撞物。
  require(scene_->applyCollisionObject(cube), "无法更新 MoveIt 中的工件碰撞物");

  // 先执行预抓轨迹，再将同一组末端目标用于下降和抬升。
  // 规划并执行代价最低的预抓轨迹。
  const auto poses = move_to_pregrasp(base_cube);
  // 保持选中的朝向下降、闭合并抬升。
  grasp_and_lift(base_cube, cube, poses);
  return cube;
}

void PickMotion::wait_for_scene(const std::vector<std::string> & scene_objects)
{
  // 先确认静态环境已经提交。目标在此之后才用视觉结果覆盖同一 ID。
  // 设置等待场景就绪的截止时间。
  const auto deadline = Clock::now() + 10s;
  // 在 ROS 运行期间轮询场景。
  while (rclcpp::ok() && Clock::now() < deadline) {
    // 检查桌面、盒底和方块是否全部加载。
    if (scene_->getObjects(scene_objects).size() == scene_objects.size()) {
      // 拒绝上一次仍处于附着状态的场景，避免把同一物体再次当作桌面目标。
      // 检查方块是否已经附着在机械臂上。
      require(scene_->getAttachedObjects(scene_objects).empty(),
        "工件仍附着在末端，请重置场景后重试");
      // 场景可用时结束等待。
      return;
    }
    // 给碰撞节点留出更新时间。
    std::this_thread::sleep_for(200ms);
  }
  // 超时后报告碰撞场景未就绪。
  throw std::runtime_error("未加载当前世界对应的 MoveIt 碰撞场景");
}

void PickMotion::move_to_observation()
{
  // 先张开夹爪，再执行 observation_joints 中的关节角。轨迹成功后才开始观察。
  // 先打开夹爪为观察和接近留出空间。
  command_gripper(0.0);
  // 记录即将使用的预设观察位。
  RCLCPP_INFO(node_->get_logger(), "规划到临时观察位 pose1");
  // 观察位用关节角目标，从实际反馈的起点进行全局规划。
  // 用当前反馈作为观察位规划起点。
  arm_.setStartStateToCurrentState();
  // 写入六轴目标并核对关节限制。
  require(arm_.setJointValueTarget(observation_joints), "观察关节角超出机器人限制");
  // 准备保存观察位的规划结果。
  Arm::Plan plan;
  // 计算去观察位的关节轨迹。
  require(arm_.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS, "机械臂规划失败");
  // 执行轨迹并确认到达观察位。
  require(arm_.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS, "机械臂执行失败");
}

bool PickMotion::at_observation()
{
  const auto state = arm_.getCurrentState(0.2);
  if (!state) {
    return false;
  }
  constexpr double tolerance = 0.015;
  for (const auto & [name, expected] : observation_joints) {
    const double actual = state->getVariablePosition(name);
    if (!std::isfinite(actual) || std::abs(actual - expected) > tolerance) {
      return false;
    }
  }
  return true;
}

PickMotion::PickPoses PickMotion::move_to_pregrasp(const Eigen::Isometry3d & base_cube)
{
  // 方块每旋转 90° 都等价，因此为四个夹持方向分别规划局部直线路径。
  // 以实测关节状态为起点做局部逆解，检查相邻路点的关节变化。
  // 用零时间戳请求最新的固定 TF。
  const rclcpp::Time latest(0, 0, node_->get_clock()->get_clock_type());
  // 获取从 TCP 到 tool0 的固定变换。
  const auto tool_tcp = tf(tool, tcp, latest);
  // 读取方块 X 轴在基座 XY 平面的朝向。
  const double yaw = std::atan2(base_cube.linear()(1, 0), base_cube.linear()(0, 0));
  // 读取用于比较各条候选轨迹的实测状态。
  const auto start = arm_.getCurrentState(2.0);
  // 检查观察位的关节状态是否可用。
  require(start != nullptr, "无法读取观察位的当前关节状态");

  // 准备保存选中的抓取位与预抓位。
  PickPoses poses{Eigen::Isometry3d::Identity(), Eigen::Isometry3d::Identity()};
  // 准备保存关节运动量最小的轨迹。
  moveit_msgs::msg::RobotTrajectory transfer;
  // 初始化最优代价，便于接受首个有效候选。
  double best_cost = std::numeric_limits<double>::infinity();
  // 枚举方块每隔 90° 的四个夹持方向。
  for (int quarter = 0; quarter < 4; ++quarter) {
    // TCP 的 ±X 轴连接两侧指垫。绕基座 Z 对准视觉方块边，
    // 再翻转 TCP 的 Z 轴朝向桌面，使两个指垫分列于方块对边。
    // 初始化当前候选的 TCP 位姿。
    Eigen::Isometry3d tcp_goal = Eigen::Isometry3d::Identity();
    // 让夹爪向下并对准对应的方块边。
    tcp_goal.linear() = (
      Eigen::AngleAxisd(yaw + quarter * pi / 2, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(pi, Eigen::Vector3d::UnitX())).toRotationMatrix();
    // 让 TCP 位于视觉检测到的方块中心。
    tcp_goal.translation() = base_cube.translation();
    // MoveIt 控制的是 tool0。通过 TCP 安装偏移的逆变换，求出 tool0 的目标。
    // 反算 MoveIt 规划末端的抓取位姿。
    const Eigen::Isometry3d tool_grasp = tcp_goal * tool_tcp.inverse();
    // 仅将目标沿基座 +Z 提高 90 mm，保持抓取朝向。
    // 复制抓取姿态作为预抓位的基础。
    Eigen::Isometry3d tool_pregrasp = tool_grasp;
    // 沿基座 Z 正向抬高预抓位置。
    tool_pregrasp.translation().z() += pregrasp_height;

    // 保存当前方向求得的候选轨迹。
    moveit_msgs::msg::RobotTrajectory candidate;
    // 让每条候选都从同一份实测状态出发。
    arm_.setStartState(*start);
    // 启用碰撞检查；同时记录路径完成比例和所有关节的累计变化量。
    // 对当前预抓位计算带碰撞检查的直线路径。
    const double fraction = arm_.computeCartesianPath(
      {tf2::toMsg(tool_pregrasp)}, cartesian_step, 2.0, candidate, true);
    // 计算关节总变化并排除跳变。
    const double cost = joint_travel(candidate);
    // 记录候选路径的完成率与关节代价。
    RCLCPP_INFO(node_->get_logger(), "预抓候选 %d：路径 %.1f%%，关节总变化 %.3f rad",
      quarter + 1, fraction * 100, cost);
    // 只考虑接近完整且无关节跳变的轨迹，再选累计关节变化最小的一条。
    // 检查路径完成率和代价是否优于当前结果。
    if (fraction >= minimum_path_fraction && cost < best_cost) {
      // 保存更小的关节运动量。
      best_cost = cost;
      // 保留同一朝向的抓取位与预抓位。
      poses = {tool_grasp, tool_pregrasp};
      // 将新候选保存为最佳轨迹。
      transfer = std::move(candidate);
    }
  }
  // 没有有效候选时终止本轮预抓。
  if (!std::isfinite(best_cost)) {
    throw PregraspUnavailable("没有可达的局部预抓轨迹");
  }
  // 记录选中轨迹的代价和视觉方块边朝向。
  RCLCPP_INFO(node_->get_logger(), "预抓采用关节总变化 %.3f rad 的路径；方块边角 %.2f°",
    best_cost, yaw * 180 / pi);
  // 为预抓轨迹补齐时间后执行。
  execute_cartesian(*start, transfer, 0.12, 0.12);
  // 返回后续下降和抬升共用的末端位姿。
  return poses;
}

void PickMotion::grasp_and_lift(
  const Eigen::Isometry3d & base_cube,
  const moveit_msgs::msg::CollisionObject & cube, const PickPoses & poses)
{
  // 用最新 TF 检查实际对位结果。
  const rclcpp::Time latest(0, 0, node_->get_clock()->get_clock_type());
  // 读取方块边在基座水平面内的角度。
  const double yaw = std::atan2(base_cube.linear()(1, 0), base_cube.linear()(0, 0));
  // 下降时允许指尖接触目标。桌面、盒子和其余连杆仍参与碰撞检查。
  // 保存进入抓取阶段之前的碰撞矩阵。
  const auto original_matrix = read_collision_matrix();
  // 从原矩阵复制一份临时接触规则。
  collision_detection::AllowedCollisionMatrix contact(original_matrix);
  // 逐个处理允许接触方块的指尖。
  for (const auto & link : touch_links) {
    // 临时允许该指尖与方块接触。
    contact.setEntry(cube.id, link, true);
  }
  // 把下降阶段的规则提交给规划场景。
  apply_contact_permissions(contact);
  // 捕获下降、闭合和抬升过程的异常。
  try {
    // 记录即将进入低速接近阶段。
    RCLCPP_INFO(node_->get_logger(), "低速接近并闭合夹爪");
    // 用笛卡尔路径下降到抓取位。
    cartesian(poses.grasp);
    // 用真实关节状态的 TCP 校验中心和开合轴，避免轨迹控制误差
    // 或姿态构造错误时仍执行闭合。正方形的误差按 90° 对称折叠。
    // 读取实测 TCP 的基座位姿。
    const auto actual_tcp = tf(base_frame, tcp, latest);
    // 计算 TCP 与视觉方块中心的距离。
    const double center_error = (actual_tcp.translation() - base_cube.translation()).norm();
    // 旋转矩阵第一列是 TCP 的 X 轴在基座中的方向。取其 XY 投影角作为开合方向。
    // 由 TCP 的 X 轴计算真实开合方向。
    const double opening_yaw = std::atan2(actual_tcp.linear()(1, 0), actual_tcp.linear()(0, 0));
    // 利用正方形的 90° 对称性计算最小角度误差。
    const double yaw_error = std::abs(std::remainder(opening_yaw - yaw, pi / 2));
    // 输出夹持中心与开合方向的偏差。
    RCLCPP_INFO(node_->get_logger(), "抓取对齐：中心偏差 %.2f mm，开合轴偏差 %.2f°",
      center_error * 1000, yaw_error * 180 / pi);
    // 只有位置和朝向都对准才允许闭合。
    require(center_error < 0.004 && yaw_error < 3 * pi / 180, "夹爪未对正视觉抓取目标");

    // 约 0.357 rad 时两侧指垫间距为 50 mm。摩擦模式继续给出更小开口的
    // 目标，指垫接触后由位置误差产生保持力矩。闭合前记录实际高度以验收抬升。
    // 记录闭合前方块的实测高度。
    const double initial_height = cube_position(cube.id).z();
    // 按当前夹持模式发送对应的闭合目标。
    command_gripper(simulate_attachment_ ? attachment_grip_angle : friction_grip_angle);
    // 附着仅用于在仿真中保持已对正的夹持。先用两侧指垫的实测 TF
    // 检查指垫是否真的到达方块两侧；当前间距太大或夹偏都应退出。
    // 在固定关节辅助模式下才执行指垫检查。
    if (simulate_attachment_) {
      // 验证两侧指垫已到达方块的相对侧面。
      verify_pad_alignment(base_cube.translation(), tf(base_frame, tcp, latest), latest);
    }
    // 规划侧附着用视觉目标在基座下的位姿换算成 TCP 相对位姿。
    // MoveIt 随动几何和 Gazebo 中的物理约束是两个独立接口。
    // 构造随夹爪移动的碰撞物消息。
    moveit_msgs::msg::AttachedCollisionObject attached;
    // 设置方块随动的目标链接为 TCP。
    attached.link_name = tcp;
    // 允许附着方块同两侧指尖接触。
    attached.touch_links = touch_links;
    // 闭合后方块与内侧指节的碰撞网格相接。仅对随爪运动的方块
    // 允许这两个额外接触，整个夹爪和方块仍与桌面、盒壁做碰撞检查。
    // 允许附着方块接触左内侧指节。
    attached.touch_links.push_back("robotiq_85_left_inner_knuckle_link");
    // 允许附着方块接触右内侧指节。
    attached.touch_links.push_back("robotiq_85_right_inner_knuckle_link");
    // 复用视觉方块的尺寸和 ID。
    attached.object = cube;
    // 将附着方块的参考系切换到 TCP。
    attached.object.header.frame_id = tcp;
    // T_tcp_cube = inverse(T_base_tcp_actual) * T_base_cube。
    // 把方块几何从基座系改写到 TCP 系，使 MoveIt 能随末端检查碰撞。
    // 将方块位姿从基座换算到实测 TCP 坐标系。
    attached.object.primitive_poses[0] = tf2::toMsg(
      Eigen::Isometry3d(actual_tcp.inverse() * base_cube));
    // MoveIt 附着时会自动移除同 ID 的世界物体。
    // 在 MoveIt 规划场景中建立随动碰撞物。
    require(scene_->applyAttachedCollisionObject(attached), "无法更新 MoveIt 的附着物");

    // 仿真抓取入口启用固定关节来保持夹持，闭合和指垫检查都已完成。
    // 服务失败时尝试撤销 MoveIt 附着并恢复目标在规划场景中的表示。
    // 根据启动选项决定是否建立 Gazebo 固定关节。
    if (simulate_attachment_) {
      // 单独处理仿真附着失败的情况。
      try {
        // 请求 Gazebo 将方块固定到 TCP。
        attach_in_gazebo(cube.id);
      } catch (...) {
        // 将规划侧附着操作切换为移除。
        attached.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
        // 撤销 MoveIt 的方块附着。
        scene_->applyAttachedCollisionObject(attached);
        // 将方块放回 MoveIt 的世界碰撞场景。
        scene_->applyCollisionObject(cube);
        // 将原始附着失败继续向上抛出。
        throw;
      }
    }

    // 抬升的第一小段允许方块离开桌面时仍有接触，然后恢复原始碰撞规则。
    // 短暂允许方块与桌面保持接触。
    contact.setEntry(cube.id, "work_table_top", true);
    // 将离桌阶段的接触规则提交给 MoveIt。
    apply_contact_permissions(contact);
    // 以抓取位为起点构造第一段抬升目标。
    auto clearance = poses.grasp;
    // 将目标竖直抬高到离桌高度。
    clearance.translation().z() += clearance_height;
    // 先沿直线将方块带离桌面。
    cartesian(clearance);
    // 恢复原始碰撞规则以继续抬升。
    set_collision_matrix(original_matrix);
    // 保持抓取朝向回到预抓高度。
    cartesian(poses.pregrasp);

    // Gazebo 验收在抬升后等一秒，检查是否实际升高 40 mm 且仍在 TCP 附近。
    // 留一秒检查方块是否能保持夹持。
    std::this_thread::sleep_for(1s);
    // 读取 Gazebo 中方块的当前中心位置。
    const auto lifted_cube = cube_position(cube.id);
    // 用中心高度差计算实际抬升量。
    const double lift = lifted_cube.z() - initial_height;
    // 直接在 Gazebo 的 TCP 链节坐标系下查询方块，避免比较两个不同时刻的位姿。
    // 计算方块中心相对 TCP 的实际距离。
    const double hold_error = cube_position(cube.id, "ur5::" + std::string(tcp)).norm();
    // 记录实际抬升高度和保持误差。
    RCLCPP_INFO(node_->get_logger(), "Gazebo 方块实际升高 %.1f mm，保持后方块距 TCP %.1f mm",
      lift * 1000, hold_error * 1000);
    // 识别未抬高或已经滑离夹爪的方块。
    if (lift < 0.04 || hold_error > 0.015) {
      // 将未成功抓住的方块标记为取消附着。
      attached.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
      // 清理 MoveIt 中无效的随动方块。
      require(scene_->applyAttachedCollisionObject(attached), "未抬起方块且无法清理规划附着物");
      // 用异常报告方块未能随夹爪抬升。
      throw std::runtime_error("末端已抬升，但 Gazebo 中红方块未随夹爪升高");
    }
  } catch (...) {
    // 接近、闭合或抬升异常时也尝试恢复本轮开始前的碰撞矩阵。
    // 尝试清理异常前设置的临时碰撞规则。
    try {
      // 将碰撞矩阵恢复到抓取前的状态。
      set_collision_matrix(original_matrix);
    } catch (const std::exception & error) {
      // 记录恢复碰撞矩阵时发生的错误。
      RCLCPP_ERROR(node_->get_logger(), "恢复碰撞矩阵失败：%s", error.what());
    }
    // 继续向上报告原始抓取错误。
    throw;
  }
  // 成功结束抓取阶段后恢复原矩阵。
  set_collision_matrix(original_matrix);
}

void PickMotion::move_above_bin(const std::string & object_id, const BinTarget & bin)
{
  // 使用最新变换进行搬运规划。
  const rclcpp::Time latest(0, 0, node_->get_clock()->get_clock_type());
  // 取得世界坐标到规划基座系的变换。
  const auto base_world = tf(base_frame, "world", latest);
  // 读取夹持中心到规划末端的固定偏移。
  const auto tool_tcp = tf(tool, tcp, latest);
  // 测量实际方块中心相对 TCP 的偏移。
  const Eigen::Vector3d tcp_cube = cube_position(object_id, std::string(robot_model) + "::" + tcp);
  // 计算世界系中靠近基座一侧的释放点。
  const Eigen::Vector3d world_target(
    bin.slot.x(), bin.slot.y(), bin.rim + release_above_rim);
  // 把世界竖直方向表示在基座坐标系中。
  const Eigen::Vector3d world_up = base_world.linear().col(2);

  // 从同一份实测关节状态取得当前规划末端，避免重新求起点逆解时换到另一组关节角。
  // 取出搬运起点的实测关节角。
  const auto start = arm_.getCurrentState(2.0);
  // 缺少当前状态时终止搬运规划。
  require(start != nullptr, "无法读取搬运起点的关节状态");
  // 通过正运动学求实测末端在基座下的位姿。
  const Eigen::Isometry3d base_tool =
    start->getGlobalLinkTransform(base_frame).inverse() * start->getGlobalLinkTransform(tool);
  // 将实测末端位姿换算到夹持中心。
  const Eigen::Isometry3d base_tcp = base_tool * tool_tcp;
  // 把世界系释放点变换到基座系。
  const Eigen::Vector3d base_target = base_world * world_target;
  // 计算搬运起点的实测方块中心。
  const Eigen::Vector3d base_cube = base_tcp * tcp_cube;

  // 先在桌上方竖直抬到释放高度，再保持姿态水平移过盒壁。
  // 一次检查两个路点，只有整段完整且关节连续才执行，避免抬到中途才发现横移不可达。
  // 保持当前末端姿态构造抬高路点。
  Eigen::Isometry3d raised = base_tool;
  // 只补偿竖直高度差，再准备横移。
  raised.translation() += world_up * world_up.dot(base_target - base_cube);
  // 保持当前末端姿态构造释放路点。
  Eigen::Isometry3d release = base_tool;
  // 加上当前方块中心到释放点的平移。
  release.translation() += base_target - base_cube;
  // 只覆盖快照里的关节状态，保留 MoveIt 场景中的随爪方块用于碰撞检查。
  // 准备显式传入 MoveIt 的起点消息。
  moveit_msgs::msg::RobotState start_update;
  // 导出关节状态，保留场景现有的附着物。
  moveit::core::robotStateToRobotStateMsg(*start, start_update, false);
  // 将起点标记为对场景当前状态的增量更新。
  start_update.is_diff = true;
  // 设置本次直线规划的起点。
  arm_.setStartState(start_update);
  // 保存由抬高和横移组成的候选轨迹。
  moveit_msgs::msg::RobotTrajectory transfer;
  // 一次计算从起点依次经过两个路点的避障路径。
  const double fraction = arm_.computeCartesianPath(
    {tf2::toMsg(raised), tf2::toMsg(release)}, cartesian_step, 2.0, transfer, true);
  // 计算关节运动量并检查相邻路点是否连续。
  const double travel = joint_travel(transfer);
  // 输出直线搬运的完成率和累计关节变化。
  RCLCPP_INFO(node_->get_logger(), "直线搬运候选：路径 %.1f%%，关节总变化 %.3f rad",
    fraction * 100, travel);
  // 只接受完整且没有明显关节跳变的直线路径。
  if (fraction >= minimum_path_fraction && std::isfinite(travel)) {
    // 记录将采用竖直再水平的搬运动作。
    RCLCPP_INFO(node_->get_logger(), "竖直抬高后直线搬运到盒口 world (%.3f, %.3f, %.3f) m",
      world_target.x(), world_target.y(), world_target.z());
    // 按较低速度和加速度执行搬运轨迹。
    execute_cartesian(*start, transfer, 0.10, 0.10);
    // 搬运完成后交回主流程释放方块。
    return;
  }

  // 直线遇到碰撞或不可达时，仍可使用全局避障。优先沿用当前朝向，再尝试 90° 的等价朝向。
  // 记录直线失败后切换到全局规划。
  RCLCPP_WARN(node_->get_logger(), "直线搬运不可用，改用 MoveIt 全局避障");
  // 按 90° 间隔逐一尝试四个夹持朝向。
  for (int quarter = 0; quarter < 4; ++quarter) {
    // 用当前 TCP 位姿作为候选基础。
    Eigen::Isometry3d tcp_goal = base_tcp;
    // 沿世界向上方向旋转到候选朝向。
    tcp_goal.linear() = (
      Eigen::AngleAxisd(quarter * pi / 2, world_up).toRotationMatrix() *
      tcp_goal.linear()).eval();
    // 位姿目标由希望方块到达的位置反推，补偿方块相对 TCP 的实测偏移。
    // 补偿方块相对 TCP 的偏移以对准落点。
    tcp_goal.translation() = base_target - tcp_goal.linear() * tcp_cube;
    // 将 TCP 位姿换算为 MoveIt 的 tool0 位姿。
    const Eigen::Isometry3d tool_goal = tcp_goal * tool_tcp.inverse();
    // 使用最新的实测状态开始全局规划。
    arm_.setStartStateToCurrentState();
    // 将该候选的末端位姿提交给 MoveIt。
    require(arm_.setPoseTarget(tf2::toMsg(tool_goal)), "无法设置盒口上方的 MoveIt 位姿目标");
    // 准备保存全局规划结果。
    Arm::Plan plan;
    // 求出一条可避障的搬运轨迹。
    const auto result = arm_.plan(plan);
    // 清除本次末端目标，以免影响后续规划。
    arm_.clearPoseTargets();
    // 检查当前候选能否规划成功。
    if (result != moveit::core::MoveItErrorCode::SUCCESS) {
      // 失败时继续尝试下一种朝向。
      continue;
    }
    // 记录找到轨迹的世界系释放点。
    RCLCPP_INFO(node_->get_logger(), "搬运到盒口上方 world (%.3f, %.3f, %.3f) m",
      world_target.x(), world_target.y(), world_target.z());
    // 执行已通过全局规划检查的轨迹。
    require(arm_.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS, "盒口搬运轨迹执行失败");
    // 到达盒口后结束搬运。
    return;
  }
  // 所有候选失败时终止任务并报告原因。
  throw std::runtime_error("MoveIt 无法规划到盒口上方");
}

void PickMotion::place_in_bin(
  const moveit_msgs::msg::CollisionObject & cube, const BinTarget & bin)
{
  // 用方块外接球半径保守估计净空，确认悬在开口内且高于盒沿才允许释放。
  // 用外接球半径保守表示方块的最大范围。
  const double cube_radius = std::sqrt(3.0) * cube_size / 2;
  // 获取释放前方块在世界坐标系的实际中心。
  const auto above_bin = cube_position(cube.id, "world");
  // 检查方块是否完全位于盒口内且高于盒沿。
  require(
    ((above_bin.head<2>() - bin.center).cwiseAbs().array() + cube_radius <
    bin.half_opening.array()).all() && above_bin.z() - cube_radius > bin.rim,
    "方块未到达盒口的安全释放区域");

  // 记录即将张爪放置。
  RCLCPP_INFO(node_->get_logger(), "张开夹爪，释放方块入盒");
  // 命令两侧夹爪张开。
  command_gripper(0.0);
  // 检查是否需要同时解除物理固定关节。
  if (simulate_attachment_) {
    // 解除对照模式使用的 Gazebo 固定关节。
    detach_in_gazebo(cube.id);
  }

  // 手臂停在盒口上方等待方块落下，再把实际落点同步为 MoveIt 世界碰撞物。
  // 等待重力让方块落到盒底。
  std::this_thread::sleep_for(1s);
  // 从 Gazebo 读取放置后的实测位姿。
  const auto landed = cube_pose(cube.id, "world");
  // 准备从规划场景移除随动方块的消息。
  moveit_msgs::msg::AttachedCollisionObject detach;
  // 指定原来附着方块的 TCP 链接。
  detach.link_name = tcp;
  // 用同一个方块 ID 定位待移除的对象。
  detach.object.id = cube.id;
  // 将操作设为解除规划附着。
  detach.object.operation = detach.object.REMOVE;
  // 提交解除附着的消息并确认成功。
  require(scene_->applyAttachedCollisionObject(detach), "无法移除 MoveIt 中的随动方块");
  // 复制原方块的尺寸与标识。
  auto placed = cube;
  // 让落点以世界坐标系表达。
  placed.header.frame_id = "world";
  // 将几何体位姿更新为实测落点。
  placed.primitive_poses[0] = landed;
  // 以世界碰撞物的形式重新加入方块。
  require(scene_->applyCollisionObject(placed), "无法将落下的方块更新到 MoveIt 场景");
  // 提取落点的水平坐标用来核对盒口边界。
  const Eigen::Vector2d landed_xy(landed.position.x, landed.position.y);
  // 核对方块是否落入盒底且未越出内边界。
  require(
    ((landed_xy - bin.center).cwiseAbs().array() + cube_radius < bin.half_opening.array()).all() &&
    std::abs(landed.position.z - (bin.floor + cube_size / 2)) < 0.010,
    "方块释放后未落到盒底内部");
  // 输出已入盒方块实际落下的位置。
  RCLCPP_INFO(node_->get_logger(), "方块已落入盒底 world (%.3f, %.3f, %.3f) m",
    landed.position.x, landed.position.y, landed.position.z);
}

void PickMotion::move_home()
{
  // Home 使用 ur5_arm 在 SRDF 中定义的命名关节目标，从释放后的实测状态重新规划。
  // 记录回 Home 规划开始。
  RCLCPP_INFO(node_->get_logger(), "规划返回 MoveIt Home");
  // 选中 SRDF 定义的命名关节目标。
  require(arm_.setNamedTarget("home"), "MoveIt 未找到 home 关节目标");
  // 轨迹后处理可能引入前臂与相机的碰撞。被 MoveIt 拒绝时重新采样，只有通过检查才执行。
  // 将回位规划限制在最多三次请求。
  for (int attempt = 0; attempt < 3; ++attempt) {
    // 每次从实测关节状态重新开始。
    arm_.setStartStateToCurrentState();
    // 准备保存本次回位轨迹。
    Arm::Plan plan;
    // 仅执行通过 MoveIt 检查的回位规划。
    if (arm_.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
      // 执行返回 Home 的轨迹并校验结果。
      require(arm_.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS, "回 Home 执行失败");
      // 成功抵达后结束回位流程。
      return;
    }
  }
  // 多次规划失败后报告回位错误。
  throw std::runtime_error("回 Home 规划失败");
}

// 查 T_target_source，最多等待 200 ms 让指定时间的变换进入缓存。
Eigen::Isometry3d PickMotion::tf(const std::string & target, const std::string & source,
  const rclcpp::Time & stamp)
{
  // 按指定时间查询 TF，并转换为 Eigen 刚体变换。
  return tf2::transformToEigen(buffer_.lookupTransform(target, source, stamp, 200ms));
}

void PickMotion::execute_cartesian(
  const moveit::core::RobotState & start,
  moveit_msgs::msg::RobotTrajectory & message, double velocity, double acceleration)
{
  // 笛卡尔插值给出了路点。根据关节限制补齐时间、速度和加速度后才发给控制器。
  // 根据机器人模型和规划组建立轨迹对象。
  robot_trajectory::RobotTrajectory trajectory(arm_.getRobotModel(), "ur5_arm");
  // 导入起点状态和已规划的关节路径。
  trajectory.setRobotTrajectoryMsg(start, message);
  // 创建用于计算路点时间的参数化过程。
  trajectory_processing::IterativeParabolicTimeParameterization timing;
  // 应用速度与加速度缩放计算时间戳。
  require(timing.computeTimeStamps(trajectory, velocity, acceleration), "笛卡尔轨迹限速失败");
  // 将含时间信息的轨迹写回执行消息。
  trajectory.getRobotTrajectoryMsg(message);
  // 发送轨迹给 MoveIt 并确认执行成功。
  require(arm_.execute(message) == moveit::core::MoveItErrorCode::SUCCESS, "执行笛卡尔轨迹失败");
}

void PickMotion::cartesian(const Eigen::Isometry3d & goal)
{
  // 从本段实测起点检查完整、无碰撞、无明显关节跳变的路径，再低速执行。
  // 读取当前关节位置作为这段直线的起点。
  const auto state = arm_.getCurrentState(2.0);
  // 当前状态不可用时立即终止这段动作。
  require(state != nullptr, "没有笛卡尔规划所需的当前关节状态");
  // 将实测起点交给笛卡尔规划器。
  arm_.setStartState(*state);
  // 准备存放直线路径的关节轨迹。
  moveit_msgs::msg::RobotTrajectory message;
  // 在碰撞检查开启的条件下计算目标直线。
  const double fraction = arm_.computeCartesianPath(
    {tf2::toMsg(goal)}, cartesian_step, 2.0, message, true);
  // 核对完成率并排除关节跳变。
  require(fraction >= minimum_path_fraction && std::isfinite(joint_travel(message)),
    "笛卡尔路径不完整或关节跳变");
  // 按设定速度和加速度低速执行。
  execute_cartesian(*state, message, 0.06, 0.08);
}

void PickMotion::command_gripper(double q)
{
  // 等待夹爪轨迹控制器上线。
  require(gripper_->wait_for_action_server(10s), "夹爪控制器未就绪");
  // 准备完整的夹爪轨迹目标。
  Gripper::Goal goal;
  // 按当前控制器配置填写六个关节名。
  goal.trajectory.joint_names = finger_joints;
  // 构造用于指定夹爪最终开口的轨迹点。
  trajectory_msgs::msg::JointTrajectoryPoint point;
  // Gazebo 夹爪控制器需要同时接收六个关节目标。
  // q 是左侧主动关节角，其他关节按镜像方向和连杆关系带上正负号。
  // 两指从当前开口运动到目标开口，分配 3 秒完成。
  // 按夹爪镜像关系填入六个目标角度。
  point.positions = {q, -q, q, -q, -q, q};
  // 设定张开或闭合动作的持续时间。
  point.time_from_start.sec = 3;
  // 将目标路点写入 Action 消息。
  goal.trajectory.points.push_back(point);
  // 先确认控制器接收目标，再等待执行结果，等待超时就请求取消。
  // 发送轨迹并等待控制器给出目标句柄。
  const auto handle = wait_result(gripper_->async_send_goal(goal), "发送夹爪目标");
  // 检查控制器是否接收了本次夹爪目标。
  require(handle != nullptr, "夹爪拒绝目标");
  // 发起对轨迹执行结果的异步等待。
  const auto future = gripper_->async_get_result(handle);
  // 检查结果是否在 10 秒内到达。
  if (future.wait_for(10s) != std::future_status::ready) {
    // 超时时请求取消仍在运行的轨迹。
    gripper_->async_cancel_goal(handle);
    // 报告等待夹爪反馈超时。
    throw std::runtime_error("等待夹爪执行结果超时，已请求取消");
  }
  // action 的执行状态和控制器的轨迹错误码都成功才继续。
  // 取回夹爪的动作结果。
  const auto result = future.get();
  // 检查控制器是否返回结果消息。
  require(result.result != nullptr, "夹爪未返回执行结果");
  // 同时检查 Action 状态和轨迹执行错误码。
  require(result.code == rclcpp_action::ResultCode::SUCCEEDED &&
    result.result->error_code == Gripper::Result::SUCCESSFUL,
    "夹爪轨迹执行失败：" + result.result->error_string);
}

// 读取 MoveIt 当前的允许碰撞矩阵，以便任务结束后恢复。
moveit_msgs::msg::AllowedCollisionMatrix PickMotion::read_collision_matrix()
{
  // 等待读取规划场景的服务就绪。
  require(get_scene_->wait_for_service(5s), "MoveIt 碰撞场景服务未就绪");
  // 准备读取碰撞规则的服务请求。
  auto request = std::make_shared<GetScene::Request>();
  // 指定只读取允许碰撞矩阵。
  request->components.components = moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX;
  // 发送请求，并从应答提取碰撞矩阵。
  return wait_result(get_scene_->async_send_request(request), "读取碰撞矩阵")
    ->scene.allowed_collision_matrix;
}

// 只提交碰撞矩阵的增量更新，保留场景中的其他物体和机器人状态。
void PickMotion::set_collision_matrix(
  const moveit_msgs::msg::AllowedCollisionMatrix & matrix)
{
  // 构造规划场景更新消息。
  moveit_msgs::msg::PlanningScene update;
  // 声明本次更新是场景增量。
  update.is_diff = true;
  // 保留规划场景中已有的机器人状态。
  update.robot_state.is_diff = true;
  // 填入新的允许碰撞规则。
  update.allowed_collision_matrix = matrix;
  // 同步提交更新并确认规划场景接收。
  require(scene_->applyPlanningScene(update), "无法设置允许碰撞矩阵");
}

// 把本阶段的接触规则转换成 MoveIt 消息，再提交给规划场景服务。
void PickMotion::apply_contact_permissions(
  const collision_detection::AllowedCollisionMatrix & contact)
{
  // 准备用 ROS 消息承载内部矩阵。
  moveit_msgs::msg::AllowedCollisionMatrix message;
  // 将当前接触规则转换为 MoveIt 消息。
  contact.getMessage(message);
  // 提交转换后的允许碰撞矩阵。
  set_collision_matrix(message);
}

// 查询物理方块的位姿，供抬升、释放和落点验收使用。抓取目标仍来自视觉。
geometry_msgs::msg::Pose PickMotion::cube_pose(
  const std::string & object_id, const std::string & reference_frame)
{
  // 等待 Gazebo 位姿查询服务上线。
  require(get_entity_->wait_for_service(5s), "Gazebo 验证服务未就绪");
  // 准备查询仿真实体状态的请求。
  auto request = std::make_shared<GetEntity::Request>();
  // 指定要查询红方块。
  request->name = object_id;
  // 指定应答所使用的坐标系。
  request->reference_frame = reference_frame;
  // 向 Gazebo 请求当前方块状态。
  const auto response = wait_result(get_entity_->async_send_request(request), "读取方块位置");
  // 检查查询是否成功。
  require(response->success, "Gazebo 无法查询红方块位姿");
  // 返回包含中心和朝向的方块位姿。
  return response->state.pose;
}

Eigen::Vector3d PickMotion::cube_position(
  const std::string & object_id, const std::string & reference_frame)
{
  // 从实测位姿中取出平移部分。
  const auto p = cube_pose(object_id, reference_frame).position;
  // 将三维位置转换为 Eigen 向量。
  return {p.x, p.y, p.z};
}

void PickMotion::verify_pad_alignment(
  const Eigen::Vector3d & target, const Eigen::Isometry3d & base_tcp,
  const rclcpp::Time & stamp)
{
  // 由左右指尖碰撞网格的内侧平面范围得到指垫中心，单位为米。
  // 将左指垫中心从指尖坐标系变换到基座系。
  const Eigen::Vector3d left_center = tf(base_frame, touch_links[0], stamp) *
    Eigen::Vector3d(-0.025256, -0.000800, 0.032017);
  // 将右指垫中心从指尖坐标系变换到基座系。
  const Eigen::Vector3d right_center = tf(base_frame, touch_links[1], stamp) *
    Eigen::Vector3d(0.025256, 0.000050, 0.032017);
  // 将两个指垫相对目标的偏移旋转到 TCP 轴向，分别比较开合方向和侧向偏差。
  // 在 TCP 轴向上量度左指垫相对方块中心的偏移。
  const Eigen::Vector3d left = base_tcp.linear().transpose() * (left_center - target);
  // 按镜像方向量度右指垫的对应偏移。
  const Eigen::Vector3d right = base_tcp.linear().transpose() * (target - right_center);
  // +X 方向两侧应各离方块中心 25 mm，并且在夹持面的有效范围内。
  // 设置两侧夹持距离可接受的误差。
  constexpr double side_tolerance = 0.004;
  // 设置指垫沿侧面方向可接受的偏差。
  constexpr double center_tolerance = 0.010;
  // 核对两侧距离和侧向偏差是否同时达标。
  require(std::abs(left.x() - cube_size / 2) < side_tolerance &&
    left.tail<2>().norm() < center_tolerance &&
    std::abs(right.x() - cube_size / 2) < side_tolerance &&
    right.tail<2>().norm() < center_tolerance,
    "两侧指垫未到达方块的相对侧面，不能建立仿真附着");
  // 输出通过对位检查后的实测指垫间距。
  RCLCPP_INFO(node_->get_logger(), "指垫对位通过：指垫间距 %.1f mm，启用 Gazebo 夹持保持",
    (left.x() + right.x()) * 1000);
}

// 可选仿真模式。通过固定关节使方块跟随夹爪的参考链节。
void PickMotion::attach_in_gazebo(const std::string & object_id)
{
  // 连接 Gazebo 的附着服务。
  auto client = node_->create_client<Attach>("/gazebo/attach");
  // 等待附着服务准备就绪。
  require(client->wait_for_service(5s), "Gazebo 固定关节服务未就绪");
  // 通过模型和链节名称建立固定关节。这个服务只改变 Gazebo 的物理约束。
  // 构造建立固定关节的服务请求。
  auto request = std::make_shared<Attach::Request>();
  // 填入此次抓取的固定关节名。
  request->joint_name = grasp_joint;
  // 指定机器人模型作为固定关节的一端。
  request->model_name_1 = robot_model;
  // 将一端定位到夹持中心链接。
  request->link_name_1 = tcp;
  // 指定红方块模型作为固定关节的另一端。
  request->model_name_2 = object_id;
  // 将另一端定位到方块模型的刚体链接。
  request->link_name_2 = "link";
  // 发送附着请求并等待 Gazebo 应答。
  const auto response = wait_result(client->async_send_request(request), "附着仿真方块");
  // 检查固定关节是否建立成功。
  require(response->success, "Gazebo 无法附着方块：" + response->message);
}

void PickMotion::detach_in_gazebo(const std::string & object_id)
{
  // 连接 Gazebo 的解除附着服务。
  auto client = node_->create_client<Detach>("/gazebo/detach");
  // 等待解除固定关节的服务就绪。
  require(client->wait_for_service(5s), "Gazebo 解除固定关节服务未就绪");
  // 创建移除固定关节的服务请求。
  auto request = std::make_shared<Detach::Request>();
  // 指定先前建立的固定关节。
  request->joint_name = grasp_joint;
  // 指定固定关节的机器人模型一端。
  request->model_name_1 = robot_model;
  // 指定固定关节的红方块模型一端。
  request->model_name_2 = object_id;
  // 发送释放请求并等待应答。
  const auto response = wait_result(client->async_send_request(request), "释放仿真方块");
  // 检查 Gazebo 是否确实解除了固定关节。
  require(response->success, "Gazebo 无法释放方块：" + response->message);
}
}  // namespace armrobot_visual_pick
