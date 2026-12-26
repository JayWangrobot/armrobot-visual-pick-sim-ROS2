// UR5 腕部 RGB-D 视觉抓取节点。每次启动执行一轮任务：
// 到观察位 → 融合彩色图和深度图 → 计算基座下的目标 → 预抓 → 闭合 → 抬升。
// 坐标约定：T_A_B 把 B 系中的点变换到 A 系，p_A = T_A_B * p_B。
// 三维位置、深度和距离统一用米，关节角和旋转角统一用弧度。

#include "cube_vision.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <cv_bridge/cv_bridge.h>
#include <gazebo_model_attachment_plugin_msgs/srv/attach.hpp>
#include <gazebo_msgs/srv/get_entity_state.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <moveit/collision_detection/collision_matrix.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <nlohmann/json.hpp>
#include <Eigen/Geometry>
#include <opencv2/core/eigen.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>

namespace
{
using namespace std::chrono_literals;
// 等待时长用单调时钟，图像和 TF 则用节点的 ROS 时钟。
using Clock = std::chrono::steady_clock;
using Image = sensor_msgs::msg::Image;
using CameraInfo = sensor_msgs::msg::CameraInfo;
using Arm = moveit::planning_interface::MoveGroupInterface;
using Gripper = control_msgs::action::FollowJointTrajectory;
using GetScene = moveit_msgs::srv::GetPlanningScene;
using GetEntity = gazebo_msgs::srv::GetEntityState;
using Attach = gazebo_model_attachment_plugin_msgs::srv::Attach;
using SyncPolicy = message_filters::sync_policies::ApproximateTime<Image, Image>;

// base 是基座参考系，flange 是手眼标定的法兰坐标系。
// tool 是 MoveIt 规划组的末端链节，tcp 是当前模型中用作夹持中心的参考链节。
// camera 是光学坐标系，X 向图像右侧，Y 向下，Z 沿光轴向前。
constexpr char base[] = "base_link";
constexpr char flange[] = "flange";
constexpr char tool[] = "tool0";
constexpr char tcp[] = "grasp_attachment_link";
constexpr char camera[] = "wrist_depth_camera_optical_frame";
// 与现有 Gazebo 模型和 MoveIt 碰撞物共用 ID。
constexpr char object_id[] = "red_cube";
using armrobot_visual_pick::cube_size;
constexpr double pregrasp_height = 0.09;
constexpr double pi = 3.14159265358979323846;

// 临时沿用已记录的 pose1。六个目标以关节名对应，单位是弧度。
// 以后确认观察位后直接替换这里的六个数值。
const std::map<std::string, double> observe{
  {"shoulder_pan_joint", -0.6771662089},
  {"shoulder_lift_joint", -1.7915440604},
  {"elbow_joint", 1.7732117851},
  {"wrist_1_joint", -1.5279129456},
  {"wrist_2_joint", -1.5959224558},
  {"wrist_3_joint", -0.5749225688},
};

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

Eigen::Isometry3d read_handeye(const std::string & filename)
{
  // 标定 JSON 中的矩阵把相机光学帧坐标转换到 flange。
  std::ifstream input(filename);
  require(input.good(), "无法读取手眼标定文件 " + filename);
  const auto report = nlohmann::json::parse(input);
  require(report.at("camera_frame") == camera, "手眼外参的相机坐标系不匹配");
  const auto & values = report.at("T_flange_camera");
  require(values.size() == 4, "手眼外参必须是 4×4 矩阵");
  Eigen::Matrix4d matrix;
  for (int row = 0; row < 4; ++row) {
    require(values.at(row).size() == 4, "手眼外参必须是 4×4 矩阵");
    for (int column = 0; column < 4; ++column) {
      matrix(row, column) = values.at(row).at(column).get<double>();
    }
  }
  // 刚体变换的最后一行是 [0, 0, 0, 1]，旋转须正交且行列式为 +1。
  const Eigen::Matrix3d rotation = matrix.topLeftCorner<3, 3>();
  require(
    matrix.allFinite() && matrix.row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1)) &&
    (rotation.transpose() * rotation).isApprox(Eigen::Matrix3d::Identity(), 1e-5) &&
    std::abs(rotation.determinant() - 1.0) < 1e-5,
    "手眼外参不是有效的刚体变换");
  return Eigen::Isometry3d(matrix);
}

// 缓存最近配对的彩色图、深度图和各自最近收到的相机内参。
struct Frames
{
  Image::ConstSharedPtr rgb;
  Image::ConstSharedPtr depth;
  CameraInfo::ConstSharedPtr rgb_info;
  CameraInfo::ConstSharedPtr depth_info;
};

struct Detection
{
  // center 在 base_link 下用于规划；camera_center 用于输出定位结果。
  Eigen::Vector3d center;
  Eigen::Vector3d camera_center;
  // 方块边缘在基座 XY 平面中的朝向，由顶面轮廓拟合得到。
  double yaw;
};

class VisualPick
{
public:
  explicit VisualPick(const rclcpp::Node::SharedPtr & node)
  : node_(node),
    buffer_(node_->get_clock()),
    listener_(buffer_, node_, false),
    flange_camera_(read_handeye(node_->declare_parameter<std::string>(
      "calibration_file", "src/armrobot_debug_ui/data/handeye_calibration_result.json"))),
    simulate_attachment_(node_->declare_parameter("simulate_attachment", false)),
    gripper_(rclcpp_action::create_client<Gripper>(node_, "/gripper_controller/follow_joint_trajectory")),
    get_scene_(node_->create_client<GetScene>("/get_planning_scene")),
    get_entity_(node_->create_client<GetEntity>("/verification/get_entity_state"))
  {
    // TF 订阅在独立执行线程中处理，主线程可以带超时等待时间戳对应的变换。
    buffer_.setUsingDedicatedThread(true);
    // 与 Gazebo 图像发布器使用可靠 QoS。同步器最多允许 30 ms 的帧间差。
    const std::string prefix = "/wrist_depth_camera/camera/";
    const auto camera_qos = rclcpp::QoS(5).reliable();
    auto policy = SyncPolicy(10);
    policy.setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.03));
    rgb_.subscribe(node_.get(), prefix + "image_raw", camera_qos.get_rmw_qos_profile());
    depth_.subscribe(node_.get(), prefix + "depth/image_raw", camera_qos.get_rmw_qos_profile());
    synchronizer_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(
      static_cast<const SyncPolicy &>(policy), rgb_, depth_);
    synchronizer_->registerCallback(&VisualPick::store_frames, this);
    // 单独保存两路 CameraInfo，并在定位前核对坐标系、分辨率和相机模型。
    rgb_info_ = node_->create_subscription<CameraInfo>(prefix + "camera_info", camera_qos,
        [this](CameraInfo::ConstSharedPtr info) {
          std::lock_guard<std::mutex> lock(mutex_);
          frames_.rgb_info = info;
        });
    depth_info_ = node_->create_subscription<CameraInfo>(prefix + "depth/camera_info", camera_qos,
        [this](CameraInfo::ConstSharedPtr info) {
          std::lock_guard<std::mutex> lock(mutex_);
          frames_.depth_info = info;
        });
    joints_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr state) {
        // Gazebo 的速度反馈在位置保持时仍可能有抖动。
        // 只看 UR5 六轴的位置，并与稳定窗口起点比较，避免慢速漂移被误判为停稳。
        std::map<std::string, double> positions;
        for (size_t i = 0; i < state->name.size() && i < state->position.size(); ++i) {
          if (observe.count(state->name[i]) && std::isfinite(state->position[i])) {
            positions.emplace(state->name[i], state->position[i]);
          }
        }
        if (positions.size() != observe.size()) {
          return;
        }
        const auto now = Clock::now();
        std::lock_guard<std::mutex> lock(mutex_);
        if (settling_reference_.empty() || now - last_joint_update_ >= 500ms ||
          std::any_of(positions.begin(), positions.end(), [&](const auto & joint) {
            return std::abs(joint.second - settling_reference_.at(joint.first)) > 0.001;
          }))
        {
          settling_reference_ = std::move(positions);
          last_position_change_ = now;
        }
        last_joint_update_ = now;
      });
    // RViz 可以订阅 ~/target 查看定位结果。节点存活期间，新订阅者可收到最近一次标记。
    marker_ = node_->create_publisher<visualization_msgs::msg::Marker>(
      "~/target", rclcpp::QoS(1).transient_local());
  }

  void run()
  {
    // 第一步：等待机器人状态和抓取世界的碰撞场景就绪。
    // MoveIt 用 ur5_arm 规划，笛卡尔目标表达在 base_link 下，作用于 tool0。
    // 起始关节状态来自仿真反馈，速度和加速度先用模型上限的 10%。
    Arm arm(node_, "ur5_arm", nullptr, rclcpp::Duration::from_seconds(20.0));
    require(arm.setEndEffectorLink(tool), "MoveIt 无法设置 tool0 为末端");
    arm.setPoseReferenceFrame(base);
    arm.setPlanningTime(10.0);
    arm.setMaxVelocityScalingFactor(0.1);
    arm.setMaxAccelerationScalingFactor(0.1);
    require(arm.getCurrentState(10.0) != nullptr, "没有收到机械臂当前状态");

    require(get_scene_->wait_for_service(10s), "MoveIt 碰撞场景服务未就绪");
    moveit::planning_interface::PlanningSceneInterface scene("", false);
    // 先确认静态环境已经提交。目标在此之后才用视觉结果覆盖同一 ID。
    const auto deadline = Clock::now() + 10s;
    bool scene_ready = false;
    while (rclcpp::ok() && Clock::now() < deadline) {
      if (scene.getObjects({"work_table_top", "storage_bin_bottom", object_id}).size() == 3) {
        scene_ready = true;
        break;
      }
      std::this_thread::sleep_for(200ms);
    }
    require(scene_ready, "未加载红方块世界对应的 MoveIt 碰撞场景");
    require(scene.getAttachedObjects({object_id}).empty(), "红方块仍附着在末端，请重置场景后重试");

    // 第二步：关节空间运动到观察位，计算基座下的红方块位姿。
    // 先张开夹爪，再把 observe 中的关节角交给 MoveIt。等待执行成功后才开始观察。
    command_gripper(0.0);
    RCLCPP_INFO(node_->get_logger(), "规划到临时观察位 pose1");
    arm.setStartStateToCurrentState();
    require(arm.setJointValueTarget(observe), "观察关节角超出机器人限制");
    execute_plan(arm);
    const auto target = observe_target();
    publish_target(target);

    // 用视觉位置更新同名方块，桌面和收纳盒仍使用已有的碰撞几何。
    auto cube = collision_cube(target);
    require(scene.applyCollisionObject(cube), "无法更新 MoveIt 中的红方块碰撞物");

    // 第三步：先验证四个对称夹持方向的局部直线路径，再选择关节运动最短的一条。
    // 沿用观察位的逆解分支，避免全局规划绕到几何上等价但关节上相差很远的姿态。
    const rclcpp::Time latest(0, 0, node_->get_clock()->get_clock_type());
    const auto tool_tcp = tf(tool, tcp, latest);
    const auto start = arm.getCurrentState(2.0);
    require(start != nullptr, "无法读取观察位的当前关节状态");

    Eigen::Isometry3d grasp = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d pregrasp = grasp;
    moveit_msgs::msg::RobotTrajectory transfer;
    double best_cost = std::numeric_limits<double>::infinity();
    for (int quarter = 0; quarter < 4; ++quarter) {
      // TCP 的 ±X 轴连接两侧指垫。绕基座 Z 对准视觉方块边，
      // 再翻转 TCP 的 Z 轴朝向桌面，使两个指垫分列于方块对边。
      Eigen::Isometry3d tcp_goal = Eigen::Isometry3d::Identity();
      tcp_goal.linear() = (
        Eigen::AngleAxisd(target.yaw + quarter * pi / 2, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(pi, Eigen::Vector3d::UnitX())).toRotationMatrix();
      tcp_goal.translation() = target.center;
      const Eigen::Isometry3d tool_grasp = tcp_goal * tool_tcp.inverse();
      Eigen::Isometry3d tool_pregrasp = tool_grasp;
      tool_pregrasp.translation().z() += pregrasp_height;

      moveit_msgs::msg::RobotTrajectory candidate;
      arm.setStartState(*start);
      const double fraction = arm.computeCartesianPath(
        {tf2::toMsg(tool_pregrasp)}, 0.005, 2.0, candidate, true);
      const double cost = joint_travel(candidate);
      RCLCPP_INFO(node_->get_logger(), "预抓候选 %d：路径 %.1f%%，关节总变化 %.3f rad",
        quarter + 1, fraction * 100, cost);
      if (fraction >= 0.999 && cost < best_cost) {
        best_cost = cost;
        grasp = tool_grasp;
        pregrasp = tool_pregrasp;
        transfer = std::move(candidate);
      }
    }
    require(std::isfinite(best_cost), "没有可达的局部预抓轨迹");
    RCLCPP_INFO(node_->get_logger(), "预抓采用关节总变化 %.3f rad 的路径；方块边角 %.2f°",
      best_cost, target.yaw * 180 / pi);
    execute_cartesian(arm, *start, transfer, 0.12, 0.12);

    // 第四步：允许指尖接触目标，直线下降到抓取位并闭合。
    // 只开放红方块与指尖的碰撞。保留桌面、盒子、其他连杆碰撞约束。
    const auto original_matrix = read_collision_matrix();
    collision_detection::AllowedCollisionMatrix contact(original_matrix);
    for (const auto & link : touch_links) {
      contact.setEntry(object_id, link, true);
    }
    moveit_msgs::msg::AllowedCollisionMatrix contact_matrix;
    contact.getMessage(contact_matrix);
    set_collision_matrix(scene, contact_matrix);
    try {
      RCLCPP_INFO(node_->get_logger(), "低速接近并闭合夹爪");
      cartesian(arm, grasp);
      // 用真实关节状态的 TCP 校验中心和开合轴，避免轨迹控制误差
      // 或姿态构造错误时仍执行闭合。正方形的误差按 90° 对称折叠。
      const auto actual_tcp = tf(base, tcp, latest);
      const double center_error = (actual_tcp.translation() - target.center).norm();
      const double opening_yaw = std::atan2(actual_tcp.linear()(1, 0), actual_tcp.linear()(0, 0));
      const double yaw_error = std::abs(std::remainder(opening_yaw - target.yaw, pi / 2));
      RCLCPP_INFO(node_->get_logger(), "抓取对齐：中心偏差 %.2f mm，开合轴偏差 %.2f°",
        center_error * 1000, yaw_error * 180 / pi);
      require(center_error < 0.004 && yaw_error < 3 * pi / 180, "夹爪未对正视觉抓取目标");

      // 指垫几何在 q≈0.357 rad 时的开口约为 50 mm。
      // 到 0.38 rad 的空载开口略小于方块，留少量预紧行程。
      const double initial_height = cube_position().z();
      command_gripper(0.38);
      // 附着仅用于在仿真中保持已对正的夹持。先用两侧指垫的实测 TF
      // 检查指垫是否真的到达方块两侧；当前间距太大或夹偏都应退出。
      if (simulate_attachment_) {
        verify_pad_alignment(target.center, tf(base, tcp, latest), latest);
      }
      // 规划侧附着使用目标当前世界位姿换算出的 TCP 相对位姿。
      // MoveIt 随动几何和 Gazebo 中的物理约束是两个独立接口。
      moveit_msgs::msg::AttachedCollisionObject attached;
      attached.link_name = tcp;
      attached.touch_links = touch_links;
      attached.object = cube;
      attached.object.header.frame_id = tcp;
      // T_tcp_cube = inverse(T_base_tcp_actual) * T_base_cube。
      // 把方块几何从基座系改写到 TCP 系，使 MoveIt 能随末端检查碰撞。
      attached.object.primitive_poses[0] = tf2::toMsg(
        Eigen::Isometry3d(actual_tcp.inverse() * cube_transform(target)));
      // MoveIt 附着时会自动移除同 ID 的世界物体。
      require(scene.applyAttachedCollisionObject(attached), "无法更新 MoveIt 的附着物");

      // 仿真抓取入口启用固定关节来保持夹持，闭合和指垫检查都已完成。
      // 服务失败时尝试撤销 MoveIt 附着并恢复目标在规划场景中的表示。
      if (simulate_attachment_) {
        try {
          attach_in_gazebo();
        } catch (...) {
          attached.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
          scene.applyAttachedCollisionObject(attached);
          scene.applyCollisionObject(cube);
          throw;
        }
      }

      // 第五步：先抬离桌面，再升到预抓高度并检查方块是否跟随上升。
      // 方块开始抬升时仍与桌面接触，仅在脱离桌面的短路径中允许这对接触。
      // 机械臂与桌面的碰撞检查始终开启。
      contact.setEntry(object_id, "work_table_top", true);
      contact.getMessage(contact_matrix);
      set_collision_matrix(scene, contact_matrix);
      auto clearance = grasp;
      clearance.translation().z() += 0.015;
      cartesian(arm, clearance);
      set_collision_matrix(scene, original_matrix);
      cartesian(arm, pregrasp);

      // 查询只用于检查物体是否实际被抬起，目标坐标始终来自 RGB-D。
      // 实体高度至少增加 40 mm，才把本轮记为抓取并抬升成功。
      // 抬升后保持一秒，再核对实体仍悬在两指之间，排除短暂弹起或滑落。
      std::this_thread::sleep_for(1s);
      const auto lifted_cube = cube_position();
      const double lift = lifted_cube.z() - initial_height;
      // 直接在 Gazebo 的 TCP 链节坐标系下查询方块，避免比较两个不同时刻的位姿。
      const double hold_error = cube_position("ur5::" + std::string(tcp)).norm();
      RCLCPP_INFO(node_->get_logger(), "Gazebo 方块实际升高 %.1f mm，保持后方块距 TCP %.1f mm",
        lift * 1000, hold_error * 1000);
      if (lift < 0.04 || hold_error > 0.015) {
        attached.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
        require(scene.applyAttachedCollisionObject(attached), "未抬起方块且无法清理规划附着物");
        throw std::runtime_error("末端已抬升，但 Gazebo 中红方块未随夹爪升高");
      }
    } catch (...) {
      // 接近、闭合或抬升异常时也尝试恢复本轮开始前的碰撞矩阵。
      try {
        set_collision_matrix(scene, original_matrix);
      } catch (const std::exception & error) {
        RCLCPP_ERROR(node_->get_logger(), "恢复碰撞矩阵失败：%s", error.what());
      }
      throw;
    }
    set_collision_matrix(scene, original_matrix);
    RCLCPP_INFO(node_->get_logger(), "完成抓取与抬升，夹爪保持闭合");
  }

private:
  void store_frames(const Image::ConstSharedPtr & rgb, const Image::ConstSharedPtr & depth)
  {
    // 一次写入配对的两张图，避免主线程读到来自不同配对的图像。
    std::lock_guard<std::mutex> lock(mutex_);
    frames_.rgb = rgb;
    frames_.depth = depth;
  }

  Detection observe_target()
  {
    // 确认停稳后读取最近配对的图像。法兰 TF 由 robot_state_publisher
    // 根据实测关节角执行正运动学后发布，查询时使用 RGB 图像的时间戳。
    // 用单调时间限制整段等待，用 ROS 时间判断图像新旧并查询同一时刻的 TF。
    const auto deadline = Clock::now() + 12s;
    const auto after_motion = Clock::now();
    const auto after_stamp = node_->now();
    std::string reason = "未收到新鲜的六轴关节位置反馈";
    bool attempted_detection = false;
    RCLCPP_INFO(node_->get_logger(), "已到观察位，等待关节位置稳定并采集 RGB-D");
    rclcpp::Time last_stamp(0, 0, node_->get_clock()->get_clock_type());
    while (rclcpp::ok() && Clock::now() < deadline) {
      Frames sample;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now = Clock::now();
        if (now - last_joint_update_ >= 500ms) {
          if (!attempted_detection) {
            reason = "未收到新鲜的六轴关节位置反馈";
          }
        } else if (now - std::max(after_motion, last_position_change_) >= 500ms) {
          // 到位后观察至少 500 ms，六轴相对窗口起点的变化量均须小于等于 0.001 rad。
          sample = frames_;
          if (!attempted_detection) {
            reason = "缺少配对的 RGB-D 图像或相机内参";
          }
        } else if (!attempted_detection) {
          reason = "六轴关节位置还未稳定";
        }
      }
      if (sample.rgb && sample.depth && sample.rgb_info && sample.depth_info) {
        const rclcpp::Time stamp(sample.rgb->header.stamp, after_stamp.get_clock_type());
        const rclcpp::Time depth_stamp(sample.depth->header.stamp, after_stamp.get_clock_type());
        // 两张图均需要晚于观察位轨迹执行完成的时间。RGB 图距当前不超过 0.5 秒，
        // last_stamp 确保每个候选时间戳只尝试一次，失败后等下一对图像。
        if (stamp > after_stamp && depth_stamp > after_stamp && stamp > last_stamp &&
          node_->now() - stamp < rclcpp::Duration::from_seconds(0.5))
        {
          last_stamp = stamp;
          attempted_detection = true;
          try {
            // T_base_camera(t) = T_base_flange(t) * T_flange_camera。
            // 前一项是该图像时刻的正运动学结果，后一项是标定得出的固定外参。
            return detect_target(sample, tf(base, flange, stamp) * flange_camera_);
          } catch (const std::exception & error) {
            reason = error.what();
          }
        } else if (!attempted_detection) {
          reason = "没有收到观察位到位后采集的新鲜 RGB-D 图像";
        }
      }
      std::this_thread::sleep_for(30ms);
    }
    throw std::runtime_error("观察位未获得有效红方块定位：" + reason);
  }

  // ROS 图像、相机模型和 TF 与独立 OpenCV 处理流程的交接处。
  Detection detect_target(const Frames & sample, const Eigen::Isometry3d & base_camera)
  {
    // 当前 Gazebo 相机使用同一个光学帧和针孔模型。只有检查通过，
    // 才允许把 RGB 像素索引直接用于访问深度。
    const auto & info = *sample.rgb_info;
    const auto & depth_info = *sample.depth_info;
    require(sample.rgb->header.frame_id == camera && sample.depth->header.frame_id == camera &&
      info.header.frame_id == camera && depth_info.header.frame_id == camera &&
      sample.rgb->width == sample.depth->width && sample.rgb->height == sample.depth->height &&
      info.width == sample.rgb->width && info.height == sample.rgb->height &&
      depth_info.width == info.width && depth_info.height == info.height &&
      info.k == depth_info.k && info.k[0] > 0 && info.k[4] > 0 &&
      std::all_of(info.d.begin(), info.d.end(), [](double value) {return value == 0.0;}) &&
      std::all_of(depth_info.d.begin(), depth_info.d.end(), [](double value) {return value == 0.0;}),
      "RGB 和深度的光学帧、内参或尺寸不一致");
    // cv_bridge 把 ROS 图像转换成 OpenCV 视图，彩色图统一为 BGR8。
    // 图像处理和点集拟合全部由 cube_vision.cpp 负责，此处只传入内参和变换。
    const auto bgr = cv_bridge::toCvShare(sample.rgb, "bgr8");
    const auto depth = cv_bridge::toCvShare(sample.depth);
    const cv::Matx33d camera_matrix(info.k.data());
    const Eigen::Matrix<double, 3, 4> affine = base_camera.matrix().topRows<3>();
    cv::Matx34d t_base_camera;
    cv::eigen2cv(affine, t_base_camera);
    const auto result = armrobot_visual_pick::detect_red_cube(
      bgr->image, depth->image, camera_matrix, t_base_camera);

    // 视觉模块输出基座系下的方块中心和边方向。再应用逆变换，
    // 输出相机系中的同一个中心点，方便和 RGB-D 定位结果对照。
    const Eigen::Vector3d center(result.center_base.x, result.center_base.y, result.center_base.z);
    return {center, base_camera.inverse() * center, result.yaw};
  }

  // 由三维中心和绕基座 Z 轴的角度构造 T_base_cube。
  Eigen::Isometry3d cube_transform(const Detection & target) const
  {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = target.center;
    pose.linear() = Eigen::AngleAxisd(target.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return pose;
  }

  // 用视觉估计生成与实物等尺寸的碰撞盒，交给 MoveIt 避障。
  moveit_msgs::msg::CollisionObject collision_cube(const Detection & target) const
  {
    moveit_msgs::msg::CollisionObject object;
    object.header.frame_id = base;
    object.id = object_id;
    object.operation = object.ADD;
    object.pose.orientation.w = 1.0;
    shape_msgs::msg::SolidPrimitive box;
    box.type = box.BOX;
    box.dimensions = {cube_size, cube_size, cube_size};
    object.primitives.push_back(box);
    object.primitive_poses.push_back(tf2::toMsg(cube_transform(target)));
    return object;
  }

  // 日志同时输出两套坐标。RViz Marker 使用基座系中的方块位姿。
  void publish_target(const Detection & target)
  {
    RCLCPP_INFO(node_->get_logger(), "方块中心 camera=(%.4f, %.4f, %.4f) m，base=(%.4f, %.4f, %.4f) m",
      target.camera_center.x(), target.camera_center.y(), target.camera_center.z(),
      target.center.x(), target.center.y(), target.center.z());
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = base;
    marker.header.stamp = node_->now();
    marker.ns = "visual_pick";
    marker.type = marker.CUBE;
    marker.action = marker.ADD;
    marker.pose = collision_cube(target).primitive_poses[0];
    marker.scale.x = marker.scale.y = marker.scale.z = cube_size;
    marker.color.r = 1.0;
    marker.color.a = 0.5;
    marker_->publish(marker);
  }

  // 查 T_target_source，最多等待 200 ms 让指定时间的变换进入缓存。
  Eigen::Isometry3d tf(const std::string & target, const std::string & source,
    const rclcpp::Time & stamp)
  {
    return tf2::transformToEigen(buffer_.lookupTransform(target, source, stamp, 200ms));
  }

  // 执行常规 MoveIt 规划，只有返回完整的成功状态才进入下一步。
  void execute_plan(Arm & arm)
  {
    Arm::Plan plan;
    require(arm.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS, "机械臂规划失败");
    require(arm.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS, "机械臂执行失败");
  }

  // 分数完整仍可能遇到逆解跳变。按相邻关节位置检查实际发送给控制器的轨迹，
  // 禁止突然切换逆解或以跨 ±2π 的方式绕行。
  double joint_travel(const moveit_msgs::msg::RobotTrajectory & trajectory) const
  {
    const auto & points = trajectory.joint_trajectory.points;
    if (points.size() < 2) {
      return std::numeric_limits<double>::infinity();
    }
    double total = 0;
    for (size_t step = 1; step < points.size(); ++step) {
      for (size_t joint = 0; joint < points[step].positions.size(); ++joint) {
        const double delta = std::abs(points[step].positions[joint] - points[step - 1].positions[joint]);
        if (delta > 0.25) {
          return std::numeric_limits<double>::infinity();
        }
        total += delta;
      }
    }
    return total;
  }

  void execute_cartesian(
    Arm & arm, const moveit::core::RobotState & start,
    moveit_msgs::msg::RobotTrajectory & message, double velocity, double acceleration)
  {
    robot_trajectory::RobotTrajectory trajectory(arm.getRobotModel(), "ur5_arm");
    trajectory.setRobotTrajectoryMsg(start, message);
    trajectory_processing::IterativeParabolicTimeParameterization timing;
    require(timing.computeTimeStamps(trajectory, velocity, acceleration), "笛卡尔轨迹限速失败");
    trajectory.getRobotTrajectoryMsg(message);
    require(arm.execute(message) == moveit::core::MoveItErrorCode::SUCCESS, "执行笛卡尔轨迹失败");
  }

  void cartesian(Arm & arm, const Eigen::Isometry3d & goal)
  {
    // 从本段实测起点检查完整、无碰撞、无明显关节跳变的路径，再低速执行。
    const auto state = arm.getCurrentState(2.0);
    require(state != nullptr, "没有笛卡尔规划所需的当前关节状态");
    arm.setStartState(*state);
    moveit_msgs::msg::RobotTrajectory message;
    const double fraction = arm.computeCartesianPath({tf2::toMsg(goal)}, 0.005, 2.0, message, true);
    require(fraction >= 0.999 && std::isfinite(joint_travel(message)), "笛卡尔路径不完整或关节跳变");
    execute_cartesian(arm, *state, message, 0.06, 0.08);
  }

  void command_gripper(double q)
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
    const auto handle = wait_result(gripper_->async_send_goal(goal), "发送夹爪目标");
    require(handle != nullptr, "夹爪拒绝目标");
    const auto future = gripper_->async_get_result(handle);
    if (future.wait_for(10s) != std::future_status::ready) {
      gripper_->async_cancel_goal(handle);
      throw std::runtime_error("等待夹爪执行结果超时，已请求取消");
    }
    // action 的执行状态和控制器的轨迹错误码都成功才继续。
    const auto result = future.get();
    require(result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result &&
      result.result->error_code == Gripper::Result::SUCCESSFUL, result.result ? "夹爪轨迹执行失败：" + result.result->error_string : "夹爪未返回执行结果");
  }

  // 读取 MoveIt 当前的允许碰撞矩阵，以便任务结束后恢复。
  moveit_msgs::msg::AllowedCollisionMatrix read_collision_matrix()
  {
    require(get_scene_->wait_for_service(5s), "MoveIt 碰撞场景服务未就绪");
    auto request = std::make_shared<GetScene::Request>();
    request->components.components = moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX;
    return wait_result(get_scene_->async_send_request(request), "读取碰撞矩阵")
      ->scene.allowed_collision_matrix;
  }

  // 只提交碰撞矩阵的增量更新，保留场景中的其他物体和机器人状态。
  void set_collision_matrix(moveit::planning_interface::PlanningSceneInterface & scene,
    const moveit_msgs::msg::AllowedCollisionMatrix & matrix)
  {
    moveit_msgs::msg::PlanningScene update;
    update.is_diff = true;
    update.robot_state.is_diff = true;
    update.allowed_collision_matrix = matrix;
    require(scene.applyPlanningScene(update), "无法设置允许碰撞矩阵");
  }

  // 仿真真值只用于检查方块是否抬起，抓取目标来自视觉。
  Eigen::Vector3d cube_position(const std::string & reference_frame = "ur5::base_link")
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

  void verify_pad_alignment(
    const Eigen::Vector3d & target, const Eigen::Isometry3d & base_tcp,
    const rclcpp::Time & stamp)
  {
    // 由左右指尖碰撞网格的内侧平面范围得到指垫中心，单位为米。
    const Eigen::Vector3d left_center = tf(base, touch_links[0], stamp) *
      Eigen::Vector3d(-0.025256, -0.000800, 0.032017);
    const Eigen::Vector3d right_center = tf(base, touch_links[1], stamp) *
      Eigen::Vector3d(0.025256, 0.000050, 0.032017);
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
  void attach_in_gazebo()
  {
    auto client = node_->create_client<Attach>("/gazebo/attach");
    require(client->wait_for_service(5s), "Gazebo 固定关节服务未就绪");
    auto request = std::make_shared<Attach::Request>();
    request->joint_name = "visual_pick_grasp";
    request->model_name_1 = "ur5";
    request->link_name_1 = tcp;
    request->model_name_2 = object_id;
    request->link_name_2 = "link";
    const auto response = wait_result(client->async_send_request(request), "附着仿真方块");
    require(response->success, "Gazebo 无法附着方块：" + response->message);
  }

  // RGB-D 缓存和关节反馈时刻由回调线程写入、主线程读取，由 mutex_ 保护。
  rclcpp::Node::SharedPtr node_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  Eigen::Isometry3d flange_camera_;
  bool simulate_attachment_;
  rclcpp_action::Client<Gripper>::SharedPtr gripper_;
  rclcpp::Client<GetScene>::SharedPtr get_scene_;
  rclcpp::Client<GetEntity>::SharedPtr get_entity_;
  std::mutex mutex_;
  Frames frames_;
  std::map<std::string, double> settling_reference_;
  Clock::time_point last_joint_update_{};
  Clock::time_point last_position_change_{};
  message_filters::Subscriber<Image> rgb_;
  message_filters::Subscriber<Image> depth_;
  std::unique_ptr<message_filters::Synchronizer<SyncPolicy>> synchronizer_;
  rclcpp::Subscription<CameraInfo>::SharedPtr rgb_info_, depth_info_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("visual_pick_node");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  int result = 1;
  std::unique_ptr<VisualPick> workflow;
  std::thread callbacks;
  try {
    workflow = std::make_unique<VisualPick>(node);
    // 让执行器在独立线程处理图像、TF、服务和 action 回调。
    // 主线程顺序执行抓取流程，等待规划、执行和控制器结果。
    callbacks = std::thread([&executor]() {executor.spin();});
    workflow->run();
    result = 0;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
  }
  // 等回调线程退出后再释放节点组件，避免回调引用已销毁的对象。
  executor.cancel();
  if (callbacks.joinable()) {
    callbacks.join();
  }
  workflow.reset();
  rclcpp::shutdown();
  return result;
}
