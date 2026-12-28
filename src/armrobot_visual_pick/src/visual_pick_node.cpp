// 视觉抓放的 ROS 2 入口，按启动参数执行单方块抓放或三色分拣。
// 主线程执行运动任务，分拣模式支持自动开始和 Trigger 服务下发。
// ROS 执行器线程接收图像、关节状态、TF、服务和 Action 回调，供主线程使用。
// 观测细节见 rgbd_observation.cpp，图像算法见 cube_vision.cpp，运动执行见 pick_motion.cpp。

#include "pick_motion.hpp"
#include "rgbd_observation.hpp"
#include "sorting_control.hpp"
#include "sorting_task.hpp"

#include <std_srvs/srv/trigger.hpp>

#include <chrono>
#include <exception>
#include <future>
#include <memory>
#include <thread>

int main(int argc, char ** argv)
{
  // 1. 初始化 ROS，创建节点并交给执行器管理。
  // 初始化 ROS 2，读取启动参数。
  rclcpp::init(argc, argv);
  // 创建视觉抓取节点。
  auto node = rclcpp::Node::make_shared("visual_pick_node");
  // 创建处理订阅和反馈的单线程执行器。
  rclcpp::executors::SingleThreadedExecutor executor;
  // 将节点注册到执行器中。
  executor.add_node(node);

  // 准备在主线程持有观测模块。
  std::unique_ptr<armrobot_visual_pick::RgbdObservation> observation;
  // 准备用独立线程运行 ROS 回调。
  std::thread callbacks;
  // 默认以失败状态退出。
  int result = 1;
  using Trigger = std_srvs::srv::Trigger;
  std::promise<void> start_signal;
  auto start = start_signal.get_future();
  bool accepted = false;  // 只由单线程执行器里的服务回调读写。
  rclcpp::Service<Trigger>::SharedPtr start_service;
  // 捕获整轮任务中的执行异常。
  try {
    // 2. 先建立观测订阅，再启动回调线程，让后续阻塞调用可以收到反馈。
    // 创建图像、关节状态和 TF 观测模块。
    observation = std::make_unique<armrobot_visual_pick::RgbdObservation>(node);
    // 读取是否启用 Gazebo 固定关节辅助。
    const bool simulate_attachment = node->declare_parameter("simulate_attachment", true);
    const bool sorting = node->declare_parameter("sorting", false);
    const bool auto_start = node->declare_parameter("auto_start", true);
    const bool interactive = node->declare_parameter("interactive", false);
    // 手动模式用一次 Trigger 服务接收任务，执行期间由主线程顺序调度。
    if (sorting && !auto_start && !interactive) {
      start_service = node->create_service<Trigger>("~/start",
        [&start_signal, &accepted](const Trigger::Request::SharedPtr,
          const Trigger::Response::SharedPtr response) {
          response->success = !accepted;
          response->message = accepted ? "分拣任务已下发" : "已接收分拣任务";
          if (!accepted) {
            accepted = true;
            start_signal.set_value();
          }
        });
    }
    // 执行器持续接收图像、TF 和 Action 反馈，主线程串行执行抓取流程。
    // 启动回调线程，主线程继续执行抓放动作。
    callbacks = std::thread([&executor]() {executor.spin();});

    if (sorting && interactive) {
      armrobot_visual_pick::PickMotion motion(
        node, observation->tf_buffer(), simulate_attachment,
        armrobot_visual_pick::sorting_scene_objects());
      armrobot_visual_pick::run_sorting_control(*node, motion, *observation);
      result = 0;
    } else if (sorting) {
      if (!auto_start) {
        RCLCPP_INFO(node->get_logger(), "等待 ~/start 下发三色分拣任务");
        while (rclcpp::ok() && start.wait_for(std::chrono::milliseconds(100)) !=
          std::future_status::ready) {}
      }
      if (rclcpp::ok()) {
        armrobot_visual_pick::PickMotion motion(
          node, observation->tf_buffer(), simulate_attachment,
          armrobot_visual_pick::sorting_scene_objects());
        result = armrobot_visual_pick::run_sorting(motion, *observation, node->get_logger()) ? 0 : 1;
      }
    } else {
      // 3. 等待 MoveIt 与场景就绪，张开夹爪并执行预设观察位的关节轨迹。
      // 建立 MoveIt、夹爪与仿真服务的运动接口。
      armrobot_visual_pick::PickMotion motion(node, observation->tf_buffer(), simulate_attachment);
      // 张开夹爪并运动到观察位。
      motion.move_to_observation();
      // 4. 到位后等待停稳，获取基座下的方块中心与朝向。
      // 读取停稳后的方块位姿。
      const auto base_cube = observation->observe_target();
      // 5. 先显示定位结果，再抓起方块、放入盒中并返回 Home。
      // 在 RViz 显示此次视觉定位结果。
      observation->publish_target(base_cube);
      // 执行抓取、搬运、释放和回位。
      motion.pick(base_cube);
      // 任务完全结束后才返回成功，异常则由日志说明失败原因。
      // 所有动作成功后设置退出码为零。
      result = 0;
    }
  } catch (const std::exception & error) {
    // 记录导致任务结束的错误。
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
  }

  // 先停止回调，再释放图像订阅及其缓存。
  // 通知执行器停止处理回调。
  executor.cancel();
  // 检查是否已启动回调线程。
  if (callbacks.joinable()) {
    // 等待回调线程退出。
    callbacks.join();
  }
  // 释放订阅、TF 和图像缓存。
  observation.reset();
  // 结束 ROS 2 运行环境。
  rclcpp::shutdown();
  // 将任务结果返回给调用进程。
  return result;
}
