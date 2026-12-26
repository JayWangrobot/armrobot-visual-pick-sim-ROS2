// 视觉抓取的 ROS 2 入口，每次启动调度一轮桌面红方块抓取。
// 主线程依次到达观察位、取得基座下的目标位姿、发布 RViz 标记并发起抓取。
// ROS 执行器线程接收图像、关节状态、TF、服务和 Action 回调，供主线程使用。
// 观测细节见 rgbd_observation.cpp，图像算法见 cube_vision.cpp，运动执行见 pick_motion.cpp。

#include "pick_motion.hpp"
#include "rgbd_observation.hpp"

#include <exception>
#include <memory>
#include <thread>

int main(int argc, char ** argv)
{
  //   // 1. 初始化 ROS，创建节点并交给执行器管理。
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("visual_pick_node");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  std::unique_ptr<armrobot_visual_pick::RgbdObservation> observation;
  std::thread callbacks;
  int result = 1;
  try {
    //     // 2. 先建立观测订阅，再启动回调线程，让后续阻塞调用可以收到反馈。
    observation = std::make_unique<armrobot_visual_pick::RgbdObservation>(node);
    const bool simulate_attachment = node->declare_parameter("simulate_attachment", false);
    // 执行器持续接收图像、TF 和 Action 反馈，主线程串行执行抓取流程。
    callbacks = std::thread([&executor]() {executor.spin();});

    //     // 3. 等待 MoveIt 与场景就绪，张开夹爪并执行预设观察位的关节轨迹。
    armrobot_visual_pick::PickMotion motion(node, observation->tf_buffer(), simulate_attachment);
    motion.move_to_observation();
    //     // 4. 到位后等待停稳，获取基座下的方块中心与朝向。
    const auto base_cube = observation->observe_target();
    //     // 5. 先显示定位结果，再用同一个位姿执行预抓、下降、闭合和抬升。
    observation->publish_target(base_cube);
    motion.pick(base_cube);
    //     // 任务完全结束后才返回成功，异常则由日志说明失败原因。
    result = 0;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
  }

  // 先停止回调，再释放图像订阅及其缓存。
  executor.cancel();
  if (callbacks.joinable()) {
    callbacks.join();
  }
  observation.reset();
  rclcpp::shutdown();
  return result;
}
