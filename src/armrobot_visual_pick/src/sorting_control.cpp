// 分拣交互控制。位姿命令和单件分拣共用一个运动线程。
#include "sorting_control.hpp"

#include "cube_vision.hpp"
#include "pick_motion.hpp"
#include "sorting_task.hpp"

#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>

#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace armrobot_visual_pick
{
void run_sorting_control(rclcpp::Node & node, PickMotion & motion, RgbdObservation & observation)
{
  using namespace std::chrono_literals;
  using Trigger = std_srvs::srv::Trigger;
  using Status = std_msgs::msg::String;
  enum class Command {Home, Observe, Sort};
  struct Request
  {
    Command command;
    CubeColor color = CubeColor::Red;
    const char * label = "";
  };

  struct ControlState
  {
    std::mutex mutex;
    std::condition_variable changed;
    std::optional<Request> pending;
    std::set<CubeColor> placed;
    bool busy = false;
    bool observed = false;
    bool blocked = false;
  };
  const auto control = std::make_shared<ControlState>();
  auto publisher = node.create_publisher<Status>("~/status", rclcpp::QoS(1).transient_local());
  // 发布时持有状态锁，消息包含状态码、界面提示和已入盒颜色。
  const auto publish = [publisher, control](const std::string & state, const std::string & detail) {
    std::string colors;
    for (const auto color : control->placed) {
      if (!colors.empty()) {
        colors += ',';
      }
      colors += cube_color_name(color);
    }
    Status message;
    message.data = state + "|" + detail + "|" + colors;
    publisher->publish(message);
  };

  auto create_service = [&](const char * name, Request request) {
    return node.create_service<Trigger>(name,
      [control, publish, request](
        const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        std::lock_guard<std::mutex> lock(control->mutex);
        if (control->blocked) {
          response->message = "分拣异常，请复位仿真后重试";
        } else if (control->busy) {
          response->message = "机械臂正在执行任务";
        } else if (request.command == Command::Sort && control->placed.count(request.color)) {
          response->message = std::string(request.label) + "方块已入盒";
        } else if (request.command == Command::Sort && !control->observed) {
          response->message = "请先到达观察位";
        } else {
          control->busy = true;
          control->observed = false;
          publish("busy", request.command == Command::Home ? "正在返回 Home" :
            request.command == Command::Observe ? "正在前往观察位" :
            std::string("正在分拣") + request.label + "方块");
          control->pending = request;
          response->success = true;
          response->message = "命令已接收";
          control->changed.notify_one();
        }
      });
  };

  publish("idle", "请先点击观察位置");
  const auto home = create_service("~/home", {Command::Home});
  const auto observe = create_service("~/observe", {Command::Observe});
  const auto red = create_service("~/sort_red", {Command::Sort, CubeColor::Red, "红色"});
  const auto yellow = create_service("~/sort_yellow", {Command::Sort, CubeColor::Yellow, "黄色"});
  const auto blue = create_service("~/sort_blue", {Command::Sort, CubeColor::Blue, "蓝色"});

  while (rclcpp::ok()) {
    std::unique_lock<std::mutex> lock(control->mutex);
    control->changed.wait_for(lock, 100ms, [&] {return control->pending.has_value();});
    if (!control->pending) {
      // 外部运动指令使机械臂离开观察位时，撤销观察就绪状态。
      const bool check_pose = control->observed;
      lock.unlock();
      if (check_pose && !motion.at_observation()) {
        lock.lock();
        if (control->observed) {
          control->observed = false;
          publish("idle", "机械臂已离开观察位，请重新定位");
        }
      }
      continue;
    }
    const auto request = *control->pending;
    control->pending.reset();
    lock.unlock();

    std::string state = "idle";
    std::string detail;
    bool placed = false;
    bool returning_to_observation = false;
    try {
      switch (request.command) {
        case Command::Home:
          motion.move_home();
          detail = "已返回 Home";
          break;
        case Command::Observe:
          motion.move_to_observation();
          if (motion.at_observation()) {
            state = "ready";
            detail = "已到达观察位，请选择方块颜色";
          } else {
            detail = "观察位未通过关节反馈确认，请重试";
          }
          break;
        case Command::Sort:
          if (motion.at_observation()) {
            placed = sort_one(motion, observation, node.get_logger(), request.color);
            // 工件已释放或安全跳过，此时可移动到观察位。
            returning_to_observation = true;
            motion.move_to_observation();
            const bool at_observation = motion.at_observation();
            state = at_observation ? "ready" : "idle";
            detail = std::string(request.label) +
              (placed ? "方块已入盒" : "方块未入盒") +
              (at_observation ? "，已返回观察位" : "，观察位未通过核对，请重新定位");
          } else {
            detail = "机械臂已离开观察位，请重新定位";
          }
          break;
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR(node.get_logger(), "%s", error.what());
      if (request.command == Command::Sort && !returning_to_observation) {
        state = "blocked";
      }
      if (returning_to_observation) {
        detail = std::string(request.label) + (placed ? "方块已入盒" : "方块未入盒") +
          "，返回观察位失败：" + error.what();
      } else {
        detail = std::string("执行失败：") + error.what();
      }
    }

    lock.lock();
    if (placed) {
      control->placed.insert(request.color);
    }
    control->observed = state == "ready";
    control->blocked = state == "blocked";
    control->busy = false;
    publish(state, detail);
  }
}
}  // namespace armrobot_visual_pick
