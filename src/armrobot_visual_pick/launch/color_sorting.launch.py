"""启动三色分拣世界、MoveIt 和一次性分拣节点。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from armrobot_bringup.scenes import load_scene


def generate_launch_description():
    bringup = load_scene(
        "sorting",
        gazebo_gui=LaunchConfiguration("gazebo_gui"),
        use_rviz=LaunchConfiguration("use_rviz"),
    )
    pick = Node(
        package="armrobot_visual_pick",
        executable="visual_pick_node",
        name="color_sorting_node",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "sorting": True,
            "interactive": ParameterValue(LaunchConfiguration("interactive"), value_type=bool),
            "auto_start": ParameterValue(LaunchConfiguration("auto_start"), value_type=bool),
            "calibration_file": LaunchConfiguration("calibration_file"),
            "simulate_attachment": ParameterValue(
                LaunchConfiguration("simulate_attachment"), value_type=bool
            ),
        }],
    )
    return LaunchDescription([
        DeclareLaunchArgument("gazebo_gui", default_value="true", description="打开 Gazebo 图形窗口。"),
        DeclareLaunchArgument("use_rviz", default_value="true", description="打开抓取专用 RViz 界面。"),
        DeclareLaunchArgument(
            "start_delay",
            default_value="8.0",
            description="启动抓取节点前等待的秒数，方便先查看两个窗口。",
        ),
        DeclareLaunchArgument(
            "simulate_attachment",
            default_value="true",
            description="闭合并验证两侧指垫对位后，用 Gazebo 固定关节保持夹持。",
        ),
        DeclareLaunchArgument(
            "calibration_file",
            default_value="src/armrobot_debug_ui/data/handeye_calibration_result.json",
        ),
        DeclareLaunchArgument("auto_start", default_value="true", description="自动下发一轮分拣。"),
        DeclareLaunchArgument("interactive", default_value="false", description="启用调试界面控制服务。"),
        bringup,
        # 给两个窗口留出加载时间，抓取节点启动后还会等机械臂和碰撞场景就绪。
        TimerAction(period=LaunchConfiguration("start_delay"), actions=[pick]),
    ])
