"""启动红方块世界、MoveIt 和一次性视觉抓取节点。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = PathJoinSubstitution([
        FindPackageShare("armrobot_description"), "worlds", "table_pick_scene.world"
    ])
    rviz_config = PathJoinSubstitution([
        FindPackageShare("armrobot_visual_pick"), "rviz", "visual_pick.rviz"
    ])
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("armrobot_bringup"), "launch", "gazebo_moveit.launch.py"
        ])),
        launch_arguments={
            "world_file": world,
            "planning_scene_type": "table",
            "load_planning_scene": "true",
            "gazebo_gui": LaunchConfiguration("gazebo_gui"),
            "use_rviz": LaunchConfiguration("use_rviz"),
            "rviz_config": rviz_config,
        }.items(),
    )
    pick = Node(
        package="armrobot_visual_pick",
        executable="visual_pick_node",
        output="screen",
        parameters=[{
            "use_sim_time": True,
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
        bringup,
        # 给两个窗口留出加载时间，抓取节点启动后还会等机械臂和碰撞场景就绪。
        TimerAction(period=LaunchConfiguration("start_delay"), actions=[pick]),
    ])
