from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    gazebo_gui = LaunchConfiguration("gazebo_gui")
    show_rviz = LaunchConfiguration("show_rviz")
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare("armrobot_bringup"), "/launch/gazebo_moveit.launch.py"]
        ),
        launch_arguments={
            "gazebo_gui": gazebo_gui,
            "use_rviz": show_rviz,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "gazebo_gui",
            default_value="true",
            description="是否显示 Gazebo 图形窗口。",
        ),
        DeclareLaunchArgument(
            "show_rviz",
            default_value="true",
            description="是否同时启动 MoveIt RViz。",
        ),
        simulation,
        Node(
            package="armrobot_debug_ui",
            executable="armrobot_debug_ui",
            name="armrobot_debug_ui",
            output="screen",
        ),
    ])
