from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from armrobot_bringup.scenes import load_scene


def generate_launch_description():
    gazebo_gui = LaunchConfiguration("gazebo_gui")
    show_rviz = LaunchConfiguration("show_rviz")

    simulation = load_scene("handeye", gazebo_gui=gazebo_gui, use_rviz=show_rviz)

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "gazebo_gui",
                default_value="true",
                description="Whether to launch the Gazebo graphical interface.",
            ),
            DeclareLaunchArgument(
                "show_rviz",
                default_value="true",
                description="Whether to launch RViz with the robot and point cloud.",
            ),
            simulation,
        ]
    )
