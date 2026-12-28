"""启动三维重建用的标准阶梯块场景。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from armrobot_bringup.scenes import load_scene


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gazebo_gui", default_value="true", description="打开 Gazebo 窗口。"),
        DeclareLaunchArgument("use_rviz", default_value="true", description="打开 MoveIt 和点云 RViz。"),
        load_scene(
            "reconstruction",
            gazebo_gui=LaunchConfiguration("gazebo_gui"),
            use_rviz=LaunchConfiguration("use_rviz"),
        ),
    ])
