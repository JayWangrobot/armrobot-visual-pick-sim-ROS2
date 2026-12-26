from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    gazebo_gui = LaunchConfiguration("gazebo_gui")
    show_rviz = LaunchConfiguration("show_rviz")

    handeye_package = "armrobot_handeye_calibration"
    handeye_world = PathJoinSubstitution(
        [FindPackageShare(handeye_package), "worlds", "handeye_calibration.world"]
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare(handeye_package), "rviz", "handeye_demo.rviz"]
    )

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare("armrobot_bringup"), "/launch/gazebo_moveit.launch.py"]
        ),
        launch_arguments={
            "world_file": handeye_world,
            "gazebo_gui": gazebo_gui,
            "use_rviz": show_rviz,
            "rviz_config": rviz_config,
            "load_planning_scene": "false",
        }.items(),
    )

    planning_scene = Node(
        package="armrobot_planning_scene",
        executable="handeye_collision_node",
        name="handeye_collision_node",
        output="screen",
    )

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
            planning_scene,
        ]
    )
