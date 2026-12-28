"""启动调试界面及选定的 Gazebo/MoveIt 场景，分拣由界面手动下发。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from armrobot_bringup.scenes import SCENE_NAMES, load_scene


def launch_scene(context):
    scene = LaunchConfiguration("scene").perform(context)
    common_args = {
        "gazebo_gui": LaunchConfiguration("gazebo_gui"),
        "use_rviz": LaunchConfiguration("show_rviz"),
    }
    if scene == "sorting":
        simulation = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare("armrobot_visual_pick"), "launch", "color_sorting.launch.py",
            ])),
            launch_arguments={**common_args, "interactive": "true", "auto_start": "false"}.items(),
        )
    else:
        simulation = load_scene(scene, **common_args)

    return [
        simulation,
        Node(
            package="armrobot_debug_ui",
            executable="armrobot_debug_ui",
            name="armrobot_debug_ui",
            output="screen",
            parameters=[{"sorting_enabled": scene == "sorting"}],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "scene", default_value="reconstruction", choices=SCENE_NAMES,
            description="三色分拣、手眼标定、单方块或三维重建场景。",
        ),
        DeclareLaunchArgument(
            "gazebo_gui", default_value="true", description="是否显示 Gazebo 图形窗口。",
        ),
        DeclareLaunchArgument(
            "show_rviz", default_value="true", description="是否同时启动 MoveIt RViz。",
        ),
        OpaqueFunction(function=launch_scene),
    ])
# _SCENES = {
#     "table": Scene("table_pick_scene.world", "visual_pick.rviz", "table_collision_node"),
#     "handeye": Scene("handeye_calibration.world", "handeye_demo.rviz", "handeye_collision_node"),
#     "sorting": Scene("color_sorting_scene.world", "color_sorting.rviz", "table_collision_node", sorting=True),
#     "reconstruction": Scene(
#         "reconstruction_scene.world", "reconstruction.rviz", "table_collision_node",
#         reconstruction=True,
#     ),