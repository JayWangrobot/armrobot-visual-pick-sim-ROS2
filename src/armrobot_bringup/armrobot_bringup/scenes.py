"""Gazebo 与 MoveIt 的场景加载接口。调用方只需选择场景名。"""

from dataclasses import dataclass

from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


@dataclass(frozen=True)
class Scene:
    world: str
    rviz: str
    collision_node: str
    sorting: bool = False
    reconstruction: bool = False


_SCENES = {
    "table": Scene("table_pick_scene.world", "visual_pick.rviz", "table_collision_node"),
    "handeye": Scene("handeye_calibration.world", "handeye_demo.rviz", "handeye_collision_node"),
    "sorting": Scene("color_sorting_scene.world", "color_sorting.rviz", "table_collision_node", sorting=True),
    "reconstruction": Scene(
        "reconstruction_scene.world", "reconstruction.rviz", "table_collision_node",
        reconstruction=True,
    ),
}
SCENE_NAMES = tuple(_SCENES)


def get_scene(name):
    return _SCENES[name]


def load_scene(scene, **launch_arguments):
    """加载所选场景的 Gazebo、MoveIt 碰撞物和 RViz。"""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("armrobot_bringup"), "launch", "gazebo_moveit.launch.py",
        ])),
        launch_arguments={"scene": scene, **launch_arguments}.items(),
    )
