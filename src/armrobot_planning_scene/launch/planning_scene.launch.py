"""单独启动桌面 Planning Scene 发布节点，便于调试和验证。"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            # 节点会等待 MoveIt 的 /apply_planning_scene 服务，然后添加桌面碰撞物。
            Node(
                package="armrobot_planning_scene",
                executable="table_collision_node",
                name="table_collision_node",
                output="screen",
            )
        ]
    )
