# 在 RViz2 里显示 UR5 + Robotiq 2F-85，并用 joint_state_publisher_gui 拖动滑块
# 控制各关节角度。纯可视化，不涉及 Gazebo，也不加载任何 ros2_control 插件。
#
# 用法：
#   ros2 launch armrobot_description display.launch.py
#   ros2 launch armrobot_description display.launch.py use_gui:=false
#   不要滑块，用 joint_state_publisher
#   ros2 launch armrobot_description display.launch.py launch_rviz:=false
#
# 滑块说明：会看到 7 个滑块
#   - shoulder_pan/lift, elbow, wrist_1/2/3  共 6 个（机械臂）
#   - robotiq_85_left_knuckle_joint          1 个（夹爪主动关节）
# 夹爪另外 5 个关节是 URDF <mimic>，joint_state_publisher 会自动按倍率跟随，
# 所以不会给它们单独出滑块（见 use_mimic_tags，默认 true）。

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# 构造纯可视化节点组，并按 launch 参数选择滑块 GUI 和 RViz。
def generate_launch_description():

    # ---------- launch 参数 ----------
    ur_type = LaunchConfiguration("ur_type")
    name = LaunchConfiguration("name")
    tf_prefix = LaunchConfiguration("tf_prefix")
    description_package = LaunchConfiguration("description_package")
    description_file = LaunchConfiguration("description_file")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    use_gui = LaunchConfiguration("use_gui")
    launch_rviz = LaunchConfiguration("launch_rviz")

    declared_arguments = [
        DeclareLaunchArgument(
            "ur_type",
            default_value="ur5",
            description="UR 机械臂型号。",
        ),
        DeclareLaunchArgument(
            "name",
            default_value="ur5",
            description="机器人实例名，会成为 ros2_control 里的 system 名字。",
        ),
        DeclareLaunchArgument(
            "tf_prefix",
            default_value="",
            description="关节/link 名前缀，多机器人时用。",
        ),
        DeclareLaunchArgument(
            "description_package",
            default_value="armrobot_description",
            description="提供 URDF/xacro 的包。",
        ),
        DeclareLaunchArgument(
            "description_file",
            default_value="ur5_robotiq.urdf.xacro",
            description="描述文件名。",
        ),
        DeclareLaunchArgument(
            "rviz_config_file",
            default_value="display.rviz",
            description="本包 rviz/ 目录下的 RViz 配置文件名。",
        ),
        DeclareLaunchArgument(
            "use_gui",
            default_value="true",
            description="true 用 joint_state_publisher_gui（带滑块），false 用 joint_state_publisher。",
        ),
        DeclareLaunchArgument(
            "launch_rviz",
            default_value="true",
            description="是否启动 RViz2。",
        ),
    ]

    # ---------- 生成 robot_description ----------
    # xacro 命令展开模型宏，launch substitutions 在启动时解析包路径和用户参数。
    # sim_gazebo 保持默认 false：不注入 gazebo 插件，也不走 ros2_control。
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [FindPackageShare(description_package), "urdf", description_file]
            ),
            " ",
            "ur_type:=", ur_type,
            " ",
            "name:=", name,
            " ",
            "tf_prefix:=", tf_prefix,
        ]
    )
    robot_description = {"robot_description": robot_description_content}

    rviz_config = PathJoinSubstitution(
        [FindPackageShare(description_package), "rviz", rviz_config_file]
    )

    # ---------- 节点 ----------
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description],
    )

    # 带滑块的版本
    joint_state_publisher_gui_node = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
        output="both",
        condition=IfCondition(use_gui),
    )

    # 不带滑块的版本（headless / 自己发 /joint_states 时用）
    joint_state_publisher_node = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        output="both",
        condition=UnlessCondition(use_gui),
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="both",
        arguments=["-d", rviz_config],
        condition=IfCondition(launch_rviz),
    )

    return LaunchDescription(
        declared_arguments
        + [
            robot_state_publisher_node,
            joint_state_publisher_gui_node,
            joint_state_publisher_node,
            rviz_node,
        ]
    )
