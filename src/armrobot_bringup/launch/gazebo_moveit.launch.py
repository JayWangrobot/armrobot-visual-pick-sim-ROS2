"""启动“Gazebo 物理仿真 + MoveIt 运动规划 + Motion Planning RViz”。

这是 Gazebo 联动入口，和 armrobot_moveit_config 的 demo.launch.py 有本质区别：

* demo.launch.py 会启动 FakeSystem，只在 RViz 中模拟关节变化；
* 本文件会启动真实的 Gazebo 仿真控制器，MoveIt 执行轨迹时会发送到
  /arm_controller/follow_joint_trajectory，Gazebo 中的机械臂会实际运动。

启动链路：

  gazebo_sim.launch.py
    -> Gazebo 加载 scene 对应的 world、生成 UR5，并启动 ros2_control 控制器
    -> 发布 /joint_states 与机器人 TF
  move_group
    -> 根据 MoveIt 配置规划轨迹，并监听 Gazebo 的 /joint_states 作为当前状态
    -> 将执行轨迹交给 arm_controller / gripper_controller
  RViz Motion Planning
    -> 交互式设置目标位姿、查看规划轨迹、发送 Plan & Execute 请求

Gazebo world 的碰撞几何通过 armrobot_planning_scene 的节点加入 MoveIt。
scene 同时选择 Gazebo 世界、MoveIt 碰撞物和 RViz 配置。
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder

from armrobot_bringup.scenes import SCENE_NAMES, get_scene


def configure_scene(context):
    scene = LaunchConfiguration("scene").perform(context)
    profile = get_scene(scene)
    rviz = LaunchConfiguration("rviz_config").perform(context) or PathJoinSubstitution(
        [FindPackageShare("armrobot_bringup"), "rviz", profile.rviz]
    ).perform(context)
    collision_parameters = {}
    if profile.sorting:
        collision_parameters["sorting"] = True
    if profile.reconstruction:
        collision_parameters["reconstruction"] = True
    return [
        SetLaunchConfiguration("rviz_config", rviz),
        LogInfo(msg=f"MoveIt 场景 {scene}，RViz 配置 {rviz}"),
        Node(
            package="armrobot_planning_scene",
            executable=profile.collision_node,
            name="sorting_collision_node" if profile.sorting else profile.collision_node,
            parameters=[collision_parameters] if collision_parameters else [],
            output="screen",
            condition=IfCondition(LaunchConfiguration("load_planning_scene")),
        ),
    ]


def generate_launch_description():
    """构造 Gazebo 与 MoveIt 共用同一机器人模型、关节状态和控制器的启动描述。"""

    # -------------------------------------------------------------------------
    # 1. 声明并读取启动参数
    # -------------------------------------------------------------------------
    # 这些参数同时传给 gazebo_sim.launch.py 和本文件生成的 MoveIt robot_description。
    # 保持两边完全相同，是避免“RViz 模型与 Gazebo 模型不一致”的关键。
    ur_type = LaunchConfiguration("ur_type")
    robot_name = LaunchConfiguration("robot_name")
    tf_prefix = LaunchConfiguration("tf_prefix")
    world_file = LaunchConfiguration("world_file")
    controllers_file = LaunchConfiguration("controllers_file")
    initial_positions_file = LaunchConfiguration("initial_positions_file")
    gazebo_gui = LaunchConfiguration("gazebo_gui")
    use_rviz = LaunchConfiguration("use_rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    robot_x = LaunchConfiguration("robot_x")
    robot_y = LaunchConfiguration("robot_y")
    robot_z = LaunchConfiguration("robot_z")
    robot_yaw = LaunchConfiguration("robot_yaw")

    description_package = "armrobot_description"
    moveit_package = "armrobot_moveit_config"

    # -------------------------------------------------------------------------
    # 2. 为 MoveIt 展开与 Gazebo 相同的机器人描述
    # -------------------------------------------------------------------------
    # Gazebo 的启动文件内部也会执行同等的 Xacro 命令。这里再展开一次并非生成第二个
    # 机器人，而是将相同的 URDF 字符串作为 move_group/RViz 的 robot_description 参数。
    # 绝对不要使用 demo.launch.py 的 FakeSystem 包装 Xacro；它的控制器名称和 Gazebo
    # 实际运行的控制器不同，且会与 Gazebo 的 /joint_states 产生冲突。
    controllers_path = PathJoinSubstitution(
        [FindPackageShare(description_package), "config", controllers_file]
    )
    initial_positions_path = PathJoinSubstitution(
        [FindPackageShare(description_package), "config", initial_positions_file]
    )
    gazebo_robot_description = {
        "robot_description": ParameterValue(
            Command(
                [
                    FindExecutable(name="xacro"),
                    " ",
                    PathJoinSubstitution(
                        [
                            FindPackageShare(description_package),
                            "urdf",
                            "ur5_robotiq.urdf.xacro",
                        ]
                    ),
                    " ",
                    "ur_type:=",
                    ur_type,
                    " ",
                    "name:=",
                    robot_name,
                    " ",
                    "tf_prefix:=",
                    tf_prefix,
                    " ",
                    "sim_gazebo:=true",
                    " ",
                    "gripper_closed_position:=0.0",
                    " ",
                    "simulation_controllers:=",
                    controllers_path,
                    " ",
                    "initial_positions_file:=",
                    initial_positions_path,
                ]
            ),
            value_type=str,
        )
    }

    # -------------------------------------------------------------------------
    # 3. 读取 MoveIt 的语义和规划配置
    # -------------------------------------------------------------------------
    # SRDF 提供规划组 ur5_arm、夹爪组和 home 姿态；kinematics.yaml 提供 IK 求解器；
    # joint_limits.yaml 约束规划速度；gazebo_moveit_controllers.yaml 将 MoveIt 执行
    # 接口明确映射到 Gazebo 中已经激活的 arm_controller/gripper_controller。
    # moveit_manage_controllers=False 很重要：控制器已经由 gazebo_sim.launch.py 负责
    # 创建和激活，MoveIt 只发送轨迹，不重复切换或加载控制器。
    moveit_config = (
        MoveItConfigsBuilder("ur5_robotiq", package_name=moveit_package)
        .trajectory_execution(
            file_path="config/gazebo_moveit_controllers.yaml",
            moveit_manage_controllers=False,
        )
        .to_moveit_configs()
    )
    # 覆盖 Setup Assistant 默认的 FakeSystem robot_description；其余 SRDF、运动学和
    # 规划管线配置仍沿用 armrobot_moveit_config 包。
    moveit_config.robot_description = gazebo_robot_description

    # -------------------------------------------------------------------------
    # 4. 启动 Gazebo 基础仿真
    # -------------------------------------------------------------------------
    # 此 include 启动 gzserver、可选 gzclient、robot_state_publisher、spawn_entity.py，
    # 并按顺序激活 joint_state_broadcaster、arm_controller、gripper_controller。
    # launch_rviz:=false 避免启动普通 RobotModel RViz；下面会改为启动 MoveIt 专用 RViz。
    gazebo_simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare("armrobot_bringup"), "/launch/gazebo_sim.launch.py"]
        ),
        launch_arguments={
            "ur_type": ur_type,
            "robot_name": robot_name,
            "tf_prefix": tf_prefix,
            "scene": LaunchConfiguration("scene"),
            "world_file": world_file,
            "controllers_file": controllers_file,
            "initial_positions_file": initial_positions_file,
            "gazebo_gui": gazebo_gui,
            "launch_rviz": "false",
            "robot_x": robot_x,
            "robot_y": robot_y,
            "robot_z": robot_z,
            "robot_yaw": robot_yaw,
        }.items(),
    )

    # -------------------------------------------------------------------------
    # 5. 启动 move_group：MoveIt 的规划与执行核心
    # -------------------------------------------------------------------------
    # move_group 会监听 Gazebo 的 /joint_states，把它作为 Current State；收到 RViz 的
    # 规划请求后计算无自碰撞路径。Plan & Execute 时根据 gazebo_moveit_controllers.yaml
    # 向 /arm_controller/follow_joint_trajectory 发送目标轨迹。
    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        name="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "use_sim_time": True,
                "publish_robot_description_semantic": True,
                "allow_trajectory_execution": True,
                "publish_planning_scene": True,
                "publish_geometry_updates": True,
                "publish_state_updates": True,
                "publish_transforms_updates": True,
            },
        ],
    )

    # -------------------------------------------------------------------------
    # 6. 启动带 Motion Planning 面板的 RViz
    # -------------------------------------------------------------------------
    # 此 RViz 提供目标位姿交互标记、Plan、Execute、Planning Scene 等界面。它不启动
    # robot_state_publisher，机器人 TF 已由 Gazebo 基础仿真中的同名节点发布。
    moveit_rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="moveit_rviz",
        output="screen",
        arguments=[
            "-d",
            rviz_config,
        ],
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": True},
        ],
        condition=IfCondition(use_rviz),
    )

    # -------------------------------------------------------------------------
    # 7. 启动参数默认值
    # -------------------------------------------------------------------------
    # SRDF 将 world -> base_link 定义为固定的单位变换。为使 MoveIt 的 world 与 Gazebo
    # 中机器人基座一致，本入口默认让机器人在 Gazebo world 原点且不旋转。若要修改
    # robot_x/y/z/yaw，还必须同步修改 MoveIt 的固定基座变换和 Planning Scene 中碰撞物
    # 的坐标；初学阶段请保持下列默认值。
    declared_arguments = [
        DeclareLaunchArgument("ur_type", default_value="ur5", description="UR 机械臂型号。"),
        DeclareLaunchArgument("robot_name", default_value="ur5", description="Gazebo 实体和 ros2_control 系统名称。"),
        DeclareLaunchArgument("tf_prefix", default_value="", description="机器人 TF 前缀；单机械臂通常留空。"),
        DeclareLaunchArgument(
            "planning_scene_type", default_value="table", choices=SCENE_NAMES,
            description="兼容旧命令的场景选择。显式传入 scene 时优先使用 scene。",
        ),
        DeclareLaunchArgument(
            "scene", default_value=LaunchConfiguration("planning_scene_type"), choices=SCENE_NAMES,
            description="统一选择世界、碰撞场景和 RViz。",
        ),
        DeclareLaunchArgument(
            "world_file", default_value="", description="自定义 world 路径，留空时使用 scene 对应的世界。",
        ),
        DeclareLaunchArgument(
            "controllers_file",
            default_value="robotiq_controllers.yaml",
            description="Gazebo ros2_control 控制器 YAML 文件。",
        ),
        DeclareLaunchArgument(
            "initial_positions_file",
            default_value="initial_positions.yaml",
            description="Gazebo 创建机器人时使用的初始关节角 YAML 文件。",
        ),
        DeclareLaunchArgument("gazebo_gui", default_value="true", description="是否显示 Gazebo 窗口。"),
        DeclareLaunchArgument("use_rviz", default_value="true", description="是否显示 MoveIt Motion Planning RViz。"),
        DeclareLaunchArgument(
            "load_planning_scene", default_value="true",
            description="是否加载 scene 对应的 MoveIt 碰撞物。",
        ),
        DeclareLaunchArgument(
            "rviz_config", default_value="", description="自定义 RViz 配置，留空时使用 scene 的默认配置。",
        ),
        DeclareLaunchArgument("robot_x", default_value="0.0", description="机器人基座 world X 坐标（米）。"),
        DeclareLaunchArgument("robot_y", default_value="0.0", description="机器人基座 world Y 坐标（米）。"),
        DeclareLaunchArgument("robot_z", default_value="0.0", description="机器人基座 world Z 坐标（米）。"),
        DeclareLaunchArgument("robot_yaw", default_value="0.0", description="机器人基座绕 world Z 轴旋转（弧度）。"),
    ]

    return LaunchDescription(
        declared_arguments + [
            OpaqueFunction(function=configure_scene),
            gazebo_simulation,
            move_group,
            moveit_rviz,
        ]
    )
