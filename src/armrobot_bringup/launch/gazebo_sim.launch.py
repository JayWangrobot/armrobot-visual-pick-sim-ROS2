"""启动 UR5 + Robotiq 2F-85 + 腕部相机的 Gazebo Classic 基础仿真。

可以把本文件理解成仿真系统的“总装配说明”：它不直接定义机器人几何形状或控制器
内部算法，而是把已经准备好的 Xacro、Gazebo 场景、ros2_control 控制器配置和可视化
程序按合适顺序连接起来。

主要启动链路如下：
  启动参数
    -> xacro 展开 ur5_robotiq.urdf.xacro，得到完整 robot_description
    -> robot_state_publisher 发布机器人模型和 TF
    -> Gazebo Classic 加载 world 场景
    -> spawn_entity.py 把 robot_description 中的机器人生成到 Gazebo
    -> Gazebo 模型中的 gazebo_ros2_control 插件创建 controller_manager
    -> 依次加载关节状态广播器、机械臂控制器、夹爪控制器
    -> （可选）启动 RViz 查看模型和关节状态

这里启动的是 Gazebo Classic，不是新版本 Gazebo（Gazebo Sim）。本文件只建立“可仿真、
可通过关节轨迹控制”的基础环境，不启动 MoveIt，不识别物体，也不执行抓取任务。
"""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from armrobot_bringup.scenes import SCENE_NAMES, get_scene


def _gazebo_model_path():
    """拼出 Gazebo Classic 查找机器人网格模型时使用的搜索路径。

    URDF/Xacro 中的网格通常写成 package://包名/路径。Gazebo Classic 解析模型时可能
    将其按 model://包名/路径查找，因此需要把 ROS 安装空间中的 share 目录加到
    GAZEBO_MODEL_PATH。ament 安装前缀通常形如 /某个工作区/install，包资源则在
    /某个工作区/install/share/包名 下；追加 share 后 Gazebo 才能按包名找到资源。

    同时保留用户原来设置的 GAZEBO_MODEL_PATH 项，避免覆盖其他 Gazebo 模型目录。
    """
    paths = [
        path
        for path in os.environ.get("GAZEBO_MODEL_PATH", "").split(os.pathsep)
        if path
    ]
    # AMENT_PREFIX_PATH 可能包含 ROS 系统安装空间和当前工作区的 install 前缀；
    # 每个前缀都追加 share，覆盖这些前缀下安装的 ROS 包资源。
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if prefix:
            paths.append(os.path.join(prefix, "share"))
    return os.pathsep.join(paths)


def configure_world(context):
    scene = LaunchConfiguration("scene").perform(context)
    profile = get_scene(scene)
    world = LaunchConfiguration("world_file").perform(context)
    if not world:
        world = PathJoinSubstitution(
            [FindPackageShare("armrobot_description"), "worlds", profile.world]
        ).perform(context)
        if not Path(world).is_file():
            raise FileNotFoundError(
                f"场景 {scene} 的世界文件未安装：{world}。请重新构建 armrobot_description。"
            )
    return [SetLaunchConfiguration("world_file", world), LogInfo(msg=f"Gazebo 世界 {world}")]


def generate_launch_description():
    # ---------- 可从命令行修改的启动参数 ----------
    # LaunchConfiguration 是“延迟读取”的启动参数引用：这里先保存名字，真正运行
    # launch 时才会替换成用户传入的值或 DeclareLaunchArgument 中的默认值。
    ur_type = LaunchConfiguration("ur_type")
    robot_name = LaunchConfiguration("robot_name")
    tf_prefix = LaunchConfiguration("tf_prefix")
    world_file = LaunchConfiguration("world_file")
    controllers_file = LaunchConfiguration("controllers_file")
    initial_positions_file = LaunchConfiguration("initial_positions_file")
    gazebo_gui = LaunchConfiguration("gazebo_gui")
    launch_rviz = LaunchConfiguration("launch_rviz")
    robot_x = LaunchConfiguration("robot_x")
    robot_y = LaunchConfiguration("robot_y")
    robot_z = LaunchConfiguration("robot_z")
    robot_yaw = LaunchConfiguration("robot_yaw")

    # 本项目自己的描述包和组合模型文件。把它们集中定义，后续路径均由包共享目录查找，
    # 因此不依赖用户从哪个当前目录执行 ros2 launch。
    description_package = "armrobot_description"
    description_file = "ur5_robotiq.urdf.xacro"

    # 生成控制器 YAML 的安装空间绝对路径。Gazebo 插件会读取此文件，创建控制器管理器
    # 以及 YAML 中声明的三个控制器。
    controllers_path = PathJoinSubstitution(
        [FindPackageShare(description_package), "config", controllers_file]
    )
    # 初始姿态 YAML 与控制器 YAML 是两类不同配置：前者决定机器人生成时的关节角，
    # 后者定义运行期间由哪些控制器管理这些关节。
    initial_positions_path = PathJoinSubstitution(
        [FindPackageShare(description_package), "config", initial_positions_file]
    )

    # Command 会在 launch 运行时执行类似下面的命令，并将命令输出作为 robot_description：
    #   xacro <模型文件> ur_type:=ur5 name:=ur5 tf_prefix:= sim_gazebo:=true ...
    # sim_gazebo:=true 让 UR、夹爪和相机宏加入 Gazebo 所需插件/参数；若设为 false，
    # 模型适合纯 RViz 展示，但不会具备这里需要的 Gazebo 仿真硬件接口。
    # initial_positions_file 将本包的初始关节角 YAML 传给上游 UR 宏。这样用户可单独
    # 修改本项目的仿真初始姿态，而无需改动上游 ur_description 的默认配置。
    robot_description_content = Command(
        [
            FindExecutable(name="xacro"),
            " ",
            PathJoinSubstitution(
                [FindPackageShare(description_package), "urdf", description_file]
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
            # Robotiq 宏通常用 mimic 关系描述从动手指；Gazebo Classic 的这套控制配置
            # 由 gripper_controller 显式控制六个关节，不依赖 Gazebo 自动执行 mimic。
            # 将主动关节的“闭合位置”参数设成 0.0，使初始主动/从动关节角一致，夹爪开局张开。
            "gripper_closed_position:=0.0",
            " ",
            "simulation_controllers:=",
            controllers_path,
            " ",
            "initial_positions_file:=",
            initial_positions_path,
        ]
    )
    # ROS 参数字典：robot_state_publisher 和 RViz 都使用同一份展开后的机器人描述。
    robot_description = {"robot_description": robot_description_content}

    # robot_state_publisher 接收 robot_description 和控制器发布的 /joint_states，计算并发布
    # 各 link 之间的 TF；它不控制关节，只负责把机器人模型和关节状态转换成坐标关系。
    # use_sim_time=true 让它使用 Gazebo 发布的 /clock，避免仿真时间与系统时间不一致。
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[robot_description, {"use_sim_time": True}],
    )

    # gzserver 是 Gazebo Classic 的物理仿真服务端：即使不打开窗口，它仍负责加载 world、
    # 运行物理引擎、Gazebo 插件和 ROS 服务。gazebo_gui 参数只决定是否额外启动 gzclient。
    gazebo_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare("gazebo_ros"), "/launch/gzserver.launch.py"]
        ),
        launch_arguments={"world": world_file}.items(),
    )
    # gzclient 是 Gazebo 的图形窗口；关闭 gazebo_gui 后仍保留 gzserver，因此仍可无界面仿真。
    gazebo_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare("gazebo_ros"), "/launch/gzclient.launch.py"]
        ),
        condition=IfCondition(gazebo_gui),
    )

    # spawn_entity.py 调用 Gazebo 的 /spawn_entity 服务，把 robot_description 中的 URDF
    # 作为一个 Gazebo 实体创建。-entity 是 Gazebo 实体名；-topic 指模型描述来源；
    # -x/-y/-z 是机器人基座在 world 中的位置（米），-Y 是绕 Z 轴的偏航角（弧度）。
    # 注意：这组位置只改变 Gazebo 中机器人整体摆放，不会修改 URDF 内部 link/joint 几何。
    spawn_robot = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_ur5_robotiq",
        output="screen",
        # ROS 2 Humble 的 rclpy 使用系统 Python 3.10。显式指定解释器，避免
        # 启动终端激活 Miniforge Python 3.14 时 spawn_entity.py 无法导入 rclpy。
        prefix="/usr/bin/python3",
        arguments=[
            "-entity",
            robot_name,
            "-topic",
            "robot_description",
            "-x",
            robot_x,
            "-y",
            robot_y,
            "-z",
            robot_z,
            "-Y",
            robot_yaw,
        ],
    )

    # controller_manager/spawner 是 ros2_control 提供的控制器加载工具。Gazebo 模型生成后，
    # 模型内部的 gazebo_ros2_control 插件才会创建 /controller_manager 服务；spawner 会等待
    # 这个服务，再从 controllers_file 加载指定控制器。
    # joint_state_broadcaster 把关节状态发布到 /joint_states；机械臂和夹爪轨迹控制器则
    # 分别接收对应关节的目标轨迹。下面的三个 spawner 通过事件处理器依次启动。
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="spawn_joint_state_broadcaster",
        output="screen",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "120",
        ],
    )
    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="spawn_arm_controller",
        output="screen",
        arguments=[
            "arm_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "120",
        ],
    )
    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="spawn_gripper_controller",
        output="screen",
        arguments=[
            "gripper_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "120",
        ],
    )

    # OnProcessExit 表示“目标进程退出时执行后续动作”。正常情况下 spawner 成功加载控制器
    # 后会退出，所以这里形成：状态广播器 -> 手臂控制器 -> 夹爪控制器 -> RViz 的顺序。
    # 需要注意：事件本身不检查退出码；若某个 spawner 失败退出，下一个仍会启动，必须查看
    # 终端日志或用 ros2 control list_controllers 确认控制器确实为 active。
    start_arm_after_state_broadcaster = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[arm_controller_spawner],
        )
    )
    start_gripper_after_arm = RegisterEventHandler(
        OnProcessExit(
            target_action=arm_controller_spawner,
            on_exit=[gripper_controller_spawner],
        )
    )

    # RViz 仅用于观察模型/TF/关节状态，不会替代 Gazebo，也不会提供 MoveIt 运动规划。
    # display.rviz 配置了本项目机器人的显示设置；launch_rviz=false 时跳过 RViz。
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=[
            "-d",
            PathJoinSubstitution(
                [FindPackageShare(description_package), "rviz", "display.rviz"]
            ),
        ],
        parameters=[robot_description, {"use_sim_time": True}],
        condition=IfCondition(launch_rviz),
    )
    # 等夹爪控制器 spawner 退出后再打开 RViz。即使 launch_rviz=false，事件仍可触发，
    # 但 rviz 节点自身的 IfCondition 会阻止其启动。
    start_rviz_after_gripper = RegisterEventHandler(
        OnProcessExit(
            target_action=gripper_controller_spawner,
            on_exit=[rviz],
        )
    )

    # DeclareLaunchArgument 同时定义参数默认值和 ros2 launch --show-args 中显示的说明。
    # 示例：ros2 launch armrobot_bringup gazebo_sim.launch.py gazebo_gui:=false
    declared_arguments = [
        DeclareLaunchArgument(
            "ur_type",
            default_value="ur5",
            description="UR 机械臂型号。",
        ),
        DeclareLaunchArgument(
            "robot_name",
            default_value="ur5",
            description="Gazebo 中机器人实体和 ros2_control 系统的名称。",
        ),
        DeclareLaunchArgument(
            "tf_prefix",
            default_value="",
            description="机器人 TF 和关节名称前缀；单机械臂通常留空。",
        ),
        DeclareLaunchArgument(
            "scene", default_value="table", choices=SCENE_NAMES,
            description="选择 Gazebo 内置世界。",
        ),
        DeclareLaunchArgument(
            "world_file", default_value="", description="自定义 world 路径，留空时使用 scene 对应的世界。",
        ),
        DeclareLaunchArgument(
            "controllers_file",
            default_value="robotiq_controllers.yaml",
            description="机械臂和夹爪的 ros2_control 控制器配置文件。",
        ),
        DeclareLaunchArgument(
            "initial_positions_file",
            default_value="initial_positions.yaml",
            description="机器人生成到 Gazebo 时使用的六轴初始关节角 YAML 文件。",
        ),
        DeclareLaunchArgument(
            "gazebo_gui",
            default_value="true",
            description="是否启动 Gazebo 图形界面。",
        ),
        DeclareLaunchArgument(
            "launch_rviz",
            default_value="true",
            description="是否启动 RViz 查看机器人状态。",
        ),
        # 机器人在 Gazebo world 中的初始基座位姿。默认向 X 负方向偏移 0.35 米，
        # 为桌面场景留出工作空间；yaw 是绕竖直 Z 轴的旋转角，单位为弧度。
        DeclareLaunchArgument("robot_x", default_value="0.0", description="机器人基座 X 位置（米）。"),
        DeclareLaunchArgument("robot_y", default_value="0.0", description="机器人基座 Y 位置（米）。"),
        DeclareLaunchArgument("robot_z", default_value="0.0", description="机器人基座 Z 位置（米）。"),
        DeclareLaunchArgument("robot_yaw", default_value="-1.5708", description="机器人基座绕 Z 轴旋转（弧度）。"),
    ]

    # LaunchDescription 将参数声明与启动动作交给 ROS 2 Launch 系统。
    # 环境变量动作放在其他节点之前：后续启动的 Gazebo 子进程会继承这些设置。
    # GAZEBO_MODEL_DATABASE_URI 设为空可避免 Gazebo 启动时联网下载在线模型；
    # GAZEBO_MODEL_PATH 则补充 ROS 包的 share 目录，使 Robotiq 网格能从本机找到。
    return LaunchDescription(
        declared_arguments
        + [
            # Gazebo 启动前设置资源搜索路径，并禁用在线模型库访问，避免离线时卡在加载 world。
            OpaqueFunction(function=configure_world),
            SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", ""),
            SetEnvironmentVariable("GAZEBO_MODEL_PATH", _gazebo_model_path()),
            robot_state_publisher,
            gazebo_server,
            gazebo_client,
            spawn_robot,
            # 先注册退出事件处理器，再启动第一个 spawner，避免 spawner 很快退出时错过事件。
            start_arm_after_state_broadcaster,
            start_gripper_after_arm,
            start_rviz_after_gripper,
            joint_state_broadcaster_spawner,
        ]
    )
