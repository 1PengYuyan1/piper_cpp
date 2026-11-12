"""
Brings up the Piper arm under ros2_control.

Spawns:
  - controller_manager / ros2_control_node
  - robot_state_publisher
  - joint_state_broadcaster
  - joint_trajectory_controller
  - joint_position_controller (loaded but not started; activate from CLI when needed)
  - gripper_controller (only when with_gripper:=true)

Pass `use_real_hardware:=false` to run with mock_components/GenericSystem instead of the
real CAN-driven PiperHardware.

To run a different URDF, override `description_package`, `description_file`, and
`controllers_file` directly -- those take precedence over the with_gripper toggle.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _build_actions(context, *args, **kwargs):
    """将 launch 参数展开为 ros2_control 启动动作图。

    ``OpaqueFunction`` 会延迟到 launch 期间替换值可用后再执行，
    因此所选 URDF 和控制器文件可以依赖 ``with_gripper`` 参数。

    参数:
        context: 用于解析 ``LaunchConfiguration`` 值的 launch 上下文。

    返回:
        包含 robot_state_publisher、ros2_control_node、joint_state_broadcaster
        启动器以及其余控制器启动事件处理器的动作列表。
    """
    # 一次性解析所有参数，使条件默认值和 xacro 命令使用同一组取值。
    description_package = LaunchConfiguration("description_package").perform(context)
    description_file_arg = LaunchConfiguration("description_file").perform(context)
    controllers_file_arg = LaunchConfiguration("controllers_file").perform(context)
    use_real_hardware = LaunchConfiguration("use_real_hardware").perform(context)
    can_interface = LaunchConfiguration("can_interface").perform(context)
    speed_pct = LaunchConfiguration("speed_pct").perform(context)
    go_to_zero_on_activate = LaunchConfiguration("go_to_zero_on_activate").perform(context)
    with_gripper = LaunchConfiguration("with_gripper").perform(context).lower() in (
        "true",
        "1",
    )
    gripper_max_effort = LaunchConfiguration("gripper_max_effort").perform(context)
    home_gripper_on_activate = LaunchConfiguration("home_gripper_on_activate").perform(
        context
    )

    # 除非调用方显式覆盖文件名，否则根据夹爪开关选择对应的 URDF。
    if not description_file_arg:
        description_file_arg = (
            "piper_with_gripper_with_ros2_control.urdf.xacro"
            if with_gripper
            else "piper_with_ros2_control.urdf.xacro"
        )
    if not controllers_file_arg:
        controllers_file_arg = "piper_controllers.yaml"

    # 构造 xacro 调用命令。真实硬件和模拟硬件变体都会注入相同的 ros2_control 参数，
    # 从而保持 ROS 侧接口布局一致。
    xacro_cmd = [
        PathJoinSubstitution([FindExecutable(name="xacro")]),
        " ",
        PathJoinSubstitution(
            [FindPackageShare(description_package), "urdf", description_file_arg]
        ),
        " ",
        f"use_real_hardware:={use_real_hardware}",
        " ",
        f"can_interface:={can_interface}",
        " ",
        f"speed_pct:={speed_pct}",
        " ",
        f"go_to_zero_on_activate:={go_to_zero_on_activate}",
    ]
    if with_gripper:
        xacro_cmd += [
            " ",
            f"gripper_max_effort:={gripper_max_effort}",
            " ",
            f"home_gripper_on_activate:={home_gripper_on_activate}",
        ]

    # 强制按字符串处理，否则 launch 会将类似 YAML 的描述解析为参数。
    robot_description_content = Command(xacro_cmd)
    robot_description = {
        "robot_description": ParameterValue(robot_description_content, value_type=str)
    }

    # 真实硬件和模拟硬件共用同一套控制器名称与关节映射。
    controllers_yaml = PathJoinSubstitution(
        [FindPackageShare("piper_cpp_ros"), "config", controllers_file_arg]
    )

    # ros2_control_node 负责硬件插件生命周期和控制器管理器服务。
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, controllers_yaml],
        output="both",
    )

    # 发布 URDF 和动态 TF 树，供其他节点使用。
    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description],
        output="screen",
    )

    # 必须先启动状态广播器，之后才能启动使用状态接口的控制器。
    spawn_jsb = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
        ],
    )

    spawn_jtc = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_trajectory_controller",
            "--controller-manager",
            "/controller_manager",
        ],
    )

    # 已加载但保持未激活；需要使用前向控制器时，可从命令行激活：
    #   ros2 control set_controller_state joint_position_controller active
    spawn_fwd = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_position_controller",
            "--controller-manager",
            "/controller_manager",
            "--inactive",
        ],
    )

    # 启动轨迹控制器，保持前向位置控制器未激活；
    # 当 URDF 提供第七个关节时，再添加夹爪控制器。
    post_jsb_actions = [spawn_jtc, spawn_fwd]
    if with_gripper:
        spawn_gripper = Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "gripper_controller",
                "--controller-manager",
                "/controller_manager",
            ],
        )
        post_jsb_actions.append(spawn_gripper)

    # 仅在广播器成功退出后，才按顺序启动后续控制器。
    delay_after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_jsb,
            on_exit=post_jsb_actions,
        )
    )

    return [rsp_node, control_node, spawn_jsb, delay_after_jsb]


def generate_launch_description():
    """声明公开的 launch 参数，并将节点构建延迟到 ``_build_actions``。

    返回:
        包含硬件、控制器和夹爪选项的 LaunchDescription。
    """
    return LaunchDescription(
        [
            DeclareLaunchArgument("description_package", default_value="piper_cpp_ros"),
            # 默认留空，让 _build_actions 选择能识别夹爪的默认文件。也可覆盖为具体文件名，
            # 强制使用指定的 URDF。
            DeclareLaunchArgument("description_file", default_value=""),
            DeclareLaunchArgument("controllers_file", default_value=""),
            DeclareLaunchArgument(
                "use_real_hardware",
                default_value="true",
                description="false runs ros2_control with mock_components/GenericSystem instead of "
                "the real CAN-driven PiperHardware.",
            ),
            DeclareLaunchArgument("can_interface", default_value="can0"),
            DeclareLaunchArgument("speed_pct", default_value="30"),
            DeclareLaunchArgument("go_to_zero_on_activate", default_value="true"),
            DeclareLaunchArgument(
                "with_gripper",
                default_value="false",
                description="Expose the parallel-jaw gripper as a 7th prismatic joint and "
                "spawn a gripper_controller for it.",
            ),
            DeclareLaunchArgument(
                "gripper_max_effort",
                default_value="1.0",
                description="Max gripper torque in N*m (range 0..5). Ignored unless "
                "with_gripper:=true.",
            ),
            DeclareLaunchArgument(
                "home_gripper_on_activate",
                default_value="false",
                description="Latch the current jaw position as gripper zero on activate. "
                "Only enable if you always activate from a known reference.",
            ),
            OpaqueFunction(function=_build_actions),
        ]
    )
