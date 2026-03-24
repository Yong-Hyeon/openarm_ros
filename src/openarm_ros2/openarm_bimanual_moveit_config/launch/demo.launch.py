# Copyright 2025 Enactic, Inc.
#
# Modified for hybrid OpenArm + Tesollo GUI/control split launch.

import os
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchContext
from launch.actions import DeclareLaunchArgument, TimerAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def resolve_description_path(package_name: str, description_file: str) -> str:
    """Resolve a URDF/Xacro path inside a package."""
    pkg_share = get_package_share_directory(package_name)
    candidates = [
        os.path.join(pkg_share, "urdf", "robot", description_file),
        os.path.join(pkg_share, "urdf", description_file),
        os.path.join(pkg_share, description_file),
    ]
    for path in candidates:
        if os.path.exists(path):
            return path
    raise FileNotFoundError(
        f"Could not find '{description_file}' in package '{package_name}'. Tried: {candidates}"
    )


def render_description_file(path: str, mappings: dict | None = None) -> str:
    """Render xacro or read raw URDF."""
    if path.endswith(".xacro"):
        return xacro.process_file(path, mappings=mappings or {}).toprettyxml(indent="  ")
    if path.endswith(".urdf"):
        with open(path, "r", encoding="utf-8") as f:
            return f.read()
    raise ValueError(f"Unsupported description type: {path}")


def generate_gui_robot_description(
    context: LaunchContext,
    gui_description_package,
    gui_description_file,
):
    gui_pkg = context.perform_substitution(gui_description_package)
    gui_file = context.perform_substitution(gui_description_file)
    gui_path = resolve_description_path(gui_pkg, gui_file)
    return render_description_file(gui_path)


def generate_control_robot_description(
    context: LaunchContext,
    control_description_package,
    control_description_file,
    arm_type,
    use_fake_hardware,
    right_can_interface,
    left_can_interface,
):
    control_pkg = context.perform_substitution(control_description_package)
    control_file = context.perform_substitution(control_description_file)
    arm_type_str = context.perform_substitution(arm_type)
    use_fake_hardware_str = context.perform_substitution(use_fake_hardware)
    right_can_interface_str = context.perform_substitution(right_can_interface)
    left_can_interface_str = context.perform_substitution(left_can_interface)

    control_path = resolve_description_path(control_pkg, control_file)

    return render_description_file(
        control_path,
        mappings={
            "arm_type": arm_type_str,
            "bimanual": "true",
            "use_fake_hardware": use_fake_hardware_str,
            "ros2_control": "true",
            "left_can_interface": left_can_interface_str,
            "right_can_interface": right_can_interface_str,
        },
    )


def robot_nodes_spawner(
    context: LaunchContext,
    gui_description_package,
    gui_description_file,
    control_description_package,
    control_description_file,
    arm_type,
    use_fake_hardware,
    controllers_file,
    right_can_interface,
    left_can_interface,
):
    gui_robot_description = generate_gui_robot_description(
        context,
        gui_description_package,
        gui_description_file,
    )
    control_robot_description = generate_control_robot_description(
        context,
        control_description_package,
        control_description_file,
        arm_type,
        use_fake_hardware,
        right_can_interface,
        left_can_interface,
    )

    controllers_file_str = context.perform_substitution(controllers_file)

    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": gui_robot_description}],
    )

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="both",
        parameters=[{"robot_description": control_robot_description}, controllers_file_str],
    )

    return [robot_state_pub_node, control_node]


def controller_spawner(context: LaunchContext, robot_controller):
    robot_controller_str = context.perform_substitution(robot_controller)

    if robot_controller_str == "forward_position_controller":
        left = "left_forward_position_controller"
        right = "right_forward_position_controller"
    elif robot_controller_str == "joint_trajectory_controller":
        left = "left_joint_trajectory_controller"
        right = "right_joint_trajectory_controller"
    else:
        raise ValueError(f"Unknown robot_controller: {robot_controller_str}")

    return [
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[left, right, "-c", "/controller_manager"],
        )
    ]


def moveit_nodes_spawner(
    context: LaunchContext,
    gui_description_package,
    gui_description_file,
):
    """
    MoveIt and RViz must use the same GUI robot_description,
    otherwise the old right OpenArm gripper comes back.
    """
    gui_robot_description = generate_gui_robot_description(
        context,
        gui_description_package,
        gui_description_file,
    )

    moveit_config = MoveItConfigsBuilder(
        "openarm",
        package_name="openarm_bimanual_moveit_config",
    ).to_moveit_configs()

    moveit_params = moveit_config.to_dict()

    # Force MoveIt to use the custom GUI robot, not the original package robot.
    moveit_params["robot_description"] = gui_robot_description

    rviz_cfg = os.path.join(
        get_package_share_directory("openarm_bimanual_moveit_config"),
        "config",
        "moveit.rviz",
    )

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_params],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_cfg],
        parameters=[moveit_params],
    )

    return [move_group_node, rviz_node]


def generate_launch_description():
    declared_arguments = [
        # GUI/display robot
        DeclareLaunchArgument(
            "gui_description_package",
            default_value="openarm_half_tesollo_description",
            description="Package containing the GUI/display URDF.",
        ),
        DeclareLaunchArgument(
            "gui_description_file",
            default_value="openarm_half_tesollo_gui.urdf",
            description="GUI/display robot file (.urdf or .xacro).",
        ),

        # Control robot
        DeclareLaunchArgument(
            "control_description_package",
            default_value="openarm_description",
            description="Package containing the control xacro.",
        ),
        DeclareLaunchArgument(
            "control_description_file",
            default_value="v10.urdf.xacro",
            description="Control robot xacro file.",
        ),

        DeclareLaunchArgument("arm_type", default_value="v10"),
        DeclareLaunchArgument("use_fake_hardware", default_value="false"),
        DeclareLaunchArgument(
            "robot_controller",
            default_value="joint_trajectory_controller",
            choices=["forward_position_controller", "joint_trajectory_controller"],
        ),
        DeclareLaunchArgument(
            "runtime_config_package",
            default_value="openarm_bringup",
        ),
        DeclareLaunchArgument(
            "controllers_file",
            default_value="openarm_v10_bimanual_controllers.yaml",
        ),
        DeclareLaunchArgument("right_can_interface", default_value="can0"),
        DeclareLaunchArgument("left_can_interface", default_value="can1"),
    ]

    gui_description_package = LaunchConfiguration("gui_description_package")
    gui_description_file = LaunchConfiguration("gui_description_file")
    control_description_package = LaunchConfiguration("control_description_package")
    control_description_file = LaunchConfiguration("control_description_file")
    arm_type = LaunchConfiguration("arm_type")
    use_fake_hardware = LaunchConfiguration("use_fake_hardware")
    robot_controller = LaunchConfiguration("robot_controller")
    runtime_config_package = LaunchConfiguration("runtime_config_package")
    controllers_file = LaunchConfiguration("controllers_file")
    right_can_interface = LaunchConfiguration("right_can_interface")
    left_can_interface = LaunchConfiguration("left_can_interface")

    controllers_file_path = PathJoinSubstitution(
        [FindPackageShare(runtime_config_package), "config", "v10_controllers", controllers_file]
    )

    robot_nodes_spawner_func = OpaqueFunction(
        function=robot_nodes_spawner,
        args=[
            gui_description_package,
            gui_description_file,
            control_description_package,
            control_description_file,
            arm_type,
            use_fake_hardware,
            controllers_file_path,
            right_can_interface,
            left_can_interface,
        ],
    )

    jsb_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    controller_spawner_func = OpaqueFunction(
        function=controller_spawner,
        args=[robot_controller],
    )

    gripper_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["left_gripper_controller", "-c", "/controller_manager"],
    )

    delayed_jsb = TimerAction(period=2.0, actions=[jsb_spawner])
    delayed_arm_ctrl = TimerAction(period=3.0, actions=[controller_spawner_func])
    delayed_gripper = TimerAction(period=3.5, actions=[gripper_spawner])

    moveit_nodes_spawner_func = OpaqueFunction(
        function=moveit_nodes_spawner,
        args=[
            gui_description_package,
            gui_description_file,
        ],
    )

    delayed_moveit = TimerAction(period=4.5, actions=[moveit_nodes_spawner_func])

    return LaunchDescription(
        declared_arguments
        + [
            robot_nodes_spawner_func,
            delayed_jsb,
            delayed_arm_ctrl,
            delayed_gripper,
            delayed_moveit,
        ]
    )