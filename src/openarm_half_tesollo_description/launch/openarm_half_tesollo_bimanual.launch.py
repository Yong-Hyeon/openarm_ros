#!/usr/bin/env python3
import os
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def namespace_from_context(context, arm_prefix):
    arm_prefix_str = context.perform_substitution(arm_prefix)
    if arm_prefix_str:
        return arm_prefix_str.strip('/')
    return None


def resolve_description_path(package_name: str, description_file: str) -> str:
    if os.path.isabs(description_file):
        return description_file

    pkg_share = get_package_share_directory(package_name)
    candidates = [
        os.path.join(pkg_share, 'urdf', 'robot', description_file),
        os.path.join(pkg_share, 'urdf', description_file),
        os.path.join(pkg_share, description_file),
    ]
    for path in candidates:
        if os.path.exists(path):
            return path
    raise FileNotFoundError(
        f"Could not find description file '{description_file}' in package '{package_name}'. Tried: {candidates}"
    )


def render_description_file(path: str, mappings=None) -> str:
    if path.endswith('.xacro'):
        return xacro.process_file(path, mappings=mappings or {}).toprettyxml(indent='  ')
    if path.endswith('.urdf'):
        with open(path, 'r', encoding='utf-8') as f:
            return f.read()
    raise ValueError(f'Unsupported description file type: {path}')


def generate_gui_robot_description(context: LaunchContext, gui_description_package, gui_description_file):
    gui_description_package_str = context.perform_substitution(gui_description_package)
    gui_description_file_str = context.perform_substitution(gui_description_file)
    gui_path = resolve_description_path(gui_description_package_str, gui_description_file_str)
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
    control_description_package_str = context.perform_substitution(control_description_package)
    control_description_file_str = context.perform_substitution(control_description_file)
    arm_type_str = context.perform_substitution(arm_type)
    use_fake_hardware_str = context.perform_substitution(use_fake_hardware)
    right_can_interface_str = context.perform_substitution(right_can_interface)
    left_can_interface_str = context.perform_substitution(left_can_interface)

    control_path = resolve_description_path(control_description_package_str, control_description_file_str)
    return render_description_file(
        control_path,
        mappings={
            'arm_type': arm_type_str,
            'bimanual': 'true',
            'use_fake_hardware': use_fake_hardware_str,
            'ros2_control': 'true',
            'right_can_interface': right_can_interface_str,
            'left_can_interface': left_can_interface_str,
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
    arm_prefix,
):
    namespace = namespace_from_context(context, arm_prefix)

    gui_robot_description = generate_gui_robot_description(context, gui_description_package, gui_description_file)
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
    if namespace:
        controllers_file_str = controllers_file_str.replace(
            'openarm_v10_bimanual_controllers.yaml',
            'openarm_v10_bimanual_controllers_namespaced.yaml',
        )

    robot_state_pub_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        namespace=namespace,
        parameters=[{'robot_description': gui_robot_description}],
    )

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        output='both',
        namespace=namespace,
        parameters=[{'robot_description': control_robot_description}, controllers_file_str],
    )

    return [robot_state_pub_node, control_node]


def controller_spawner(context: LaunchContext, robot_controller, arm_prefix):
    namespace = namespace_from_context(context, arm_prefix)
    controller_manager_ref = f'/{namespace}/controller_manager' if namespace else '/controller_manager'
    robot_controller_str = context.perform_substitution(robot_controller)

    if robot_controller_str == 'forward_position_controller':
        robot_controller_left = 'left_forward_position_controller'
        robot_controller_right = 'right_forward_position_controller'
    elif robot_controller_str == 'joint_trajectory_controller':
        robot_controller_left = 'left_joint_trajectory_controller'
        robot_controller_right = 'right_joint_trajectory_controller'
    else:
        raise ValueError(f'Unknown robot_controller: {robot_controller_str}')

    return [
        Node(
            package='controller_manager',
            executable='spawner',
            namespace=namespace,
            arguments=[robot_controller_left, robot_controller_right, '-c', controller_manager_ref],
        )
    ]


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument('gui_description_package', default_value='openarm_half_tesollo_description'),
        DeclareLaunchArgument('gui_description_file', default_value='openarm_half_tesollo_gui.urdf'),
        DeclareLaunchArgument('control_description_package', default_value='openarm_description'),
        DeclareLaunchArgument('control_description_file', default_value='v10.urdf.xacro'),
        DeclareLaunchArgument('arm_type', default_value='v10'),
        DeclareLaunchArgument('use_fake_hardware', default_value='false'),
        DeclareLaunchArgument(
            'robot_controller',
            default_value='joint_trajectory_controller',
            choices=['forward_position_controller', 'joint_trajectory_controller'],
        ),
        DeclareLaunchArgument('runtime_config_package', default_value='openarm_bringup'),
        DeclareLaunchArgument('controllers_file', default_value='openarm_v10_bimanual_controllers.yaml'),
        DeclareLaunchArgument('arm_prefix', default_value=''),
        DeclareLaunchArgument('right_can_interface', default_value='can0'),
        DeclareLaunchArgument('left_can_interface', default_value='can1'),
        DeclareLaunchArgument('rviz_config_package', default_value='openarm_half_tesollo_description'),
        DeclareLaunchArgument('rviz_config_file', default_value='bimanual.rviz'),
    ]

    gui_description_package = LaunchConfiguration('gui_description_package')
    gui_description_file = LaunchConfiguration('gui_description_file')
    control_description_package = LaunchConfiguration('control_description_package')
    control_description_file = LaunchConfiguration('control_description_file')
    arm_type = LaunchConfiguration('arm_type')
    use_fake_hardware = LaunchConfiguration('use_fake_hardware')
    robot_controller = LaunchConfiguration('robot_controller')
    runtime_config_package = LaunchConfiguration('runtime_config_package')
    controllers_file = LaunchConfiguration('controllers_file')
    right_can_interface = LaunchConfiguration('right_can_interface')
    left_can_interface = LaunchConfiguration('left_can_interface')
    arm_prefix = LaunchConfiguration('arm_prefix')
    rviz_config_package = LaunchConfiguration('rviz_config_package')
    rviz_config_file = LaunchConfiguration('rviz_config_file')

    controllers_file_path = PathJoinSubstitution(
        [FindPackageShare(runtime_config_package), 'config', 'v10_controllers', controllers_file]
    )
    rviz_config_path = PathJoinSubstitution([FindPackageShare(rviz_config_package), 'rviz', rviz_config_file])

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
            arm_prefix,
        ],
    )

    rviz_node = Node(package='rviz2', executable='rviz2', name='rviz2', output='log', arguments=['-d', rviz_config_path])

    joint_state_broadcaster_spawner = OpaqueFunction(
        function=lambda context: [
            Node(
                package='controller_manager',
                executable='spawner',
                namespace=namespace_from_context(context, arm_prefix),
                arguments=[
                    'joint_state_broadcaster',
                    '--controller-manager',
                    f"/{namespace_from_context(context, arm_prefix)}/controller_manager"
                    if namespace_from_context(context, arm_prefix)
                    else '/controller_manager',
                ],
            )
        ]
    )

    controller_spawner_func = OpaqueFunction(function=controller_spawner, args=[robot_controller, arm_prefix])

    gripper_controller_spawner = OpaqueFunction(
        function=lambda context: [
            Node(
                package='controller_manager',
                executable='spawner',
                namespace=namespace_from_context(context, arm_prefix),
                arguments=[
                    'left_gripper_controller',
                    '-c',
                    f"/{namespace_from_context(context, arm_prefix)}/controller_manager"
                    if namespace_from_context(context, arm_prefix)
                    else '/controller_manager',
                ],
            )
        ]
    )

    delayed_joint_state_broadcaster = TimerAction(period=1.0, actions=[joint_state_broadcaster_spawner])
    delayed_robot_controller = TimerAction(period=1.0, actions=[controller_spawner_func])
    delayed_gripper_controller = TimerAction(period=1.0, actions=[gripper_controller_spawner])

    return LaunchDescription(
        declared_arguments
        + [
            robot_nodes_spawner_func,
            rviz_node,
            delayed_joint_state_broadcaster,
            delayed_robot_controller,
            delayed_gripper_controller,
        ]
    )
