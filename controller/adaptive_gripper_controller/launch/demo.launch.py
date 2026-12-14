import os

import xacro
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    cfg = context.launch_configurations
    gripper_name = cfg.get('gripper', 'changingtek')
    gripper_type = cfg.get('type', 'AG2F90-C').strip()
    hardware = cfg.get('hardware', 'mock_components')
    use_rviz = cfg.get('use_rviz', 'true').lower() == 'true'
    use_sim_time = hardware in ('gz', 'isaac')
    sim_param = {'use_sim_time': use_sim_time}

    gripper_pkg_name = f'{gripper_name}_description'
    try:
        gripper_pkg_path = get_package_share_directory(gripper_pkg_name)
    except PackageNotFoundError:
        print(f"[ERROR] Cannot find package '{gripper_pkg_name}'")
        return []

    gripper_xacro_path = os.path.join(gripper_pkg_path, 'xacro', 'ros2_control', 'gripper.xacro')
    controllers_config_path = os.path.join(
        gripper_pkg_path, 'config', 'ros2_control', 'ros2_controllers.yaml'
    )
    for label, path in (('Gripper xacro', gripper_xacro_path), ('Controllers config', controllers_config_path)):
        if not os.path.exists(path):
            print(f'[ERROR] {label} file not found: {path}')
            return []

    mappings = {'ros2_control_hardware_type': hardware}
    if gripper_type:
        mappings['type'] = gripper_type
    if hardware == 'gz':
        mappings['gazebo'] = 'true'

    try:
        robot_description = xacro.process_file(gripper_xacro_path, mappings=mappings).toxml()
    except Exception as exc:
        print(f'[ERROR] Failed to process gripper xacro file: {exc}')
        return []

    nodes = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                **sim_param,
                'publish_frequency': 100.0,
                'use_tf_static': True,
                'robot_description': robot_description,
            }],
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            output='screen',
            parameters=[controllers_config_path, sim_param],
            remappings=[('/controller_manager/robot_description', '/robot_description')],
        ),
        *[
            Node(
                package='controller_manager',
                executable='spawner',
                output='screen',
                arguments=[ctrl, '--controller-manager', '/controller_manager'],
                parameters=[sim_param],
            )
            for ctrl in ('joint_state_broadcaster', 'hand_controller')
        ],
    ]

    if use_rviz:
        rviz_config = os.path.join(
            get_package_share_directory('adaptive_gripper_controller'), 'config', 'demo.rviz'
        )
        if not os.path.exists(rviz_config):
            print(f'[WARN] RViz config file not found: {rviz_config}, skipping RViz')
        else:
            nodes.append(
                Node(
                    package='rviz2',
                    executable='rviz2',
                    output='log',
                    arguments=['-d', rviz_config],
                    parameters=[sim_param],
                )
            )

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'gripper',
            default_value='changingtek',
            description='Gripper name (changingtek, robotiq, etc.)',
        ),
        DeclareLaunchArgument(
            'type',
            default_value='AG2F90-C',
            description='Gripper type (AG2F90-C, AG2F90-C-Soft, AG2F120S, etc.). Leave empty to omit.',
        ),
        DeclareLaunchArgument(
            'hardware',
            default_value='mock_components',
            description="Hardware type: 'gz', 'isaac', 'mock_components', or 'real'",
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Whether to launch RViz visualization',
        ),
        OpaqueFunction(function=launch_setup),
    ])
