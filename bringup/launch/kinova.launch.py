from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import yaml


def launch_nodes(context, controller_config):
    controller_config = controller_config.perform(context)
    config = yaml.safe_load(Path(controller_config).read_text())
    profile = config['qontrol_explorer']['ros__parameters']
    mode = LaunchConfiguration('arm_command_mode').perform(context) or profile['arm_command_mode']
    if mode not in ('position', 'velocity'):
        raise ValueError(f'Unknown Kinova arm_command_mode {mode!r}')
    velocity = mode == 'velocity'
    control_parameters = config['controller_manager']['ros__parameters']
    if velocity:
        control_parameters['update_rate'] = 1000
    parameters = [controller_config]
    extra_params = LaunchConfiguration('extra_params').perform(context)
    if extra_params:
        parameters.append(extra_params)

    manager_node = Node(
        package='cartesian_manager',
        executable='cartesian_manager_node',
        name='cartesian_manager',
        output='screen',
        parameters=parameters,
    )

    use_simulation = LaunchConfiguration('use_simulation').perform(context).lower()
    joystick_config_file = LaunchConfiguration('joystick_config_file')

    robot_ip = LaunchConfiguration('robot_ip')

    urdf_cmd = Command(
        [
            PathJoinSubstitution([FindExecutable(name='xacro')]),
            ' ',
            PathJoinSubstitution(
                [FindPackageShare('kortex_description'), 'robots', 'gen3.xacro']
            ),
            ' ',
            'robot_ip:=',
            robot_ip,
            ' ',
            'name:=',
            'arm',
            ' ',
            'arm_command_mode:=',
            mode,
            ' joint_velocity_limits_rad_s:=',
            ','.join(str(limit) for limit in profile['joint_velocity_limits_rad_s']),
            ' qontrol_result_timeout_ms:=',
            str(profile['qontrol_result_timeout_ms']),
            ' cyclic_udp_timeout_ms:=',
            str(profile['cyclic_udp_timeout_ms']),
            ' ',
            'arm:=',
            'gen3',
            ' ',
            'dof:=7',
            ' ',
            'prefix:=',
            '',
            ' ',
            'use_fake_hardware:=',
            use_simulation,
            ' ',
            'fake_sensor_commands:=',
            use_simulation,
            ' ',
            'gripper:=',
            'robotiq_2f_85',
            ' ',
            'use_internal_bus_gripper_comm:=',
            'true',
            ' ',
            'gripper_max_velocity:=',
            '100.0',
            ' ',
            'gripper_max_force:=',
            '100.0',
            ' ',
            'gripper_joint_name:=',
            'robotiq_85_left_knuckle_joint',
            ' ',
            'use_external_cable:=',
            'true',
        ]
    )

    robot_description = {'robot_description': urdf_cmd}

    # Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[robot_description],
        output='screen',
    )

    # --------------------------------------------------------------------------
    # Controllers spawner
    # --------------------------------------------------------------------------
    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        name='controller_manager',
        namespace='/',
        parameters=[robot_description, control_parameters],
        output='both',
    )

    spawner_qontrol = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'qontrol_explorer', '--controller-manager', '/controller_manager',
            '--param-file', controller_config,
            '--controller-ros-args=--ros-args -p qontrol_explorer:arm_command_mode:=' + mode,
        ],
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '-c',
            '/controller_manager',
            '--param-file',
            controller_config,
        ],
        output='screen',
    )

    # Spawner for robotiq_gripper_controller
    gripper_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'gripper_controller', '-c', '/controller_manager', '--param-file', controller_config,
        ],
        output='screen',
    )

    # --------------------------------------------------------------------------
    # Other Nodes
    # --------------------------------------------------------------------------

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        parameters=[{'autorepeat_rate': 50.0}] if velocity else [],
    )

    joystick_mapper_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('joystick_mapper'),
                'launch',
                'joystick_mapper.launch.py',
            ])
        ),
        launch_arguments={
            'config_file': joystick_config_file,
        }.items(),
    )

    # --------------------------------------------------------------------------
    # Event Handlers
    # --------------------------------------------------------------------------
    delayed_spawner_qontrol = TimerAction(
        period=2.0,
        actions=[spawner_qontrol]
    )

    # --------------------------------------------------------------------------
    # Launch Description
    # --------------------------------------------------------------------------

    return [
        robot_state_publisher_node,
        ros2_control_node,
        joint_state_broadcaster_spawner,
        delayed_spawner_qontrol,
        gripper_controller_spawner,
        manager_node,
        joy_node,
        joystick_mapper_launch,
    ]


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            'arm_command_mode', default_value='',
            description='Override the Kinova profile (position or velocity).',
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Start RViz2 automatically with this launch file.',
        ),
        DeclareLaunchArgument(
            'use_simulation',
            default_value='false',
            description='Use simulated ros2_control hardware.',
        ),
        DeclareLaunchArgument(
            'joystick_config_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('joystick_mapper'),
                'config',
                'joystick_3d.yaml',
            ]),
            description='Joystick mapper parameter file.',
        ),
        DeclareLaunchArgument(
            'robot_ip',
            default_value='192.168.1.10',
            description='IP address by which the robot can be reached.'
        ),
        DeclareLaunchArgument(
            'extra_params',
            default_value='',
            description='Parameter file layered after kinova_params.yaml for the manager.',
        ),
    ]
    controller_config = PathJoinSubstitution([
        FindPackageShare('cartesian_manager'),
        'config',
        'kinova_params.yaml'
    ])

    return LaunchDescription(declared_arguments + [
        OpaqueFunction(function=launch_nodes, args=[controller_config]),
    ])
