import json
import os
import platform

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
    Shutdown,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_share = get_package_share_directory('autowheel_description')
    with open(os.path.join(desc_share, 'models', 'wheelchair', 'dimensions.json'), encoding='utf-8') as stream:
        dimensions = json.load(stream)
    gazebo_share = get_package_share_directory('autowheel_gazebo')
    xacro_path = os.path.join(desc_share, 'urdf', 'autowheel.urdf.xacro')
    world_name = LaunchConfiguration('world')
    world_path = PathJoinSubstitution([gazebo_share, 'worlds', world_name])
    calibration = LaunchConfiguration('calibration')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_z = LaunchConfiguration('spawn_z')
    spawn_yaw = LaunchConfiguration('spawn_yaw')
    gazebo_gui = LaunchConfiguration('gazebo_gui')
    sensor_profile = LaunchConfiguration('sensor_profile')
    gui_config = os.path.join(gazebo_share, 'config', 'gui.config')
    urdf_out = os.environ.get('AUTOWHEEL_URDF_OUTPUT', '/tmp/autowheel.urdf')

    transport = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(desc_share)),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(gazebo_share)),
    ]
    if 'microsoft' in platform.release().lower() and not os.environ.get('GZ_IP'):
        # On WSL use the local interface for Gazebo, its bridge and GUI.
        transport.append(SetEnvironmentVariable('GZ_IP', '127.0.0.1'))

    robot_description = ParameterValue(
        Command(['xacro ', xacro_path, ' sensor_profile:=', sensor_profile]),
        value_type=str,
    )

    rendering = '--headless-rendering ' if os.environ.get('AUTOWHEEL_GZ_HEADLESS') == '1' else ''
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': [f'-r -s -v 2 {rendering}', world_path]}.items(),
    )

    gui = ExecuteProcess(
        cmd=['gz', 'sim', '-g', '--gui-config', gui_config],
        condition=IfCondition(gazebo_gui),
        output='screen',
    )

    render_urdf = ExecuteProcess(
        cmd=['xacro', xacro_path, ['sensor_profile:=', sensor_profile], '-o', urdf_out],
        output='screen',
    )

    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        arguments=['--ros-args', '--log-level', 'warn'],
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-file', urdf_out,
            '-name', 'autowheel',
            '-x', spawn_x,
            '-y', spawn_y,
            '-z', spawn_z,
            '-Y', spawn_yaw,
            '--ros-args', '--log-level', 'warn',
        ],
    )

    # Clock bridge stays on the wall clock so it can publish /clock.
    # gpu_lidar puts the 3D cloud on <topic>/points and a LaserScan on <topic>.
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{
            'config_file': os.path.join(gazebo_share, 'config', 'bridge.yaml'),
            'use_sim_time': False,
        }],
        arguments=['--ros-args', '--log-level', 'warn'],
    )

    mixer = Node(
        package='autowheel_control',
        executable='dc_motor',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'tau_stall': 20.0,
            'v_no_load': 1.95,
            'deadzone_duty': 0.03,
            'wheel_radius': dimensions['rear_wheel_diameter'] / 2000.0,
            'track': dimensions['rear_track'] / 1000.0,
            'v_full': 1.91,
            'yaw_gain': 2.0,
            'min_yaw_duty': 0.05,
            'forward_sign': -1.0,
            'brake_torque': 12.0,
            'gear_damping': 0.8,
            'gear_friction': 1.5,
            'v_droop': 0.08,
            'cmd_timeout': 0.25,
            'publish_rate': 100.0,
            'calibration_file': calibration,
            'coast': os.environ.get('AUTOWHEEL_KINEMATIC', '0') == '1',
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='campus.sdf'),
        DeclareLaunchArgument('calibration', default_value=''),
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        DeclareLaunchArgument('sensor_profile', default_value='full'),
        DeclareLaunchArgument('spawn_x', default_value='24.0'),
        DeclareLaunchArgument('spawn_y', default_value='6.0'),
        DeclareLaunchArgument('spawn_z', default_value='0.0'),
        DeclareLaunchArgument('spawn_yaw', default_value='1.5708'),
        *transport,
        gz,
        render_urdf,
        state_publisher,
        bridge,
        mixer,
        RegisterEventHandler(OnProcessExit(
            target_action=spawn,
            on_exit=lambda event, context: [TimerAction(period=2.0, actions=[gui])]
            if event.returncode == 0 else [],
        )),
        *[RegisterEventHandler(OnProcessExit(
            target_action=action,
            on_exit=[Shutdown(reason='Simulation core process exited')],
        )) for action in (state_publisher, bridge, mixer)],
        TimerAction(period=3.0, actions=[spawn]),
    ])
