from pathlib import Path
import sys

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, Shutdown
from launch.conditions import IfCondition, LaunchConfigurationNotEquals
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    root = Path(__file__).resolve().parents[1]
    config = yaml.safe_load((root / 'src/autowheel_bringup/config/real_sensors.yaml').read_text())
    sensor = ExecuteProcess(cmd=[sys.executable, str(root / 'scripts/real_sensors_node.py'),
                                 '--ros-args', '-p', 'use_sim_time:=false'], output='screen')
    self_filter = ExecuteProcess(cmd=[sys.executable, str(root / 'scripts/lidar_self_filter.py'),
                                      '--ros-args', '-p', 'use_sim_time:=false'], output='screen')
    ports = {key: LaunchConfiguration(key + '_device') for key in ('n10', 'n10_right', 'imu', 'gnss')}
    c16_enabled = IfCondition(LaunchConfiguration('c16_enabled'))
    first_n10 = IfCondition(LaunchConfiguration('n10_enabled'))
    second_n10 = LaunchConfigurationNotEquals('n10_right_device', '')
    gnss_enabled = IfCondition(LaunchConfiguration('gnss_enabled'))
    h30_enabled = IfCondition(LaunchConfiguration('h30_enabled'))
    critical_drivers = [
        ExecuteProcess(cmd=['bash', str(root / 'scripts/run_official_lidar.sh'), 'c16'],
                       name='official_c16', output='screen', condition=c16_enabled),
        *[ExecuteProcess(cmd=['bash', str(root / 'scripts/run_official_sensor.sh'), model, ports[key]],
                         name='official_' + model, output='screen', condition=condition)
          for model, key, condition in [('h30', 'imu', h30_enabled), ('g60', 'gnss', gnss_enabled)]],
    ]
    n10_drivers = [
        ExecuteProcess(cmd=['bash', str(root / 'scripts/run_official_lidar.sh'), 'n10', ports[key], side],
                       name='official_' + key, output='screen', condition=condition,
                       respawn=True, respawn_delay=1.0)
        for key, side, condition in [('n10', 'left', first_n10), ('n10_right', 'right', second_n10)]
    ]
    drivers = [*critical_drivers, *n10_drivers]
    nodes = [DeclareLaunchArgument('rviz', default_value='true'),
             DeclareLaunchArgument('web', default_value='true'),
             DeclareLaunchArgument('c16_enabled', default_value='true'),
             DeclareLaunchArgument('n10_enabled', default_value='true'),
             DeclareLaunchArgument('h30_enabled', default_value='true'),
             DeclareLaunchArgument('gnss_enabled', default_value='true'),
             *[DeclareLaunchArgument(key + '_device', default_value='') for key in ports],
             sensor, self_filter, *drivers,
             Node(package='tf2_ros', executable='static_transform_publisher',
                  arguments=['--frame-id', 'base_footprint', '--child-frame-id', 'base_link', '--z', '0.13']),
             ExecuteProcess(cmd=[sys.executable, str(root / 'scripts/sensor_view_node.py'),
                                 '--ros-args', '-p', 'use_sim_time:=false'],
                            condition=IfCondition(LaunchConfiguration('web')), output='screen')]
    for process in [sensor, self_filter, *critical_drivers]:
        nodes.append(RegisterEventHandler(OnProcessExit(target_action=process,
                     on_exit=[Shutdown(reason='Hardware driver or adapter exited')])))
    for frame, transform in config['extrinsics'].items():
        args = ['--frame-id', 'base_link', '--child-frame-id', frame]
        for key, value in zip(['--x', '--y', '--z', '--roll', '--pitch', '--yaw'],
                              transform['xyz'] + transform['rpy']):
            args.extend([key, str(value)])
        nodes.append(Node(package='tf2_ros', executable='static_transform_publisher',
                          name='real_tf_' + frame, arguments=args,
                          condition=second_n10 if frame == 'scan_right_link' else None,
                          parameters=[{'use_sim_time': False}], output='screen'))
    nodes.extend([
        Node(package='rviz2', executable='rviz2', name='real_sensors_rviz',
             arguments=['-d', str(root / 'src/autowheel_bringup/rviz/real_sensors.rviz')],
             parameters=[{'use_sim_time': False}], condition=IfCondition(LaunchConfiguration('rviz'))),
        Node(package='rosbridge_server', executable='rosbridge_websocket',
             parameters=[{'use_sim_time': False, 'address': '127.0.0.1', 'port': 9091}],
             condition=IfCondition(LaunchConfiguration('web')), output='screen'),
        ExecuteProcess(cmd=[sys.executable, str(root / 'scripts/web_server.py'),
                            '--bind', '127.0.0.1', '--port', '8080'],
                       condition=IfCondition(LaunchConfiguration('web')), output='screen')])
    return LaunchDescription(nodes)
