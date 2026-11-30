import math
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

QUIET = ['--ros-args', '--log-level', 'warn']


def _build_nodes(context, *args, **kwargs):
    bringup_dir = Path(get_package_share_directory('autowheel_bringup'))
    repo_root = Path(LaunchConfiguration('repo_root').perform(context))
    sensors_cfg = yaml.safe_load((bringup_dir / 'config' / 'real_sensors.yaml').read_text())
    ext = sensors_cfg['extrinsics']
    crop = sensors_cfg['lidar_self_crop']

    map_dir = LaunchConfiguration('map_dir').perform(context).strip()
    map_pcd = LaunchConfiguration('map_pcd').perform(context).strip()
    grid_yaml = LaunchConfiguration('grid_yaml').perform(context).strip()
    if map_dir:
        if not map_pcd:
            map_pcd = str(Path(map_dir) / 'map.pcd')
        if not grid_yaml:
            grid_yaml = str(Path(map_dir) / 'map.yaml')

    spawn_x = float(LaunchConfiguration('spawn_x').perform(context))
    spawn_y = float(LaunchConfiguration('spawn_y').perform(context))
    spawn_z = float(LaunchConfiguration('spawn_z').perform(context))
    spawn_yaw = float(LaunchConfiguration('spawn_yaw').perform(context))
    nav_params = LaunchConfiguration('nav_params_file').perform(context)
    web_port = LaunchConfiguration('web_port').perform(context)
    bridge_port = int(LaunchConfiguration('bridge_port').perform(context))

    kinematic_sim = Node(
        package='autowheel_kinematic_sim',
        executable='kinematic_sim_node',
        name='kinematic_sim',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'map_pcd': map_pcd,
            'spawn_x': spawn_x,
            'spawn_y': spawn_y,
            'spawn_z': spawn_z,
            'spawn_yaw': spawn_yaw,
            'lidar_16_xyz': [float(v) for v in ext['lidar_16_link']['xyz']],
            'lidar_16_rpy': [float(v) for v in ext['lidar_16_link']['rpy']],
            'scan_left_xyz': [float(v) for v in ext['scan_left_link']['xyz']],
            'scan_left_rpy': [float(v) for v in ext['scan_left_link']['rpy']],
            'scan_right_xyz': [float(v) for v in ext['scan_right_link']['xyz']],
            'scan_right_rpy': [float(v) for v in ext['scan_right_link']['rpy']],
            'imu_xyz': [float(v) for v in ext['imu_link']['xyz']],
            'imu_rpy': [float(v) for v in ext['imu_link']['rpy']],
            'self_crop_min': [float(v) for v in crop['min_xyz']],
            'self_crop_max': [float(v) for v in crop['max_xyz']],
        }],
    )

    pointcloud_filter = Node(
        package='autowheel_perception',
        executable='pointcloud_filter',
        output='screen',
        arguments=QUIET,
        parameters=[
            str(bringup_dir / 'config' / 'perception.yaml'),
            {'use_sim_time': False},
        ],
    )

    slice_scan = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='lidar16_slice',
        output='screen',
        arguments=QUIET,
        parameters=[{
            'use_sim_time': False,
            'target_frame': 'base_link',
            'transform_tolerance': 0.3,
            'min_height': -0.35,
            'max_height': 1.30,
            'angle_min': -math.pi,
            'angle_max': math.pi,
            'angle_increment': 0.00872665,
            'scan_time': 0.1,
            'range_min': 0.28,
            'range_max': 5.0,
            'use_inf': True,
            'inf_epsilon': 1.0,
        }],
        remappings=[
            ('cloud_in', '/lidar_16/obstacle_points'),
            ('scan', '/scan_nav'),
        ],
    )

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        arguments=QUIET,
        parameters=[{
            'use_sim_time': False,
            'yaml_filename': grid_yaml,
        }],
    )

    map_lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        arguments=QUIET,
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': ['map_server'],
            'bond_timeout': 0.0,
        }],
    )

    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(bringup_dir / 'launch' / 'navigation.launch.py')),
        launch_arguments={
            'use_sim_time': 'false',
            'autostart': 'false',
            'params_file': nav_params,
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_nav')),
    )

    nav_initializer = Node(
        package='autowheel_control',
        executable='nav2_initializer',
        output='screen',
        parameters=[{'use_sim_time': False}],
        condition=IfCondition(LaunchConfiguration('use_nav')),
    )

    web_navigation = Node(
        package='autowheel_control',
        executable='web_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'require_navigation_ready': True,
            'require_known_goal': False,
        }],
        condition=IfCondition(LaunchConfiguration('use_nav')),
    )

    rosbridge = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        parameters=[{'use_sim_time': False, 'address': '0.0.0.0', 'port': bridge_port}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_web')),
    )

    map_label = Path(map_dir).name if map_dir else Path(map_pcd).stem
    web_server = ExecuteProcess(
        cmd=[
            'python3',
            str(repo_root / 'scripts' / 'web_server.py'),
            '--bind', '0.0.0.0',
            '--port', web_port,
            '--kinematic-sim',
            '--bridge-port', str(bridge_port),
            '--map-label', map_label,
        ],
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_web')),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', str(bringup_dir / 'rviz' / 'nav.rviz'), *QUIET],
        parameters=[{'use_sim_time': False}],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    return [
        kinematic_sim,
        pointcloud_filter,
        slice_scan,
        map_server,
        map_lifecycle,
        nav,
        nav_initializer,
        web_navigation,
        rosbridge,
        web_server,
        rviz,
    ]


def generate_launch_description():
    bringup_dir = get_package_share_directory('autowheel_bringup')
    default_repo = os.getcwd()
    return LaunchDescription([
        DeclareLaunchArgument('repo_root', default_value=default_repo),
        DeclareLaunchArgument('map_dir', default_value=os.path.join(default_repo, 'maps', 'real_a2c181')),
        DeclareLaunchArgument('map_pcd', default_value=''),
        DeclareLaunchArgument('grid_yaml', default_value=''),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_z', default_value='0.0'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        DeclareLaunchArgument('use_nav', default_value='true'),
        DeclareLaunchArgument('use_web', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('web_port', default_value='8080'),
        DeclareLaunchArgument('bridge_port', default_value='9091'),
        DeclareLaunchArgument(
            'nav_params_file',
            default_value=os.path.join(bringup_dir, 'config', 'nav2_params.yaml'),
        ),
        OpaqueFunction(function=_build_nodes),
    ])
