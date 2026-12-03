import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

QUIET = ['--ros-args', '--log-level', 'warn']


def generate_launch_description():
    bringup_dir = get_package_share_directory('autowheel_bringup')
    gazebo_dir = get_package_share_directory('autowheel_gazebo')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    use_nav = LaunchConfiguration('use_nav')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_perception = LaunchConfiguration('use_perception')
    use_map_server = LaunchConfiguration('use_map_server')
    mode = LaunchConfiguration('mode')
    calibration = LaunchConfiguration('calibration')
    autosave_interval = LaunchConfiguration('autosave_interval')
    wait_for_initial_pose = LaunchConfiguration('wait_for_initial_pose')
    use_odometry = LaunchConfiguration('use_odometry')
    world = LaunchConfiguration('world')
    gazebo_gui = LaunchConfiguration('gazebo_gui')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_z = LaunchConfiguration('spawn_z')
    spawn_yaw = LaunchConfiguration('spawn_yaw')
    map_path = LaunchConfiguration('map_path')
    grid_path = LaunchConfiguration('grid_path')
    grid_yaml = LaunchConfiguration('grid_yaml')

    localization_mode = LaunchConfiguration('localization_mode')
    mock_localization_rate = LaunchConfiguration('mock_localization_rate')
    sensor_profile = LaunchConfiguration('sensor_profile')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_dir, 'launch', 'sim.launch.py')),
        condition=IfCondition(LaunchConfiguration('start_sim')),
        launch_arguments={
            'world': world,
            'calibration': calibration,
            'gazebo_gui': gazebo_gui,
            'sensor_profile': sensor_profile,
            'spawn_x': spawn_x,
            'spawn_y': spawn_y,
            'spawn_z': spawn_z,
            'spawn_yaw': spawn_yaw,
        }.items(),
    )
    ekf_open_loop = LaunchConfiguration('ekf_open_loop')
    ekf = Node(
        package='autowheel_localization',
        executable='core_ekf_node',
        name='core_ekf',
        output='screen',
        arguments=QUIET,
        parameters=[
            os.path.join(bringup_dir, 'config', 'core_ekf.yaml'),
            LaunchConfiguration('ekf_config'),
            {
                'use_sim_time': use_sim_time,
                'sources.imu': LaunchConfiguration('ekf_imu'),
                'sources.ndt': LaunchConfiguration('ekf_ndt'),
                'sources.gnss': LaunchConfiguration('ekf_gnss'),
                'sources.open_loop': PythonExpression(["'false' if '", mode, "' == 'calibration' else '", ekf_open_loop, "'"]),
            },
        ],
        condition=IfCondition(PythonExpression([
            "'", localization_mode, "' == 'ndt' and '", use_odometry, "' == 'true'"])),
    )
    open_loop = Node(
        package='autowheel_control',
        executable='open_loop_odometry',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'calibration_file': calibration}],
        condition=IfCondition(PythonExpression([
            "'", localization_mode, "' == 'ndt' and '", mode, "' != 'calibration' and '", ekf_open_loop, "' == 'true'"])),
    )
    pointcloud_filter = Node(
        package='autowheel_perception',
        executable='pointcloud_filter',
        condition=IfCondition(use_perception),
        output='screen',
        arguments=QUIET,
        remappings=[('/lidar_16/points', LaunchConfiguration('pointcloud_input'))],
        parameters=[
            os.path.join(bringup_dir, 'config', 'perception.yaml'),
            {
                'use_sim_time': use_sim_time,
            },
        ],
    )
    ndt = Node(
        package='autowheel_ndt',
        executable='ndt_node',
        output='screen',
        condition=IfCondition(PythonExpression(["'", localization_mode, "' == 'ndt'"])),
        parameters=[os.path.join(bringup_dir, 'config', 'core_ndt.yaml'), {
            'use_sim_time': use_sim_time,
            'mode': mode,
            'map_path': map_path,
            'grid_path': grid_path,
            'publish_grid': PythonExpression(["'true' if '", mode, "' == 'mapping' else 'false'"]),
            'grid.min_obstacle_height': LaunchConfiguration('grid_min_obstacle_height'),
            'grid.max_obstacle_height': LaunchConfiguration('grid_max_obstacle_height'),
            'map_voxel': 0.15,
            'source_voxel_size': PythonExpression(["'0.35' if '", mode, "' == 'localization' else '0.20'"]),
            'max_source_points': PythonExpression(["'1500' if '", mode, "' == 'localization' else '0'"]),
            'ndt_resolution': PythonExpression(["'2.0' if '", mode, "' == 'localization' else '1.0'"]),
            'keyframe_distance': PythonExpression(["'0.60' if '", mode, "' == 'calibration' else '1.0'"]),
            'keyframe_angle': PythonExpression(["'0.25' if '", mode, "' == 'calibration' else '0.35'"]),
            'target_update_distance': PythonExpression(["'10.0' if '", mode, "' == 'localization' else '2.0'"]),
            'autosave_interval': autosave_interval,
            'wait_for_initial_pose': wait_for_initial_pose,
            'use_odometry': use_odometry,
            'publish_map_tf': PythonExpression(["'false' if '", use_odometry, "' == 'true' else 'true'"]),
            'use_ekf_prediction': PythonExpression([
                "'true' if '", mode, "' in ('localization', 'mapping') and '", use_odometry, "' == 'true' else 'false'"]),
        }],
        remappings=[('/lidar_16/points', '/lidar_16/filtered_points')],
    )
    mock_localization = Node(
        package='autowheel_control',
        executable='gz_mock_localization',
        name='gz_mock_localization',
        output='screen',
        condition=IfCondition(PythonExpression(["'", localization_mode, "' == 'mock_gt'"])),
        parameters=[{
            'use_sim_time': use_sim_time,
            'rate_hz': ParameterValue(mock_localization_rate, value_type=float),
            'origin_x': ParameterValue(spawn_x, value_type=float),
            'origin_y': ParameterValue(spawn_y, value_type=float),
            'origin_z': ParameterValue(spawn_z, value_type=float),
            'origin_yaw': ParameterValue(spawn_yaw, value_type=float),
        }],
    )
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        arguments=QUIET,
        parameters=[{
            'use_sim_time': use_sim_time,
            'yaml_filename': grid_yaml,
        }],
    )
    map_lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        condition=IfCondition(LaunchConfiguration('manage_saved_map')),
        output='screen',
        arguments=QUIET,
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': ['map_server'],
        }],
    )
    saved_map = GroupAction(
        actions=[map_server, map_lifecycle],
        condition=IfCondition(use_map_server),
    )
    slice_scan = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='lidar16_slice',
        output='screen',
        arguments=QUIET,
        parameters=[{
            'use_sim_time': use_sim_time,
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
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_dir, 'launch', 'navigation.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'autostart': 'false',
            'params_file': LaunchConfiguration('nav_params_file'),
        }.items(),
        condition=IfCondition(use_nav),
    )
    nav_initializer = Node(
        package='autowheel_control',
        executable='nav2_initializer',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_nav),
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config, *QUIET],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz),
    )

    default_rviz = 'debug.rviz' if os.environ.get('AUTOWHEEL_RVIZ_DEBUG') == '1' else 'nav.rviz'
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_rviz', default_value='true' if os.environ.get('AUTOWHEEL_RVIZ_DEBUG') == '1' else 'false'),
        DeclareLaunchArgument(
            'rviz_config', default_value=os.path.join(bringup_dir, 'rviz', default_rviz)),
        DeclareLaunchArgument('use_nav', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('start_sim', default_value='true'),
        DeclareLaunchArgument('use_perception', default_value='true'),
        DeclareLaunchArgument('pointcloud_input', default_value='/lidar_16/points'),
        DeclareLaunchArgument('nav_params_file', default_value=os.path.join(bringup_dir, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('grid_min_obstacle_height', default_value='0.15'),
        DeclareLaunchArgument('grid_max_obstacle_height', default_value='1.40'),
        DeclareLaunchArgument('use_map_server', default_value='true'),
        DeclareLaunchArgument('manage_saved_map', default_value='true'),
        DeclareLaunchArgument('mode', default_value='mapping'),
        DeclareLaunchArgument('localization_mode', default_value='ndt'),
        DeclareLaunchArgument('mock_localization_rate', default_value='10.0'),
        DeclareLaunchArgument('calibration', default_value=''),
        DeclareLaunchArgument('autosave_interval', default_value='5.0'),
        DeclareLaunchArgument('wait_for_initial_pose', default_value='true'),
        DeclareLaunchArgument('use_odometry', default_value='true'),
        DeclareLaunchArgument('ekf_config', default_value=os.path.join(bringup_dir, 'config', 'core_ekf_sim.yaml')),
        DeclareLaunchArgument('ekf_imu', default_value='true'),
        DeclareLaunchArgument('ekf_ndt', default_value='true'),
        DeclareLaunchArgument('ekf_gnss', default_value='false'),
        DeclareLaunchArgument('ekf_open_loop', default_value=PythonExpression([
            "'true' if '", mode, "' != 'calibration' and '", calibration, "' != '' else 'false'"])),
        open_loop,
        DeclareLaunchArgument('world', default_value='campus.sdf'),
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        DeclareLaunchArgument('sensor_profile', default_value='full'),
        DeclareLaunchArgument('spawn_x', default_value='24.0'),
        DeclareLaunchArgument('spawn_y', default_value='6.0'),
        DeclareLaunchArgument('spawn_z', default_value='0.0'),
        DeclareLaunchArgument('spawn_yaw', default_value='1.5708'),
        DeclareLaunchArgument('map_path', default_value='/workspace/maps/campus.pcd'),
        DeclareLaunchArgument('grid_path', default_value='/workspace/maps/campus'),
        DeclareLaunchArgument('grid_yaml', default_value='/workspace/maps/campus.yaml'),
        sim,
        ekf,
        pointcloud_filter,
        ndt,
        mock_localization,
        saved_map,
        slice_scan,
        nav,
        nav_initializer,
        rviz,
        *[RegisterEventHandler(OnProcessExit(
            target_action=action,
            on_exit=[Shutdown(reason='Core localization/perception node exited')],
        )) for action in (ekf, pointcloud_filter, ndt, mock_localization)],
    ])
