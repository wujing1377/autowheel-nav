from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from pathlib import Path
import os


def generate_launch_description():
    root = Path(__file__).resolve().parent.parent
    bringup = root / 'src/nav_car_bringup/config'
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
            Path(get_package_share_directory('nav_car_gazebo')) / 'launch/sim.launch.py')),
            launch_arguments={'gazebo_gui': 'false',
                              'calibration': os.environ.get('NAV_CAR_TEST_CALIBRATION', str(root / 'calibration/drive.json'))}.items()),
        Node(package='nav_car_localization', executable='core_ekf_node',
             parameters=[str(bringup / 'core_ekf.yaml'), str(bringup / 'core_ekf_sim.yaml'),
                         {'use_sim_time': True, 'sources.gnss': True, 'sources.open_loop': True}],
             remappings=[('/ndt/pose_with_covariance', '/test/reference_initial_pose')],
             output='screen'),
        Node(package='nav_car_control', executable='open_loop_odometry',
             parameters=[{'use_sim_time': True,
                          'calibration_file': os.environ.get('NAV_CAR_TEST_CALIBRATION', str(root / 'calibration/drive.json'))}],
             output='screen'),
    ])
