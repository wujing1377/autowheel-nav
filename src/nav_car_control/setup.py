from setuptools import setup

package_name = 'nav_car_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'dc_motor = nav_car_control.dc_motor:main',
            'real_base = nav_car_control.real_base:main',
            'xbox_gamepad = nav_car_control.xbox_gamepad:main',
            'open_loop_odometry = nav_car_control.open_loop_odometry:main',
            'drive_calibrator = nav_car_control.drive_calibrator:main',
            'nav2_initializer = nav_car_control.nav2_initializer:main',
            'web_navigation = nav_car_control.web_navigation:main',
        ],
    },
)
