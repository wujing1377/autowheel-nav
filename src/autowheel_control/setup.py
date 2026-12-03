from setuptools import setup

package_name = 'autowheel_control'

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
            'dc_motor = autowheel_control.dc_motor:main',
            'real_base = autowheel_control.real_base:main',
            'xbox_gamepad = autowheel_control.xbox_gamepad:main',
            'open_loop_odometry = autowheel_control.open_loop_odometry:main',
            'drive_calibrator = autowheel_control.drive_calibrator:main',
            'nav2_initializer = autowheel_control.nav2_initializer:main',
            'web_navigation = autowheel_control.web_navigation:main',
            'gz_mock_localization = autowheel_control.gz_mock_localization:main',
        ],
    },
)
