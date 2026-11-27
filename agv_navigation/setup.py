from glob import glob

from setuptools import setup

package_name = 'agv_navigation'

setup(
    name=package_name,
    version='1.3.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hodanbao',
    maintainer_email='hodanbao@todo.todo',
    description='AGV A->B: Bước 3b-8 (kiểm tra LiDAR/odom, slam_toolbox, AMCL, Nav2 + mode 0x07, demo_runner)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'agv_preflight = agv_navigation.agv_preflight:main',
            'scan_selfcheck = agv_navigation.scan_selfcheck:main',
            'lidar_direction_check = agv_navigation.lidar_direction_check:main',
            'odom_check = agv_navigation.odom_check:main',
            'save_map = agv_navigation.save_map:main',
            'save_pose = agv_navigation.save_pose:main',
            'check_localization = agv_navigation.check_localization:main',
            'set_pose = agv_navigation.set_pose:main',
            'nav_mode_gate = agv_navigation.nav_mode_gate:main',
            'nav_pause = agv_navigation.nav_pause:main',
            'test_mode07 = agv_navigation.test_mode07:main',
            'teleop_nav = agv_navigation.teleop_nav:main',
            'rot_min_check = agv_navigation.rot_min_check:main',
            'demo_runner = agv_navigation.demo_runner:main',
            'sysmon = agv_navigation.sysmon:main',
        ],
    },
)
