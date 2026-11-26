"""Bước 7-8 - chạy cả định vị (map_server + AMCL tại A) và Nav2 + nav_mode_gate.

    ros2 launch agv_navigation bringup.launch.py                                  # L2: 0.10 m/s
    ros2 launch agv_navigation bringup.launch.py speed:=0.20 w_max:=0.75          # L3
    ros2 launch agv_navigation bringup.launch.py map:=/home/hodanbao/agv_maps/phong_lab.yaml

Chạy TAY sau khi agv.service đã calib xong; không bao giờ đưa vào agv.service. Xe phải đứng đúng băng keo A.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from agv_navigation.common import MAP_DIR, POSES_FILE


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory('agv_navigation'), 'launch')
    loc_args = {k: LaunchConfiguration(k) for k in ('map', 'poses', 'start', 'use_sim_time')}
    nav_args = {k: LaunchConfiguration(k) for k in ('use_sim_time', 'speed', 'w_max')}
    loc = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(launch_dir, 'localization.launch.py')),
                                   launch_arguments=loc_args.items())
    nav = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(launch_dir, 'navigation.launch.py')),
                                   launch_arguments=nav_args.items())
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(MAP_DIR, 'phong_lab.yaml')),
        DeclareLaunchArgument('poses', default_value=POSES_FILE),
        DeclareLaunchArgument('start', default_value='A'),
        DeclareLaunchArgument('speed', default_value='0.10'),
        DeclareLaunchArgument('w_max', default_value='0.40'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        loc,
        TimerAction(period=5.0, actions=[nav]),   # để AMCL có map->odom trước khi Nav2 dựng costmap
    ])
