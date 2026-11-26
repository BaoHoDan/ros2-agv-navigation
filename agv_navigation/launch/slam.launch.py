"""Bước 4 - lập bản đồ bằng slam_toolbox (online_async), cấu hình nhẹ cho Raspberry Pi 4.

    ros2 launch agv_navigation slam.launch.py

Yêu cầu: agv.service (robot_launch.py) đang chạy, IMU calib xong: /scan, /odom/filtered, TF odom->base_link->laser.
Trình tự: đặt xe đúng băng keo A -> chạy launch này -> ngay lập tức: ros2 run agv_navigation save_pose A
-> lái bằng PythonRobotApp (giữ phím W/A/S/D, nhấp ngắn khi quay) đi hết phòng, quay chậm, khép vòng về A
-> tới B: save_pose B -> ros2 run agv_navigation save_map. KHÔNG chạy cùng localization/bringup (AMCL).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('agv_navigation')
    params = LaunchConfiguration('slam_params')
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('slam_params', default_value=os.path.join(share, 'config', 'slam_toolbox_pi4.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        LogInfo(msg='Bước 4: slam_toolbox đang chạy. Xe đang ở băng keo A? -> save_pose A ngay. Lái chậm bằng App, '
                    'quay chậm, khép vòng về A; tới B: save_pose B; xong: save_map'),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox', output='screen',
             parameters=[params, {'use_sim_time': use_sim_time}]),
    ])
