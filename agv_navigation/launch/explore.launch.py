"""Khám phá môi trường MỚI (v1.4): slam_toolbox vẽ bản đồ từ đầu + Nav2 + nav_mode_gate. Không cần bản đồ hay điểm mốc.

    ros2 launch agv_navigation explore.launch.py                      # 0.10 m/s (mặc định cho môi trường lạ)
    ros2 launch agv_navigation explore.launch.py speed:=0.15 w_max:=0.50
Rồi ở terminal khác:   ros2 run agv_nav_cpp explorer     -> xe tự đi quét, xong quay về chỗ xuất phát, lưu bản đồ.
Laptop Ubuntu (cùng Wi-Fi):   rviz2 -d agv_explore.rviz   -> bản đồ hiện dần khi xe chạy.

Chạy TAY sau khi agv.service calib IMU xong; KHÔNG chạy cùng bringup / localization / slam.launch.py.
Gốc bản đồ (0, 0) = chỗ xe đứng lúc bật launch này.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

RESET_HINT = ('dừng khám phá: Ctrl+C explore.launch.py, chờ agv.service calib xong rồi chạy lại từ đầu '
              '(bản đồ đang vẽ không còn đúng)')


def generate_launch_description():
    share = get_package_share_directory('agv_navigation')
    use_sim_time = LaunchConfiguration('use_sim_time')
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'navigation.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'speed': LaunchConfiguration('speed'),
            'w_max': LaunchConfiguration('w_max'),
            'nav2_overrides': os.path.join(share, 'config', 'nav2_explore_overrides.yaml'),
            'gate_match_check': 'false',          # bản đồ đang lớn dần: tỉ lệ laser khớp bản đồ không có nghĩa
            'gate_reset_hint': RESET_HINT,
        }.items())
    return LaunchDescription([
        DeclareLaunchArgument('slam_params', default_value=os.path.join(share, 'config', 'slam_toolbox_pi4.yaml')),
        DeclareLaunchArgument('speed', default_value='0.10'),
        DeclareLaunchArgument('w_max', default_value='0.40'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        LogInfo(msg='KHÁM PHÁ: slam_toolbox vẽ bản đồ mới (gốc = chỗ xe đang đứng) + Nav2. Chờ "Managed nodes are '
                    'active" rồi chạy:  ros2 run agv_nav_cpp explorer'),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox', output='screen',
             parameters=[LaunchConfiguration('slam_params'), {'use_sim_time': use_sim_time}]),
        TimerAction(period=4.0, actions=[nav]),    # để slam_toolbox phát map->odom và /map trước khi Nav2 dựng costmap
    ])
