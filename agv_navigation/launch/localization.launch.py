"""Bước 5 - map_server + AMCL + lifecycle_manager (autostart). TẮT slam_toolbox trước khi chạy.

    ros2 launch agv_navigation localization.launch.py                 # bản đồ ~/agv_maps/phong_lab.yaml, khởi động tại A
    ros2 launch agv_navigation localization.launch.py map:=/home/hodanbao/agv_maps/phong_lab.yaml start:=A

Xe phải đặt đúng băng keo A (đúng hướng đầu xe) khi khởi động. Khi AMCL active, launch chạy 'set_pose A':
gửi /initialpose = A (demo_poses.yaml) với σxy 0.15 m, σyaw 10° -> lái chậm ~1 m cho hạt tụ lại.
Lạc vị trí: đưa xe về băng keo A rồi  ros2 run agv_navigation set_pose A   (hoặc set_pose global).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from agv_navigation.common import MAP_DIR, POSES_FILE, load_poses


def _truthy(s):
    return str(s).strip().lower() in ('1', 'true', 'yes', 'on')


def launch_setup(context):
    map_yaml = os.path.expanduser(LaunchConfiguration('map').perform(context))
    poses_file = os.path.expanduser(LaunchConfiguration('poses').perform(context))
    start = LaunchConfiguration('start').perform(context)
    params = LaunchConfiguration('amcl_params').perform(context)
    use_sim = _truthy(LaunchConfiguration('use_sim_time').perform(context))
    autostart = _truthy(LaunchConfiguration('autostart').perform(context))
    actions = []
    if not os.path.isfile(map_yaml):
        actions.append(LogInfo(msg=f'LỖI: không thấy bản đồ {map_yaml} (Bước 4: ros2 run agv_navigation save_map)'))

    amcl_over = {'use_sim_time': use_sim}
    pose = load_poses(poses_file).get(start)
    if pose:
        amcl_over.update({'set_initial_pose': True, 'initial_pose.x': pose['x'], 'initial_pose.y': pose['y'],
                          'initial_pose.z': 0.0, 'initial_pose.yaw': pose['yaw']})
        actions.append(LogInfo(msg=f"AMCL khởi động tại {start}: x={pose['x']:.3f}, y={pose['y']:.3f}, "
                                   f"yaw={pose['yaw']:.3f} rad - xe phải đứng đúng băng keo {start}"))
    else:
        actions.append(LogInfo(msg=f'CẢNH BÁO: không có điểm {start} trong {poses_file}: đặt vị trí bằng '
                                   f'"2D Pose Estimate" trên RViz2'))

    actions += [
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[params, {'yaml_filename': map_yaml, 'use_sim_time': use_sim}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[params, amcl_over]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_localization',
             output='screen',
             parameters=[{'use_sim_time': use_sim, 'autostart': autostart, 'node_names': ['map_server', 'amcl'],
                          'bond_timeout': 4.0}]),
    ]
    if pose:
        # đặt lại vị trí có độ phân tán (set_initial_pose của AMCL Humble cho hiệp phương sai = 0)
        actions.append(Node(package='agv_navigation', executable='set_pose', name='set_pose_start', output='screen',
                            arguments=[start], parameters=[{'file': poses_file, 'use_sim_time': use_sim}]))
    return actions


def generate_launch_description():
    share = get_package_share_directory('agv_navigation')
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(MAP_DIR, 'phong_lab.yaml')),
        DeclareLaunchArgument('poses', default_value=POSES_FILE),
        DeclareLaunchArgument('start', default_value='A'),
        DeclareLaunchArgument('amcl_params', default_value=os.path.join(share, 'config', 'amcl_pi4.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        LogInfo(msg='Bước 5: nhớ TẮT slam_toolbox (nếu không, 2 node cùng phát map->odom)'),
        OpaqueFunction(function=launch_setup),
    ])
