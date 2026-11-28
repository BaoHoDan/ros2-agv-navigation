"""Bước 7 - Nav2 (planner, controller RPP, behavior, bt_navigator, velocity_smoother) + nav_mode_gate cho Pi 4.

    ros2 launch agv_navigation navigation.launch.py                       # L2: 0.10 m/s, quay <= 0.40 rad/s
    ros2 launch agv_navigation navigation.launch.py speed:=0.20 w_max:=0.75   # L3 (nghiệm thu)
(thường dùng bringup.launch.py = localization + navigation)

Lệnh vận tốc KHÔNG bao giờ ra /cmd_vel (trên xe /cmd_vel là Float32MultiArray [id, wL, wR] của uart_node):
controller_server + behavior_server -> /nav2/cmd_vel_nav -> velocity_smoother -> /nav2/cmd_vel (Twist)
-> robot_main_controller mode 0x07 (chỉ khi nav_mode_gate giữ robot_mode = 7, tức là đang có goal).
Bỏ smoother_server và waypoint_follower (demo không dùng) cho nhẹ CPU.
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

RAW_CMD = '/nav2/cmd_vel_nav'


def _truthy(s):
    return str(s).strip().lower() in ('1', 'true', 'yes', 'on')


def launch_setup(context):
    params = LaunchConfiguration('nav2_params').perform(context)
    overrides = LaunchConfiguration('nav2_overrides').perform(context).strip()   # v1.4: lớp tham số chồng (khám phá)
    files = [params] + ([overrides] if overrides else [])
    bt_xml = LaunchConfiguration('bt_xml').perform(context)
    nav_cmd = LaunchConfiguration('cmd_vel_topic').perform(context)
    use_sim = _truthy(LaunchConfiguration('use_sim_time').perform(context))
    autostart = _truthy(LaunchConfiguration('autostart').perform(context))
    speed = min(max(float(LaunchConfiguration('speed').perform(context)), 0.05), 0.30)   # trần 0.30 m/s (giáo án)
    w_max = min(max(float(LaunchConfiguration('w_max').perform(context)), 0.20), 0.75)   # trần 0.75 rad/s (w_max)
    common = {'use_sim_time': use_sim}
    ctrl_over = {'FollowPath.desired_linear_vel': speed,
                 'FollowPath.regulated_linear_scaling_min_speed': round(min(0.10, speed * 0.5), 3),
                 'FollowPath.rotate_to_heading_angular_vel': round(min(0.45, w_max), 3)}
    smooth_over = {'max_velocity': [round(min(0.30, speed + 0.05), 3), 0.0, w_max],
                   'min_velocity': [-0.10, 0.0, -w_max]}
    behav_over = {'max_rotational_vel': round(min(0.6, w_max), 3)}
    lifecycle_nodes = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'velocity_smoother']
    # v1.2: nav_mode_gate bản C++ (agv_nav_cpp) - cùng tên node / topic / tham số, nhẹ CPU hơn bản Python.
    # Terminal mở TRƯỚC khi cài gói chưa thấy agv_nav_cpp: thay vì làm cả launch sập, dùng tạm bản Python (cùng hành vi).
    try:
        get_package_share_directory('agv_nav_cpp')
        gate_pkg, gate_msg = 'agv_nav_cpp', []
    except PackageNotFoundError:
        gate_pkg = 'agv_navigation'
        gate_msg = [LogInfo(msg='CẢNH BÁO: không thấy gói agv_nav_cpp (terminal chưa source lại sau khi cài?) -> dùng '
                                'nav_mode_gate bản Python. Sửa: source ~/auto_nav_ws/install/setup.bash')]
    gate_params = {'match_check': _truthy(LaunchConfiguration('gate_match_check').perform(context))}
    hint = LaunchConfiguration('gate_reset_hint').perform(context).strip()
    if hint:
        gate_params['reset_hint'] = hint
    gate = Node(package=gate_pkg, executable='nav_mode_gate', name='nav_mode_gate', output='screen',
                parameters=[common, gate_params])
    return [
        LogInfo(msg=f'Nav2: tốc độ danh định {speed:.2f} m/s, quay tối đa {w_max:.2f} rad/s, lệnh ra {nav_cmd}'),
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=files + [common, ctrl_over], remappings=[('cmd_vel', RAW_CMD)]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', output='screen',
             parameters=files + [common]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server', output='screen',
             parameters=files + [common, behav_over], remappings=[('cmd_vel', RAW_CMD)]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', output='screen',
             parameters=files + [common, {'default_nav_to_pose_bt_xml': bt_xml}]),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother', name='velocity_smoother',
             output='screen', parameters=files + [common, smooth_over],
             remappings=[('cmd_vel', RAW_CMD), ('cmd_vel_smoothed', nav_cmd)]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
             output='screen',
             parameters=[{'use_sim_time': use_sim, 'autostart': autostart, 'node_names': lifecycle_nodes,
                          'bond_timeout': 4.0}]),
        gate,
    ] + gate_msg


def generate_launch_description():
    share = get_package_share_directory('agv_navigation')
    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        DeclareLaunchArgument('nav2_params', default_value=os.path.join(share, 'config', 'nav2_params_pi4.yaml')),
        DeclareLaunchArgument('bt_xml', default_value=os.path.join(share, 'config', 'bt_nav_to_pose_no_spin.xml')),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/nav2/cmd_vel'),
        DeclareLaunchArgument('speed', default_value='0.10', description='m/s: 0.10 cho L2, 0.20 cho L3'),
        DeclareLaunchArgument('w_max', default_value='0.40', description='rad/s: 0.40 cho L2, 0.75 cho L3'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('nav2_overrides', default_value='',
                              description='file YAML chồng lên nav2_params (explore.launch.py dùng)'),
        DeclareLaunchArgument('gate_match_check', default_value='true',
                              description='nav_mode_gate: kiểm tra laser khớp bản đồ (false khi SLAM)'),
        DeclareLaunchArgument('gate_reset_hint', default_value='', description='nav_mode_gate: cách sửa khi odom reset'),
        OpaqueFunction(function=launch_setup),
    ])
