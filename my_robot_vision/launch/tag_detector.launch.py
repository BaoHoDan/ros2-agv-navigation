import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('my_robot_vision')
    default_params_file = os.path.join(pkg_share, 'config', 'tag_detector_params.yaml')
    default_video_params_file = os.path.join(pkg_share, 'config', 'tag_video_stream_params.yaml')

    cam_x = LaunchConfiguration('cam_x')
    cam_y = LaunchConfiguration('cam_y')
    cam_z = LaunchConfiguration('cam_z')
    cam_pitch_rad = LaunchConfiguration('cam_pitch_rad')
    enabled_on_start = LaunchConfiguration('enabled_on_start')
    publish_debug_image = LaunchConfiguration('publish_debug_image')
    preview_enable = LaunchConfiguration('preview_enable')      # [v1.4 AGV] ảnh nhỏ nén JPEG cho RViz qua Wi-Fi
    publish_tag_tf = LaunchConfiguration('publish_tag_tf')      # [v1.4 AGV] TF base_link -> tag_<id>
    enable_video_stream = LaunchConfiguration('enable_video_stream')  # [T3B] UDP 5002 video stream

    # 1) Static TF: base_link -> camera_link (REP-103: +X tiến, +Y trái, +Z lên)
    tf_base_to_camera = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_camera_link_tf',
        arguments=[
            '--x', cam_x,
            '--y', cam_y,
            '--z', cam_z,
            '--roll', '0.0',
            '--pitch', cam_pitch_rad,
            '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'camera_link',
        ],
        output='screen',
    )

    # 2) Static TF: camera_link -> camera_optical_frame (REP-103 optical: +X phải, +Y xuống, +Z tiến)
    half_pi = str(-math.pi / 2.0)
    tf_camera_to_optical = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_link_to_optical_tf',
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.0',
            '--roll', half_pi,
            '--pitch', '0.0',
            '--yaw', half_pi,
            '--frame-id', 'camera_link',
            '--child-frame-id', 'camera_optical_frame',
        ],
        output='screen',
    )

    # 3) Node detect AprilTag (C++)
    tag_detector_node = Node(
        package='my_robot_vision',
        executable='tag_detector_node',
        name='tag_detector_node',
        parameters=[
            default_params_file,
            {
                'enabled_on_start': enabled_on_start,
                'publish_debug_image': publish_debug_image,
                'preview_enable': preview_enable,
                'publish_tag_tf': publish_tag_tf,
            },
        ],
        output='screen',
    )

    # 4) Node stream video UDP 5002 (chạy ưu tiên thấp nice -n 10 để không tranh CPU với Nav2/udp_node)
    tag_video_stream_node = Node(
        package='my_robot_vision',
        executable='tag_video_stream',
        name='tag_video_stream',
        prefix='nice -n 10',
        parameters=[default_video_params_file],
        condition=IfCondition(enable_video_stream),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('cam_x', default_value='0.570'),
        DeclareLaunchArgument('cam_y', default_value='0.0'),
        DeclareLaunchArgument('cam_z', default_value='0.220'),
        DeclareLaunchArgument('cam_pitch_rad', default_value='0.0'),
        DeclareLaunchArgument('enabled_on_start', default_value='false'),
        DeclareLaunchArgument('publish_debug_image', default_value='false'),
        DeclareLaunchArgument('preview_enable', default_value='false',
                              description='true: /tag/preview/compressed (640x360 JPEG 5 Hz) de xem tren RViz'),
        DeclareLaunchArgument('publish_tag_tf', default_value='false',
                              description='true: phat TF base_link -> tag_<id> khi thay tag hop le'),
        DeclareLaunchArgument('enable_video_stream', default_value='true',
                              description='true: chay node tag_video_stream (UDP 5002, nice -n 10)'),
        tf_base_to_camera,
        tf_camera_to_optical,
        tag_detector_node,
        tag_video_stream_node,
    ])