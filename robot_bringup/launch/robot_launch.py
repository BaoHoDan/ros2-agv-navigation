import os
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 1. Lấy đường dẫn tuyệt đối tới các file YAML
    config_file = os.path.join(
        get_package_share_directory('my_robot_communication'),
        'config',
        'params.yaml'
    )

    robot_config_file = os.path.join(
        get_package_share_directory('robot_bringup'),
        'config',
        'robot_params.yaml'
    )

    with open(robot_config_file, 'r') as f:
        robot_params = yaml.safe_load(f)
    tf_cfg = robot_params['lidar_static_tf']['ros__parameters']

    # 2. Khởi động UART Node (Giao tiếp phần cứng)
    uart_node = Node(
        package='my_robot_sensors',
        executable='uart_node',
        name='uart_node',
        output='screen'
    )

    # 3. Khởi động IMU Node (Calibrate tĩnh + xoay tự động)
    imu_node = Node(
        package='my_robot_sensors',
        executable='imu_node',
        name='imu_node',
        output='screen'
    )

    # 4. Khởi động cụm giao tiếp (PLC / UDP / VDA5050 / Safety Monitor)
    plc_gateway_node = Node(
        package='my_robot_communication',
        executable='plc_gateway_node',
        name='plc_gateway_node',
        output='screen',
        parameters=[config_file]
    )

    udp_node = Node(
        package='my_robot_communication',
        executable='udp_node',
        name='udp_bridge_node',
        output='screen'
    )

    vda5050_node = Node(
        package='my_robot_communication',
        executable='vda5050_node',
        name='vda5050_node',
        output='screen',
        parameters=[config_file]
    )

    safety_monitor_node = Node(
        package='my_robot_communication',
        executable='safety_monitor_node',
        name='safety_monitor_node',
        output='screen',
        parameters=[config_file]
    )

    # 5. Khởi động Main Controller
    controller_node = Node(
        package='my_robot_controller',
        executable='robot_main_controller',
        name='robot_main_controller',
        output='screen',
        parameters=[robot_config_file]
    )

    # 6. Khởi động EKF
    ekf_node = Node(
        package='my_robot_controller',
        executable='ekf_fusion_node',
        name='ekf_fusion_node',
        output='screen',
        parameters=[robot_config_file]
    )

    # 7. Khởi động RPLIDAR C1 -> /scan_raw -> Scan Filter -> /scan
    sllidar_node = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        output='screen',
        parameters=[robot_config_file],
        remappings=[('scan', 'scan_raw')]
    )

    scan_filter_node = Node(
        package='my_robot_controller',
        executable='scan_filter_node',
        name='scan_filter_node',
        output='screen',
        parameters=[robot_config_file]
    )

    # 8. Static TF: base_link -> laser (đọc trực tiếp từ robot_params.yaml)
    lidar_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_laser_tf',
        output='screen',
        arguments=[
            '--x', str(tf_cfg['x']),
            '--y', str(tf_cfg['y']),
            '--z', str(tf_cfg['z']),
            '--roll', str(tf_cfg['roll']),
            '--pitch', str(tf_cfg['pitch']),
            '--yaw', str(tf_cfg['yaw']),
            '--frame-id', str(tf_cfg['parent_frame']),
            '--child-frame-id', str(tf_cfg['child_frame'])
        ]
    )

    return LaunchDescription([
        uart_node,
        imu_node,
        plc_gateway_node,
        udp_node,
        vda5050_node,
        safety_monitor_node,
        controller_node,
        ekf_node,
        sllidar_node,
        scan_filter_node,
        lidar_tf_node
    ])