"""Bước 5: đặt (lại) vị trí xe cho AMCL, không cần RViz.

    ros2 run agv_navigation set_pose A          # xe đang đứng đúng băng keo A (đúng hướng mũi xe)
    ros2 run agv_navigation set_pose B
    ros2 run agv_navigation set_pose global     # lạc hẳn: rải hạt khắp bản đồ, rồi lái chậm 2-3 m cho hạt tụ lại

Gửi /initialpose có độ phân tán (mặc định σxy = 0.15 m, σyaw = 10°) để AMCL tự tinh chỉnh khi xe di chuyển.
(set_initial_pose sẵn có của AMCL Humble đặt mọi hạt trùng một điểm, xe lệch băng keo vài cm là hạt bám sai.)
localization.launch.py tự chạy 'set_pose A' khi khởi động. Công cụ chờ AMCL ở trạng thái active (tối đa 'wait' giây).
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from rclpy.node import Node
from std_srvs.srv import Empty

from agv_navigation.common import POSES_FILE, load_poses, quat_from_yaw


def wait_amcl_active(node, timeout):
    cli = node.create_client(GetState, '/amcl/get_state')
    t_end = time.time() + timeout
    while time.time() < t_end:
        if cli.wait_for_service(timeout_sec=1.0):
            fut = cli.call_async(GetState.Request())
            rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)
            res = fut.result()
            if res is not None and res.current_state.label == 'active':
                node.destroy_client(cli)
                return True
        time.sleep(0.5)
    node.destroy_client(cli)
    return False


def main(argv=None):
    argv = sys.argv if argv is None else argv
    rclpy.init(args=argv)
    args = rclpy.utilities.remove_ros_args(argv)[1:]
    name = args[0] if args else 'A'
    node = Node('set_pose')
    node.declare_parameter('file', POSES_FILE)
    node.declare_parameter('sigma_xy', 0.15)
    node.declare_parameter('sigma_yaw_deg', 10.0)
    node.declare_parameter('wait', 40.0)
    wait = float(node.get_parameter('wait').value)

    print('Chờ AMCL active ...')
    if not wait_amcl_active(node, wait):
        print('LỖI: AMCL chưa active (localization.launch.py có chạy không? slam_toolbox đã tắt chưa?)')
        node.destroy_node()
        rclpy.shutdown()
        return 2

    if name.lower() == 'global':
        cli = node.create_client(Empty, '/reinitialize_global_localization')
        if not cli.wait_for_service(timeout_sec=5.0):
            print('LỖI: không có dịch vụ /reinitialize_global_localization')
            return 2
        fut = cli.call_async(Empty.Request())
        rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
        print('Đã rải hạt khắp bản đồ. Lái CHẬM 2-3 m, quay vài nhịp, rồi: ros2 run agv_navigation check_localization')
        node.destroy_node()
        rclpy.shutdown()
        return 0

    pose = load_poses(node.get_parameter('file').value).get(name)
    if pose is None:
        print(f'LỖI: không có điểm {name} trong {node.get_parameter("file").value}')
        node.destroy_node()
        rclpy.shutdown()
        return 2
    pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    t_end = time.time() + 5.0
    while pub.get_subscription_count() == 0 and time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    sxy = float(node.get_parameter('sigma_xy').value)
    syaw = math.radians(float(node.get_parameter('sigma_yaw_deg').value))
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.pose.pose.position.x = pose['x']
    msg.pose.pose.position.y = pose['y']
    _, _, qz, qw = quat_from_yaw(pose['yaw'])
    msg.pose.pose.orientation.z = qz
    msg.pose.pose.orientation.w = qw
    cov = [0.0] * 36
    cov[0] = cov[7] = sxy * sxy
    cov[35] = syaw * syaw
    msg.pose.covariance = cov
    pub.publish(msg)
    t_end = time.time() + 1.0
    while time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    print(f"Đã đặt vị trí AMCL = {name}: x={pose['x']:.3f} y={pose['y']:.3f} yaw={math.degrees(pose['yaw']):.1f}° "
          f"(σxy {sxy:.2f} m, σyaw {math.degrees(syaw):.0f}°). Lái chậm ~1 m cho hạt tụ lại rồi check_localization.")
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
