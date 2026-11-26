"""Bước 5: kiểm tra AMCL đã định vị đúng chưa (CHỈ ĐỌC).

    ros2 run agv_navigation check_localization          # in vị trí + độ phân tán hạt
    ros2 run agv_navigation check_localization A        # so với điểm A trong demo_poses.yaml (xe đứng đúng băng keo A)

ĐẠT khi: lệch so với điểm chuẩn <= 5 cm và <= 3°, σxy <= 5 cm, σyaw <= 3°, và không có slam_toolbox chạy song song.
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from agv_navigation.common import POSES_FILE, load_poses, table, wrap, yaw_from_quat


def main(argv=None):
    argv = sys.argv if argv is None else argv
    rclpy.init(args=argv)
    args = rclpy.utilities.remove_ros_args(argv)[1:]
    name = args[0] if args else ''
    node = Node('check_localization')
    node.declare_parameter('file', POSES_FILE)
    node.declare_parameter('tol_xy', 0.05)
    node.declare_parameter('tol_yaw_deg', 3.0)
    msgs = []
    qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', msgs.append, qos)
    t_end = time.time() + 4.0
    while time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    names = [n for n, _ in node.get_node_names_and_namespaces()]
    rows = []
    both = any('slam_toolbox' in n for n in names) and any(n == 'amcl' for n in names)
    rows.append(('Chỉ một nguồn map->odom', 'amcl, không có slam_toolbox', 'CÓ CẢ HAI' if both else 'đúng',
                 'LỖI' if both else 'ĐẠT'))
    if not msgs:
        print('LỖI: không nhận được /amcl_pose (AMCL chưa chạy hoặc chưa có initial pose)')
        return 2
    m = msgs[-1].pose
    x, y, yaw = m.pose.position.x, m.pose.position.y, yaw_from_quat(m.pose.orientation)
    sx, sy = math.sqrt(max(m.covariance[0], 0)), math.sqrt(max(m.covariance[7], 0))
    syaw = math.degrees(math.sqrt(max(m.covariance[35], 0)))
    txy = float(node.get_parameter('tol_xy').value)
    tyaw = float(node.get_parameter('tol_yaw_deg').value)
    rows.append(('Vị trí AMCL', '—', f'x={x:.3f} m, y={y:.3f} m, yaw={math.degrees(yaw):.1f}°', '—'))
    ok_s = max(sx, sy) <= txy and syaw <= tyaw
    rows.append(('Độ phân tán hạt', f'σxy <= {txy * 100:.0f} cm, σyaw <= {tyaw:.0f}°',
                 f'σx={sx * 100:.1f} cm, σy={sy * 100:.1f} cm, σyaw={syaw:.1f}°', 'ĐẠT' if ok_s else 'CHƯA (đi thêm ~1 m)'))
    if name:
        ref = load_poses(node.get_parameter('file').value).get(name)
        if ref is None:
            rows.append((f'So với {name}', '—', f'không có {name} trong demo_poses.yaml', 'LỖI'))
        else:
            d = math.hypot(x - ref['x'], y - ref['y'])
            dyaw = math.degrees(wrap(yaw - ref['yaw']))
            ok = d <= txy and abs(dyaw) <= tyaw
            rows.append((f'So với điểm {name}', f'<= {txy * 100:.0f} cm, <= {tyaw:.0f}°',
                         f'lệch {d * 100:.1f} cm, {dyaw:+.1f}°', 'ĐẠT' if ok else 'LỖI'))
    print('\n## Bước 5 - định vị AMCL\n')
    print(table(rows, ['Mục', 'Ngưỡng', 'Đo được', 'Kết quả']))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if all(r[3] in ('ĐẠT', '—') for r in rows) else 1


if __name__ == '__main__':
    raise SystemExit(main())
