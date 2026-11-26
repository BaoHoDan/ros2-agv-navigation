"""Bước 4: ghi vị trí hiện tại của xe (base_link trong khung map) vào demo_poses.yaml.

    # xe đứng đúng băng keo A, đúng hướng đầu xe đã đánh dấu (slam_toolbox hoặc AMCL đang chạy):
    ros2 run agv_navigation save_pose A
    ros2 run agv_navigation save_pose B
    ros2 run agv_navigation save_pose A --ros-args -p file:=/home/hodanbao/agv_maps/demo_poses.yaml

Lấy trung bình nhiều mẫu TF trong ~2 s (xe phải đứng yên) để giảm rung. In ra và ghi file.
"""
import math
import sys
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from agv_navigation.common import POSES_FILE, circular_mean, load_poses, save_pose, yaw_from_quat


def main(argv=None):
    argv = sys.argv if argv is None else argv
    rclpy.init(args=argv)
    args = rclpy.utilities.remove_ros_args(argv)[1:]
    name = args[0] if args else 'A'
    node = Node('save_pose')
    node.declare_parameter('file', POSES_FILE)
    node.declare_parameter('samples', 20)
    node.declare_parameter('map_frame', 'map')
    node.declare_parameter('base_frame', 'base_link')
    path = node.get_parameter('file').value
    n = int(node.get_parameter('samples').value)
    mf, bf = node.get_parameter('map_frame').value, node.get_parameter('base_frame').value
    buf = Buffer(cache_time=Duration(seconds=10.0))
    TransformListener(buf, node)

    xs, ys, yaws = [], [], []
    deadline = time.time() + 10.0
    print(f'Đang đọc TF {mf} -> {bf} (xe đứng yên) ...')
    while len(xs) < n and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            t = buf.lookup_transform(mf, bf, Time(), timeout=Duration(seconds=0.0))
        except Exception:  # noqa: BLE001 - chưa có TF
            continue
        xs.append(t.transform.translation.x)
        ys.append(t.transform.translation.y)
        yaws.append(yaw_from_quat(t.transform.rotation))
        time.sleep(0.1)
    if not xs:
        print(f'LỖI: không có TF {mf} -> {bf}. slam_toolbox (Bước 4) hoặc AMCL (Bước 5) đang chạy chưa?')
        node.destroy_node()
        rclpy.shutdown()
        return 1
    x, y = sum(xs) / len(xs), sum(ys) / len(ys)
    yaw = circular_mean(yaws)
    spread = max(math.hypot(a - x, b - y) for a, b in zip(xs, ys))
    if spread > 0.03:
        print(f'CẢNH BÁO: vị trí dao động {spread * 100:.1f} cm trong lúc đo - xe có đứng yên không?')
    old = load_poses(path).get(name)
    entry = save_pose(path, name, x, y, yaw)
    print(f"Đã ghi {name}: x={entry['x']:.3f} m, y={entry['y']:.3f} m, yaw={entry['yaw']:.3f} rad "
          f"({entry['yaw_deg']:.1f}°) từ {len(xs)} mẫu -> {path}")
    if old:
        d = math.hypot(old['x'] - x, old['y'] - y)
        print(f'(Giá trị cũ của {name} lệch {d * 100:.1f} cm, {math.degrees(old["yaw"] - yaw):+.1f}°)')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
