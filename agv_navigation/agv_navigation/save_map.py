"""Bước 4: lưu bản đồ (.pgm + .yaml) và pose-graph của slam_toolbox vào ~/agv_maps.

    ros2 run agv_navigation save_map                       # -> ~/agv_maps/phong_lab.pgm, .yaml, .posegraph, .data
    ros2 run agv_navigation save_map --ros-args -p name:=phong_lab -p dir:=/home/hodanbao/agv_maps

Gọi map_saver_cli (nav2_map_server) để ghi ảnh bản đồ và dịch vụ /slam_toolbox/serialize_map để ghi pose-graph
(dùng tiếp tục vẽ bản đồ hoặc định vị bằng slam_toolbox về sau).
"""
import os
import subprocess

import rclpy
from rclpy.node import Node

from agv_navigation.common import MAP_DIR


def main():
    rclpy.init()
    node = Node('save_map')
    node.declare_parameter('name', 'phong_lab')
    node.declare_parameter('dir', MAP_DIR)
    node.declare_parameter('free_thresh', 0.25)
    node.declare_parameter('occupied_thresh', 0.65)
    name = node.get_parameter('name').value
    out_dir = os.path.expanduser(node.get_parameter('dir').value)
    os.makedirs(out_dir, exist_ok=True)
    base = os.path.join(out_dir, name)
    use_sim = node.get_parameter('use_sim_time').value
    ok = True

    print(f'[1/2] Lưu ảnh bản đồ -> {base}.pgm / .yaml')
    cmd = ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', base,
           '--occ', str(node.get_parameter('occupied_thresh').value),
           '--free', str(node.get_parameter('free_thresh').value),
           '--ros-args', '-p', 'save_map_timeout:=10.0', '-p', f'use_sim_time:={str(use_sim).lower()}']
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
    if r.returncode != 0 or not os.path.isfile(base + '.yaml'):
        ok = False
        print('LỖI map_saver_cli:\n' + (r.stdout + r.stderr)[-800:])

    print(f'[2/2] Lưu pose-graph -> {base}.posegraph / .data')
    try:
        from slam_toolbox.srv import SerializePoseGraph
        cli = node.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
        if not cli.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('không thấy dịch vụ /slam_toolbox/serialize_map (slam_toolbox chưa chạy?)')
        req = SerializePoseGraph.Request()
        req.filename = base
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=30.0)
        if fut.result() is None:
            raise RuntimeError('gọi dịch vụ không có phản hồi')
    except Exception as e:  # noqa: BLE001
        ok = False
        print(f'LỖI pose-graph: {e}')

    files = sorted(f for f in os.listdir(out_dir) if f.startswith(name + '.'))
    print('Các file đã có: ' + ', '.join(files))
    print('XONG' if ok else 'CHƯA ĐỦ - xem lỗi ở trên')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
