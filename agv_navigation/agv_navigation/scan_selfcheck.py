"""Bước 3b: tìm các tia LiDAR chạm vào chính thân xe và đề xuất cấu hình lọc cho scan_filter_node.

    ros2 run agv_navigation scan_selfcheck                                # kiểm tra /scan (sau bộ lọc)
    ros2 run agv_navigation scan_selfcheck --ros-args -p topic:=/scan_raw  # xem dữ liệu gốc của LiDAR

AN TOÀN: chỉ đọc (subscribe), không gửi lệnh. Xe đứng yên, trong bán kính 1 m quanh xe không có vật gì
(người đứng xa ra) để mọi điểm rơi vào footprint chắc chắn là thân xe.

Cách làm: gom N scan, đổi từng điểm sang khung base_link bằng TF base_link -> laser, đếm điểm nằm trong
footprint (đa giác thân xe trong giáo án). Các tia hay chạm thân xe được gom thành dải góc (khung laser,
đúng quy ước exclude_angles_*_deg của scan_filter_node) -> in khối YAML để dán vào robot_params.yaml.
ĐẠT khi 0 điểm trong footprint.
"""
import math
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from agv_navigation.common import sensor_qos, yaw_from_quat

FOOTPRINT = [(-0.06, -0.30), (0.54, -0.30), (0.54, 0.30), (-0.06, 0.30)]


def inside(px, py, poly):
    """Điểm (px, py) nằm trong đa giác (ray casting)."""
    hit = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > py) != (y2 > py):
            xc = x1 + (py - y1) * (x2 - x1) / (y2 - y1)
            if px < xc:
                hit = not hit
    return hit


def padded(poly, pad):
    """Phóng to đa giác chữ nhật theo trục (đủ cho footprint hình chữ nhật của xe)."""
    xs = [p[0] for p in poly]
    ys = [p[1] for p in poly]
    x0, x1, y0, y1 = min(xs) - pad, max(xs) + pad, min(ys) - pad, max(ys) + pad
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


class SelfCheck(Node):
    def __init__(self):
        super().__init__('scan_selfcheck')
        self.declare_parameter('topic', '/scan')
        self.declare_parameter('scans', 50)
        self.declare_parameter('padding', 0.02)          # m, nới footprint cho chắc
        self.declare_parameter('min_hit_ratio', 0.10)    # tia chạm thân xe >= 10% số scan -> cắt
        self.declare_parameter('sector_pad_deg', 2.0)    # nới mỗi dải góc 2° mỗi bên
        self.scans = []
        self.create_subscription(LaserScan, self.get_parameter('topic').value, self.scans.append, sensor_qos())
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        TransformListener(self.tf_buffer, self)

    def laser_tf(self):
        try:
            t = self.tf_buffer.lookup_transform('base_link', 'laser', Time(), timeout=Duration(seconds=2.0))
            tr = t.transform.translation
            return tr.x, tr.y, yaw_from_quat(t.transform.rotation), 'TF'
        except Exception:  # noqa: BLE001
            return 0.240, 0.0, math.pi, 'giá trị robot_params.yaml (không tra được TF)'


def group_sectors(beams, n_beams, gap=2):
    """Gom chỉ số tia liên tiếp (có nối vòng qua ±180°) thành các dải [đầu, cuối]."""
    if not beams:
        return []
    s = sorted(beams)
    groups = [[s[0], s[0]]]
    for b in s[1:]:
        if b - groups[-1][1] <= gap:
            groups[-1][1] = b
        else:
            groups.append([b, b])
    if len(groups) > 1 and (groups[0][0] + n_beams) - groups[-1][1] <= gap:   # nối vòng
        groups[0][0] = groups[-1][0] - n_beams
        groups.pop()
    return groups


def main():
    rclpy.init()
    node = SelfCheck()
    want = int(node.get_parameter('scans').value)
    topic = node.get_parameter('topic').value
    print(f'Đang gom {want} scan trên {topic} (xe đứng yên, quanh xe 1 m không có vật) ...')
    t_end = time.time() + want / 5.0 + 10.0
    while len(node.scans) < want and time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not node.scans:
        print(f'LỖI: không nhận được scan nào trên {topic}')
        return 2
    tx, ty, tyaw, src = node.laser_tf()
    poly = padded(FOOTPRINT, float(node.get_parameter('padding').value))
    c, s = math.cos(tyaw), math.sin(tyaw)
    first = node.scans[0]
    n = len(first.ranges)
    hits = [0] * n
    hit_range = [0.0] * n
    inside_per_scan, valid_per_scan = [], []
    for msg in node.scans:
        if len(msg.ranges) != n:
            continue
        cnt = valid = 0
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue
            valid += 1
            a = msg.angle_min + i * msg.angle_increment
            xl, yl = r * math.cos(a), r * math.sin(a)
            xb, yb = tx + c * xl - s * yl, ty + s * xl + c * yl
            if inside(xb, yb, poly):
                cnt += 1
                hits[i] += 1
                hit_range[i] = max(hit_range[i], r)
        inside_per_scan.append(cnt)
        valid_per_scan.append(valid)
    k = len(inside_per_scan)
    avg_in = sum(inside_per_scan) / k
    avg_valid = sum(valid_per_scan) / k
    print(f'\nTF base_link -> laser ({src}): x={tx:.3f} y={ty:.3f} yaw={math.degrees(tyaw):.1f}°')
    print(f'{k} scan, {n} tia/scan, trung bình {avg_valid:.0f} tia hợp lệ/scan')
    print(f'Điểm nằm trong footprint (nới {node.get_parameter("padding").value} m): trung bình {avg_in:.1f}/scan, '
          f'nhiều nhất {max(inside_per_scan)}')

    ratio = float(node.get_parameter('min_hit_ratio').value)
    beams = [i for i in range(n) if hits[i] >= ratio * k]
    if avg_in == 0 and max(inside_per_scan) == 0:
        print('\nKẾT QUẢ: ĐẠT - không có điểm nào trong footprint.')
        node.destroy_node()
        rclpy.shutdown()
        return 0
    groups = group_sectors(beams, n)
    pad = float(node.get_parameter('sector_pad_deg').value)
    inc = math.degrees(first.angle_increment)
    a0 = math.degrees(first.angle_min)
    mins, maxs, rmax = [], [], 0.0
    print('\nCác dải góc (khung laser, độ) có tia chạm thân xe:')
    for g0, g1 in groups:
        lo = a0 + g0 * inc - pad
        hi = a0 + g1 * inc + pad
        lo = (lo + 180.0) % 360.0 - 180.0
        hi = (hi + 180.0) % 360.0 - 180.0
        r = max(hit_range[i % n] for i in range(g0, g1 + 1))
        rmax = max(rmax, r)
        mins.append(round(lo, 1))
        maxs.append(round(hi, 1))
        print(f'  {lo:7.1f}° .. {hi:7.1f}°   xa nhất {r:.3f} m')
    if not groups:
        print('  (điểm lẻ tẻ, mỗi tia < {:.0f}% số scan) - có thể do người/vật đi qua; chạy lại'.format(ratio * 100))
    cut = round(rmax + 0.03, 2)
    print('\nKẾT QUẢ: CHƯA ĐẠT - cần lọc. Dán khối sau vào mục scan_filter_node của')
    print('~/auto_nav_ws/src/robot_bringup/config/robot_params.yaml (thay khối cũ), rồi build robot_bringup')
    print('và restart agv.service, chạy lại công cụ này với topic /scan:\n')
    print('scan_filter_node:\n  ros__parameters:\n    input_topic: "scan_raw"\n    output_topic: "scan"')
    print('    # Bước 3b: cắt các tia chạm thân xe (đo bằng scan_selfcheck ' + time.strftime('%Y-%m-%d') + ')')
    print('    filter_enabled: true\n    range_filter_enabled: true\n    min_valid_range: 0.05\n'
          '    max_valid_range: 12.0')
    print('    angle_filter_enabled: ' + ('true' if groups else 'false'))
    print(f'    exclude_max_distance: {cut}      # chỉ cắt điểm gần hơn {cut} m trong các dải góc dưới')
    print(f'    exclude_angles_min_deg: {mins}')
    print(f'    exclude_angles_max_deg: {maxs}')
    print('\n(Phương án đơn giản hơn: min_valid_range: 0.30 - bỏ mọi điểm cách LiDAR < 0.30 m; LiDAR nằm giữa '
          'thân xe 0.6 x 0.6 m nên mọi điểm < 0.30 m chắc chắn là thân xe, nhưng góc xe (tới 0.42 m) chưa được cắt.)')
    node.destroy_node()
    rclpy.shutdown()
    return 1


if __name__ == '__main__':
    raise SystemExit(main())
