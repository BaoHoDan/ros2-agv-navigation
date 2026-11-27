"""Bước 3b: kiểm tra hướng LiDAR (bài 360° - mục 5.5 giáo án) bằng một thùng carton.

    ros2 run agv_navigation lidar_direction_check

AN TOÀN: chỉ đọc, xe đứng yên. Công cụ nhắc lần lượt đặt thùng ở 4 phía của xe (cách thân xe ~1 m, trên
đường tâm của phía đó), mỗi lần đo hướng của thùng nhìn từ TÂM THÂN XE (x = 0.24 m trong base_link) và so
với hướng phải có: trước 0°, trái +90°, sau 180°, phải -90°. Lệch ~180° = yaw TF base_link -> laser sai.
Trong bán kính 'max_range' quanh tâm xe chỉ được có cái thùng (người đứng xa hơn).
"""
import math
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from agv_navigation.common import circular_mean, sensor_qos, table, wrap, yaw_from_quat
from agv_navigation.scan_selfcheck import FOOTPRINT, inside, padded

SIDES = [('TRƯỚC (mũi xe)', 0.0), ('TRÁI', 90.0), ('SAU (đuôi xe)', 180.0), ('PHẢI', -90.0)]


class DirCheck(Node):
    def __init__(self):
        super().__init__('lidar_direction_check')
        self.declare_parameter('topic', '/scan')
        self.declare_parameter('max_range', 1.8)     # m tính từ tâm thân xe
        self.declare_parameter('tolerance_deg', 5.0)
        self.declare_parameter('center_x', 0.24)     # tâm thân xe trong base_link
        self.latest = None
        self.count = 0
        self.create_subscription(LaserScan, self.get_parameter('topic').value, self._scan, sensor_qos())
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        TransformListener(self.tf_buffer, self)

    def _scan(self, m):
        self.latest = m
        self.count += 1

    def laser_tf(self):
        t = self.tf_buffer.lookup_transform('base_link', 'laser', Time(), timeout=Duration(seconds=2.0))
        tr = t.transform.translation
        return tr.x, tr.y, yaw_from_quat(t.transform.rotation)

    def measure(self, n_scans=20):
        """Hướng (độ) và khoảng cách (m) của cụm điểm nhìn từ tâm thân xe, gom n scan."""
        tx, ty, tyaw = self.laser_tf()
        c, s = math.cos(tyaw), math.sin(tyaw)
        cx = float(self.get_parameter('center_x').value)
        rmax = float(self.get_parameter('max_range').value)
        poly = padded(FOOTPRINT, 0.05)
        bearings, dists = [], []
        start = self.count
        seen = start
        t_end = time.time() + 10.0
        while self.count - start < n_scans and time.time() < t_end:
            rclpy.spin_once(self, timeout_sec=0.1)
            m = self.latest
            if m is None or self.count == seen:     # chỉ xử lý scan mới
                continue
            seen = self.count
            for i, r in enumerate(m.ranges):
                if not math.isfinite(r) or r < m.range_min or r > m.range_max:
                    continue
                a = m.angle_min + i * m.angle_increment
                xl, yl = r * math.cos(a), r * math.sin(a)
                xb, yb = tx + c * xl - s * yl, ty + s * xl + c * yl
                if inside(xb, yb, poly):
                    continue
                d = math.hypot(xb - cx, yb)
                if d <= rmax:
                    bearings.append(math.atan2(yb, xb - cx))
                    dists.append(d)
        if len(bearings) < 5:
            return None
        # chỉ lấy CỤM GẦN NHẤT (cái thùng): điểm gần nhất + các điểm cách nó <= 25° và xa hơn nó <= 0.5 m.
        # Vật khác (chân bàn ghế, người) ở xa hơn không làm lệch kết quả.
        i0 = min(range(len(dists)), key=lambda i: dists[i])
        b0, d0 = bearings[i0], dists[i0]
        cl = [(b, d) for b, d in zip(bearings, dists) if abs(wrap(b - b0)) <= math.radians(25) and d <= d0 + 0.5]
        cb = [b for b, _ in cl]
        cd = sorted(d for _, d in cl)
        mean = circular_mean(cb)
        spread = max(abs(wrap(b - mean)) for b in cb)
        return math.degrees(mean), cd[len(cd) // 2], math.degrees(spread), len(cl)


def main():
    rclpy.init()
    node = DirCheck()
    tol = float(node.get_parameter('tolerance_deg').value)
    rows = []
    t_end = time.time() + 3.0          # nhận /tf_static trước khi tra TF
    while time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    try:
        node.laser_tf()
    except Exception:  # noqa: BLE001
        print('LỖI: không tra được TF base_link -> laser (agv.service có chạy không?)')
        return 2
    print(f'Trong bán kính {node.get_parameter("max_range").value} m quanh tâm xe chỉ được có cái thùng.')
    for name, expect in SIDES:
        try:
            input(f'\nĐặt thùng phía {name}, cách thân xe ~1 m, trên đường tâm. Đứng ra xa rồi nhấn Enter ... ')
        except EOFError:
            pass
        r = node.measure()
        if r is None:
            rows.append((name, f'{expect:+.0f}°', 'không thấy vật nào', '—', 'LỖI'))
            continue
        bearing, dist, spread, npts = r
        err = wrap(math.radians(bearing - expect))
        ok = abs(math.degrees(err)) <= tol
        note = ''
        if abs(abs(math.degrees(err)) - 180) < 20:
            note += ' -> LỆCH ~180°: yaw TF base_link->laser sai'
        rows.append((name, f'{expect:+.0f}°', f'{bearing:+.1f}° ({npts} điểm){note}', f'{dist:.2f} m',
                     'ĐẠT' if ok else 'LỖI'))
    print('\n## Bước 3b - hướng LiDAR\n')
    print(table(rows, ['Phía', 'Hướng phải có', 'Hướng đo được', 'Khoảng cách tới tâm xe', 'Kết quả']))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if all(r[4] == 'ĐẠT' for r in rows) else 1


if __name__ == '__main__':
    raise SystemExit(main())
