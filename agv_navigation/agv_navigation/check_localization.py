"""Bước 5: kiểm tra AMCL đã định vị đúng chưa (CHỈ ĐỌC, không cần RViz).

    ros2 run agv_navigation check_localization          # vị trí + độ phân tán hạt + tia laser khớp tường
    ros2 run agv_navigation check_localization A        # thêm: so với điểm A (xe đứng đúng băng keo A)

ĐẠT khi:
  - chỉ AMCL phát map->odom (không có slam_toolbox chạy song song);
  - độ phân tán hạt σxy <= 5 cm, σyaw <= 3° (cần xe đã đi ~1 m sau khi đặt vị trí);
  - >= 70% điểm laser nằm cách tường/vật trên bản đồ <= 10 cm ("laser khớp tường" - tiêu chí giáo án);
  - (nếu có tên điểm) lệch so với điểm chuẩn <= 5 cm và <= 3°.
Laser khớp < 50% = AMCL đã LẠC: đưa xe về băng keo A rồi  ros2 run agv_navigation set_pose A
"""
import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from agv_navigation.common import POSES_FILE, load_poses, sensor_qos, table, wrap, yaw_from_quat

MATCH_TOL = 0.10          # m
MATCH_OK = 0.70
MATCH_LOST = 0.50


def distance_cells(occ, max_cells):
    """Khoảng cách (số ô, chuẩn 8 hướng) từ mỗi ô tới ô có vật gần nhất, cắt ở max_cells."""
    dist = np.full(occ.shape, max_cells + 1, dtype=np.int16)
    reached = occ.copy()
    dist[reached] = 0
    for k in range(1, max_cells + 1):
        grown = reached.copy()
        grown[1:, :] |= reached[:-1, :]
        grown[:-1, :] |= reached[1:, :]
        grown[:, 1:] |= reached[:, :-1]
        grown[:, :-1] |= reached[:, 1:]
        grown[1:, 1:] |= reached[:-1, :-1]
        grown[:-1, :-1] |= reached[1:, 1:]
        grown[1:, :-1] |= reached[:-1, 1:]
        grown[:-1, 1:] |= reached[1:, :-1]
        new = grown & ~reached
        dist[new] = k
        reached = grown
    return dist


def scan_match(map_msg, scan, tf):
    """Tỉ lệ điểm laser (khung map) cách vật trên bản đồ <= MATCH_TOL. tf = (x, y, yaw) của laser trong map."""
    info = map_msg.info
    res = info.resolution
    grid = np.array(map_msg.data, dtype=np.int16).reshape(info.height, info.width)
    occ = grid >= 65
    max_cells = int(math.ceil(MATCH_TOL / res))
    dist = distance_cells(occ, max_cells)
    ranges = np.array(scan.ranges, dtype=np.float64)
    ang = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
    ok = np.isfinite(ranges) & (ranges >= max(scan.range_min, 0.30)) & (ranges <= min(scan.range_max, 10.0))
    if ok.sum() < 30:
        return None, 0
    lx, ly, lyaw = tf
    a = lyaw + ang[ok]
    px = lx + ranges[ok] * np.cos(a)
    py = ly + ranges[ok] * np.sin(a)
    oy = info.origin.position.y
    ox = info.origin.position.x
    oyaw = yaw_from_quat(info.origin.orientation)
    if abs(oyaw) > 1e-6:   # bản đồ có gốc xoay (hiếm)
        c, s = math.cos(-oyaw), math.sin(-oyaw)
        dx, dy = px - ox, py - oy
        px, py = ox + c * dx - s * dy, oy + s * dx + c * dy
    cx = np.floor((px - ox) / res).astype(int)
    cy = np.floor((py - oy) / res).astype(int)
    inside = (cx >= 0) & (cx < info.width) & (cy >= 0) & (cy < info.height)
    hit = np.zeros(len(px), dtype=bool)
    hit[inside] = dist[cy[inside], cx[inside]] <= max_cells
    return float(hit.mean()), int(len(px))


def main(argv=None):
    argv = sys.argv if argv is None else argv
    rclpy.init(args=argv)
    args = rclpy.utilities.remove_ros_args(argv)[1:]
    name = args[0] if args else ''
    node = Node('check_localization')
    node.declare_parameter('file', POSES_FILE)
    node.declare_parameter('tol_xy', 0.05)
    node.declare_parameter('tol_yaw_deg', 3.0)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    poses, maps, scans = [], [], []
    node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', poses.append, latched)
    node.create_subscription(OccupancyGrid, '/map', maps.append, latched)
    node.create_subscription(LaserScan, '/scan', scans.append, sensor_qos())
    buf = Buffer(cache_time=Duration(seconds=10.0))
    TransformListener(buf, node)
    t_end = time.time() + 4.0
    while time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    rows = []
    names = [n for n, _ in node.get_node_names_and_namespaces()]
    both = any('slam_toolbox' in n for n in names) and any(n == 'amcl' for n in names)
    rows.append(('Chỉ một nguồn map->odom', 'amcl, không có slam_toolbox', 'CÓ CẢ HAI' if both else 'đúng',
                 'LỖI' if both else 'ĐẠT'))
    if not poses:
        print('LỖI: không nhận được /amcl_pose (AMCL chưa chạy hoặc chưa có vị trí ban đầu: set_pose A)')
        return 2
    m = poses[-1].pose
    x, y, yaw = m.pose.position.x, m.pose.position.y, yaw_from_quat(m.pose.orientation)
    sx, sy = math.sqrt(max(m.covariance[0], 0)), math.sqrt(max(m.covariance[7], 0))
    syaw = math.degrees(math.sqrt(max(m.covariance[35], 0)))
    txy = float(node.get_parameter('tol_xy').value)
    tyaw = float(node.get_parameter('tol_yaw_deg').value)
    rows.append(('Vị trí AMCL', '—', f'x={x:.3f} m, y={y:.3f} m, yaw={math.degrees(yaw):.1f}°', '—'))
    if max(sx, sy) < 1e-4 and syaw < 1e-3:
        rows.append(('Độ phân tán hạt', f'σxy <= {txy * 100:.0f} cm, σyaw <= {tyaw:.0f}°', 'σ = 0: hạt chưa cập nhật lần nào',
                     'CHƯA (lái ~1 m)'))
    else:
        ok_s = max(sx, sy) <= txy and syaw <= tyaw
        rows.append(('Độ phân tán hạt', f'σxy <= {txy * 100:.0f} cm, σyaw <= {tyaw:.0f}°',
                     f'σx={sx * 100:.1f} cm, σy={sy * 100:.1f} cm, σyaw={syaw:.1f}°', 'ĐẠT' if ok_s else 'CHƯA (lái ~1 m)'))
    # laser khớp tường
    if maps and scans:
        sc = scans[-1]
        try:
            t = buf.lookup_transform('map', sc.header.frame_id, Time.from_msg(sc.header.stamp),
                                     timeout=Duration(seconds=0.5))
        except Exception:  # noqa: BLE001
            t = None
            try:
                t = buf.lookup_transform('map', sc.header.frame_id, Time(), timeout=Duration(seconds=0.5))
            except Exception:  # noqa: BLE001
                pass
        if t is None:
            rows.append(('Laser khớp tường', f'>= {MATCH_OK * 100:.0f}% điểm <= {MATCH_TOL * 100:.0f} cm',
                         'không tra được TF map -> laser', 'LỖI'))
        else:
            tr = t.transform.translation
            frac, n = scan_match(maps[-1], sc, (tr.x, tr.y, yaw_from_quat(t.transform.rotation)))
            if frac is None:
                rows.append(('Laser khớp tường', '—', 'quá ít điểm laser hợp lệ', 'LỖI'))
            else:
                verdict = 'ĐẠT' if frac >= MATCH_OK else ('LẠC VỊ TRÍ' if frac < MATCH_LOST else 'CHƯA')
                rows.append(('Laser khớp tường', f'>= {MATCH_OK * 100:.0f}% điểm <= {MATCH_TOL * 100:.0f} cm',
                             f'{frac * 100:.0f}% ({n} điểm)', verdict))
    else:
        rows.append(('Laser khớp tường', '—', 'chưa nhận /map hoặc /scan', 'LỖI'))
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
    if any(r[3] == 'LẠC VỊ TRÍ' for r in rows):
        print('\nAMCL đã lạc: đưa xe về đúng băng keo A rồi chạy  ros2 run agv_navigation set_pose A  ,'
              ' lái chậm ~1 m, kiểm tra lại.')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if all(r[3] in ('ĐẠT', '—') for r in rows) else 1


if __name__ == '__main__':
    raise SystemExit(main())
