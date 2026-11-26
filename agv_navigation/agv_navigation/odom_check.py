"""Bước 3b - kiểm tra odometry (mục 4.5 + 5.5 giáo án) trước khi sang Bước 4. Ngưỡng: thẳng 2 m sai <= 2%, xoay 360° sai yaw <= 3°.

    ros2 run agv_navigation odom_check                         # chỉ phần tự động (xe đứng yên)
    ros2 run agv_navigation odom_check --ros-args -p interactive:=true   # thêm: chạy thẳng 2 m + xoay 360° / đẩy 1 vòng

Phần tự động: tần số /odom/filtered, khung và timestamp TF odom->base_link, chuỗi TF odom->base_link->laser,
covariance khi đứng yên, các tham số nhiễu của ekf_fusion_node (q_yaw, sigma_dist ...).
Phần tương tác (làm theo lời nhắc):
  1. chạy thẳng ~2 m bằng tay rồi nhập quãng đường đo bằng thước -> sai số odometry, covariance sau 2 m;
  2. xoay tại chỗ 360° (hoặc đẩy xe 1 vòng phòng) rồi đặt lại đúng vạch xuất phát -> sai số vị trí/góc.
     Ngoài số odometry, công cụ còn so khớp quét LiDAR lúc đầu và lúc cuối (ICP) để đo trôi odometry
     một cách khách quan, không cần đặt xe về vạch thật chính xác.
Kết quả in ra và lưu ~/agv_runs/step3_<thời gian>.md (dán thẳng vào hồ sơ nghiệm thu).
"""
import math
import os
import threading
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from agv_navigation.common import RUN_DIR, find_node, get_remote_params, sensor_qos, stamp_str, table, wrap, \
    yaw_from_quat


# ------------------------------------------------------------------ ICP 2D (numpy, không cần scipy)
def scan_to_points(msg, tf_xy_yaw=None, max_range=8.0):
    """Điểm quét (N x 2) trong khung laser, hoặc đổi sang base_link nếu có tf_xy_yaw = (x, y, yaw)."""
    r = np.asarray(msg.ranges, dtype=float)
    a = msg.angle_min + msg.angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r > max(msg.range_min, 0.05)) & (r < min(msg.range_max, max_range))
    pts = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)
    if tf_xy_yaw is not None:
        x, y, th = tf_xy_yaw
        c, s = math.cos(th), math.sin(th)
        pts = pts @ np.array([[c, s], [-s, c]]) + np.array([x, y])
    return pts


def icp(src, dst, guess=(0.0, 0.0, 0.0), iters=40):
    """Tìm (dx, dy, dyaw) sao cho R*src + t khớp dst. Trả về (dx, dy, dyaw, rms, tỉ lệ điểm khớp)."""
    x, y, th = guess
    if len(src) < 20 or len(dst) < 20:
        return None
    src = src[:: max(1, len(src) // 400)]
    thr = 0.5
    rms, frac = float('nan'), 0.0
    for _ in range(iters):
        c, s = math.cos(th), math.sin(th)
        cur = src @ np.array([[c, s], [-s, c]]) + np.array([x, y])
        d2 = ((cur[:, None, :] - dst[None, :, :]) ** 2).sum(axis=2)
        j = d2.argmin(axis=1)
        dist = np.sqrt(d2[np.arange(len(cur)), j])
        m = dist < thr
        if m.sum() < 10:
            return None
        p, q = src[m], dst[j[m]]
        pc, qc = p.mean(axis=0), q.mean(axis=0)
        h = (p - pc).T @ (q - qc)
        u, _, vt = np.linalg.svd(h)
        rot = vt.T @ u.T
        if np.linalg.det(rot) < 0:
            vt[1] *= -1
            rot = vt.T @ u.T
        th = math.atan2(rot[1, 0], rot[0, 0])
        t = qc - rot @ pc
        x, y = float(t[0]), float(t[1])
        rms, frac = float(np.sqrt((dist[m] ** 2).mean())), float(m.mean())
        thr = max(0.08, thr * 0.8)
    return x, y, th, rms, frac


def relative(p0, p1):
    """Tư thế p1 nhìn từ p0 (cả hai là (x, y, yaw) trong cùng một khung)."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    c, s = math.cos(p0[2]), math.sin(p0[2])
    return c * dx + s * dy, -s * dx + c * dy, wrap(p1[2] - p0[2])


class Step3(Node):
    def __init__(self):
        super().__init__('odom_check')
        self.declare_parameter('interactive', False)
        self.declare_parameter('rate_seconds', 10.0)
        self.declare_parameter('ekf_node', 'ekf_fusion_node')
        self.lock = threading.Lock()
        self.odom_times = []
        self.odom_stamps = []
        self.odom = None
        self.scan = None
        self.yaw_total = 0.0
        self._yaw_prev = None
        qos = sensor_qos()
        self.create_subscription(Odometry, '/odom/filtered', self._odom, qos)
        self.create_subscription(LaserScan, '/scan', self._scan, qos)
        self.tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _odom(self, m):
        with self.lock:
            self.odom_times.append(time.time())
            self.odom_stamps.append(Time.from_msg(m.header.stamp).nanoseconds)
            self.odom = m
            yaw = yaw_from_quat(m.pose.pose.orientation)
            if self._yaw_prev is not None:
                self.yaw_total += wrap(yaw - self._yaw_prev)
            self._yaw_prev = yaw

    def _scan(self, m):
        with self.lock:
            self.scan = m

    def pose(self):
        with self.lock:
            m = self.odom
        if m is None:
            return None
        p = m.pose.pose
        return p.position.x, p.position.y, yaw_from_quat(p.orientation)

    def cov(self):
        with self.lock:
            m = self.odom
        if m is None:
            return None
        c = m.pose.covariance
        t = m.twist.covariance
        return {'x': c[0], 'y': c[7], 'yaw': c[35], 'vx': t[0], 'wz': t[35]}

    def laser_tf(self):
        t = self.tf_buffer.lookup_transform('base_link', 'laser', Time(), timeout=Duration(seconds=1.0))
        tr = t.transform.translation
        return tr.x, tr.y, yaw_from_quat(t.transform.rotation)


def fmt_cov(c):
    if not c:
        return '—'
    return (f"σx={math.sqrt(max(c['x'], 0)):.4f} m, σy={math.sqrt(max(c['y'], 0)):.4f} m, "
            f"σyaw={math.degrees(math.sqrt(max(c['yaw'], 0))):.2f}° (var x={c['x']:.2e}, y={c['y']:.2e}, "
            f"yaw={c['yaw']:.2e})")


def ask(prompt):
    try:
        return input(prompt)
    except EOFError:
        return ''


def main():
    rclpy.init()
    node = Step3()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    rows = []
    secs = float(node.get_parameter('rate_seconds').value)

    print(f'[1] Đo tần số /odom/filtered trong {secs:.0f} s (xe đứng yên) ...')
    t0 = time.time()
    time.sleep(secs)
    with node.lock:
        ts = [t for t in node.odom_times if t >= t0]
        stamps = list(node.odom_stamps)
        last = node.odom
    if len(ts) > 2:
        dt = np.diff(ts)
        hz = (len(ts) - 1) / (ts[-1] - ts[0])
        rows.append(('Tần số /odom/filtered', 'Timer 50.0 Hz', f'{hz:.2f} Hz (std chu kỳ {dt.std() * 1000:.1f} ms)'))
    else:
        rows.append(('Tần số /odom/filtered', 'Timer 50.0 Hz', 'KHÔNG CÓ DỮ LIỆU'))

    # TF: khung, chuỗi, timestamp trùng odom
    chain = []
    try:
        t_ob = node.tf_buffer.lookup_transform('odom', 'base_link', Time(), timeout=Duration(seconds=1.0))
        chain.append('odom -> base_link')
        tf_ns = Time.from_msg(t_ob.header.stamp).nanoseconds
        same = min((abs(tf_ns - s) for s in stamps), default=None)
        same_txt = (f'timestamp TF trùng /odom/filtered (lệch {same / 1e6:.2f} ms)' if same is not None and same < 1e6
                    else f'timestamp TF lệch odom {same / 1e6:.1f} ms' if same is not None else '')
    except Exception:  # noqa: BLE001
        same_txt = 'không tra được odom -> base_link'
    try:
        lx, ly, lyaw = node.laser_tf()
        chain.append('base_link -> laser')
        laser_txt = f'[{lx:.3f}, {ly:.3f}] yaw {math.degrees(lyaw):.0f}°'
    except Exception:  # noqa: BLE001
        laser_txt = 'không tra được base_link -> laser'
    frames = f'{last.header.frame_id} -> {last.child_frame_id}' if last else '?'
    rows.append(('Chuỗi TF (view_frames)', 'odom -> base_link -> laser',
                 ('ĐẠT: ' if len(chain) == 2 else 'THIẾU: ') + ' + '.join(chain) + f'; odom msg {frames}; '
                 + same_txt + f'; laser {laser_txt}'))

    rows.append(('Covariance khi đứng yên', '—', fmt_cov(node.cov())))

    ekf = find_node(node, node.get_parameter('ekf_node').value)
    noise = ''
    if ekf:
        params = get_remote_params(node, ekf) or {}
        keys = [k for k in params if any(s in k.lower() for s in ('q_', 'sigma', 'noise', 'cov', 'r_'))]
        noise = ', '.join(f'{k}={params[k]}' for k in sorted(keys)) or '(không thấy tham số nhiễu nào)'
    rows.append(('Giá trị sigma_dist và công thức nhiễu vị trí', '—',
                 (noise or 'không đọc được ekf_fusion_node')
                 + ' | công thức: xem ekf_fusion_node.cpp chỗ tính Q vị trí theo quãng đường (ghi tay vào đây)'))

    if node.get_parameter('interactive').value:
        # ---------------------------------------------- chạy thẳng 2 m
        ask('\n[2] Đặt xe ở vạch xuất phát, đánh dấu vị trí bánh. Nhấn Enter để bắt đầu ghi ... ')
        p0 = node.pose()
        ask('    Lái tay chạy THẲNG khoảng 2 m (<= 0.2 m/s), dừng hẳn rồi nhấn Enter ... ')
        time.sleep(0.5)
        p1 = node.pose()
        if p0 and p1:
            d = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            meas = ask(f'    Odometry đo được {d:.3f} m. Nhập quãng đường đo bằng thước (m), Enter để bỏ qua: ').strip()
            err = ''
            try:
                m = float(meas.replace(',', '.'))
                err = f'; thước {m:.3f} m -> sai số {100 * (d - m) / m:+.1f}%'
            except ValueError:
                pass
            rows.append(('Covariance sau khi chạy thẳng 2 m', '—',
                         f'odom {d:.3f} m, lệch hướng {math.degrees(wrap(p1[2] - p0[2])):+.1f}°{err}; '
                         + fmt_cov(node.cov())))

        # ---------------------------------------------- xoay 360° / đẩy 1 vòng phòng
        ask('\n[3] Đặt xe đúng vạch xuất phát (đánh dấu hướng đầu xe). Nhấn Enter để ghi điểm đầu ... ')
        with node.lock:
            node.yaw_total = 0.0
            scan0 = node.scan
        p0 = node.pose()
        ask('    Xoay tại chỗ 1 vòng 360° (hoặc đẩy xe đi 1 vòng phòng), đặt lại đúng vạch + hướng cũ, nhấn Enter ... ')
        time.sleep(1.0)
        with node.lock:
            scan1 = node.scan
            turned = node.yaw_total
        p1 = node.pose()
        txt = 'thiếu dữ liệu'
        if p0 and p1:
            rel_odom = relative(p0, p1)
            txt = (f'odom tổng góc quay {math.degrees(turned):+.1f}°; về vạch: lệch vị trí '
                   f'{math.hypot(rel_odom[0], rel_odom[1]) * 100:.1f} cm, lệch góc {math.degrees(rel_odom[2]):+.1f}°')
            try:
                ltf = node.laser_tf()
                a = scan_to_points(scan0, ltf)
                b = scan_to_points(scan1, ltf)
                # tìm tư thế cuối so với đầu theo LiDAR (đoán ban đầu = odometry)
                r = icp(b, a, guess=rel_odom)
                if r:
                    dx, dy, dth, rms, frac = r
                    drift_xy = math.hypot(rel_odom[0] - dx, rel_odom[1] - dy)
                    drift_yaw = math.degrees(wrap(rel_odom[2] - dth))
                    txt += (f'; LiDAR (ICP, khớp {frac * 100:.0f}% điểm, rms {rms * 100:.1f} cm): trôi odometry '
                            f'{drift_xy * 100:.1f} cm, {drift_yaw:+.1f}°')
                    if abs(drift_yaw) > 3.0:
                        txt += ' -> TRÔI YAW LỚN (> 3°): CHƯA ĐẠT, báo kỹ sư trước khi sang Bước 4'
            except Exception as e:  # noqa: BLE001
                txt += f' (không so khớp LiDAR được: {type(e).__name__})'
        rows.append(('Xoay 360° và đẩy 1 vòng phòng', 'Xem mục 5.5', txt))
    else:
        rows.append(('Covariance sau khi chạy thẳng 2 m', '—', 'chạy lại với -p interactive:=true'))
        rows.append(('Xoay 360° và đẩy 1 vòng phòng', 'Xem mục 5.5', 'chạy lại với -p interactive:=true'))

    md = '## Bước 3b - odometry\n\n' + table(rows, ['Phép kiểm tra', 'Thiết kế / kỳ vọng', 'Kết quả đo'])
    print('\n' + md)
    os.makedirs(RUN_DIR, exist_ok=True)
    path = os.path.join(RUN_DIR, f'odom_check_{stamp_str()}.md')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(md + '\n')
    print(f'\nĐã lưu: {path}')
    ex.shutdown()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
