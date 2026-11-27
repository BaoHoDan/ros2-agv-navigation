"""Bước 7: đo tốc độ xoay tại chỗ nhỏ nhất xe thực sự quay được (giáo án: "tốc độ quay tối thiểu khoảng
0.2 rad/s, phải kiểm chứng thực nghiệm"). Cấp L2: XE TRÊN SÀN, xoay tại chỗ quanh trục bánh sau.

    ros2 run agv_navigation rot_min_check
    ros2 run agv_navigation rot_min_check --ros-args -p speeds:="[0.05, 0.1, 0.15, 0.2, 0.25, 0.3]"

Với mỗi tốc độ w: xoay trái 3 s, dừng, xoay phải 3 s, dừng (xe về gần hướng cũ); đo tốc độ quay thật từ
/odom/filtered (IMU). Kết luận: w nhỏ nhất mà xe quay được >= 80% lệnh ở cả 2 chiều -> điền nav_w_min_turn.
AN TOÀN: góc đầu xe quét bán kính 0.62 m quanh trục bánh sau -> trống >= 1.5 m quanh xe; người cầm nút dừng.
Điều kiện: đã cài stage2, Nav2 KHÔNG chạy, App lái Disconnect, imu/status = 3.
"""
import os
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Int8

from agv_navigation.common import stop_spin_and_exit, RUN_DIR, find_node, get_remote_params, stamp_str, table, wait_node, wrap, yaw_from_quat


class RotCheck(Node):
    def __init__(self):
        super().__init__('rot_min_check')
        self.declare_parameter('speeds', [0.05, 0.10, 0.15, 0.20, 0.25, 0.30])
        self.declare_parameter('seconds', 3.0)
        self.lock = threading.Lock()
        self.yaws = []                      # (t, yaw liên tục)
        self.last_raw = None
        self.unwrapped = 0.0
        self.imu_status = None
        self.foreign = None
        self.hold = False
        self.cmd = None
        self.mode_pub = self.create_publisher(Int8, '/robot_mode', 10)
        self.cmd_pub = self.create_publisher(Twist, '/nav2/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom/filtered', self._odom, 50)
        self.create_subscription(Int8, '/imu/status', lambda m: setattr(self, 'imu_status', int(m.data)), 10)
        self.create_subscription(Int8, '/robot_mode', self._mode, 10)
        self.create_timer(0.05, self._tick)

    def _odom(self, m):
        y = yaw_from_quat(m.pose.pose.orientation)
        with self.lock:
            if self.last_raw is not None:
                self.unwrapped += wrap(y - self.last_raw)
            self.last_raw = y
            self.yaws.append((time.monotonic(), self.unwrapped))

    def _mode(self, m):
        if int(m.data) != 7:
            self.foreign = (time.monotonic(), int(m.data))

    def _tick(self):
        if self.hold:
            self.mode_pub.publish(Int8(data=7))
        if self.cmd is not None:
            t = Twist()
            t.angular.z = float(self.cmd)
            self.cmd_pub.publish(t)

    def rate(self, t0, t1):
        with self.lock:
            pts = [p for p in self.yaws if t0 <= p[0] <= t1]
        if len(pts) < 5:
            return None
        return (pts[-1][1] - pts[0][1]) / (pts[-1][0] - pts[0][0])


def main():
    rclpy.init()
    n = RotCheck()
    ex = SingleThreadedExecutor()
    ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()

    def finish(code):
        n.cmd = None
        n.hold = False
        for _ in range(5):
            n.cmd_pub.publish(Twist())
            n.mode_pub.publish(Int8(data=1))
            time.sleep(0.05)
        stop_spin_and_exit(ex, th, n, code)
        return code

    t_end = time.time() + 8.0          # chờ DDS discovery + tin /imu/status đầu tiên
    while time.time() < t_end and (n.imu_status is None or time.time() < t_end - 6.5):
        time.sleep(0.1)
    ctrl = wait_node(n, 'robot_main_controller')
    params = get_remote_params(n, ctrl) if ctrl else None
    problems = []
    if not params or 'nav_cmd_topic' not in params:
        problems.append('robot_main_controller chưa có mode 0x07 (cài stage2 + restart agv.service)')
    if find_node(n, 'velocity_smoother') or find_node(n, 'controller_server'):
        problems.append('Nav2 đang chạy: tắt Nav2 trước')
    if n.imu_status != 3:
        problems.append(f'imu/status = {n.imu_status} (phải = 3)')
    if n.foreign:
        problems.append(f'có node khác gửi robot_mode = {n.foreign[1]} (App lái đang kết nối?)')
    if problems:
        print('KHÔNG chạy:\n  - ' + '\n  - '.join(problems))
        return finish(2)
    wmin_now = float(params.get('nav_w_min_turn', 0.0) or 0.0)
    if wmin_now > 0:
        print(f'LỖI: nav_w_min_turn đang = {wmin_now} (lệnh nhỏ bị nâng lên). Đặt 0.0 trong robot_params.yaml, '
              'build robot_bringup, restart agv.service rồi đo lại.')
        return finish(2)
    ans = input('AN TOÀN: xe trên sàn, trống >= 1.5 m quanh xe, có người cầm nút dừng? Gõ OK để bắt đầu: ')
    if ans.strip().upper() != 'OK':
        print('Đã huỷ.')
        return finish(1)
    secs = float(n.get_parameter('seconds').value)
    rows, best = [], None
    n.hold = True
    time.sleep(0.5)
    for w in [float(s) for s in n.get_parameter('speeds').value]:
        res = []
        for sign in (1.0, -1.0):
            print(f'  lệnh w = {sign * w:+.2f} rad/s ...')
            n.cmd = sign * w
            t0 = time.monotonic()
            time.sleep(secs)
            r = n.rate(t0 + 1.0, time.monotonic())     # bỏ 1 s đầu (tăng tốc)
            n.cmd = 0.0
            time.sleep(1.0)
            res.append(r)
        if None in res:
            rows.append((f'{w:.2f}', '—', '—', 'không có odom'))
            continue
        left, right = res[0], -res[1]
        ratio = min(left / w, right / w)
        ok = ratio >= 0.8
        rows.append((f'{w:.2f}', f'{left:+.3f}', f'{right:+.3f}', f'{max(ratio, 0.0) * 100:.0f}% ' + ('QUAY ĐƯỢC' if ok else 'chưa')))
        if ok and best is None:
            best = w
    n.cmd = 0.0
    md = ('## Bước 7 - tốc độ xoay tại chỗ nhỏ nhất\n\n'
          + table(rows, ['Lệnh w (rad/s)', 'Thật, quay trái', 'Thật, quay phải', 'Tỉ lệ nhỏ nhất']))
    if best is None:
        md += '\n\nKhông mức nào đạt 80%: kiểm tra bánh/động cơ, thử lại với speeds lớn hơn.'
    else:
        md += (f'\n\nKẾT LUẬN: xe xoay tại chỗ được từ {best:.2f} rad/s. Đề xuất:\n'
               f'  robot_params.yaml (robot_main_controller):  nav_w_min_turn: {best:.2f}\n'
               f'  navigation.launch.py giữ w_max >= {max(best, 0.40):.2f}; rotate_to_heading_angular_vel >= {best:.2f}')
    print('\n' + md)
    os.makedirs(RUN_DIR, exist_ok=True)
    path = os.path.join(RUN_DIR, f'rot_min_check_{stamp_str()}.md')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(md + '\n')
    print(f'\nĐã lưu: {path}')
    return finish(0 if best is not None else 1)


if __name__ == '__main__':
    raise SystemExit(main())
