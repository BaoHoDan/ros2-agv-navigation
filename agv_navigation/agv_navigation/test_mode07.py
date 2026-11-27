"""Nghiệm thu Bước 6 (mode 0x07) ở cấp L1: XE KÊ BÁNH, bánh quay tự do, không chạm sàn.

    ros2 run agv_navigation test_mode07

Công cụ tự giữ robot_mode = 7, gửi Twist lên /nav2/cmd_vel và đo lệnh bánh trên /cmd_vel [id, wL, wR]:
  1. đi thẳng v = 0.10 m/s        -> [2, 2.857, 2.857] rad/s
  2. xoay tại chỗ w = 0.50 rad/s   -> wL = -3.75, wR = +3.75 rad/s
  3. lệnh quá lớn v = 1.0          -> kẹp 0.30 m/s (wL = wR = 8.571)
  4. ngừng gửi Twist               -> bánh về 0 trong <= nav_cmd_timeout (0.5 s)
  5. /agv/nav_pause = true         -> bánh về 0 trong <= 0.1 s; nhả ra -> chạy lại
  6. ngừng giữ robot_mode = 7      -> bánh về 0 trong <= nav_mode_timeout (1.0 s)
Điều kiện: Nav2 KHÔNG chạy, App lái đã NGẮT KẾT NỐI, IMU đã calib xong (imu/status = 3).
Kết quả lưu ~/agv_runs/test_mode07_<thời gian>.md
"""
import os
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray, Int8

from agv_navigation.common import RUN_DIR, get_remote_params, stamp_str, table, wait_node

R, L = 0.035, 0.2625


class Tester(Node):
    def __init__(self):
        super().__init__('test_mode07')
        self.declare_parameter('yes', False)           # bỏ qua câu hỏi xác nhận kê bánh (chỉ dùng khi chạy tự động)
        self.lock = threading.Lock()
        self.wheels = []                                # (t, id, wL, wR)
        self.imu_status = None
        self.ext_pause = None
        self.foreign_modes = []
        self.hold_mode = False
        self.twist = None                               # (v, w) đang gửi, None = không gửi
        self.mode_pub = self.create_publisher(Int8, '/robot_mode', 10)
        self.twist_pub = self.create_publisher(Twist, '/nav2/cmd_vel', 10)
        self.pause_pub = self.create_publisher(Bool, '/agv/nav_pause', 10)
        self.create_subscription(Float32MultiArray, '/cmd_vel', self._wheel, 50)
        self.create_subscription(Int8, '/imu/status', lambda m: setattr(self, 'imu_status', int(m.data)), 10)
        self.create_subscription(Bool, '/external_pause_request', lambda m: setattr(self, 'ext_pause', m.data), 10)
        self.create_subscription(Int8, '/robot_mode', self._mode, 10)
        self.create_timer(0.1, self._mode_tick)
        self.create_timer(0.05, self._twist_tick)       # 20 Hz như velocity_smoother

    def _wheel(self, m):
        if len(m.data) >= 3:
            with self.lock:
                self.wheels.append((time.monotonic(), float(m.data[0]), float(m.data[1]), float(m.data[2])))

    def _mode(self, m):
        if int(m.data) != 7:
            self.foreign_modes.append((time.monotonic(), int(m.data)))

    def _mode_tick(self):
        if self.hold_mode:
            self.mode_pub.publish(Int8(data=7))

    def _twist_tick(self):
        if self.twist is not None:
            msg = Twist()
            msg.linear.x, msg.angular.z = float(self.twist[0]), float(self.twist[1])
            self.twist_pub.publish(msg)

    def between(self, t0, t1):
        with self.lock:
            return [w for w in self.wheels if t0 <= w[0] <= t1]

    def first_zero_after(self, t0, t1):
        for t, _, a, b in self.between(t0, t1):
            if abs(a) < 1e-3 and abs(b) < 1e-3:
                return t - t0
        return None


def main():
    rclpy.init()
    n = Tester()
    ex = SingleThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    rows = []

    def finish(code):
        n.twist = None
        n.hold_mode = False
        for _ in range(3):
            n.mode_pub.publish(Int8(data=1))
            n.pause_pub.publish(Bool(data=False))
            time.sleep(0.05)
        time.sleep(0.2)
        ex.shutdown()
        n.destroy_node()
        rclpy.try_shutdown()
        return code

    print('Kiểm tra điều kiện ...')
    t_end = time.time() + 8.0          # chờ DDS discovery + tin /imu/status đầu tiên
    while time.time() < t_end and (n.imu_status is None or time.time() < t_end - 6.5):
        time.sleep(0.1)
    ctrl = wait_node(n, 'robot_main_controller')
    params = get_remote_params(n, ctrl) if ctrl else None
    if not params or 'nav_cmd_topic' not in params:
        print('LỖI: robot_main_controller chưa có mode 0x07 (chưa cài giai đoạn 2 / chưa restart agv.service)')
        return finish(2)
    if any('controller_server' in x or 'velocity_smoother' in x for x, _ in n.get_node_names_and_namespaces()):
        print('LỖI: Nav2 đang chạy - tắt Nav2 trước khi chạy bài test này')
        return finish(2)
    if n.imu_status != 3:
        print(f'LỖI: imu/status = {n.imu_status} (phải = 3: IMU calib xong)')
        return finish(2)
    if n.foreign_modes:
        print(f'LỖI: có node khác đang gửi robot_mode = {n.foreign_modes[-1][1]} (App lái đang kết nối?) -> '
              'bấm Disconnect trên App rồi chạy lại')
        return finish(2)
    if params.get('nav_use_external_pause', True) and n.ext_pause is not False:
        print('LỖI: nav_use_external_pause = true nhưng external_pause_request đang '
              f'{n.ext_pause} (camera proximity không gửi tin) -> mode 0x07 sẽ luôn dừng.\n'
              '  Cách 1: bật hệ camera proximity (Pi#2) rồi chạy lại.\n'
              '  Cách 2 (chỉ cho bài test kê bánh): đặt nav_use_external_pause: false trong robot_params.yaml,\n'
              '          build robot_bringup, restart agv.service, ghi vào biên bản; test xong đổi lại true.')
        return finish(2)
    print(f"Tham số: nav_cmd_timeout={params.get('nav_cmd_timeout')} s, nav_mode_timeout={params.get('nav_mode_timeout')} s, "
          f"nav_v_max={params.get('nav_v_max')} m/s, nav_w_max={params.get('nav_w_max')} rad/s, "
          f"nav_use_external_pause={params.get('nav_use_external_pause')}")
    if not n.get_parameter('yes').value:
        ans = input('\nAN TOÀN: xe đã KÊ BÁNH (2 bánh không chạm sàn), có người cầm nút dừng? Gõ KE BANH để chạy: ')
        if ans.strip().upper() != 'KE BANH':
            print('Đã huỷ.')
            return finish(1)
    timeout = float(params.get('nav_cmd_timeout', 0.5))
    mode_timeout = float(params.get('nav_mode_timeout', 1.0))

    def phase(label, v, w, exp_l, exp_r, secs=2.0, tol=0.02):
        n.twist = (v, w)
        t0 = time.monotonic()
        time.sleep(secs)
        got = n.between(t0 + 0.5, time.monotonic())
        if not got:
            rows.append((label, f'[2, {exp_l:+.3f}, {exp_r:+.3f}]', 'không có /cmd_vel', 'LỖI'))
            return
        ids = {round(g[1]) for g in got}
        al = sum(g[2] for g in got) / len(got)
        ar = sum(g[3] for g in got) / len(got)
        ok = ids == {2} and abs(al - exp_l) <= tol * max(1.0, abs(exp_l)) and abs(ar - exp_r) <= tol * max(1.0, abs(exp_r))
        rows.append((label, f'[2, {exp_l:+.3f}, {exp_r:+.3f}]', f'[{"/".join(str(i) for i in sorted(ids))}, {al:+.3f}, {ar:+.3f}]',
                     'ĐẠT' if ok else 'LỖI'))

    n.hold_mode = True
    time.sleep(0.5)
    print('1/6 đi thẳng v = 0.10 m/s ...')
    phase('Đi thẳng v=0.10 m/s', 0.10, 0.0, 0.10 / R, 0.10 / R)
    print('2/6 xoay tại chỗ w = 0.50 rad/s ...')
    phase('Xoay w=0.50 rad/s', 0.0, 0.50, -0.50 * L / R, 0.50 * L / R)
    print('3/6 lệnh quá lớn v = 1.0 m/s ...')
    vmax = float(params.get('nav_v_max', 0.30))
    phase(f'Kẹp v=1.0 -> {vmax}', 1.0, 0.0, vmax / R, vmax / R)

    print('4/6 ngừng gửi Twist ...')
    n.twist = (0.10, 0.0)
    time.sleep(1.0)
    t0 = time.monotonic()
    n.twist = None
    time.sleep(timeout + 1.0)
    z = n.first_zero_after(t0, time.monotonic())
    rows.append(('Ngừng gửi Twist (watchdog)', f'bánh = 0 trong <= {timeout:.1f} s',
                 'KHÔNG DỪNG' if z is None else f'bánh = 0 sau {z:.2f} s',
                 'ĐẠT' if z is not None and z <= timeout + 0.1 else 'LỖI'))

    print('5/6 /agv/nav_pause ...')
    n.twist = (0.10, 0.0)
    time.sleep(1.0)
    t0 = time.monotonic()
    n.pause_pub.publish(Bool(data=True))
    time.sleep(1.0)
    z = n.first_zero_after(t0, time.monotonic())
    held = n.between(t0 + 0.2, time.monotonic())
    still = any(abs(w[2]) > 1e-3 for w in held)
    t1 = time.monotonic()
    n.pause_pub.publish(Bool(data=False))
    time.sleep(1.0)
    resumed = [w for w in n.between(t1, time.monotonic()) if abs(w[2] - 0.10 / R) < 0.1]
    t_res = resumed[0][0] - t1 if resumed else None
    ok = z is not None and z <= 0.15 and not still and t_res is not None and t_res <= 0.3
    rows.append(('nav_pause = true / false', 'dừng <= 0.1 s, nhả ra chạy lại',
                 ('KHÔNG DỪNG' if z is None else f'dừng sau {z:.2f} s') + ('' if not still else ', có lúc vẫn quay')
                 + (f', chạy lại sau {t_res:.2f} s' if t_res is not None else ', KHÔNG chạy lại'),
                 'ĐẠT' if ok else 'LỖI'))

    print('6/6 ngừng giữ robot_mode = 7 ...')
    time.sleep(0.5)
    t0 = time.monotonic()
    n.hold_mode = False
    time.sleep(mode_timeout + 1.0)
    z = n.first_zero_after(t0, time.monotonic())
    rows.append(('Không còn robot_mode = 7', f'bánh = 0 trong <= {mode_timeout:.1f} s',
                 'KHÔNG DỪNG' if z is None else f'bánh = 0 sau {z:.2f} s',
                 'ĐẠT' if z is not None and z <= mode_timeout + 0.15 else 'LỖI'))
    n.twist = None

    md = '## Bước 6 - nghiệm thu mode 0x07 (L1, kê bánh)\n\n' + table(rows, ['Phép thử', 'Kỳ vọng', 'Đo được', 'Kết quả'])
    print('\n' + md)
    os.makedirs(RUN_DIR, exist_ok=True)
    path = os.path.join(RUN_DIR, f'test_mode07_{stamp_str()}.md')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(md + '\n')
    print(f'\nĐã lưu: {path}')
    return finish(0 if all(r[3] == 'ĐẠT' for r in rows) else 1)


if __name__ == '__main__':
    raise SystemExit(main())
