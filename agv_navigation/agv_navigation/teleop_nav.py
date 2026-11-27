"""Bước 6: lái tay xe qua ĐÚNG đường lệnh của Nav2 (Twist /nav2/cmd_vel -> mode 0x07), để nghiệm thu
"điều khiển được robot bằng teleop" mà vẫn đi qua mọi lớp an toàn của mode 0x07 (watchdog 0.5 s, odom, LiDAR,
nav_pause, external_pause).

    ros2 run agv_navigation teleop_nav                    # mặc định tối đa 0.15 m/s, 0.50 rad/s
    ros2 run agv_navigation teleop_nav --ros-args -p max_v:=0.10

Phím:  w / x : tăng / giảm tốc độ tiến (bước 0.05 m/s)     a / d : quay trái / phải (bước 0.10 rad/s)
       s hoặc SPACE : DỪNG (v = w = 0)                       q hoặc Ctrl+C : thoát (xe dừng, về 0x01)
Xe giữ tốc độ đã đặt (như teleop_twist_keyboard). Không bấm phím nào 'idle_stop' giây -> tự dừng.
Điều kiện: Nav2 KHÔNG chạy, App lái đã Disconnect, IMU calib xong, khu vực trống, có người cầm nút dừng.
"""
import os
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Int8

from agv_navigation.common import find_node, get_remote_params, wait_node


class Teleop(Node):
    def __init__(self):
        super().__init__('teleop_nav')
        self.declare_parameter('max_v', 0.15)
        self.declare_parameter('max_w', 0.50)
        self.declare_parameter('idle_stop', 15.0)
        self.v = 0.0
        self.w = 0.0
        self.foreign = None
        self.mode_pub = self.create_publisher(Int8, '/robot_mode', 10)
        self.cmd_pub = self.create_publisher(Twist, '/nav2/cmd_vel', 10)
        self.create_subscription(Int8, '/robot_mode', self._mode, 10)
        self.imu_status = None
        self.create_subscription(Int8, '/imu/status', lambda m: setattr(self, 'imu_status', int(m.data)), 10)

    def _mode(self, m):
        if int(m.data) != 7:
            self.foreign = (time.monotonic(), int(m.data))

    def send(self, hold=True):
        if hold:
            self.mode_pub.publish(Int8(data=7))
        t = Twist()
        t.linear.x = float(self.v)
        t.angular.z = float(self.w)
        self.cmd_pub.publish(t)


def main():
    rclpy.init()
    n = Teleop()
    t_end = time.time() + 8.0          # chờ DDS discovery + tin /imu/status đầu tiên
    while time.time() < t_end and (n.imu_status is None or time.time() < t_end - 6.5):
        rclpy.spin_once(n, timeout_sec=0.1)
    ctrl = wait_node(n, 'robot_main_controller')
    params = get_remote_params(n, ctrl) if ctrl else None
    problems = []
    if not params or 'nav_cmd_topic' not in params:
        problems.append('robot_main_controller chưa có mode 0x07 (cài stage2 + restart agv.service)')
    if find_node(n, 'velocity_smoother') or find_node(n, 'controller_server'):
        problems.append('Nav2 đang chạy: tắt Nav2 trước (2 nguồn cùng phát /nav2/cmd_vel)')
    if n.imu_status != 3:
        problems.append(f'imu/status = {n.imu_status} (phải = 3)')
    if n.foreign:
        problems.append(f'có node khác gửi robot_mode = {n.foreign[1]} (App lái đang kết nối?) -> Disconnect App')
    if problems:
        print('KHÔNG chạy teleop:\n  - ' + '\n  - '.join(problems))
        n.destroy_node()
        rclpy.shutdown()
        return 2
    if params.get('nav_use_external_pause', True):
        print('Lưu ý: nav_use_external_pause = true -> nếu camera proximity không gửi tin, xe sẽ đứng yên.')
    ans = input('AN TOÀN: khu vực trống >= 2 m quanh xe, có người cầm nút dừng? Gõ OK để bắt đầu: ')
    if ans.strip().upper() != 'OK':
        print('Đã huỷ.')
        n.destroy_node()
        rclpy.shutdown()
        return 1
    max_v = float(n.get_parameter('max_v').value)
    max_w = float(n.get_parameter('max_w').value)
    idle = float(n.get_parameter('idle_stop').value)
    print(__doc__.split('Phím:')[1].split('Điều kiện')[0])
    old = termios.tcgetattr(sys.stdin)
    last_key = time.monotonic()
    next_pub = 0.0
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.0)
            if select.select([sys.stdin], [], [], 0.02)[0]:
                k = os.read(sys.stdin.fileno(), 1).decode('utf-8', 'ignore').lower()   # đọc thô, không qua bộ đệm
                last_key = time.monotonic()
                if k in ('q', '\x03'):
                    break
                if k == 'w':
                    n.v = min(max_v, round(n.v + 0.05, 2))
                elif k == 'x':
                    n.v = max(-max_v, round(n.v - 0.05, 2))
                elif k == 'a':
                    n.w = min(max_w, round(n.w + 0.10, 2))
                elif k == 'd':
                    n.w = max(-max_w, round(n.w - 0.10, 2))
                elif k in ('s', ' '):
                    n.v = n.w = 0.0
            now = time.monotonic()
            if now - last_key > idle and (n.v or n.w):
                n.v = n.w = 0.0
                print(f'\r[không bấm phím {idle:.0f} s -> DỪNG]                    ')
            if n.foreign and now - n.foreign[0] < 0.5:
                n.v = n.w = 0.0
                print(f'\r[App/PLC gửi robot_mode = {n.foreign[1]} -> DỪNG, thoát]  ')
                break
            if now >= next_pub:
                n.send()
                next_pub = now + 0.05            # 20 Hz
                sys.stdout.write(f'\r  v = {n.v:+.2f} m/s   w = {n.w:+.2f} rad/s   ')
                sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        n.v = n.w = 0.0
        for _ in range(5):
            n.send(hold=False)
            n.mode_pub.publish(Int8(data=1))
            time.sleep(0.05)
        print('\nĐã dừng xe, về 0x01.')
        n.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
