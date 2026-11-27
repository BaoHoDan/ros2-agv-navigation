"""Bước 8: tự động chạy demo A -> B (lặp, có thể quay về B -> A), đo sai số, thời gian, khe hở, CPU/RAM/nhiệt,
ghi rosbag. CHỈ chạy khi người vận hành gõ lệnh (không bao giờ tự chạy lúc bật máy).

    # 3 lượt không vật cản, mỗi lượt tự quay về A:
    ros2 run agv_navigation demo_runner --ros-args -p runs:=3 -p round_trip:=true -p label:=khong_vat_can
    # 5 lượt có thùng, dừng chờ Enter giữa các lượt để đặt / đổi chỗ thùng (gõ ghi chú, vd "thung giua"):
    ros2 run agv_navigation demo_runner --ros-args -p runs:=5 -p round_trip:=true -p prompt_between:=true -p label:=co_thung

Trước đó: bringup.launch.py đang chạy, agv_preflight step:=7 không có LỖI, App lái đã Disconnect
(hoặc App đang ở chế độ NAV2 0x07). Xe đứng ở điểm start (mặc định A).

Chuyển mode 0x07: nav_mode_gate (chạy cùng Nav2) tự giữ robot_mode = 7 khi có goal; demo_runner kiểm tra gate
thật sự đã cho phép (/agv/nav_gate_active), nếu không -> huỷ goal và báo lý do.
DỪNG AN TOÀN - huỷ goal + đưa về 0x01 khi:
  - Ctrl+C;
  - /agv/nav_pause = true  (ros2 run agv_navigation nav_pause on | off);
  - /external_pause_request = true hoặc mất tín hiệu > 1 s, nếu robot_main_controller bật nav_use_external_pause
    (watch_external_pause:=auto, mặc định). Nhả pause -> gửi lại goal, chạy tiếp (resume_after_pause).
Ghi nhận mỗi chặng: kết quả, thời gian, sai số vị trí / góc (theo AMCL), khe hở nhỏ nhất thân xe - vật cản
(từ /scan), độ lệch ngang lớn nhất khỏi đường thẳng (bằng chứng đi vòng), quãng đường, recovery, pause,
CPU tb / max, RAM max, nhiệt max. Kết quả: ~/agv_runs/demo_<thời gian>_<label>/ket_qua.md, ket_qua.csv, luot_k/ (rosbag)
"""
import math
import os
import signal
import subprocess
import threading
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, Int8
from tf2_ros import Buffer, TransformListener

from agv_navigation import sysmon
from agv_navigation.common import POSES_FILE, RUN_DIR, get_remote_params, load_poses, quat_from_yaw, \
    sensor_qos, stamp_str, table, wait_node, wrap, yaw_from_quat

STATUS = {GoalStatus.STATUS_SUCCEEDED: 'ĐẾN NƠI', GoalStatus.STATUS_ABORTED: 'THẤT BẠI',
          GoalStatus.STATUS_CANCELED: 'ĐÃ HUỶ'}
BAG_TOPICS = ['/scan', '/tf', '/tf_static', '/odom/filtered', '/amcl_pose', '/plan', '/local_plan',
              '/nav2/cmd_vel', '/cmd_vel', '/robot_mode', '/agv/nav_pause', '/agv/nav_gate_active',
              '/external_pause_request', '/telemetry_data']
FP = (-0.06, 0.54, -0.30, 0.30)      # footprint: x_min, x_max, y_min, y_max (base_link)


class DemoRunner(Node):
    def __init__(self):
        super().__init__('demo_runner')
        p = self.declare_parameter
        p('poses_file', POSES_FILE)
        p('start', 'A')
        p('goal', 'B')
        p('runs', 1)
        p('round_trip', False)
        p('prompt_between', False)
        p('pause_between', 3.0)
        p('pause_topic', '/agv/nav_pause')
        p('watch_external_pause', 'auto')       # auto | true | false
        p('resume_after_pause', True)
        p('wait_imu', True)
        p('record_bag', True)
        p('bag_topics', BAG_TOPICS)
        p('out_dir', RUN_DIR)
        p('goal_timeout', 180.0)
        p('label', '')
        self.lock = threading.Lock()
        self.nav_pause = False
        self.ext_pause = None
        self.ext_t = 0.0
        self.watch_ext = False
        self.paused = False
        self.pause_reason = ''
        self.speed = 0.0
        self.imu_seen = False
        self.feedback = None
        self.gate_active = False
        self.gate_seen_true = False
        self.measuring = False
        self.min_clear = float('inf')
        self.laser_tf = None
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        qos = sensor_qos()
        self.mode_pub = self.create_publisher(Int8, '/robot_mode', 10)
        self.create_subscription(Odometry, '/odom/filtered', self._odom, qos)
        self.create_subscription(Imu, '/imu/data', lambda m: setattr(self, 'imu_seen', True), qos)
        self.create_subscription(LaserScan, '/scan', self._scan, qos)
        self.create_subscription(Bool, '/agv/nav_gate_active', self._gate, 10)
        self.create_subscription(Bool, '/external_pause_request', self._ext, 10)
        pt = self.get_parameter('pause_topic').value
        if pt:
            self.create_subscription(Bool, pt, self._nav_pause, 10)
        self.create_timer(0.1, self._update_pause)

    # ------------------------------------------------------------------ callback
    def _odom(self, m):
        with self.lock:
            self.speed = math.hypot(m.twist.twist.linear.x, m.twist.twist.angular.z * 0.3)

    def _nav_pause(self, m):
        self.nav_pause = bool(m.data)

    def _ext(self, m):
        self.ext_pause = bool(m.data)
        self.ext_t = time.monotonic()

    def _gate(self, m):
        self.gate_active = bool(m.data)
        if m.data:
            self.gate_seen_true = True

    def _update_pause(self):
        reason = ''
        if self.nav_pause:
            reason = '/agv/nav_pause = true'
        elif self.watch_ext:
            if self.ext_pause is None or time.monotonic() - self.ext_t > 1.0:
                reason = 'mất tín hiệu /external_pause_request > 1 s'
            elif self.ext_pause:
                reason = '/external_pause_request = true (camera)'
        with self.lock:
            self.paused = reason != ''
            self.pause_reason = reason

    def _scan(self, m):
        """Khe hở nhỏ nhất giữa hình chữ nhật thân xe và mọi điểm laser (khi đang đo một chặng)."""
        if not self.measuring:
            return
        if self.laser_tf is None:
            try:
                t = self.tf_buffer.lookup_transform('base_link', m.header.frame_id, Time(),
                                                    timeout=Duration(seconds=0.2))
            except Exception:  # noqa: BLE001
                return
            self.laser_tf = (t.transform.translation.x, t.transform.translation.y, yaw_from_quat(t.transform.rotation))
        tx, ty, tyaw = self.laser_tf
        r = np.asarray(m.ranges, dtype=np.float64)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment
        ok = np.isfinite(r) & (r >= max(m.range_min, 0.05)) & (r <= 3.0)
        if not ok.any():
            return
        xb = tx + r[ok] * np.cos(a[ok] + tyaw)
        yb = ty + r[ok] * np.sin(a[ok] + tyaw)
        dx = np.maximum(np.maximum(FP[0] - xb, 0.0), xb - FP[1])
        dy = np.maximum(np.maximum(FP[2] - yb, 0.0), yb - FP[3])
        d = float(np.min(np.hypot(dx, dy)))
        with self.lock:
            self.min_clear = min(self.min_clear, d)

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time(), timeout=Duration(seconds=0.5))
        except Exception:  # noqa: BLE001
            return None
        tr = t.transform.translation
        return tr.x, tr.y, yaw_from_quat(t.transform.rotation)

    def drop_to_stop_mode(self):
        """Đưa robot_main_controller về 0x01 ngay (không chờ nav_mode_timeout 1 s)."""
        for _ in range(3):
            self.mode_pub.publish(Int8(data=1))
            time.sleep(0.03)


def wait_future(fut, timeout, stop=None):
    t_end = time.time() + timeout
    while not fut.done() and time.time() < t_end:
        if stop is not None and stop():
            return False
        time.sleep(0.02)
    return fut.done()


class Runner:
    def __init__(self, node):
        self.n = node
        self.stop_all = False
        self.handle = None
        self.rows = []
        self.bag = None
        self.note = ''

    # ------------------------------------------------------------------ chuẩn bị
    def prepare(self):
        n = self.n
        poses = load_poses(n.get_parameter('poses_file').value)
        self.start_key, self.goal_key = n.get_parameter('start').value, n.get_parameter('goal').value
        for k in (self.start_key, self.goal_key):
            if k not in poses:
                raise SystemExit(f'LỖI: không có điểm {k} trong {n.get_parameter("poses_file").value} '
                                 f'(ros2 run agv_navigation save_pose {k})')
        self.poses = poses
        if n.get_parameter('wait_imu').value:
            print('Chờ /imu/data (IMU calib xong) ...')
            t_end = time.time() + 120
            while not n.imu_seen and time.time() < t_end and not self.stop_all:
                time.sleep(0.2)
            if not n.imu_seen:
                print('CẢNH BÁO: chưa thấy /imu/data sau 120 s, vẫn chạy tiếp')
        print('Chờ Nav2 (action navigate_to_pose) ...')
        if not n.client.wait_for_server(timeout_sec=60.0):
            raise SystemExit('LỖI: không thấy action server navigate_to_pose - Nav2 (bringup.launch.py) đã chạy chưa?')
        print('Chờ định vị (TF map -> base_link) ...')
        t_end = time.time() + 30
        while n.robot_pose() is None and time.time() < t_end:
            time.sleep(0.2)
        if n.robot_pose() is None:
            raise SystemExit('LỖI: chưa có TF map -> base_link (AMCL chưa định vị?)')
        if wait_node(n, 'nav_mode_gate') is None:
            raise SystemExit('LỖI: nav_mode_gate không chạy (bringup.launch.py / navigation.launch.py tự chạy nó)')
        # theo dõi external_pause_request theo đúng cấu hình của mode 0x07
        mode = str(n.get_parameter('watch_external_pause').value).strip().lower()
        if mode == 'auto':
            ctrl = wait_node(n, 'robot_main_controller')
            params = get_remote_params(n, ctrl) if ctrl else None
            if not params or 'nav_cmd_topic' not in params:
                raise SystemExit('LỖI: robot_main_controller chưa có mode 0x07 (cài stage2 + restart agv.service)')
            n.watch_ext = bool(params.get('nav_use_external_pause', True))
        else:
            n.watch_ext = mode in ('1', 'true', 'yes', 'on')
        print('Theo dõi /external_pause_request: ' + ('CÓ' if n.watch_ext else 'KHÔNG (nav_use_external_pause = false)'))
        time.sleep(1.2)
        if n.paused:
            print(f'Đang PAUSE ({n.pause_reason}) - xe sẽ chờ tới khi được phép chạy.')
        here = n.robot_pose()
        s = self.poses[self.start_key]
        d0 = math.hypot(here[0] - s['x'], here[1] - s['y'])
        if d0 > 0.30:
            print(f'CẢNH BÁO: xe đang cách điểm {self.start_key} {d0:.2f} m (theo AMCL). Lượt đầu sẽ đi từ chỗ hiện tại.')
        self.out = os.path.join(os.path.expanduser(n.get_parameter('out_dir').value),
                                'demo_' + stamp_str() + ('_' + n.get_parameter('label').value
                                                         if n.get_parameter('label').value else ''))
        os.makedirs(self.out, exist_ok=True)

    # ------------------------------------------------------------------ rosbag
    def bag_start(self, name):
        if not self.n.get_parameter('record_bag').value:
            return
        path = os.path.join(self.out, name)
        cmd = ['ros2', 'bag', 'record', '-o', path] + list(self.n.get_parameter('bag_topics').value)
        self.bag = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                    start_new_session=True)

    def bag_stop(self):
        if self.bag is None:
            return
        try:
            os.killpg(self.bag.pid, signal.SIGINT)
            self.bag.wait(timeout=10)
        except Exception:  # noqa: BLE001
            self.bag.kill()
        self.bag = None

    # ------------------------------------------------------------------ 1 chặng
    def goal_msg(self, key):
        p = self.poses[key]
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.header.stamp = self.n.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = p['x'], p['y']
        q = quat_from_yaw(p['yaw'])
        g.pose.pose.orientation.x, g.pose.pose.orientation.y, g.pose.pose.orientation.z, g.pose.pose.orientation.w = q
        return g

    def _cancel_and_stop(self, res):
        if self.handle is not None:
            self.handle.cancel_goal_async()
        wait_future(res, 5.0)
        self.n.drop_to_stop_mode()

    def leg(self, run, src, dst):
        n = self.n
        label = f'{run}: {src}->{dst}'
        print(f'\n=== Lượt {label} ===')
        mon = sysmon.Monitor(1.0).start()
        t0 = time.time()
        pauses, stop_times, recov, status = 0, [], 0, None
        timeout = float(n.get_parameter('goal_timeout').value)
        track = []
        with n.lock:
            n.min_clear = float('inf')
        n.measuring = True
        while status is None and not self.stop_all:
            if n.paused and not self.stop_all:
                print(f'  chờ được phép chạy ({n.pause_reason}) ...')
            while n.paused and not self.stop_all:          # đang pause: chưa gửi goal
                time.sleep(0.2)
            if self.stop_all:
                break
            n.gate_seen_true = False
            fut = n.client.send_goal_async(self.goal_msg(dst), feedback_callback=self._fb)
            if not wait_future(fut, 10.0) or not fut.result().accepted:
                status = 'BỊ TỪ CHỐI'
                break
            self.handle = fut.result()
            n.feedback = None
            res = self.handle.get_result_async()
            resend = False
            t_goal = time.time()
            last_track = 0.0
            while not res.done() and not self.stop_all:
                now = time.time()
                if now - last_track >= 0.2:
                    p = n.robot_pose()
                    if p:
                        track.append(p)
                    last_track = now
                if not n.gate_seen_true and now - t_goal > 3.0:
                    print('  nav_mode_gate KHÔNG cho Nav2 lái (App lái đang kết nối? control_source != 0?) '
                          '-> huỷ goal. Xem log của bringup.launch.py')
                    self._cancel_and_stop(res)
                    status = 'GATE CHẶN'
                    break
                if n.paused:
                    pauses += 1
                    tp = time.time()
                    print(f'  PAUSE ({n.pause_reason}): huỷ goal, chờ xe dừng ...')
                    self._cancel_and_stop(res)
                    while time.time() - tp < 5.0:
                        with n.lock:
                            sp = n.speed
                        if sp < 0.01:
                            break
                        time.sleep(0.05)
                    stop_times.append(time.time() - tp)
                    print(f'  xe dừng sau {stop_times[-1]:.2f} s')
                    if not n.get_parameter('resume_after_pause').value:
                        status = 'PAUSE'
                        break
                    resend = True     # vòng ngoài chờ nhả pause rồi gửi lại goal
                    break
                if now - t0 > timeout:
                    print('  QUÁ GIỜ: huỷ goal')
                    self._cancel_and_stop(res)
                    status = 'QUÁ GIỜ'
                    break
                time.sleep(0.05)
            if n.feedback is not None:
                recov += n.feedback.number_of_recoveries
            if status is None and not resend and res.done():
                st = res.result().status
                status = STATUS.get(st, f'mã {st}')
        n.measuring = False
        if self.stop_all and status is None:
            status = 'NGỪNG (Ctrl+C)'
        dur = time.time() - t0
        usage = mon.stop()
        time.sleep(0.5)
        pose = n.robot_pose()
        goal = self.poses[dst]
        if pose:
            e_xy = math.hypot(pose[0] - goal['x'], pose[1] - goal['y'])
            e_yaw = math.degrees(wrap(pose[2] - goal['yaw']))
            track.append(pose)
        else:
            e_xy = e_yaw = float('nan')
        # độ lệch ngang lớn nhất khỏi đoạn thẳng src -> dst, quãng đường đã đi
        s = self.poses[src]
        ax, ay, bx, by = s['x'], s['y'], goal['x'], goal['y']
        seg = math.hypot(bx - ax, by - ay) or 1e-6
        dev = max((abs((bx - ax) * (ay - p[1]) - (ax - p[0]) * (by - ay)) / seg for p in track), default=float('nan'))
        dist = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(track, track[1:]))
        with n.lock:
            clear = n.min_clear
        row = {'luot': run, 'chang': f'{src}->{dst}', 'ket_qua': status, 'ghi_chu': self.note,
               'thoi_gian_s': round(dur, 1), 'sai_so_cm': round(e_xy * 100, 1), 'sai_so_goc_deg': round(e_yaw, 1),
               'khe_ho_min_cm': round(clear * 100, 1) if math.isfinite(clear) else '',
               'lech_ngang_max_cm': round(dev * 100, 1) if math.isfinite(dev) else '',
               'quang_duong_m': round(dist, 2), 'recovery': recov, 'pause': pauses,
               'dung_sau_pause_s': ' '.join(f'{x:.2f}' for x in stop_times),
               'cpu_tb': usage['cpu_avg'], 'cpu_max': usage['cpu_max'], 'ram_max_mb': usage['ram_max_mb'],
               'nhiet_max': usage['temp_max']}
        self.rows.append(row)
        print(f"  {status}: {dur:.1f} s, sai số {row['sai_so_cm']} cm / {row['sai_so_goc_deg']}°, "
              f"khe hở min {row['khe_ho_min_cm']} cm, lệch ngang max {row['lech_ngang_max_cm']} cm, "
              f"CPU tb {usage['cpu_avg']}% max {usage['cpu_max']}%, RAM max {usage['ram_max_mb']} MB, "
              f"nhiệt max {usage['temp_max']}")
        self.handle = None
        return status

    def _fb(self, msg):
        self.n.feedback = msg.feedback

    def cancel(self):
        self.stop_all = True
        if self.handle is not None:
            try:
                self.handle.cancel_goal_async()
            except Exception:  # noqa: BLE001
                pass
        self.n.drop_to_stop_mode()

    # ------------------------------------------------------------------ cả buổi demo
    def run(self):
        n = self.n
        runs = int(n.get_parameter('runs').value)
        rt = n.get_parameter('round_trip').value
        for k in range(1, runs + 1):
            if self.stop_all:
                break
            self.note = ''
            if n.get_parameter('prompt_between').value:
                try:
                    self.note = input(f'\nLượt {k}: đặt / đổi thùng (xe đang ở {self.start_key}). '
                                      'Gõ ghi chú (vd: thung giua, thung lech trai) rồi Enter để chạy: ').strip()
                except EOFError:
                    pass
            elif k > 1:
                time.sleep(float(n.get_parameter('pause_between').value))
            if self.stop_all:
                break
            self.bag_start(f'luot_{k}')
            try:
                st = self.leg(k, self.start_key, self.goal_key)
                if rt and not self.stop_all and st == 'ĐẾN NƠI':
                    time.sleep(float(n.get_parameter('pause_between').value))
                    self.leg(k, self.goal_key, self.start_key)
            finally:
                self.bag_stop()
        self.report()

    def report(self):
        if not self.rows:
            return
        keys = list(self.rows[0].keys())
        with open(os.path.join(self.out, 'ket_qua.csv'), 'w', encoding='utf-8') as f:
            f.write(','.join(keys) + '\n')
            for r in self.rows:
                f.write(','.join(str(r[k]).replace(',', ';') for k in keys) + '\n')
        heads = ['Lượt', 'Chặng', 'Kết quả', 'Ghi chú', 'Thời gian (s)', 'Sai số (cm)', 'Sai số góc (°)',
                 'Khe hở min (cm)', 'Lệch ngang max (cm)', 'Quãng đường (m)', 'Recovery', 'Pause',
                 'Dừng sau pause (s)', 'CPU tb %', 'CPU max %', 'RAM max MB', 'Nhiệt max °C']
        md = table([[r[k] for k in keys] for r in self.rows], heads)
        ok = [r for r in self.rows if r['ket_qua'] == 'ĐẾN NƠI']
        summ = f'\nĐến nơi {len(ok)}/{len(self.rows)} chặng.'
        if ok:
            summ += (f" Sai số vị trí tb {sum(r['sai_so_cm'] for r in ok) / len(ok):.1f} cm (max "
                     f"{max(r['sai_so_cm'] for r in ok):.1f}), góc tb {sum(abs(r['sai_so_goc_deg']) for r in ok) / len(ok):.1f}°, "
                     f"thời gian tb {sum(r['thoi_gian_s'] for r in ok) / len(ok):.1f} s.")
            clears = [r['khe_ho_min_cm'] for r in self.rows if r['khe_ho_min_cm'] != '']
            if clears:
                summ += f' Khe hở nhỏ nhất thân xe - vật cản: {min(clears):.1f} cm (ngưỡng >= 10 cm).'
        summ += ('\nSai số ở đây theo AMCL (xe tự ước lượng). Đo thêm bằng thước từ tâm trục bánh sau tới băng keo '
                 'đích để có sai số thật. Khe hở tính từ /scan tới hình chữ nhật thân xe 0.6 x 0.6 m (mọi vật: '
                 'thùng, tường, bàn ghế).')
        text = '## Kết quả demo_runner\n\n' + md + '\n' + summ + '\n'
        with open(os.path.join(self.out, 'ket_qua.md'), 'w', encoding='utf-8') as f:
            f.write(text)
        print('\n' + text + f'\nĐã lưu: {self.out}')


def main():
    rclpy.init()
    node = DemoRunner()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    runner = Runner(node)

    def on_sigint(sig, frame):
        print('\nCtrl+C: huỷ goal, dừng xe ...')
        runner.cancel()
    signal.signal(signal.SIGINT, on_sigint)
    code = 0
    try:
        runner.prepare()
        runner.run()
    except SystemExit as e:
        print(e)
        code = 1
    finally:
        runner.cancel()
        runner.bag_stop()
        time.sleep(0.5)
        ex.shutdown()
        node.destroy_node()
        rclpy.shutdown()
    return code


if __name__ == '__main__':
    raise SystemExit(main())
