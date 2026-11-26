"""Bước 8: tự động chạy demo A -> B (lặp, có thể quay về B -> A), đo sai số, thời gian, CPU/nhiệt, ghi rosbag.

    # chạy 3 lượt A->B, mỗi lượt xong tự quay về A, ghi rosbag, nghỉ chờ Enter giữa các lượt (để đặt/đổi thùng):
    ros2 run agv_navigation demo_runner --ros-args -p runs:=3 -p round_trip:=true -p prompt_between:=true

Chỉ chạy khi người vận hành gõ lệnh (không bao giờ tự chạy lúc bật máy). Trước đó: bringup.launch.py đang chạy,
agv_preflight step:=7 không có LỖI, App lái đã Disconnect (hoặc đang ở nút NAV2 0x07).
Pause giữa đường: terminal khác gõ  ros2 run agv_navigation nav_pause on   (nhả: nav_pause off)

Tham số chính (đều có mặc định):
  poses_file   ~/agv_maps/demo_poses.yaml   start A, goal B
  runs 1, round_trip false, prompt_between false, pause_between 3.0 (s)
  pause_topic '/agv/nav_pause' (std_msgs/Bool): true -> mode 0x07 dừng bánh ngay + huỷ goal; false -> gửi lại goal
  (robot_mode = 0x07 do nav_mode_gate giữ tự động khi có goal)
  wait_imu true: chờ /imu/data (IMU calib ~50 s sau khởi động, xe phải đứng yên)
  record_bag true, out_dir ~/agv_runs, goal_timeout 180 (s)
Ctrl+C: huỷ goal đang chạy rồi thoát. Kết quả: bảng in ra + ~/agv_runs/demo_<thời gian>/ket_qua.md, ket_qua.csv
"""
import math
import os
import signal
import subprocess
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener

from agv_navigation import sysmon
from agv_navigation.common import POSES_FILE, RUN_DIR, find_node, load_poses, quat_from_yaw, sensor_qos, stamp_str, table, wrap, \
    yaw_from_quat

STATUS = {GoalStatus.STATUS_SUCCEEDED: 'ĐẾN NƠI', GoalStatus.STATUS_ABORTED: 'THẤT BẠI',
          GoalStatus.STATUS_CANCELED: 'ĐÃ HUỶ'}
BAG_TOPICS = ['/scan', '/tf', '/tf_static', '/odom/filtered', '/amcl_pose', '/plan', '/local_plan',
              '/nav2/cmd_vel', '/cmd_vel', '/robot_mode', '/agv/nav_pause', '/agv/nav_gate_active',
              '/external_pause_request', '/telemetry_data']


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
        p('resume_after_pause', True)
        p('wait_imu', True)
        p('record_bag', True)
        p('bag_topics', BAG_TOPICS)
        p('out_dir', RUN_DIR)
        p('goal_timeout', 180.0)
        p('label', '')
        self.lock = threading.Lock()
        self.paused = False
        self.pause_changed = threading.Event()
        self.speed = 0.0
        self.speed_t = 0.0
        self.imu_seen = False
        self.feedback = None
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        qos = sensor_qos()
        self.create_subscription(Odometry, '/odom/filtered', self._odom, qos)
        self.create_subscription(Imu, '/imu/data', lambda m: setattr(self, 'imu_seen', True), qos)
        pt = self.get_parameter('pause_topic').value
        if pt:
            self.create_subscription(Bool, pt, self._pause, 10)

    def _odom(self, m):
        with self.lock:
            self.speed = math.hypot(m.twist.twist.linear.x, m.twist.twist.angular.z * 0.3)
            self.speed_t = time.time()

    def _pause(self, m):
        with self.lock:
            changed = bool(m.data) != self.paused
            self.paused = bool(m.data)
        if changed:
            self.pause_changed.set()

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time(), timeout=Duration(seconds=0.5))
        except Exception:  # noqa: BLE001
            return None
        tr = t.transform.translation
        return tr.x, tr.y, yaw_from_quat(t.transform.rotation)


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

    # ------------------------------------------------------------------ chuẩn bị
    def prepare(self):
        n = self.n
        poses = load_poses(n.get_parameter('poses_file').value)
        self.start_key, self.goal_key = n.get_parameter('start').value, n.get_parameter('goal').value
        for k in (self.start_key, self.goal_key):
            if k not in poses:
                raise SystemExit(f'LỖI: không có điểm {k} trong {n.get_parameter("poses_file").value} '
                                 f'(chạy ros2 run agv_navigation save_pose {k} ở Bước 4)')
        self.poses = poses
        if n.get_parameter('wait_imu').value:
            print('Chờ /imu/data (IMU calib ~50 s sau khởi động, để xe đứng yên) ...')
            t_end = time.time() + 120
            while not n.imu_seen and time.time() < t_end and not self.stop_all:
                time.sleep(0.2)
            if not n.imu_seen:
                print('CẢNH BÁO: chưa thấy /imu/data sau 120 s, vẫn chạy tiếp')
        print('Chờ Nav2 (action navigate_to_pose) ...')
        if not n.client.wait_for_server(timeout_sec=60.0):
            raise SystemExit('LỖI: không thấy action server navigate_to_pose - Nav2 (Bước 7) đã chạy chưa?')
        print('Chờ định vị (TF map -> base_link) ...')
        t_end = time.time() + 30
        while n.robot_pose() is None and time.time() < t_end:
            time.sleep(0.2)
        if n.robot_pose() is None:
            raise SystemExit('LỖI: chưa có TF map -> base_link (AMCL chưa định vị?)')
        if find_node(n, 'nav_mode_gate') is None:
            raise SystemExit('LỖI: nav_mode_gate không chạy (bringup.launch.py / navigation.launch.py tự chạy nó)')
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

    def leg(self, run, src, dst):
        n = self.n
        label = f'{run}: {src}->{dst}'
        print(f'\n=== Lượt {label} ===')
        mon = sysmon.Monitor(1.0).start()
        t0 = time.time()
        pauses, stop_times, recov, status = 0, [], 0, None
        timeout = float(n.get_parameter('goal_timeout').value)
        while status is None and not self.stop_all:
            fut = n.client.send_goal_async(self.goal_msg(dst), feedback_callback=self._fb)
            if not wait_future(fut, 10.0) or not fut.result().accepted:
                status = 'BỊ TỪ CHỐI'
                break
            self.handle = fut.result()
            n.feedback = None
            res = self.handle.get_result_async()
            resend = False
            while not res.done() and not self.stop_all:
                if n.paused:
                    pauses += 1
                    tp = time.time()
                    print('  PAUSE: huỷ goal, chờ xe dừng ...')
                    self.handle.cancel_goal_async()
                    while time.time() - tp < 5.0:
                        with n.lock:
                            sp = n.speed
                        if sp < 0.01:
                            break
                        time.sleep(0.05)
                    stop_times.append(time.time() - tp)
                    print(f'  xe dừng sau {stop_times[-1]:.2f} s')
                    wait_future(res, 5.0)
                    if not n.get_parameter('resume_after_pause').value:
                        status = 'PAUSE'
                        break
                    print('  chờ nhả pause ...')
                    while n.paused and not self.stop_all:
                        time.sleep(0.1)
                    resend = True     # nhả pause: gửi lại goal, chạy tiếp tới đích
                    break
                if time.time() - t0 > timeout:
                    print('  QUÁ GIỜ: huỷ goal')
                    self.handle.cancel_goal_async()
                    wait_future(res, 5.0)
                    status = 'QUÁ GIỜ'
                    break
                time.sleep(0.05)
            if n.feedback is not None:
                recov += n.feedback.number_of_recoveries
            if status is None and not resend and res.done():
                st = res.result().status
                status = STATUS.get(st, f'mã {st}')
        if self.stop_all and status is None:
            status = 'NGỪNG (Ctrl+C)'
        dur = time.time() - t0
        cpu = mon.stop()
        time.sleep(0.5)
        pose = n.robot_pose()
        goal = self.poses[dst]
        if pose:
            e_xy = math.hypot(pose[0] - goal['x'], pose[1] - goal['y'])
            e_yaw = math.degrees(wrap(pose[2] - goal['yaw']))
        else:
            e_xy = e_yaw = float('nan')
        row = {'luot': run, 'chang': f'{src}->{dst}', 'ket_qua': status, 'thoi_gian_s': round(dur, 1),
               'sai_so_cm': round(e_xy * 100, 1), 'sai_so_goc_deg': round(e_yaw, 1), 'recovery': recov,
               'pause': pauses, 'dung_sau_pause_s': ' '.join(f'{s:.2f}' for s in stop_times),
               'cpu_tb': cpu['cpu_avg'], 'cpu_max': cpu['cpu_max'], 'nhiet_max': cpu['temp_max']}
        self.rows.append(row)
        print(f"  {status}: {dur:.1f} s, sai số {row['sai_so_cm']} cm / {row['sai_so_goc_deg']}°, "
              f"recovery {recov}, CPU tb {cpu['cpu_avg']}% max {cpu['cpu_max']}%, nhiệt max {cpu['temp_max']}")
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

    # ------------------------------------------------------------------ cả buổi demo
    def run(self):
        n = self.n
        runs = int(n.get_parameter('runs').value)
        rt = n.get_parameter('round_trip').value
        for k in range(1, runs + 1):
            if self.stop_all:
                break
            if k > 1 or n.get_parameter('prompt_between').value:
                if n.get_parameter('prompt_between').value:
                    try:
                        input(f'\nĐặt / đổi thùng cho lượt {k} (xe đang ở {self.start_key}), nhấn Enter để chạy ... ')
                    except EOFError:
                        pass
                else:
                    time.sleep(float(n.get_parameter('pause_between').value))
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
                f.write(','.join(str(r[k]) for k in keys) + '\n')
        heads = ['Lượt', 'Chặng', 'Kết quả', 'Thời gian (s)', 'Sai số (cm)', 'Sai số góc (°)', 'Recovery',
                 'Pause', 'Dừng sau pause (s)', 'CPU tb %', 'CPU max %', 'Nhiệt max °C']
        md = table([[r[k] for k in keys] for r in self.rows], heads)
        ok = [r for r in self.rows if r['ket_qua'] == 'ĐẾN NƠI']
        summ = f'\nĐến nơi {len(ok)}/{len(self.rows)} chặng.'
        if ok:
            summ += (f" Sai số vị trí tb {sum(r['sai_so_cm'] for r in ok) / len(ok):.1f} cm (max "
                     f"{max(r['sai_so_cm'] for r in ok):.1f}), góc tb {sum(abs(r['sai_so_goc_deg']) for r in ok) / len(ok):.1f}°, "
                     f"thời gian tb {sum(r['thoi_gian_s'] for r in ok) / len(ok):.1f} s.")
        summ += ('\nSai số ở đây là theo AMCL (vị trí xe tự ước lượng). Đo thêm bằng thước từ tâm trục bánh '
                 'tới băng keo đích để có sai số thật.')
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
