"""Preflight - kiểm tra xe trước mỗi bước, in bảng ĐẠT / CẢNH BÁO / LỖI. CHỈ ĐỌC, không gửi lệnh.

    ros2 run agv_navigation agv_preflight                          # nền Bước 0-3 (+ Bước 3b)
    ros2 run agv_navigation agv_preflight --ros-args -p step:=4    # trước khi lập bản đồ
    ros2 run agv_navigation agv_preflight --ros-args -p step:=5    # thêm bản đồ + AMCL
    ros2 run agv_navigation agv_preflight --ros-args -p step:=6    # thêm mode 0x07 đã cài
    ros2 run agv_navigation agv_preflight --ros-args -p step:=7    # thêm Nav2 active, nav_mode_gate, an toàn
Có LỖI -> KHÔNG cho xe tự chạy.

Chạy trên Pi (cùng ROS_DOMAIN_ID / RMW với start_agv.sh). Tên node thật có thể khác giáo án: công cụ
so khớp theo phần tên và chỉ cảnh báo nếu không thấy.
"""
import math
import os
import shutil
import subprocess
import time

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, Int8
from tf2_ros import Buffer, TransformListener

from agv_navigation import sysmon
from agv_navigation.common import find_node, get_remote_params, sensor_qos, table, wrap, yaw_from_quat

OK, WARN, FAIL = 'ĐẠT', 'CẢNH BÁO', 'LỖI'

EXPECTED_NODES = [  # (tên, bắt buộc) - tên thật đọc từ khảo sát 26/11
    ('uart_node', True), ('imu_node', True), ('sllidar_node', True), ('scan_filter_node', True),
    ('ekf_fusion_node', True), ('robot_main_controller', True), ('base_to_laser_tf', True),
    ('safety_monitor_node', False), ('udp_bridge_node', False), ('plc_gateway_node', False),
]
NAV2_NODES = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'velocity_smoother']


class Checker(Node):
    def __init__(self):
        super().__init__('agv_preflight')
        self.declare_parameter('step', 3)
        self.declare_parameter('listen_time', 4.0)
        self.declare_parameter('laser_xyz', [0.240, 0.0, 0.255])
        self.declare_parameter('laser_yaw', math.pi)
        self.rows = []
        self.counts = {'/scan': [], '/odom/filtered': [], '/imu/data': [], '/scan_raw': []}
        self.odom_last = None
        self.map_msg = None
        qos = sensor_qos()
        self.create_subscription(LaserScan, '/scan', lambda m: self.counts['/scan'].append(time.time()), qos)
        self.create_subscription(LaserScan, '/scan_raw', lambda m: self.counts['/scan_raw'].append(time.time()), qos)
        self.create_subscription(Odometry, '/odom/filtered', self._odom, qos)
        self.create_subscription(Imu, '/imu/data', lambda m: self.counts['/imu/data'].append(time.time()), qos)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map_msg', m), latched)
        self.imu_status = None
        self.ext_pause = None
        self.control_source = None
        self.modes = []
        self.create_subscription(Int8, '/imu/status', lambda m: setattr(self, 'imu_status', int(m.data)), 10)
        self.create_subscription(Bool, '/external_pause_request', lambda m: setattr(self, 'ext_pause', bool(m.data)), 10)
        self.create_subscription(Int8, '/control_source', lambda m: setattr(self, 'control_source', int(m.data)), 10)
        self.create_subscription(Int8, '/robot_mode', lambda m: self.modes.append(int(m.data)), 10)
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _odom(self, m):
        self.counts['/odom/filtered'].append(time.time())
        self.odom_last = m

    def add(self, group, item, status, detail):
        self.rows.append((group, item, status, detail))

    # ------------------------------------------------------------------ các nhóm kiểm tra
    def check_env(self):
        dom = os.environ.get('ROS_DOMAIN_ID')
        self.add('Môi trường', 'ROS_DOMAIN_ID', OK if dom else WARN,
                 dom if dom else 'chưa đặt (mặc định 0) - phải giống start_agv.sh và PC')
        rmw = os.environ.get('RMW_IMPLEMENTATION', '')
        self.add('Môi trường', 'RMW_IMPLEMENTATION', OK if rmw == 'rmw_cyclonedds_cpp' else FAIL,
                 rmw or 'chưa đặt (phải là rmw_cyclonedds_cpp như start_agv.sh)')
        loc = os.environ.get('ROS_LOCALHOST_ONLY', '0')
        self.add('Môi trường', 'ROS_LOCALHOST_ONLY', OK if loc in ('', '0') else WARN,
                 loc + ('' if loc in ('', '0') else ' -> RViz2 trên PC sẽ không thấy dữ liệu'))
        if shutil.which('systemctl'):
            r = subprocess.run(['systemctl', 'is-active', 'agv.service'], capture_output=True, text=True)
            state = (r.stdout.strip() or r.stderr.strip()).splitlines()[0] if (r.stdout or r.stderr) else ''
            if state and 'systemd' not in state and 'bus' not in state:
                self.add('Môi trường', 'agv.service', OK,
                         state + ' (khi test tay: sudo systemctl stop agv.service)')

    def check_devices(self):
        devs = ['/dev/rplidar', '/dev/ttyAMA0', '/dev/i2c-1']
        found = [d for d in devs if os.path.exists(d)]
        if not found:
            self.add('Thiết bị', ', '.join(devs), WARN, 'không thấy - máy này không phải Pi của xe?')
            return
        for d in devs:
            if os.path.exists(d):
                real = os.path.realpath(d)
                self.add('Thiết bị', d, OK, real if real != d else 'có')
            else:
                self.add('Thiết bị', d, FAIL, 'không thấy')

    def check_nodes(self):
        names = [n for n, _ in self.get_node_names_and_namespaces()]
        for want, required in EXPECTED_NODES:
            hit = [n for n in names if want in n]
            if hit:
                self.add('Node', want, OK, ', '.join(sorted(set(hit))))
            else:
                self.add('Node', want, FAIL if required else WARN,
                         'không thấy (kiểm tra ros2 node list, tên thật có thể khác)')
        slam = any('slam_toolbox' in n for n in names)
        amcl = any(n == 'amcl' or n.endswith('/amcl') for n in names)
        if slam and amcl:
            self.add('Node', 'slam_toolbox + amcl', FAIL, 'cả hai cùng phát map->odom: tắt slam_toolbox khi chạy AMCL')

    def check_rates(self, elapsed):
        def rate(key):
            ts = self.counts[key]
            if len(ts) < 2:
                return 0.0, len(ts)
            return (len(ts) - 1) / (ts[-1] - ts[0]), len(ts)

        hz, n = rate('/scan')
        self.add('Topic', '/scan', OK if 8.0 <= hz <= 12.5 else FAIL, f'{hz:.2f} Hz (cần ~10 Hz)')
        hz, n = rate('/scan_raw')
        if n:
            self.add('Topic', '/scan_raw', OK if hz > 5 else WARN, f'{hz:.2f} Hz')
        hz, n = rate('/odom/filtered')
        self.add('Topic', '/odom/filtered', OK if 40.0 <= hz <= 60.0 else FAIL, f'{hz:.1f} Hz (thiết kế 50 Hz)')
        if self.odom_last is not None:
            m = self.odom_last
            ok = m.header.frame_id.strip('/') == 'odom' and m.child_frame_id.strip('/') == 'base_link'
            self.add('Topic', '/odom/filtered khung', OK if ok else FAIL,
                     f'{m.header.frame_id} -> {m.child_frame_id}')
        hz, n = rate('/imu/data')
        self.add('Topic', '/imu/data', OK if n else WARN,
                 f'{hz:.1f} Hz' if n else 'chưa có - IMU cần ~50 s calib sau khi khởi động, để xe đứng yên')

    def check_tf(self):
        xyz = self.get_parameter('laser_xyz').value
        yaw_ref = self.get_parameter('laser_yaw').value
        try:
            t = self.tf_buffer.lookup_transform('base_link', 'laser', Time(), timeout=Duration(seconds=1.0))
            tr = t.transform.translation
            yaw = yaw_from_quat(t.transform.rotation)
            ok = (abs(tr.x - xyz[0]) < 0.01 and abs(tr.y - xyz[1]) < 0.01 and abs(tr.z - xyz[2]) < 0.01
                  and abs(wrap(yaw - yaw_ref)) < math.radians(2))
            self.add('TF', 'base_link -> laser', OK if ok else FAIL,
                     f'[{tr.x:.3f}, {tr.y:.3f}, {tr.z:.3f}] yaw {math.degrees(yaw):.1f}° (cần 0.240, 0, 0.255, 180°)')
        except Exception as e:  # noqa: BLE001
            self.add('TF', 'base_link -> laser', FAIL, f'không tra được: {type(e).__name__}')
        try:
            t = self.tf_buffer.lookup_transform('odom', 'base_link', Time(), timeout=Duration(seconds=1.0))
            age = max(0.0, (self.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds * 1e-9)
            self.add('TF', 'odom -> base_link', OK if age < 0.5 else WARN, f'mới cách đây {age:.2f} s')
        except Exception as e:  # noqa: BLE001
            self.add('TF', 'odom -> base_link', FAIL, f'không tra được: {type(e).__name__}')

    def check_params(self, step):
        name = find_node(self, 'robot_main_controller')
        if not name:
            return
        allp = get_remote_params(self, name)       # đọc hết rồi lọc: hỏi tên chưa khai báo sẽ làm hỏng cả lần đọc
        if allp is None:
            self.add('Tham số', name, WARN, 'không đọc được tham số')
            return
        shown = {k: allp[k] for k in ('k_p_angular', 'min_w_d', 'w_max', 'lookahead_distance', 'use_external_safety')
                 if k in allp}
        self.add('Tham số', 'robot_main_controller', OK, ', '.join(f'{k}={v}' for k, v in shown.items()))
        has07 = 'nav_cmd_topic' in allp
        if step >= 6:
            self.add('Mode 0x07', 'đã cài (giai đoạn 2)', OK if has07 else FAIL,
                     'có tham số nav_*' if has07 else 'chưa có: chạy apply_pack.sh stage2 rồi restart agv.service')
        if has07:
            use_ext = bool(allp.get('nav_use_external_pause', True))
            txt = (f"nav_cmd_timeout={allp.get('nav_cmd_timeout')} s, nav_odom_timeout={allp.get('nav_odom_timeout')} s, "
                   f"nav_scan_timeout={allp.get('nav_scan_timeout')} s, nav_v_max={allp.get('nav_v_max')} m/s")
            self.add('Mode 0x07', 'watchdog / giới hạn', OK, txt)
            if use_ext:
                st = OK if self.ext_pause is False else (FAIL if step >= 7 else WARN)
                self.add('Mode 0x07', 'nav_use_external_pause = true', st,
                         'external_pause_request = false: camera cho phép chạy' if self.ext_pause is False else
                         f'external_pause_request = {self.ext_pause}: mode 0x07 sẽ KHÔNG chạy '
                         '(bật camera proximity, hoặc đặt nav_use_external_pause: false và ghi biên bản)')
            else:
                self.add('Mode 0x07', 'nav_use_external_pause = false', WARN,
                         'Nav2 KHÔNG nghe camera: an toàn dựa vào nút dừng khẩn cấp + watchdog + tốc độ thấp')

    def check_runtime_state(self, step):
        st = self.imu_status
        self.add('Trạng thái', 'imu/status', OK if st == 3 else FAIL,
                 '3 (calib xong)' if st == 3 else f'{st} - chờ IMU calib xong (xe tự xoay ~50 s sau khi bật)')
        cs = self.control_source
        self.add('Trạng thái', 'control_source', OK if cs == 0 else (WARN if cs is None else FAIL),
                 {0: '0 (App/ROS giữ quyền)', None: 'không nhận được (plc_gateway_node?)'}.get(cs, f'{cs} (PLC/Follow giữ quyền)'))
        others = sorted({m for m in self.modes if m != 7})
        if others:
            msg = (f'đang có node gửi robot_mode = {others} ({len(self.modes)} tin/{self.listen:.0f} s): App lái đang kết nối')
            if step >= 7:
                self.add('Trạng thái', 'robot_mode', WARN, msg + ' -> Nav2 sẽ bị nhường; bấm NAV2 (0x07) trên App hoặc Disconnect')
            else:
                self.add('Trạng thái', 'robot_mode', OK, msg)
        else:
            self.add('Trạng thái', 'robot_mode', OK, 'không có lệnh chế độ từ App/PLC' if not self.modes else 'chỉ có 0x07')

    def check_step5(self):
        if self.map_msg is None:
            self.add('Bước 5', '/map', FAIL, 'không có bản đồ (map_server chưa chạy / chưa active)')
        else:
            i = self.map_msg.info
            self.add('Bước 5', '/map', OK, f'{i.width}x{i.height} ô, {i.resolution:.3f} m/ô')
        try:
            self.tf_buffer.lookup_transform('map', 'odom', Time(), timeout=Duration(seconds=1.0))
            self.add('Bước 5', 'map -> odom', OK, 'có (AMCL đã định vị)')
        except Exception:  # noqa: BLE001
            self.add('Bước 5', 'map -> odom', FAIL, 'chưa có: AMCL chưa nhận initial_pose?')

    def check_step7(self):
        from lifecycle_msgs.srv import GetState
        for n in NAV2_NODES:
            full = find_node(self, n)
            if not full:
                self.add('Bước 7', n, FAIL, 'không chạy')
                continue
            cli = self.create_client(GetState, full + '/get_state')
            label = '?'
            if cli.wait_for_service(timeout_sec=2.0):
                fut = cli.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)
                if fut.result() is not None:
                    label = fut.result().current_state.label
            self.destroy_client(cli)
            self.add('Bước 7', n, OK if label == 'active' else FAIL, label)
        pubs = self.get_publishers_info_by_topic('/cmd_vel')
        bad = [p.node_name for p in pubs if p.topic_type == 'geometry_msgs/msg/Twist']
        if bad:
            self.add('Bước 7', '/cmd_vel', FAIL, 'có node phát Twist lên cmd_vel (trùng topic bánh xe): ' + ', '.join(bad))
        gate = find_node(self, 'nav_mode_gate')
        self.add('Bước 7', 'nav_mode_gate', OK if gate else FAIL, 'đang chạy' if gate else 'không chạy (navigation.launch.py)')
        nav = self.get_publishers_info_by_topic('/nav2/cmd_vel')
        self.add('Bước 7', '/nav2/cmd_vel', OK if nav else WARN,
                 'velocity_smoother đang phát' if nav else 'chưa có ai phát (Nav2 chưa chạy?)')

    def check_resources(self):
        mon = sysmon.Monitor(0.5).start()
        time.sleep(1.6)
        s = mon.stop()
        used, total = sysmon.mem_used()
        cpu = s['cpu_avg']
        self.add('Tài nguyên', 'CPU', OK if cpu is not None and cpu < 85 else WARN, f'{cpu} %')
        self.add('Tài nguyên', 'RAM', OK if used / total < 0.85 else WARN, f'{used:.0f} / {total:.0f} MB')
        temp = sysmon.temperature()
        if temp is not None:
            st = OK if temp < 70 else (WARN if temp < 80 else FAIL)
            self.add('Tài nguyên', 'Nhiệt độ SoC', st, f'{temp:.1f} °C')
        thr = sysmon.throttled()
        if thr is not None:
            self.add('Tài nguyên', 'throttled', OK if thr in ('0x0', '0') else WARN,
                     thr + ('' if thr in ('0x0', '0') else ' - nguồn yếu hoặc quá nhiệt'))


def main():
    rclpy.init()
    node = Checker()
    step = int(node.get_parameter('step').value)
    listen = float(node.get_parameter('listen_time').value)
    node.listen = listen
    print(f'Đang nghe topic {listen:.0f} s ...')
    t0 = time.time()
    while time.time() - t0 < listen:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.check_env()
    node.check_devices()
    node.check_nodes()
    node.check_rates(time.time() - t0)
    node.check_tf()
    node.check_runtime_state(step)
    node.check_params(step)
    if step >= 5:
        node.check_step5()
    if step >= 7:
        node.check_step7()
    node.check_resources()
    print(table(node.rows, ['Nhóm', 'Mục', 'Kết quả', 'Chi tiết']))
    n_fail = sum(1 for r in node.rows if r[2] == FAIL)
    n_warn = sum(1 for r in node.rows if r[2] == WARN)
    print(f'\nTổng: {n_fail} LỖI, {n_warn} CẢNH BÁO' + ('  -> chưa đủ điều kiện sang bước tiếp' if n_fail else ''))
    node.destroy_node()
    rclpy.shutdown()
    return 1 if n_fail else 0


if __name__ == '__main__':
    raise SystemExit(main())
