"""Bước 6-7: giữ robot_mode = 0x07 (NAV2) CHỈ khi đang có goal Nav2 và không ai khác đang điều khiển.

    (navigation.launch.py tự chạy node này)
    ros2 run agv_navigation nav_mode_gate --ros-args -p always_on:=true   # chỉ dùng khi test Bước 6 (kê bánh)

Quy tắc phát /robot_mode = 7 (10 Hz):
  1. Có goal NavigateToPose đang chạy (ACCEPTED / EXECUTING / CANCELING) - hoặc always_on:=true.
  2. /control_source == 0 (App giữ quyền, không phải PLC/Follow), tin còn mới trong 1 s.
  3. Không có node nào khác gửi robot_mode khác 7 trong 'yield_time' giây gần nhất.
     App lái (PythonRobotApp / App C#) khi đang kết nối gửi robot_mode 40 Hz: ở chế độ thường (0x01, 0x02, 0x03)
     node này NHƯỜNG ngay -> xe nghe App. Muốn Nav2 lái khi App vẫn kết nối: bấm nút "NAV2 (0x07)" trên App.
     Space / Emergency Stop trên App (0x01) luôn thắng.
Khi không còn phát 7, robot_main_controller tự về 0x01 sau nav_mode_timeout (1 s); lệnh Nav2 cũ hết hạn sau 0.5 s.
"""
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Int8

ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
NAV_MODE = 7


class NavModeGate(Node):
    def __init__(self):
        super().__init__('nav_mode_gate')
        self.declare_parameter('rate', 10.0)
        self.declare_parameter('always_on', False)
        self.declare_parameter('require_control_source', True)
        self.declare_parameter('yield_time', 0.5)
        self.declare_parameter('status_topic', '/navigate_to_pose/_action/status')
        self.goal_active = False
        self.control_source = None
        self.control_source_t = 0.0
        self.foreign_mode = None
        self.foreign_t = 0.0
        self.publishing = False
        self.last_reason = ''
        self.mode_pub = self.create_publisher(Int8, '/robot_mode', 10)
        self.active_pub = self.create_publisher(Bool, '/agv/nav_gate_active', 10)
        status_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(GoalStatusArray, self.get_parameter('status_topic').value, self._status, status_qos)
        self.create_subscription(Int8, '/control_source', self._source, 10)
        self.create_subscription(Int8, '/robot_mode', self._mode, 10)
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self._tick)
        self.get_logger().info('nav_mode_gate sẵn sàng: chỉ phát robot_mode = 7 khi có goal Nav2 '
                               + ('(always_on: LUÔN PHÁT - chỉ dùng khi test kê bánh)'
                                  if self.get_parameter('always_on').value else ''))

    def _status(self, msg):
        self.goal_active = any(s.status in ACTIVE for s in msg.status_list)

    def _source(self, msg):
        self.control_source = int(msg.data)
        self.control_source_t = time.monotonic()

    def _mode(self, msg):
        if int(msg.data) != NAV_MODE:        # tin 7 có thể là của chính node này hoặc nút NAV2 của App
            self.foreign_mode = int(msg.data)
            self.foreign_t = time.monotonic()

    def _reason_blocked(self):
        now = time.monotonic()
        if not (self.goal_active or self.get_parameter('always_on').value):
            return 'idle'
        if self.get_parameter('require_control_source').value:
            if self.control_source is None or now - self.control_source_t > 1.0:
                return 'không nhận được /control_source (plc_gateway_node có chạy không?)'
            if self.control_source != 0:
                return f'control_source = {self.control_source} (PLC/Follow đang giữ quyền)'
        if self.foreign_mode is not None and now - self.foreign_t < float(self.get_parameter('yield_time').value):
            return (f'có node khác gửi robot_mode = 0x{self.foreign_mode:02X} (App lái đang kết nối?) -> nhường. '
                    'Ngắt kết nối App hoặc bấm nút NAV2 (0x07) trên App')
        return ''

    def _tick(self):
        reason = self._reason_blocked()
        allow = reason == ''
        if allow:
            self.mode_pub.publish(Int8(data=NAV_MODE))
        if allow != self.publishing or (reason != self.last_reason and reason != 'idle'):
            if allow:
                self.get_logger().info('GIỮ robot_mode = 0x07 (Nav2 được lái xe)')
            elif reason == 'idle':
                self.get_logger().info('Không còn goal: ngừng phát 0x07 (xe tự về 0x01 sau 1 s)')
            else:
                self.get_logger().warn('KHÔNG cho Nav2 lái: ' + reason)
        self.publishing = allow
        self.last_reason = reason
        self.active_pub.publish(Bool(data=allow))


def main():
    rclpy.init()
    node = NavModeGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
