"""Bật / nhả lệnh dừng cục bộ cho mode 0x07 (Nav2).

    ros2 run agv_navigation nav_pause on     # xe dừng ngay (robot_main_controller), demo_runner huỷ goal
    ros2 run agv_navigation nav_pause off    # nhả: demo_runner gửi lại goal, xe chạy tiếp

Đây là lệnh dừng PHẦN MỀM. Nút dừng khẩn cấp vật lý và Space trên App vẫn là cách dừng chính.
"""
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool


def main(argv=None):
    argv = sys.argv if argv is None else argv
    args = [a.lower() for a in rclpy.utilities.remove_ros_args(argv)[1:]]
    if not args or args[0] not in ('on', 'off', 'true', 'false', '1', '0'):
        print('Dùng: ros2 run agv_navigation nav_pause on|off')
        return 2
    value = args[0] in ('on', 'true', '1')
    rclpy.init(args=argv)
    node = Node('nav_pause_cli')
    pub = node.create_publisher(Bool, '/agv/nav_pause', 10)
    # chờ các node nghe (robot_main_controller, demo_runner) kết nối, rồi phát nhắc lại 1.5 s cho chắc
    t_end = time.time() + 3.0
    while pub.get_subscription_count() == 0 and time.time() < t_end:
        time.sleep(0.05)
    t_end = time.time() + 1.5
    while time.time() < t_end:
        pub.publish(Bool(data=value))
        time.sleep(0.1)
    print(f'/agv/nav_pause = {value} ({pub.get_subscription_count()} node đang nghe)')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
