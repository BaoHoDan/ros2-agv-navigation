"""Hàm dùng chung cho các công cụ agv_navigation: góc, demo_poses.yaml, đọc tham số node khác, QoS cảm biến."""
import datetime
import math
import os
import time

import yaml

MAP_DIR = os.path.expanduser('~/agv_maps')
RUN_DIR = os.path.expanduser('~/agv_runs')
POSES_FILE = os.path.join(MAP_DIR, 'demo_poses.yaml')


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_from_yaw(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def circular_mean(angles):
    return math.atan2(sum(math.sin(a) for a in angles), sum(math.cos(a) for a in angles))


def now_str():
    return datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')


def stamp_str():
    return datetime.datetime.now().strftime('%Y%m%d_%H%M%S')


# ---------------------------------------------------------------- demo_poses.yaml
def load_poses(path=POSES_FILE):
    """{tên: {'x', 'y', 'yaw'}} trong khung map. File thiếu thì trả về {}."""
    path = os.path.expanduser(path)
    if not os.path.isfile(path):
        return {}
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    out = {}
    for name, p in data.items():
        if isinstance(p, dict) and all(k in p for k in ('x', 'y', 'yaw')):
            out[str(name)] = {'x': float(p['x']), 'y': float(p['y']), 'yaw': float(p['yaw'])}
    return out


def save_pose(path, name, x, y, yaw, note=''):
    path = os.path.expanduser(path)
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    data = {}
    if os.path.isfile(path):
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
    data['frame_id'] = 'map'
    entry = {'x': round(float(x), 4), 'y': round(float(y), 4), 'yaw': round(float(yaw), 4),
             'yaw_deg': round(math.degrees(yaw), 1), 'saved': now_str()}
    if note:
        entry['note'] = note
    data[str(name)] = entry
    with open(path, 'w', encoding='utf-8') as f:
        f.write('# Toạ độ chuẩn của xe (base_link) trong khung map - ghi bằng: ros2 run agv_navigation save_pose <TÊN>\n')
        f.write('# yaw tính bằng radian (yaw_deg chỉ để đọc cho dễ). Dùng cho AMCL (initial_pose) và demo_runner.\n')
        yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)
    return entry


# ---------------------------------------------------------------- QoS
def sensor_qos(depth=10):
    """Best effort: nhận được cả publisher Reliable (/scan của scan_filter_node) lẫn Best effort."""
    from rclpy.qos import qos_profile_sensor_data, QoSProfile
    q = QoSProfile(depth=depth)
    q.reliability = qos_profile_sensor_data.reliability
    q.durability = qos_profile_sensor_data.durability
    q.history = qos_profile_sensor_data.history
    return q


# ---------------------------------------------------------------- tham số của node khác
def find_node(node, wanted):
    """Tên đầy đủ (/ns/name) của node có tên chứa 'wanted', hoặc None."""
    for name, ns in node.get_node_names_and_namespaces():
        if name == wanted or wanted in name:
            return (ns.rstrip('/') + '/' + name) if ns != '/' else '/' + name
    return None


def wait_node(node, wanted, timeout=8.0):
    """Như find_node nhưng chờ DDS discovery (vài giây sau khi công cụ khởi động, nhất là khi Pi đang tải nặng)."""
    t_end = time.time() + timeout
    while True:
        found = find_node(node, wanted)
        if found or time.time() > t_end:
            return found
        time.sleep(0.2)


def _wait(node, fut, timeout):
    """Chờ future. Node đã có executor riêng (luồng nền) thì chỉ chờ, không spin lại: spin_until_future_complete
    sẽ gỡ node khỏi executor đang chạy (rclpy Humble) và các subscription của công cụ ngừng nhận tin."""
    import rclpy
    ex = getattr(node, 'executor', None)
    if ex is not None and node in ex.get_nodes():
        t_end = time.time() + timeout
        while not fut.done() and time.time() < t_end:
            time.sleep(0.02)
    else:
        rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
    return fut.result() if fut.done() else None


def get_remote_params(node, full_name, names=None, timeout=3.0):
    """Đọc tham số của node khác qua dịch vụ ~/list_parameters và ~/get_parameters. Trả về dict hoặc None."""
    from rcl_interfaces.srv import GetParameters, ListParameters
    from rclpy.parameter import parameter_value_to_python
    if names is None:
        cli = node.create_client(ListParameters, full_name + '/list_parameters')
        if not cli.wait_for_service(timeout_sec=timeout):
            node.destroy_client(cli)
            return None
        res = _wait(node, cli.call_async(ListParameters.Request()), timeout)
        node.destroy_client(cli)
        if res is None:
            return None
        names = list(res.result.names)
    cli = node.create_client(GetParameters, full_name + '/get_parameters')
    if not cli.wait_for_service(timeout_sec=timeout):
        node.destroy_client(cli)
        return None
    req = GetParameters.Request()
    req.names = list(names)
    res = _wait(node, cli.call_async(req), timeout)
    node.destroy_client(cli)
    if res is None:
        return None
    out = {}
    for n, v in zip(names, res.values):
        try:
            out[n] = parameter_value_to_python(v)
        except Exception:  # noqa: BLE001 - kiểu NOT_SET
            out[n] = None
    return out


def table(rows, headers):
    """Bảng Markdown đơn giản (in ra terminal và lưu file .md)."""
    widths = [max(len(str(h)), *(len(str(r[i])) for r in rows)) for i, h in enumerate(headers)] if rows else \
        [len(h) for h in headers]
    line = '| ' + ' | '.join(str(h).ljust(w) for h, w in zip(headers, widths)) + ' |'
    sep = '|' + '|'.join('-' * (w + 2) for w in widths) + '|'
    body = ['| ' + ' | '.join(str(c).ljust(w) for c, w in zip(r, widths)) + ' |' for r in rows]
    return '\n'.join([line, sep] + body)


def stop_spin_and_exit(ex, thread, node, code=0):
    """Dừng executor chạy ở luồng nền rồi thoát tiến trình.

    Với rmw_cyclonedds_cpp (cấu hình trên Pi), Python dọn dẹp lúc thoát khi luồng spin vẫn còn trong lệnh chờ DDS
    làm hiện 'terminate called without an active exception' + Aborted (chỉ là lỗi lúc thoát, mọi kết quả đã lưu).
    Ở đây: dừng executor, đánh thức lệnh chờ (try_shutdown), chờ luồng kết thúc, rồi thoát ngay bằng os._exit
    để bỏ qua bước dọn dẹp gây lỗi. Chỉ gọi khi đã ghi xong file kết quả.
    """
    import sys
    import rclpy
    try:
        ex.shutdown(timeout_sec=2.0)
    except Exception:  # noqa: BLE001
        pass
    rclpy.try_shutdown()
    if thread is not None:
        thread.join(timeout=2.0)
    try:
        node.destroy_node()
    except Exception:  # noqa: BLE001
        pass
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(int(code))
