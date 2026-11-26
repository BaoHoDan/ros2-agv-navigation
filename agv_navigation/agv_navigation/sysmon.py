"""Theo dõi tài nguyên Raspberry Pi 4 (Bước 4, 7, 8): CPU %, RAM, nhiệt độ, điều tiết xung (throttle).

    ros2 run agv_navigation sysmon                 # in mỗi giây, Ctrl+C để dừng và in tổng kết
    ros2 run agv_navigation sysmon --csv ~/agv_runs/cpu_step4.csv

Chỉ đọc /proc và /sys, không cần cài thêm gì. Lớp Monitor được demo_runner dùng để ghi CPU/nhiệt mỗi lượt chạy.
"""
import argparse
import os
import subprocess
import threading
import time


def _cpu_times():
    with open('/proc/stat') as f:
        parts = f.readline().split()[1:]
    vals = [int(x) for x in parts]
    idle = vals[3] + (vals[4] if len(vals) > 4 else 0)
    return sum(vals), idle


def mem_used():
    """(MB đã dùng, MB tổng)."""
    info = {}
    with open('/proc/meminfo') as f:
        for line in f:
            k, v = line.split(':', 1)
            info[k] = int(v.split()[0])
    total = info.get('MemTotal', 0)
    avail = info.get('MemAvailable', info.get('MemFree', 0))
    return (total - avail) / 1024.0, total / 1024.0


def temperature():
    """Nhiệt độ SoC (°C) hoặc None (máy không có cảm biến nhiệt)."""
    for path in ('/sys/class/thermal/thermal_zone0/temp',):
        try:
            with open(path) as f:
                return int(f.read().strip()) / 1000.0
        except (OSError, ValueError):
            pass
    return None


def throttled():
    """Chuỗi trạng thái điều tiết của Pi (vcgencmd get_throttled), None nếu không có vcgencmd."""
    try:
        out = subprocess.run(['vcgencmd', 'get_throttled'], capture_output=True, text=True, timeout=1.0)
        return out.stdout.strip().split('=')[-1] if out.returncode == 0 else None
    except (OSError, subprocess.SubprocessError):
        return None


class Monitor:
    """Lấy mẫu CPU/RAM/nhiệt mỗi 'period' giây ở luồng nền."""

    def __init__(self, period=1.0):
        self.period = period
        self.samples = []          # (t, cpu %, MB RAM, °C)
        self._stop = threading.Event()
        self._thread = None

    def start(self):
        self.samples = []
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)
        return self.summary()

    def _run(self):
        tot0, idle0 = _cpu_times()
        while not self._stop.wait(self.period):
            tot1, idle1 = _cpu_times()
            dt, di = tot1 - tot0, idle1 - idle0
            cpu = 100.0 * (1.0 - di / dt) if dt > 0 else 0.0
            tot0, idle0 = tot1, idle1
            self.samples.append((time.time(), cpu, mem_used()[0], temperature()))

    def summary(self):
        if not self.samples:
            return {'cpu_avg': None, 'cpu_max': None, 'ram_max_mb': None, 'temp_max': None}
        cpus = [s[1] for s in self.samples]
        temps = [s[3] for s in self.samples if s[3] is not None]
        return {'cpu_avg': round(sum(cpus) / len(cpus), 1), 'cpu_max': round(max(cpus), 1),
                'ram_max_mb': round(max(s[2] for s in self.samples)),
                'temp_max': round(max(temps), 1) if temps else None}


def main(argv=None):
    ap = argparse.ArgumentParser(description='Theo dõi CPU/RAM/nhiệt độ của Pi')
    ap.add_argument('--csv', default='', help='ghi từng mẫu ra file CSV')
    ap.add_argument('--period', type=float, default=1.0)
    args, _ = ap.parse_known_args(argv)
    mon = Monitor(args.period).start()
    out = None
    if args.csv:
        path = os.path.expanduser(args.csv)
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        out = open(path, 'w')
        out.write('time,cpu_percent,ram_mb,temp_c\n')
    total = mem_used()[1]
    print(f'RAM tổng {total:.0f} MB. Ctrl+C để dừng.')
    shown = 0
    try:
        while True:
            time.sleep(args.period)
            while shown < len(mon.samples):
                t, cpu, ram, temp = mon.samples[shown]
                shown += 1
                ts = time.strftime('%H:%M:%S', time.localtime(t))
                tt = f'{temp:.1f}°C' if temp is not None else '  --  '
                warn = '  <-- NÓNG' if temp is not None and temp >= 75 else ''
                print(f'{ts}  CPU {cpu:5.1f}%   RAM {ram:6.0f}/{total:.0f} MB   {tt}{warn}', flush=True)
                if out:
                    out.write(f'{t:.1f},{cpu:.1f},{ram:.0f},{temp if temp is not None else ""}\n')
    except KeyboardInterrupt:
        pass
    s = mon.stop()
    if out:
        out.close()
    thr = throttled()
    print(f"\nTổng kết: CPU trung bình {s['cpu_avg']}%, cao nhất {s['cpu_max']}%, RAM cao nhất {s['ram_max_mb']} MB, "
          f"nhiệt cao nhất {s['temp_max']} °C" + (f', throttled={thr}' if thr else ''))


if __name__ == '__main__':
    main()
