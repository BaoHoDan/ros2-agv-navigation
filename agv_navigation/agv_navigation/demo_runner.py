"""Bước 8: demo_runner - từ v1.3.2 lệnh này chạy bản C++ (gói agv_nav_cpp), cùng tham số, cùng file kết quả.

    ros2 run agv_navigation demo_runner --ros-args -p runs:=3 -p round_trip:=true -p label:=khong_vat_can
    (giống hệt: ros2 run agv_nav_cpp demo_runner ...)

Bản C++ có khoá an toàn định vị (không chạy khi AMCL lạc / odom bị reset / Nav2 chưa active) và nhẹ CPU hơn bản
Python cũ ~8 lần (bản Python tự ăn ~60% một lõi trên Pi 4, làm sai cột CPU). Bản Python cũ đã bỏ để không ai lỡ dùng.
"""
import os
import sys


def main():
    try:
        from ament_index_python.packages import PackageNotFoundError, get_package_prefix
        exe = os.path.join(get_package_prefix('agv_nav_cpp'), 'lib', 'agv_nav_cpp', 'demo_runner')
    except PackageNotFoundError:
        exe = ''
    if not exe or not os.access(exe, os.X_OK):
        print('LỖI: không thấy demo_runner bản C++ (gói agv_nav_cpp).\n'
              '  Terminal mở trước khi cài gói? Chạy: source ~/auto_nav_ws/install/setup.bash (hoặc mở terminal mới).\n'
              '  Vẫn không có: cd ~/agv_pack && bash apply_pack.sh stage1')
        return 1
    print('(demo_runner bản C++ - agv_nav_cpp)', flush=True)
    os.execv(exe, [exe] + sys.argv[1:])
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
