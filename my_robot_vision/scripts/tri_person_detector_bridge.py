#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
@file tri_person_detector_bridge.py
@brief Module PYTHON CHUYÊN TRÁCH XỬ LÝ NHẬN DIỆN NGƯỜI (DETECT ONLY):
       - Thu thập luồng camera (từ Phone Camera IP http://... hoặc USB Webcam /dev/video*).
       - Xử lý AI nhận diện người.
       - Tích hợp sẵn máy chủ Web ThreadingHTTPServer đa luồng tại port 8088:
         Xem trực tiếp tại: http://<IP_PI>:8088
       - Publish dữ liệu siêu nhẹ lên topic "/vision/person_detected" để node C++ 
         (person_orbit_360_node) thực thi toàn bộ giải thuật Auto Following 360 độ.
"""

import sys
import os
import time
import cv2
import numpy as np
import threading
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

# Biến toàn cục lưu frame đã vẽ bounding box để stream lên web browser
latest_annotated_frame = None
frame_lock = threading.Lock()

class ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True

class MJPEGStreamHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        pass # Tắt log spam console

    def do_GET(self):
        global latest_annotated_frame, frame_lock
        if self.path == '/':
            html = """<!DOCTYPE html>
<html lang="vi">
<head>
  <meta charset="UTF-8">
  <title>Robot Camera AI Person Tracker</title>
  <style>
    body { background: #0B0E14; color: #F8FAFC; font-family: sans-serif; display: flex; flex-direction: column; align-items: center; justify-content: center; min-height: 100vh; margin: 0; }
    h2 { color: #00F0FF; margin-bottom: 12px; }
    .box { border: 2px solid #00F0FF; border-radius: 12px; overflow: hidden; box-shadow: 0 0 25px rgba(0,240,255,0.25); background: #000; }
    img { display: block; max-width: 92vw; max-height: 80vh; }
    p { color: #94A3B8; font-size: 13px; margin-top: 10px; }
  </style>
</head>
<body>
  <h2>🤖 ROBOT CAMERA — AI BÁM NGƯỜI 360°</h2>
  <div class="box"><img src="/video" alt="Live Camera Stream"></div>
  <p>Luồng nhận diện thời gian thực (Python Detect) &bull; Điều khiển 360° bằng C++</p>
</body>
</html>"""
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(html.encode('utf-8'))))
            self.end_headers()
            self.wfile.write(html.encode('utf-8'))
        elif self.path in ('/video', '/stream.mjpg', '/live'):
            self.send_response(200)
            self.send_header('Age', '0')
            self.send_header('Cache-Control', 'no-cache, private')
            self.send_header('Pragma', 'no-cache')
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=FRAME')
            self.end_headers()
            try:
                while True:
                    with frame_lock:
                        frame_copy = None if latest_annotated_frame is None else latest_annotated_frame.copy()
                    if frame_copy is None:
                        time.sleep(0.02)
                        continue
                    ret, jpeg = cv2.imencode('.jpg', frame_copy, [cv2.IMWRITE_JPEG_QUALITY, 75])
                    if ret:
                        data = jpeg.tobytes()
                        self.wfile.write(b'--FRAME\r\nContent-Type: image/jpeg\r\nContent-Length: ' + str(len(data)).encode() + b'\r\n\r\n' + data + b'\r\n')
                        self.wfile.flush()
                    time.sleep(0.033)
            except Exception:
                pass
        else:
            self.send_error(404)

def start_http_streamer(port, logger):
    try:
        server = ReusableThreadingHTTPServer(('0.0.0.0', port), MJPEGStreamHandler)
        logger.info(f"🌐 WEB STREAMER ĐANG CHẠY TẠI: http://0.0.0.0:{port}")
        server.serve_forever()
    except Exception as e:
        logger.error(f"❌ LỖI KHÔNG MỞ ĐƯỢC CỔNG WEB {port}: {e}")

class TriPersonDetectorBridge(Node):
    def __init__(self):
        super().__init__('tri_person_detector_bridge')

        self.declare_parameter('video_source', 'auto')
        self.declare_parameter('phone_ip', '192.168.2.62')
        self.declare_parameter('phone_port', 8081)
        self.declare_parameter('stream_port', 8088)

        self.video_source = self.get_parameter('video_source').value
        self.phone_ip = self.get_parameter('phone_ip').value
        self.phone_port = self.get_parameter('phone_port').value
        self.stream_port = self.get_parameter('stream_port').value

        # Topic bắn dữ liệu nhận diện cho node C++:
        # [found, center_x, center_y, box_w, box_h, distance]
        self.pub_person = self.create_publisher(Float32MultiArray, 'vision/person_detected', 10)

        # Mở Camera với cơ chế tự động tìm nguồn tốt nhất (Auto Fallback)
        self.cap = self.init_camera()

        # Detector người siêu nhẹ
        self.hog = cv2.HOGDescriptor()
        self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())

        # Khởi động Web Server phát video stream đa luồng ngầm
        self.stream_thread = threading.Thread(target=start_http_streamer, args=(self.stream_port, self.get_logger()), daemon=True)
        self.stream_thread.start()

        # Timer vòng lặp nhận diện 30 FPS
        self.timer = self.create_timer(1.0 / 30.0, self.timer_callback)
        self.get_logger().info("--- PYTHON PERSON DETECTOR READY (Chỉ làm nhiệm vụ Detect) ---")

    def init_camera(self):
        if self.video_source != 'auto':
            src = int(self.video_source) if self.video_source.isdigit() else self.video_source
            self.get_logger().info(f"Đang thử kết nối camera nguồn chỉ định: {src}")
            cap = cv2.VideoCapture(src)
            if cap.isOpened():
                return cap
            self.get_logger().warn(f"Không mở được {src}, chuyển sang chế độ tự dò...")

        # 1. Thử các USB Webcam trước (/dev/video0, 1, 2, 4...)
        for dev_idx in [0, 1, 2, 4]:
            self.get_logger().info(f"Thử dò USB Webcam /dev/video{dev_idx}...")
            cap = cv2.VideoCapture(dev_idx, cv2.CAP_V4L2)
            if cap.isOpened():
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc('M', 'J', 'P', 'G'))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                ret, test_frame = cap.read()
                if ret and test_frame is not None:
                    self.get_logger().info(f"✔ ĐÃ KẾT NỐI USB WEBCAM: /dev/video{dev_idx}")
                    return cap
                cap.release()

        # 2. Thử camera điện thoại nếu không có USB Webcam
        phone_url = f"http://{self.phone_ip}:{self.phone_port}/video"
        self.get_logger().info(f"Đang thử kết nối Camera điện thoại: {phone_url} ...")
        cap = cv2.VideoCapture(phone_url)
        if cap.isOpened():
            ret, test_frame = cap.read()
            if ret and test_frame is not None:
                self.get_logger().info(f"✔ ĐÃ KẾT NỐI CAMERA ĐIỆN THOẠI THÀNH CÔNG: {phone_url}")
                return cap
            cap.release()

        self.get_logger().error("❌ Không tìm thấy nguồn Camera nào khả dụng!")
        return None

    def timer_callback(self):
        global latest_annotated_frame, frame_lock
        if self.cap is None or not self.cap.isOpened():
            if int(time.time()) % 3 == 0:
                self.cap = self.init_camera()
            return

        ret, frame = self.cap.read()
        if not ret or frame is None:
            return

        h, w = frame.shape[:2]
        annotated = frame.copy()

        # Thu nhỏ để xử lý nhanh
        scale_w = 480
        scale_ratio = w / float(scale_w)
        scale_h = int(h / scale_ratio)
        small_frame = cv2.resize(frame, (scale_w, scale_h))

        # Nhận diện người
        boxes, _ = self.hog.detectMultiScale(small_frame, winStride=(8, 8), padding=(4, 4), scale=1.05)

        found = 0.0
        cx = float(w) / 2.0
        cy = float(h) / 2.0
        bw = 0.0
        bh = 0.0
        dist = 0.0

        # Vẽ tâm màn hình camera
        center_screen_x = int(w / 2)
        center_screen_y = int(h / 2)
        cv2.drawMarker(annotated, (center_screen_x, center_screen_y), (0, 255, 255), cv2.MARKER_CROSS, 20, 2)

        if len(boxes) > 0:
            best_idx = np.argmax([b[2] * b[3] for b in boxes])
            bx, by, bbw, bbh = boxes[best_idx]
            
            found = 1.0
            cx = float((bx + bbw / 2.0) * scale_ratio)
            cy = float((by + bbh / 2.0) * scale_ratio)
            bw = float(bbw * scale_ratio)
            bh = float(bbh * scale_ratio)

            focal_px = 520.0
            h_real = 1.65
            if bh > 15.0:
                dist = (focal_px * h_real) / bh

            # Vẽ khung nhận diện màu xanh lá lên ảnh stream
            x1, y1 = int(cx - bw/2), int(cy - bh/2)
            x2, y2 = int(cx + bw/2), int(cy + bh/2)
            cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.circle(annotated, (int(cx), int(cy)), 6, (0, 0, 255), -1)
            cv2.line(annotated, (center_screen_x, center_screen_y), (int(cx), int(cy)), (0, 255, 255), 1)

            label = f"TARGET PERSON | Dist: {dist:.2f}m"
            cv2.putText(annotated, label, (x1, max(y1 - 10, 20)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        else:
            cv2.putText(annotated, "SEARCHING TARGET...", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        # Cập nhật frame cho luồng Web Streamer
        with frame_lock:
            latest_annotated_frame = annotated

        # Bắn dữ liệu lên ROS 2 cho node C++
        msg = Float32MultiArray()
        msg.data = [found, cx, cy, bw, bh, dist]
        self.pub_person.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = TriPersonDetectorBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.cap:
            node.cap.release()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
