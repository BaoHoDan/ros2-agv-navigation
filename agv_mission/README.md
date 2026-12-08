# agv_mission v3.0: một lệnh chạy cả hệ thống AGV

Gói C++ riêng, **không sửa gói nào khác**. Mỗi lệnh tự bật định vị + Nav2 (hoặc SLAM), camera có ảnh xem trước cho
RViz, dò mã QR (AprilTag) trên tường, và theo dõi CPU / nhiệt độ / RAM của Pi. Xong hoặc Ctrl+C thì tự tắt hết.

| Lệnh | Việc |
|---|---|
| `agv ghi` | Ghi điểm A, B, C... tại chỗ xe đứng. Mỗi điểm lưu thêm QR camera thấy + góc bức tường LiDAR thấy |
| `agv chay` | Chạy lộ trình qua mọi điểm trong file (A→B→C). `agv chay A C B`: tự chọn thứ tự. `--ve`, `--luot 3` |
| `agv ab` | Như bản cũ = `agv chay A B` |
| `agv diem C --tag 1 --xa 0.60 --lech 0` | Đặt điểm C bằng số: xe nhìn thẳng QR ID1, camera cách QR 0,60 m |
| `agv diem C --x 1.2 --y -0.5 --huong 90` | Đặt điểm C bằng toạ độ bản đồ |
| `agv diem` | Liệt kê các điểm |
| `agv auto --ten phong_b` | Tự khám phá môi trường mới và lưu bản đồ `phong_b` (dùng explorer v1.5) |
| `agv hethong` | Chỉ xem CPU / nhiệt độ / RAM |

Tuỳ chọn: `--toc-do 0.20` (m/s; **mặc định 0,20 = gấp đôi bản cũ**, chạy chậm lại: `--toc-do 0.10`), `--dem 0.08`,
`--khong-chot` (không chốt QR), `--nhich 2` (số lần nhích lại tối đa mỗi điểm), `--quet-khi-dung` (chỉ dò QR khi
dừng ở điểm, bớt tải CPU), `--khong-camera`, `--khong-tag`, `--khong-bao-ve-cpu`, `--ban-do phong_b`.

## Chốt điểm bằng QR + bản đồ (v3.0)

Bản đồ (AMCL + Nav2) đưa xe tới gần điểm. Tới nơi, xe đứng yên 1,5 s:

1. Camera đo QR: QR cách camera bao xa, lệch trái/phải bao nhiêu.
2. LiDAR đo bức tường mang QR: thân xe đang xoay bao nhiêu độ so với tường.
3. So với lúc ghi điểm -> biết xe đang lệch điểm bao nhiêu cm, bao nhiêu độ (không phụ thuộc AMCL đang sai).
4. Lệch thì: đặt lại AMCL theo QR, gửi lại goal tới điểm (Nav2 nhích xe, vẫn qua nav_mode_gate). Tối đa 2 lần.

Không đo được tường (đồ vật che, tường quá ngắn) thì hướng lấy theo AMCL và báo kèm sai số có thể (±cm).
Độ chính xác cuối cùng bị chặn bởi dung sai đích của Nav2 (`nav2_params_pi4.yaml`: 6 cm, 0,08 rad).

Đặt QR cho tốt: AprilTag 36h11 (bộ dò đang nhận ID 1, 2, 3), camera cách QR 0,5-1,0 m khi xe đứng ở điểm, bức tường
quanh QR trống ở độ cao LiDAR (~25 cm) mỗi bên ít nhất 30 cm.

File điểm `~/agv_maps/<ban_do>_diem.yaml`, ví dụ:
`B: {x: 2.8678, y: 1.1991, yaw: 1.1592, tag: 3, qr_x: 1.7400, qr_y: 0.0310, goc_tuong: 92.40, ghi_luc: "..."}`
(`qr_x`, `qr_y` = toạ độ QR trong khung xe; `goc_tuong` = góc tường trong khung xe, độ). Điểm kiểu cũ (không có
`tag`) vẫn chạy được, chỉ không chốt QR.

## Thứ tự khởi động (v1.1)

`agv ghi` / `agv ab` bật lần lượt, mỗi bước xong mới sang bước sau:

1. `localization.launch.py map:=~/agv_maps/<ban_do>.yaml` (map_server + AMCL) và camera.
2. Đặt vị trí ban đầu: `agv ab` tự đặt tại điểm A sau khi bạn gõ OK; `agv ghi` chờ bạn bấm 2D Pose Estimate trên RViz.
3. `navigation.launch.py` (controller, planner, bt_navigator, nav_mode_gate). Nav2 cần TF `map` có sẵn mới bật xong,
   nên phải đặt vị trí trước. Lỗi thì in trạng thái từng node (map_server, amcl, ..., bt_navigator).

v1.0 chỉ bật `navigation.launch.py` (không có bản đồ / AMCL) nên Nav2 kẹt ở `inactive`.

## Tự định vị bằng tag (v2.0)

Không cần bấm 2D Pose Estimate mỗi lần. File `~/agv_maps/<ban_do>_tags.yaml` lưu vị trí các tag trên bản đồ.

- `agv ab`: xe đứng trên băng keo A, camera thấy tag. Thấy 1 tag: vị trí lấy theo băng keo A, hướng tính từ góc
  nhìn thấy tag (đặt xe lệch hướng bao nhiêu cũng được). Thấy 2 tag trở lên: tính đủ vị trí + hướng.
- `agv ghi`: thử tự định vị như trên (theo A hoặc B trong file điểm); không được thì mới chờ 2D Pose Estimate.
  Trong lúc ghi, khi định vị tốt, agv học lại vị trí tag và lưu khi gõ q.
- Tới đích: tính lại vị trí từ tag, ghi cột "Lệch theo tag" trong ket_qua.md để kiểm tra độc lập với AMCL.

## Hướng dừng ở đích (v2.2)

Xe dừng theo hướng (yaw) của điểm trong `~/agv_maps/<ban_do>_diem.yaml`, với dung sai của `nav2_params_pi4.yaml`
(6 cm, 0,08 rad). agv không ghi đè dung sai này nữa (chỉ khi gõ `--sai-so` / `--sai-so-goc`).
Khi xuất phát ở A, nếu hướng xe (đo bằng tag) khác hướng A trong file quá 20°, agv hỏi có lưu hướng đang đứng làm
hướng của A không (gõ C). Nhờ vậy khi về A xe quay đúng như lúc đặt (ví dụ nhìn thẳng vào tường có tag).

## Cài trên Pi

```bash
cd ~/auto_nav_ws/src && tar xzf ~/agv_mission_v3.0.0.tar.gz
cd ~/auto_nav_ws && colcon build --packages-select agv_mission && source install/setup.bash
grep -q "alias agv=" ~/.bashrc || echo "alias agv='ros2 run agv_mission agv'" >> ~/.bashrc
source ~/.bashrc
```

Gỡ: `rm -rf ~/auto_nav_ws/src/agv_mission ~/auto_nav_ws/build/agv_mission ~/auto_nav_ws/install/agv_mission`
rồi xoá dòng `alias agv=` trong `~/.bashrc`.

## Ghi ra những gì

Mỗi lần chạy tạo `~/agv_runs/<che_do>_<thoi_gian>/`:

- `ket_qua.md`, `ket_qua.csv`: từng chặng A→B (kết quả, thời gian, sai số, quãng đường, khe hở thân xe - vật,
  tag đọc được, CPU, nhiệt độ).
- `he_thong.md`, `he_thong.csv`: CPU tổng và từng lõi, nhiệt độ, RAM, xung nhịp, mỗi giây một dòng.
- `tag_log.csv`: mỗi lần đọc được tag (ID, khoảng cách, vị trí xe, vị trí tag trên bản đồ).
- `logs/localization.log`, `logs/navigation.log`, `logs/camera.log`, `logs/explore.log`: log của các tiến trình đã bật.

Điểm A, B lưu trong `~/agv_maps/<ban_do>_diem.yaml` (bản cũ giữ ở `.bak`).

## Trên RViz (laptop)

- Chữ CPU / nhiệt độ / RAM phía trên xe: Add → By topic → `/agv/he_thong/marker` → Marker.
- Đặt vị trí xe khi ghi điểm: nút `+` trên thanh công cụ → 2D Pose Estimate.

## An toàn

- Xe chỉ chạy sau khi gõ OK. nav_mode_gate vẫn chặn Nav2 khi App giữ quyền, mất định vị, mất LiDAR.
- Ctrl+C: huỷ goal, xe về 0x01, ghi báo cáo, tắt Nav2 / camera.
- CPU ≥ 90% suốt 10 s khi đang dò tag: tự tắt dò tag để ưu tiên dẫn đường (bật lại bằng lệnh `tag bat`).
- Không chạy chồng: nếu đang có Nav2 / SLAM / explorer chạy ở terminal khác, `agv` từ chối và báo tên node.
