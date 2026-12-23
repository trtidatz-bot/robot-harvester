# Thị giác máy & Máy trạng thái (`vision_rpi`)

Mã nguồn Python (OpenCV / AprilTag / QR / UART1) chạy trên **Raspberry Pi 4 Model B (4GB RAM)** (`rpi-harvester.local`, user `admin`, Raspberry Pi OS Lite 64-bit Debian 13 Trixie, `zram` 2GB, `journald` 32M; **đã bỏ hoàn toàn OverlayFS** để cập nhật code trực tiếp qua GitHub).

## Trạng thái hạ tầng & Dual-Camera Auto-Start
- **UART1 phần cứng:** Đã bật `GPIO14/15` → `/dev/ttyAMA0` (`/dev/serial0`, `115200 bps`), tắt Serial Console và Bluetooth (`dtoverlay=disable-bt`).
- **Môi trường Python (`~/robot_venv`):** Đã cài `OpenCV 4.10.0` (`cv2.aruco` hỗ trợ AprilTag), `numpy 2.2.4`, `pyzbar`, `pyserial`, `picamera2`.
- **Tự khởi động đồng thời 2 camera khi RPi boot (`robot-vision.service`):**
  - **Camera 1 Eye-to-Hand (`Logitech C930e/C930c`):** USB UVC `auto` (`/dev/v4l/by-id/...`), `MJPG 640×480 @ 30fps` live preview `/video_feed` chạy mặc định **thuần AprilTag (`AprilTag-Only`)** (`APRILTAG_QUAD_DECIMATE = 2.0` + `cornerSubPix`, hiển thị tọa độ 3D và góc các khớp ngay dưới mã; tùy chọn dự phòng `--enable-circle-verify` & `--enable-fruit`) và chụp tĩnh `1280×720` khớp `(K, dist)`.
  - **Camera 2 đọc QR (`Camera RPi V1.3 OV5647 5MP`, cổng CSI-2):** `picamera2` `640×480 @ 30fps` (`AeEnable=True`, `AeExposureMode=Short`, `EV=+0.7`, hỗ trợ `--qr-manual-exposure`), `pyzbar` chế độ `QRCODE`-only, đọc thẻ QR khe ray `200 mm`, live preview `/video_feed_qr` (hỗ trợ `--qr-source` USB khi test trên PC).
- **Chịu lỗi & Tự phục hồi (`3.0s`):** Khi một hoặc cả 2 camera chưa cắm hoặc rớt khung hình liên tiếp (`>= 10` frame), dịch vụ không crash mà hiển thị khung cảnh báo lên MJPEG stream, tự kết nối lại mỗi `3.0s` và gửi gói `0x11 MSG_VISION_HEALTH` qua UART1 đồng bộ trạng thái về ESP32-S3 cũng như hiển thị trực tiếp trên Web Dashboard `http://rpi-harvester.local:5000/`.
- **Giám sát Wi-Fi Read-Only khi thi đấu:** Dashboard `http://rpi-harvester.local:5000/` tự động khóa quyền điều khiển (`HTTP 403`) khi trận đấu chạy (`match_active == 1`), hiển thị song song 2 camera, FPS, tag/QR, mô hình 3D IMU và trạng thái UART1.

## Cấu trúc module
- `vision_config.py`: Tham số cấu hình tập trung (`APRILTAG_SIZE_MM = 35.0`, `DEFAULT_FRUIT_LAB_THRESHOLDS`, ngưỡng chất lượng khung hình, `QR_CAMERA_RESOLUTION`, ngưỡng ổn định `CAM_*`, thông số `UART_*`, xoay/quy đổi `CameraCalibration.rotate()` & `scale_to()`, `pixel_depth_to_cam_mm()`, `T_cam_to_robot` theo CAD v2 `(-115, +155, 620)` mm, giải IK & kiểm tra tầm với MK2 v2 kèm bước nhấc Z `+25 mm`).
- `uart_health.py`: Hiện thực giao thức nhị phân UART1 (`docs/uart_protocol.md`): `SOF 0xAA 0x55`, `CRC-16/CCITT-FALSE`, `FrameParser`, `VisionHealthPayload` (`12B`), `EspTelemetryPayload` (`10B`), `ImuOdomPayload` (`34B`), `EspNetStatusPayload` (`0x23 MSG_NET_STATUS 10B`), 6 hàm `pack_cmd_*` (`0x30..0x41, 0x43`) và `UartHealthReporter` (xóa cache telemetry khi mất kết nối UART).
- `qr_camera.py`: Luồng `QrCameraWorker` đọc Camera 2 (`picamera2` / fallback OpenCV khi truyền `--qr-source`), giải mã QR (`pyzbar` + fallback `cv2.QRCodeDetector`), trích xuất `qr_tree_id` và tự phục hồi sau `3.0s`.
- `apriltag_detector.py`: Bộ giải mã `AprilTagDetector` (`cv2.aruco` / `pupil_apriltags`), `SOLVEPNP_IPPE_SQUARE` + chirality, lọc đa khung hình `detect_multi_frame()`, tự dò họ mã và `verify_eye_to_hand()`.
- `fruit_detector.py`: Phân đoạn trái đỏ/vàng bằng không gian màu **CIE Lab** (`FruitDetector`, hỗ trợ `CLAHE` kênh `L*`, tách nền lá thông, lọc `circularity` / `solidity` / `aspect_ratio`, preview downscale `0.5x`), đánh giá chất lượng ảnh `analyze_frame_quality()` (`OK | BLUR | DARK | GLARE`) và adapter dự phòng `OnnxYoloFruitDetector` (`cv2.dnn.readNetFromONNX`).
- `vision_fusion.py`: Bộ hợp nhất `VisionFusionEngine` ghép cặp 1–1 AprilTag ↔ Trái CIE Lab (`fused`, `tag_only`, `fruit_only`), hỗ trợ tùy chọn **Circle ROI Verification** (`--enable-circle-verify`: `verify_circle_near_tag()`, `build_targets_from_tags_with_circle_verify()`, `draw_tag_circle_overlay()`), lọc ổn định đa khung hình `detect_and_fuse_multi_frame()` (kèm `pose_jitter_mm`) và xếp hạng `rank_harvest_targets()`.
- `camera_stream.py`: Điểm khởi chạy chính của `robot-vision.service`, điều phối đồng thời Cam 1 + Cam 2 + `UartHealthReporter` và web dashboard (`/`, `/video_feed`, `/video_feed_qr`, `/api/status`, `/api/sensors`, `/api/system/network`, `/api/targets`, `/api/apriltags`, `/api/qr`, `/api/system/git-status`, `/api/system/git-sync`, `/api/drive/config`, `/api/drive/command`, `/snapshot_targets`, `/snapshot_apriltag`, `/health`), mặc định chạy thuần AprilTag trên preview (`CAM1: OK`), hỗ trợ `--enable-circle-verify`, `--enable-fruit` và nút **Đồng bộ GitHub** / điều khiển thử bánh `STANDBY` (khóa cứng `HTTP 403` khi `match_active == 1`).
- `calibrate_camera.py`: Script CLI hiệu chuẩn bàn cờ cho `Logitech C930e/C930c`, lưu vào `calib_c930e.json` (nằm trong `.gitignore`, không bị ghi đè khi sync GitHub).
- `apriltag_cli.py`: Công cụ CLI thực địa (`scan`, `fuse-scan`, `tune-lab`, `probe-dict`, `verify-hand-eye`, `generate-sheet`).
- `setup_github_rpi.sh`, `sync_github.sh`, `push_github.ps1`, `setup_wifi_rpi.sh`: Bộ script đồng bộ code chính thức qua GitHub (tự chạy `scripts/verify_project_sync.py` trước khi push → RPi kéo về, kiểm tra `py_compile`, tự rollback nếu lỗi cú pháp, bảo toàn `calib_c930e.json`) và cấu hình Wi-Fi `2.4 GHz` tắt Power Save.
- `qr_test_tool.py` & `generate_dual_cam_test_pdf.py`: Công cụ kiểm thử đọc QR và tạo file PDF test 2 camera (PC-only).
- `robot-vision.service` & `setup_rpi.sh`: Cài đặt thư viện, tối ưu boot `< 30s`, bật UART1, cấp quyền `sudoers` tối thiểu để restart service cho GitHub Sync và tự kích hoạt `robot-vision.service` (`--skip-service` nếu chỉ cài thư viện).
- `setup_remote_ssh.ps1`: Script dự phòng thiết lập SSH bảo trì (`Host rpi-harvester`).
- `tests/`: Unit test tự động `test_apriltag_detector.py`, `test_drive_imu_web.py`, `test_dual_camera_health.py`, `test_fruit_vision_fusion.py` và `test_project_sync.py`.

## Đồng bộ & Cập nhật code lên Raspberry Pi bằng GitHub
> Đã bỏ hoàn toàn **OverlayFS**; các file hiệu chuẩn riêng trên Pi (`vision_rpi/calib_c930e.json`, `vision_rpi/fruit_lab_config.json`) đã được `.gitignore` bảo vệ khi cập nhật code.

```bash
# 1. Thiết lập 1 lần đầu trên Raspberry Pi 4B (repo Private: thêm --gen-deploy-key)
bash vision_rpi/setup_github_rpi.sh --repo https://github.com/<user>/<repo>.git --branch main
sudo bash ~/robot_harvester/vision_rpi/setup_rpi.sh

# 2. Kéo code mới trên RPi (tự kiểm tra py_compile, rollback nếu lỗi & khóa khi match_active == 1)
bash ~/robot_harvester/vision_rpi/sync_github.sh
# Hoặc bấm nút "Đồng bộ GitHub" trực tiếp trên http://rpi-harvester.local:5000/ (khi STANDBY)
```

```powershell
# Từ máy Windows: đẩy code lên GitHub và kích RPi tự kéo code + restart (không cần mở SSH)
powershell -ExecutionPolicy Bypass -File .\vision_rpi\push_github.ps1 -Message "Cap nhat vision" -TriggerRpi
```

## Cài đặt & Vận hành nhanh
```bash
# 1. Cài đặt môi trường & kích hoạt robot-vision.service trên Raspberry Pi 4B
sudo bash vision_rpi/setup_rpi.sh

# 2. Tạo tờ in AprilTag 35x35mm & bàn cờ 9x6 ô 25mm chuẩn 300 DPI
~/robot_venv/bin/python vision_rpi/apriltag_cli.py generate-sheet --chessboard

# 3. Hiệu chuẩn camera (calib_c930e.json đã được .gitignore bảo vệ khi sync GitHub)
~/robot_venv/bin/python vision_rpi/calibrate_camera.py --width 1280 --height 720 --cols 9 --rows 6 --square-mm 25 --interactive

# 4. Chạy toàn bộ unit test (không cần phần cứng camera/UART thật)
~/robot_venv/bin/python -m unittest discover -s vision_rpi/tests -v

# 5. Chạy thủ công Dual-Camera + UART1 Health (hoặc test trên PC với USB QR camera)
~/robot_venv/bin/python vision_rpi/camera_stream.py
# Test trên PC không có CSI/UART thật:
python vision_rpi/camera_stream.py --source 0 --qr-source 1 --no-uart

# 6. Quét hợp nhất AprilTag + CIE Lab và lấy mẫu ngưỡng màu CIE Lab thực địa
~/robot_venv/bin/python vision_rpi/apriltag_cli.py fuse-scan --json
~/robot_venv/bin/python vision_rpi/apriltag_cli.py tune-lab --color red --save
```

## Phạm vi giai đoạn tiếp theo
- **Máy trạng thái (FSM *Look-then-Move*):** Điều phối chu trình `CRUISE` → `STOP_AT_TREE` → `VISION_IK` → `PICK_DEPOSIT` → `CUTOFF_RETURN` (`230s`) qua các gói `CMD_*` trên UART1 (`docs/uart_protocol.md`).
