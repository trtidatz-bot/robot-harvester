# Thị giác máy thuần ArUco & Web Dashboard (`vision_rpi`)

Mã nguồn Python (thuần `cv2.aruco`, `picamera2`, `pyserial`, HTTP Dashboard) chạy trên **Raspberry Pi 4 Model B (4GB RAM)** (`rpi-harvester.local`, user `admin`, Raspberry Pi OS Lite 64-bit Debian 13 Trixie, `zram` 2GB, `journald` 32M; **đã bỏ hoàn toàn OverlayFS, QR, AprilTag và `pyzbar`**).

## Hệ 2 Camera Thuần ArUco (Mặc định chuẩn PDF `DICT_4X4_100`)
- **Camera 1 (`Logitech C930e/C930c` USB UVC):** `aruco_detector.py`, preview MJPEG `640×480 @ 30fps` (`/video_feed`) & chụp tĩnh `1920×1080` (`/snapshot_aruco`). Mặc định PDF: **`DICT_4X4_100`**, cạnh **`15×15 mm`**, lọc **`ID 10–99`**, `CORNER_REFINE_SUBPIX` (`winSize=3`, `minMarkerPerimeterRate=0.01`, `errorCorrectionRate=0.4`, `max_reproj_error_px=5.0`).
- **Camera 2 (`RPi V1.3 OV5647 5MP` CSI-2):** `tree_aruco_camera.py`, `picamera2` `640×480 @ 30fps` (`/video_feed_tree`, API `/api/tree`; hỗ trợ `--tree-source` USB khi test PC). Mặc định PDF: **`DICT_4X4_100`**, cạnh **`75×75 mm`**, lọc **`ID 1–6` (`T1..T6`)**, xác nhận `>= 2` khung liên tiếp.
- **Chỉnh sửa thông số ArUco trực tiếp trên Dashboard:** Panel **Cấu hình Mã ArUco 2 Camera** trên `http://rpi-harvester.local:5000/` (`GET`/`POST /api/aruco/config`) hỗ trợ đổi họ mã (`SUPPORTED_ARUCO_DICTS`), kích thước cạnh mm, dải `ID min..max`, `Corner WinSize`, `Min Perimeter Rate`, `Error Correction`, `Max Reproj` (Cam 1) và `Khung xác nhận` (Cam 2), áp dụng **hot-reload ngay lập tức không cần restart**, lưu cục bộ vào `vision_rpi/aruco_config.json` (`.gitignore`), nút **Khôi phục chuẩn PDF**, và **tự khóa cứng `HTTP 403` khi `match_active == 1`**.

## Cấu trúc module
- `vision_config.py`: Tham số cấu hình tập trung (`DICT_4X4_100` chuẩn PDF, `SUPPORTED_ARUCO_DICTS`, `load_aruco_config`/`save_aruco_config`/`validate_aruco_config`, nội tham số `K, dist`, Eye-to-Hand & IK MK2 v2).
- `aruco_detector.py`: Giải mã thuần `cv2.aruco` cho Camera 1 + `SOLVEPNP_IPPE_SQUARE` + `update_config()` thread-safe.
- `tree_aruco_camera.py`: Luồng `TreeArucoCameraWorker` thuần `cv2.aruco` cho Camera 2 OV5647 + `update_aruco_config()` thread-safe + tự phục hồi `3.0s`.
- `uart_health.py`: Giao thức nhị phân UART1 (`docs/uart_protocol.md`): `0x11 MSG_VISION_HEALTH` (`cam_tree_status`, `cam_tree_fps_x10`, `fruit_aruco_count`, `tree_aruco_id`), `0x21`, `0x22`, `0x23`, `0x30..0x43` (`SLOW_TREE`).
- `fruit_detector.py` & `vision_fusion.py`: Phân đoạn CIE Lab (tùy chọn `--enable-fruit`), Circle ROI Verification (tùy chọn `--enable-circle-verify`), `analyze_frame_quality()` và xếp hạng `rank_harvest_targets()`.
- `dashboard.html` & `camera_stream.py`: Web Dashboard tách riêng HTML + HTTP server (`/` `/video_feed` `/video_feed_tree` `/api/status` `/api/sensors` `/api/aruco` `/api/tree` `/api/aruco/config` `/api/targets` `/api/system/git-status` `/api/system/git-sync` `/api/system/network` `/api/drive/config` `/api/drive/command` `/snapshot_aruco` `/snapshot_targets` `/health`).
- `aruco_cli.py`: CLI thực địa hợp nhất (`scan`, `fuse-scan`, `tune-lab`, `probe-dict`, `verify-hand-eye`, `generate-sheet`, `verify-tree-sheet`, `watch-tree`).
- `calibrate_camera.py`: Hiệu chuẩn bàn cờ (mặc định **`1920×1080`**), lưu vào `calib_c930e.json` (`.gitignore`).
- `generate_dual_cam_test_pdf.py`: Xuất PDF vector A4 2 trang `DICT_4X4_100` (cây `75×75 mm` & trái `15×15 mm`).
- `setup_rpi.sh`, `setup_github_rpi.sh`, `sync_github.sh`, `push_github.ps1`, `setup_wifi_rpi.sh`, `robot-vision.service`: Cài đặt & đồng bộ GitHub (bảo toàn `calib_c930e.json`, `fruit_lab_config.json`, `aruco_config.json`).

## Lệnh nhanh
```bash
# Cài đặt môi trường & kích hoạt robot-vision.service
sudo bash vision_rpi/setup_rpi.sh

# Hiệu chuẩn Camera 1 ở 1920x1080
~/robot_venv/bin/python vision_rpi/calibrate_camera.py --width 1920 --height 1080 --cols 9 --rows 6 --square-mm 25 --interactive

# Tạo tờ in ArUco trái/cây hoặc bàn cờ
~/robot_venv/bin/python vision_rpi/aruco_cli.py generate-sheet --mode fruit --chessboard
~/robot_venv/bin/python vision_rpi/aruco_cli.py generate-sheet --mode tree

# Chạy toàn bộ unit test
~/robot_venv/bin/python -m unittest discover -s vision_rpi/tests -v

# Chạy thử trên PC với 2 USB webcam
python vision_rpi/camera_stream.py --source 0 --tree-source 1 --no-uart
```
