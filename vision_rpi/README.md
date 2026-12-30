# Thị giác máy thuần ArUco, Pipeline Quét Trái 3D & Web Dashboard (`vision_rpi`)

Mã nguồn Python (thuần `cv2.aruco`, `onnxruntime`, `picamera2`, `pyserial`, HTTP Dashboard) chạy trên **Raspberry Pi 4 Model B (4GB RAM)** (`rpi-harvester.local`, user `admin`, Raspberry Pi OS Lite 64-bit Debian 13 Trixie, Python 3.13.5 aarch64, `zram` 2GB, `journald` 32M; **đã bỏ hoàn toàn OverlayFS, QR, AprilTag và `pyzbar`**).

## Hệ 2 Camera Thuần ArUco & Pipeline Quét Trái 30–40 mm (Ý tưởng 1 v2)
- **Camera 1 (`Logitech C930e/C930c` USB UVC):**
  - Preview MJPEG `640×480 @ 30fps` (`/video_feed`) và chụp tĩnh **`1920×1080`** (`/snapshot_aruco`, khóa `focus=30`, đã hiệu chuẩn thật vào `calib_c930e.json`: **`9/9` ô, `RMS = 0.2452 px`, `fx = 1161.88, fy = 1165.75, fx/fy = 0.9967`**).
  - **Chốt `portrait_rotation = "90_cw"` (`1080×1920`):** Nhìn thẳng vào mặt ống kính thấy chữ `logitech` ở TRÊN, `HD 1080p` ở DƯỚI, chân kẹp bên PHẢI; VFOV `~82°`, đặt `Z_cam = 425.0 mm` (chỉnh động `[150, 850] mm` trên Dashboard), `pitch = +18.0°` phủ trọn cây thông `H = 900/1200 mm`.
  - ArUco mặc định (`28/12/2026`): **`DICT_4X4_100`**, ô đen **`14×14 mm` (dao động `14–16 mm`, viền nhựa trắng phủ bì `16×16 mm`, ở lại trên cây sau khi hái)**, lọc **`ID 10–99`**, `CORNER_REFINE_SUBPIX` (`winSize=3`, `adaptiveThreshWinSizeMax=43`, `minMarkerPerimeterRate=0.01`, `errorCorrectionRate=0.4`, `max_reproj_error_px=5.0`, fallback `ARUCO_TO_FRUIT_OFFSET_ROBOT_MM=(0, 0, -55) mm`, dung sai kiểm chéo `90 mm`).
  - **Pipeline quét trái mẫu `30–40 mm` (`fruit_scan_pipeline.py`):** **YOLO Smart 2-Crop `640×640` (`NCNN FP16` `threads=2` ưu tiên số 1, dự phòng `onnxruntime-1.32.0` FP32 `threads=2` `allow_spinning=0`, 1 class `0=fruit`)** + **OpenCV ROI tinh chỉnh tâm (lọc dây xanh dương & nắp nam châm trắng/xám)** + **ROI ArUco mở rộng lên trên `~3.15×bh`** + **Smart Burst** + **Pipelining nền** + **3-Point Forward-Only Motion-Stereo** (`-425 → -275 → -125 mm`, `TREE_STOP_FINAL_OFFSET_MM = -125.0 mm`) + IMU zero-bias (`0x24 MSG_STEP_DONE`) + Hungarian/Tree-Cylinder gate + xếp hạng **`DƯỚI → TRÊN, NGOÀI → TRONG`**.
- **Camera 2 (`RPi V1.3 OV5647 5MP` CSI-2):** `tree_aruco_camera.py`, `picamera2` `640×480 @ 30fps` (`/video_feed_tree`, API `/api/tree`; hỗ trợ `--tree-source` USB khi test PC, hỗ trợ `set_low_power_mode(True, hz=1.0)` khi đang hái giữ `CamStatus.OK`). Mặc định: **`DICT_4X4_100`**, cạnh **`75×75 mm`**, lọc **`ID 1–6` (`T1..T6`, chưa chốt vị trí dán cụ thể)**, xác nhận `>= 2` khung liên tiếp; căn dừng động qua `/api/camera/pose` (`tree_tag_to_stop1_mm`, `tree_stop_final_offset_mm`, `tree_marker_to_index`).
- **Chỉnh sửa động trên Web Dashboard (`http://rpi-harvester.local:5000/`):**
  - ArUco 2 camera: `GET`/`POST /api/aruco/config` → `vision_rpi/aruco_config.json` (`.gitignore`, hot-reload không restart).
  - Độ cao/góc đặt camera & kiểm thử quét 3D: `GET`/`POST /api/camera/pose` → `vision_rpi/camera_pose_config.json` (`.gitignore`, hot-reload), `GET /api/scan/latest`, `POST /api/scan/trigger`.
  - Hiệu chuẩn Homing `3× KW12-3` & Jog Tay (`STANDBY`): `GET /api/sensors` (block `"arm"`), `POST /api/arm/home` (`0..4`, tên trục, `"scan_park"`), `POST /api/arm/move` (tuyệt đối / `delta_*`, kiểm tra Soft Limit & góc khuỷu trong), `POST /api/arm/stop` (`STOP_ARM_ONLY=3`), `POST /api/arm/gripper`; lưu nóng `scan_park_*_deg` trong `camera_pose_config.json`.
  - FSM & Dataset (lưu RAM `/tmp/robot_dataset`, không ghi mòn thẻ SD): `GET /api/fsm/status`, `POST /api/dataset/capture`, `GET /api/dataset/download.zip`.
  - **Tất cả endpoint `POST` tự khóa cứng `HTTP 403` khi `match_active == 1`.**

## Cấu trúc module
- `vision_config.py`: Tham số SSOT (`DICT_4X4_100`, `FRUIT_SAMPLE_CLASSES`, `CAM_DEFAULT_PORTRAIT_ROTATION="90_cw"`, `SAFE_FOLD_BASE_DEG=-85.0`, `TREE_STOP_FINAL_OFFSET_MM=-125.0`, `MATCH_SOFT_CUTOFF_SEC=220`, `MATCH_CUTOFF_SEC=230`, `GRACE_FINISH_PICK_S=6.0`, `GRIP_*`, `DEPOSIT_POSE_DEG`, `compute_elbow_interior_deg()`, `validate_arm_joint_angles()`, quản lý `aruco_config.json` & `camera_pose_config.json` [gồm `scan_park_*_deg`], FK/IK MK2 v2 & `check_clamshell_detach_workspace()`).
- `aruco_detector.py`: Giải mã thuần `cv2.aruco` cho Camera 1 + `SOLVEPNP_IPPE_SQUARE` + `update_config()`/`update_extrinsics()` thread-safe.
- `tree_aruco_camera.py`: Luồng `TreeArucoCameraWorker` thuần `cv2.aruco` cho Camera 2 OV5647 + `set_low_power_mode()` + `capture_raw_frame()` + tự phục hồi `3.0s`.
- `fruit_detector.py`: `OnnxYoloFruitDetector` (`ncnn → onnxruntime → cv2.dnn`, letterbox `114` + unpad, `FRUIT_CLASS_SPECS` diameter), `refine_fruit_centroid_opencv()`, `track_fruits_opencv_roi()`, `analyze_frame_quality()` & CIE Lab dự phòng.
- `fruit_scan_pipeline.py`: Pipeline quét trái Ý tưởng 1 v2 (Smart Burst + Pipelining nền + DLT SVD + Hungarian + `quick_verify_fruit_present()`).
- `fsm_harvest.py`: `HarvestFsmController` (`Look-then-Move`: `STANDBY` pre-homed → `INIT_POSE` → `CRUISE` debounce `500 mm` → `STOP_AT_TREE` → `VISION_IK` → `PICK_DEPOSIT` Clamshell + `0x44` kéo xiên + `quick_verify` retry `<= 1` → Cutoff 2 tầng `220s/230s` + `6s` grace + `SAFE_ABORT_RETRACT` → `PRE_DELIVERY_REHOME` → `DELIVER` tham số hóa → dừng cứng `297s`).
- `uart_health.py`: Giao thức nhị phân UART1 (`docs/uart_protocol.md`): `0x11`, `0x21 (10B)`, `0x22 (34B, ARM_BUSY/ARM_HOMED)`, `0x23 (10B)`, `0x24 MSG_STEP_DONE (16B)`, `0x25 MSG_ARM_DONE (12B)`, `0x30..0x44` (`DRIVE_STEP_DIST=5`, `STOP_ARM_ONLY=3`, `GRIP_CLOSE_SOFT_RELAX=3`, `CMD_ARM_LINEAR 8B`), `execute_arm_command_and_wait()` (chờ `0x25`, fallback `0x22`).
- `vision_fusion.py`: Hợp nhất dự phòng `VisionFusionEngine` (`--enable-circle-verify` / `--enable-fruit`).
- `dashboard.html` & `camera_stream.py`: Web Dashboard + `Camera1SessionManager` (khóa `1920×1080` trọn pha cây, 0 UVC thrashing) + toàn bộ HTTP API.
- `collect_dataset.py` & `export_yolo_onnx.py`: Công cụ thu thập 5 nhóm Dataset (`A1/A2/A3/B/C`) với lọc mờ/tối/lóa & script xuất `.pt → .onnx` FP32 (`opset=12`, `imgsz=640`).
- `aruco_cli.py`, `calibrate_camera.py`, `generate_dual_cam_test_pdf.py`: CLI thực địa, hiệu chuẩn bàn cờ (`1920×1080`) và xuất PDF ArUco.
- `setup_rpi.sh`, `setup_github_rpi.sh`, `sync_github.sh`, `push_github.ps1`, `setup_wifi_rpi.sh`, `robot-vision.service`: Cài đặt & đồng bộ GitHub (bảo toàn `calib_c930e.json`, `fruit_lab_config.json`, `aruco_config.json`, `camera_pose_config.json`).

## Lệnh nhanh
```bash
# Cài đặt môi trường & kích hoạt robot-vision.service
sudo bash vision_rpi/setup_rpi.sh

# Thu thập Dataset trên Windows Laptop (Logitech C930c index=1, Portrait 90_cw, focus=30)
python vision_rpi/collect_dataset.py --index 1 --rotate 90_cw --focus 30 --out dataset_raw

# Xuất model YOLO .pt -> ONNX FP32 (opset=12, imgsz=640) & benchmark onnxruntime
python vision_rpi/export_yolo_onnx.py --weights best.pt --out vision_rpi/models/fruit_yolo.onnx --imgsz 640 --opset 12

# Chạy toàn bộ unit test (52 tests)
~/robot_venv/bin/python -m unittest discover -s vision_rpi/tests -v

# Chạy thử trên PC với 2 USB webcam
python vision_rpi/camera_stream.py --source 0 --tree-source 1 --no-uart
```
