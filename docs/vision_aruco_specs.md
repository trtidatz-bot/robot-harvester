# Đặc tả Thị giác máy & Định vị 3D Thuần ArUco `DICT_4X4_100` (`vision_rpi`)

Tài liệu chuẩn hóa quy ước hệ trục Eye-to-Hand, thông số **ArUco `DICT_4X4_100`** khớp PDF `ArUco_A4_T1-T6_Qua10-99_Tieng_Viet.pdf` (cây `75×75 mm` `ID 1–6`, trái `15×15 mm` `ID 10–99`), cấu hình động từ Web Dashboard (`vision_rpi/aruco_config.json`), hiệu chuẩn camera `Logitech C930e/C930c` (`1920×1080`) và kiểm tra tầm với EEZYbotARM MK2 v2 đồng bộ giữa `vision_rpi/` và mô hình CAD v2.

## 1. Thông số Mặc định ArUco `DICT_4X4_100` (Chuẩn PDF) & Cấu hình Động
- **Hệ 2 camera thuần `cv2.aruco` (đã loại bỏ hoàn toàn QR, AprilTag và `pyzbar`):**
  - Danh sách họ mã hỗ trợ chỉnh sửa trên Dashboard (`SUPPORTED_ARUCO_DICTS`): `DICT_4X4_50`, `DICT_4X4_100`, `DICT_4X4_250`, `DICT_4X4_1000`, `DICT_5X5_50`, `DICT_5X5_100`, `DICT_5X5_250`, `DICT_5X5_1000`, `DICT_6X6_50`, `DICT_6X6_100`, `DICT_6X6_250`, `DICT_6X6_1000`, `DICT_7X7_50`, `DICT_7X7_100`, `DICT_7X7_250`, `DICT_7X7_1000`.
- **Bảng tham số mặc định (từ PDF chuẩn):**

| Tham số | Camera 1 (`cam1_fruit` — `Logitech C930e/c`) | Camera 2 (`cam2_tree` — `RPi V1.3 OV5647`) |
|---|---|---|
| `dict_name` | `DICT_4X4_100` | `DICT_4X4_100` |
| `marker_size_mm` | **`15.0`** (`15 × 15 mm`) | **`75.0`** (`75 × 75 mm`) |
| `id_min` .. `id_max` | **`10` .. `99`** (`FRUIT_MARKER_IDS`) | **`1` .. `6`** (`TREE_MARKER_IDS`, nhãn `T1..T6`) |
| `corner_win_size` | `3` (`CORNER_REFINE_SUBPIX`) | `3` (`CORNER_REFINE_SUBPIX`) |
| `min_marker_perimeter_rate` | `0.01` | `0.02` |
| `error_correction_rate` | `0.4` | `0.4` |
| Tham số riêng | `max_reproj_error_px = 5.0` | `confirm_frames = 2` (liên tiếp) |

- **Chỉnh sửa trực tiếp trên Web Dashboard (không cần sửa code / restart service):**
  - Giao diện `vision_rpi/dashboard.html` cung cấp panel **Cấu hình Mã ArUco 2 Camera** (chỉ mở ở `STANDBY`, tự khóa cứng **`HTTP 403`** khi `match_active == 1`).
  - `GET /api/aruco/config`: trả về cấu hình hiện hành (`config`), mặc định PDF (`defaults`), danh sách `supported_dicts` và đường dẫn `config_path`.
  - `POST /api/aruco/config`: hỗ trợ cập nhật từng phần/toàn bộ `cam1_fruit` và `cam2_tree` hoặc `{"reset_defaults": true}`. Backend validate chặt trước khi áp dụng **hot-reload thread-safe** vào `ArucoDetector.update_config()` và `TreeArucoCameraWorker.update_aruco_config()`, đồng thời lưu cục bộ vào `vision_rpi/aruco_config.json` (đã đưa vào `.gitignore` để không bị ghi đè khi đồng bộ GitHub).
- **Lưu ý thực địa (*quiet zone*):** Tờ PDF hiện ghi *"Cắt theo mép ngoài của mã"*. ArUco cần một viền trắng mỏng quanh mép đen để tách biên tốt — nên kiểm chứng thực tế trên nền tán thông/trái bóng và sàn thép tối màu; nếu cắt sát mép đen bị giảm tỷ lệ bắt mã, cần chừa viền trắng `>= 1` ô bit.
- **3 hệ bù lệch tâm mã–trái (mặc định `(0.0, 0.0, 0.0)` mm):**
  - `ARUCO_TO_FRUIT_OFFSET_MARKER_MM`: Bù theo hệ tọa độ mặt mã (`+X_marker` phải, `+Y_marker` lên, `+Z_marker` hướng ra ngoài mặt mã; ví dụ dán mặt trước quả `Ø80` thì tâm quả lùi `-40 mm` theo `Z_marker`).
  - `ARUCO_TO_FRUIT_OFFSET_CAM_MM`: Bù theo hệ tọa độ Camera OpenCV.
  - `ARUCO_TO_FRUIT_OFFSET_ROBOT_MM`: Bù theo hệ Robot Base (`+Z_robot` hướng lên; ví dụ trái treo dưới mã `45 mm` theo trọng lực dùng `(0.0, 0.0, -45.0)`).
- **Lọc độ tin cậy & Định vị 3D:**
  - Kiểm tra chirality mặt mã hướng về camera (`dot(R_marker[:, 2], -tvec) > 0`), giới hạn sai số chiếu ngược `MAX_REPROJ_ERROR_PX = 5.0 px` và dải chiều sâu `MIN_MARKER_Z_MM = 120.0 mm .. MAX_MARKER_Z_MM = 2000.0 mm` từ `solvePnP` (`SOLVEPNP_IPPE_SQUARE`).
  - Khi xe dừng hái (`VISION & IK`), mặc định chụp **5 khung hình tĩnh liên tiếp (`STILL_STABILIZE_FRAMES = 5`)** tại **`1920×1080`** và lấy trung vị (`detect_multi_frame()`) để triệt tiêu rung động nhỏ và nâng độ rộng mã `15 mm` lên `~25–33 px` (bắt buộc chạy lại `calibrate_camera.py --width 1920 --height 1080`).
- **Phân loại xuất xứ trái:** Tham số hóa qua `HOME_MARKER_IDS` và `OPPONENT_MARKER_IDS` (`classify_fruit_origin()` → `"home"` / `"opponent"` / `"unknown"`), ưu tiên sắp xếp trái sân nhà trong vùng làm việc trước.

## 2. Quy ước Hệ trục, Portrait & Phép biến đổi Eye-to-Hand (`T_cam_to_robot`)
- **Hệ Robot Base (`_robot`):** Gốc `(0, 0, 0)` tại tâm khung xe trên mặt sàn (`Z = 0`):
  - `+X_robot`: Hướng sang phải xe (phía cây thông).
  - `+Y_robot`: Hướng về phía trước xe (chiều chạy thuận kim đồng hồ).
  - `+Z_robot`: Hướng thẳng đứng lên trên.
- **Vị trí gắn cố định theo CAD v2 (`cad/scripts/inv_build_assembly_v2.py` — *sẽ đồng bộ lại sau đợt thu nhỏ `merging.iam`*):**
  - Camera `Logitech C930e/C930c`: `(-115.0, +155.0, 620.0)` mm, lắp xoay dọc Portrait 90° ngược chiều kim đồng hồ (`CAD_V2_PORTRAIT_ROTATION = "90_ccw"`). Khi test camera đặt ngang trên bàn, giữ `CAM_PORTRAIT_ROTATION = "none"`; khi lắp lên robot đúng CAD v2, đặt `CAM_PORTRAIT_ROTATION = "90_ccw"`.
  - Gốc khớp vai cánh tay `EEZYbotARM MK2 v2`: `(0.0, +125.0, 675.0)` mm (`L1 = 310 mm`, `L2 = 345 mm`, `L_grip = 105 mm`, `R_w_max = 609.15 mm`). *(Trên Base 2 tầng `merging.iam` hiện hành `Z_deck ≈ 209 mm` và đang có lịch thu nhỏ thêm; sau khi hoàn tất thu nhỏ CAD mới chốt lại tọa độ `Z`.)*
- **Ma trận xoay danh định Camera OpenCV → Robot Base (khi ảnh đã dựng đứng):**
  - `+X_cv` (phải ảnh) → `-Y_robot`
  - `+Y_cv` (xuống ảnh) → `-Z_robot`
  - `+Z_cv` (trước ống kính) → `+X_robot`
  - Tọa độ mục tiêu giao cho bộ giải IK cánh tay là `fruit_arm_mm = P_fruit_robot - ARM_ORIGIN_ROBOT_MM`.
- **Biến đổi nội tham số `(K, dist)` khi xoay/đổi độ phân giải:**
  - `CameraCalibration.rotate()` biến đổi chính xác `(fx, fy, cx, cy, p1, p2)` cho `"90_cw"`, `"90_ccw"`, `"180"`.
  - `CameraCalibration.scale_to()` bảo toàn pixel vuông (`fx == fy`) khi chuyển giữa khung 16:9 (`1920×1080` / `1280×720`) và 4:3 center-crop (`640×480`) của `Logitech C930e/C930c`.
  - `default_c930e_calibration()` tính tiêu cự ước lượng theo cạnh ngắn `short_side = min(width, height)` (`fx = 736.0 * short_side / 720.0`) để không sai ở chế độ Portrait.

## 3. Kiểm tra Tầm với & Soft Limits MK2 v2 (`check_arm_workspace`, `solve_arm_ik_mk2`)
- **Đồng bộ tham số với `cad/scripts/simulate_arm_inventor_v2.py`:**
  - `ARM_L1_MM = 310.0`, `ARM_L2_MM = 345.0`, `ARM_L_GRIP_MM = 105.0`, `ARM_RW_MAX_MM = 609.15` (`0.93 × (L1 + L2)`), `ARM_RW_MIN_MM = 120.0`.
  - `ARM_LIFT_Z_MM = 25.0` (bước bắt buộc nhấc thẳng trục Z `+2,5 cm` tháo móc trước khi xoay đế).
  - `ARM_Z_MIN_ROBOT_MM = 180.0`, `ARM_Z_MAX_ROBOT_MM = 1250.0`.
  - Soft Limits khớp: `θ_base ∈ [-185°, +185°]`, `θ1 ∈ [-36°, +140°]`, `θ2 ∈ [-115°, +70°]`, góc khuỷu trong `∈ [28°, 155°]`.
- `check_arm_workspace()` kiểm tra nửa không gian `+X` (`dx > 50 mm`), giới hạn Z và nghiệm IK hợp lệ cho **cả vị trí kẹp `P` lẫn vị trí sau nhấc tháo móc `P + (0, 0, +25 mm)`**.

## 4. Giám sát Live 2 Camera, Hiệu chuẩn & Công cụ Thực địa
- **Mặc định tự khởi động đồng thời cả 2 camera khi RPi 4B boot (`robot-vision.service`):**
  - **Camera 1 (`Logitech C930e/C930c` USB `/dev/video0`):** Preview MJPEG `640 × 480 @ 30fps` (`/video_feed`) chạy mặc định **thuần ArUco** (`ENABLE_STREAM = True`, `ENABLE_ARUCO_PREVIEW = True`, `ENABLE_CIRCLE_VERIFY_PREVIEW = False`, `ENABLE_FRUIT_PREVIEW = False`, đọc cấu hình động `cam1_fruit` từ `aruco_config.json`). Hỗ trợ bật dự phòng `--enable-circle-verify` hoặc `--enable-fruit`, và chụp tĩnh **`1920 × 1080`** qua `capture_and_detect_still()` (thread-safe, khóa `AUTOFOCUS = 0`, `FIXED_FOCUS_VALUE = 30`).
  - **Camera 2 (`RPi V1.3 OV5647` CSI-2 `picamera2`):** Chốt cấu hình `640 × 480 @ 30fps` đọc mã **ArUco định danh cây** thuần `cv2.aruco` (đọc cấu hình động `cam2_tree` từ `aruco_config.json`, preview `/video_feed_tree`, API `/api/tree`, hỗ trợ `--tree-source` USB khi test PC); mặc định bật tự động phơi sáng `AeEnable = True` (`AeExposureMode = Short`, `EV = +0.7`, hỗ trợ `--tree-manual-exposure` khi bật thanh 20 LED).
- **Quy ước overlay tối giản trên khung ảnh live MJPEG:**
  - Khung video chỉ hiển thị duy nhất nhãn góc trên trái `Camera 1` (`/video_feed`) và `Camera 2` (`/video_feed_tree`), cùng khung ArUco khi phát hiện được.
  - Với mỗi mã **ArUco trái** trên Camera 1: vẽ khung viền + trục 3D trên mã; **dòng 1 ngay dưới cạnh dưới mã** hiển thị `ID:<id> XYZ(<x>,<y>,<z>)mm` (tọa độ 3D trong hệ gốc khớp vai Arm Base); **dòng 2** hiển thị góc 3 khớp `B:<base> S:<sh> E:<el> deg` (hoặc `Joint: OUT OF RANGE` nếu ngoài tầm với).
  - Với mỗi mã **ArUco cây** trên Camera 2: vẽ khung viền xanh lá + tâm pixel `(cx, cy)` + nhãn `T<id> (ID:<id>)`.
- **Giám sát qua Wi-Fi & Cảnh báo sức khỏe 2 Camera qua UART1:**
  - Dashboard `http://rpi-harvester.local:5000/` luôn mở kể cả khi thi đấu (tự khóa toàn bộ endpoint `POST` bằng `HTTP 403` ngay khi `match_active == 1`).
  - Theo tiêu chí ổn định (`INIT / OK / UNSTABLE / FAIL`), khi một hoặc cả 2 camera không kết nối được hoặc mất khung hình liên tiếp (`>= 10` frame), hệ thống không sập mà tự thử mở lại mỗi `3.0s` và gửi gói `0x11 MSG_VISION_HEALTH` (`1 Hz` + gửi ngay khi đổi trạng thái, xem [uart_protocol.md](uart_protocol.md)) sang `ESP32-S3`.
- **Endpoint HTTP đầy đủ:**
  - `GET`: `/`, `/video_feed`, `/video_feed_tree`, `/health`, `/api/status`, `/api/sensors`, `/api/system/network`, `/api/system/git-status`, `/api/targets`, `/api/aruco`, `/api/tree`, `/api/aruco/config`, `/snapshot_aruco` (chụp tĩnh `1920×1080` JSON hoặc `?format=jpg`), `/snapshot_targets`.
  - `POST` (**chỉ mở ở `STANDBY`, khóa cứng `HTTP 403` khi `match_active == 1`**): `/api/aruco/config`, `/api/drive/config`, `/api/drive/command`, `/api/system/git-sync`.
- **Hiệu chuẩn nội tham số `(K, dist)`:** Chạy `vision_rpi/calibrate_camera.py --width 1920 --height 1080` (lưu vào `vision_rpi/calib_c930e.json`, nằm trong `.gitignore`).
- **CLI thực địa (`vision_rpi/aruco_cli.py`):** Hỗ trợ 8 lệnh con `scan`, `fuse-scan`, `tune-lab`, `probe-dict`, `verify-hand-eye`, `generate-sheet` (`--mode fruit|tree`, hỗ trợ `--chessboard`), `verify-tree-sheet` và `watch-tree`.

## 5. Pipeline Mặc định: Thuần ArUco & Các Tùy chọn Bổ trợ Dự phòng
- **Thuần ArUco (Mặc định):** Camera 1 (`aruco_detector.py`) giải mã ArUco trái (`DICT_4X4_100`, `15×15 mm`, `ID 10–99`) + `solvePnP` + IK 3 khớp; Camera 2 (`tree_aruco_camera.py`) giải mã ArUco cây (`DICT_4X4_100`, `75×75 mm`, `ID 1–6`, xác nhận liên tiếp `>= 2` khung).
- **Xác nhận hình tròn cục bộ trên ROI (`--enable-circle-verify`):** `verify_circle_near_marker()` + `build_targets_from_markers_with_circle_verify()` dùng `cv2.HoughCircles` không phụ thuộc màu trên ROI quanh mã (`source = "fused"` hoặc `"aruco_only"`).
- **Phân đoạn trái đỏ/vàng bằng CIE Lab (`fruit_detector.py`, tùy chọn `--enable-fruit`):** Mặc định tắt trên live preview (`ENABLE_FRUIT_PREVIEW = False`) để tối ưu CPU RPi 4B; hỗ trợ `VisionFusionEngine` (`fused`, `aruco_only`, `fruit_only`), `CLAHE`, `OnnxYoloFruitDetector` và `vision_rpi/fruit_lab_config.json`.
- **Đánh giá chất lượng khung hình (`analyze_frame_quality`):** Giám sát định kỳ (1/10 frame trên live preview) độ nét (`laplacian_var`), độ sáng (`mean_luma`) và trạng thái `OK | BLUR | DARK | GLARE`.
- **Xếp hạng mục tiêu hái (`rank_harvest_targets`):** Ưu tiên `in_workspace == True` → không phải `opponent` → bậc tin cậy (`fused > aruco_only > fruit_only`) → gần nhất theo `radial_arm_xy_mm` → cao hơn theo `Z`.
