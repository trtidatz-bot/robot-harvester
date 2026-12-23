# Đặc tả Thị giác máy & Định vị 3D AprilTag (`vision_rpi`)

Tài liệu chuẩn hóa quy ước hệ trục Eye-to-Hand, thông số AprilTag `35×35 mm`, hiệu chuẩn camera `Logitech C930e/C930c` và kiểm tra tầm với EEZYbotARM MK2 v2 đồng bộ giữa `vision_rpi/` và mô hình CAD v2.

## 1. Thông số AprilTag & Tham số hóa
- **Kích thước tag:** `35 × 35 mm` (`APRILTAG_SIZE_MM = 35.0`), gắn kèm trái `Ø80 mm`.
- **Họ mã (`APRILTAG_DICT_NAME`):** Mặc định `DICT_APRILTAG_36h11`, hỗ trợ chuyển nhanh qua cấu hình hoặc tự dò (`auto_detect_dictionary()` / `apriltag_cli.py probe-dict`) với `DICT_APRILTAG_25h9`, `DICT_APRILTAG_16h5`, `DICT_APRILTAG_36h10` khi BTC chốt mã chính thức.
- **3 hệ bù lệch tâm tag–trái (mặc định `(0.0, 0.0, 0.0)` mm):**
  - `TAG_TO_FRUIT_OFFSET_TAG_MM`: Bù theo hệ tọa độ mặt tag (`+X_tag` phải, `+Y_tag` lên, `+Z_tag` hướng ra ngoài mặt tag; ví dụ dán mặt trước quả `Ø80` thì tâm quả lùi `-40 mm` theo `Z_tag`).
  - `TAG_TO_FRUIT_OFFSET_CAM_MM`: Bù theo hệ tọa độ Camera OpenCV.
  - `TAG_TO_FRUIT_OFFSET_ROBOT_MM`: Bù theo hệ Robot Base (`+Z_robot` hướng lên; ví dụ trái treo dưới tag `45 mm` theo trọng lực dùng `(0.0, 0.0, -45.0)`).
- **Lọc độ tin cậy & Định vị 3D:**
  - Kiểm tra chirality mặt tag hướng về camera (`dot(R_tag[:, 2], -tvec) > 0`), giới hạn sai số chiếu ngược `MAX_REPROJ_ERROR_PX = 5.0 px` và dải chiều sâu `MIN_TAG_Z_MM = 120.0 mm .. MAX_TAG_Z_MM = 2000.0 mm` từ `solvePnP` (`SOLVEPNP_IPPE_SQUARE`).
  - Khi xe dừng hái (`VISION & IK`), mặc định chụp **5 khung hình tĩnh liên tiếp (`STILL_STABILIZE_FRAMES = 5`)** tại `1280×720` và lấy trung vị (`detect_multi_frame()`) để triệt tiêu rung động nhỏ.
- **Phân loại xuất xứ trái:** Tham số hóa qua `HOME_TAG_IDS` và `OPPONENT_TAG_IDS` (`classify_fruit_origin()` → `"home"` / `"opponent"` / `"unknown"`), ưu tiên sắp xếp trái sân nhà trong vùng làm việc trước.

## 2. Quy ước Hệ trục, Portrait & Phép biến đổi Eye-to-Hand (`T_cam_to_robot`)
- **Hệ Robot Base (`_robot`):** Gốc `(0, 0, 0)` tại tâm khung xe trên mặt sàn (`Z = 0`):
  - `+X_robot`: Hướng sang phải xe (phía cây thông).
  - `+Y_robot`: Hướng về phía trước xe (chiều chạy thuận kim đồng hồ).
  - `+Z_robot`: Hướng thẳng đứng lên trên.
- **Vị trí gắn cố định theo CAD v2 (`cad/scripts/inv_build_assembly_v2.py` — *sẽ đồng bộ lại sau đợt thu nhỏ `merging.iam`*):**
  - Camera `Logitech C930e/C930c`: `(-115.0, +155.0, 620.0)` mm, lắp xoay dọc Portrait 90° ngược chiều kim đồng hồ (`CAD_V2_PORTRAIT_ROTATION = "90_ccw"`). Khi test camera đặt ngang trên bàn, giữ `CAM_PORTRAIT_ROTATION = "none"`; khi lắp lên robot đúng CAD v2, đặt `CAM_PORTRAIT_ROTATION = "90_ccw"`.
  - Gốc khớp vai cánh tay `EEZYbotARM MK2 v2`: `(0.0, +125.0, 675.0)` mm (`L1 = 310 mm`, `L2 = 345 mm`, `L_grip = 105 mm`, `R_w_max = 609.15 mm`). *(Trên Base 2 tầng `merging.iam` hiện hành `Z_deck ≈ 209 mm` và đang có lịch thu nhỏ thêm; sau khi hoàn tất thu nhỏ CAD mới chốt lại tọa độ `Z`.)*
- **Ma trận xoay danh định Camera OpenCV → Robot Base (khi ảnh đã dựng đứng):**
  - `+X_cv` (phải ảnh) $\rightarrow$ `-Y_robot`
  - `+Y_cv` (xuống ảnh) $\rightarrow$ `-Z_robot`
  - `+Z_cv` (trước ống kính) $\rightarrow$ `+X_robot`
  - Tọa độ mục tiêu giao cho bộ giải IK cánh tay là `fruit_arm_mm = P_fruit_robot - ARM_ORIGIN_ROBOT_MM`.
- **Biến đổi nội tham số `(K, dist)` khi xoay/đổi độ phân giải:**
  - `CameraCalibration.rotate()` biến đổi chính xác `(fx, fy, cx, cy, p1, p2)` cho `"90_cw"`, `"90_ccw"`, `"180"`.
  - `CameraCalibration.scale_to()` bảo toàn pixel vuông (`fx == fy`) khi chuyển giữa khung 16:9 (`1280×720`) và 4:3 center-crop (`640×480`) của `Logitech C930e/C930c`.
  - `default_c930e_calibration()` tính tiêu cự ước lượng theo cạnh ngắn `short_side = min(width, height)` (`fx = 736.0 * short_side / 720.0`) để không sai ở chế độ Portrait.

## 3. Kiểm tra Tầm với & Soft Limits MK2 v2 (`check_arm_workspace`, `solve_arm_ik_mk2`)
- **Đồng bộ tham số với `cad/scripts/simulate_arm_inventor_v2.py`:**
  - `ARM_L1_MM = 310.0`, `ARM_L2_MM = 345.0`, `ARM_L_GRIP_MM = 105.0`, `ARM_RW_MAX_MM = 609.15` (`0.93 × (L1 + L2)`), `ARM_RW_MIN_MM = 120.0`.
  - `ARM_LIFT_Z_MM = 25.0` (bước bắt buộc nhấc thẳng trục Z `+2,5 cm` tháo móc trước khi xoay đế).
  - `ARM_Z_MIN_ROBOT_MM = 180.0`, `ARM_Z_MAX_ROBOT_MM = 1250.0`.
  - Soft Limits khớp: `θ_base ∈ [-185°, +185°]`, `θ1 ∈ [-36°, +140°]`, `θ2 ∈ [-115°, +70°]`, góc khuỷu trong `∈ [28°, 155°]`.
- `check_arm_workspace()` kiểm tra nửa không gian `+X` (`dx > 50 mm`), giới hạn Z và nghiệm IK hợp lệ cho **cả vị trí kẹp `P` lẫn vị trí sau nhấc tháo móc `P + (0, 0, +25 mm)`**.

## 4. Giám sát Live 2 Camera (Read-Only), Hiệu chuẩn & Công cụ Thực địa
- **Mặc định tự khởi động đồng thời cả 2 camera khi RPi 4B boot (`robot-vision.service`):**
  - **Camera 1 (`Logitech C930e/C930c` USB `/dev/video0`):** Preview MJPEG `640 × 480 @ 30fps` (`/video_feed`) chạy mặc định **thuần AprilTag (`AprilTag-Only`)** (`ENABLE_STREAM = True`, `ENABLE_APRILTAG_PREVIEW = True`, `ENABLE_CIRCLE_VERIFY_PREVIEW = False`, `ENABLE_FRUIT_PREVIEW = False`), tối ưu với `APRILTAG_QUAD_DECIMATE = 2.0` (khi dùng `CORNER_REFINE_APRILTAG`) kết hợp tinh chỉnh góc `cv2.cornerSubPix` trên ảnh xám gốc full-res để giữ độ chính xác `solvePnP` và đạt `CAM1: OK` (`>= 10 fps`). Hỗ trợ bật dự phòng `--enable-circle-verify` hoặc `--enable-fruit`, và chụp tĩnh `1280 × 720` qua `capture_still_for_apriltag()` / `capture_and_detect_still()` (thread-safe, khóa `AUTOFOCUS = 0`, `FIXED_FOCUS_VALUE = 30`).
  - **Camera 2 (`RPi V1.3 OV5647` CSI-2 `picamera2`):** Chốt cấu hình `640 × 480 @ 30fps` đọc QR khe ray `200 mm` (preview `/video_feed_qr`, hỗ trợ `--qr-source` USB khi test PC); mặc định bật tự động phơi sáng `AeEnable = True` (`AeExposureMode = Short`, `EV = +0.7`, hỗ trợ chuyển thủ công `--qr-manual-exposure` khi bật thanh 20 LED) và giải mã `pyzbar` ở chế độ `QRCODE`-only (`CAM2: OK`).
- **Quy ước overlay tối giản trên khung ảnh live MJPEG:**
  - Khung video chỉ hiển thị duy nhất nhãn góc trên trái `Camera 1` (`/video_feed`) và `Camera 2` (`/video_feed_qr`), cùng khung AprilTag / khung QR khi phát hiện được.
  - Với mỗi mã **AprilTag** phát hiện trên Camera 1: vẽ khung viền + trục 3D trên mã; **dòng 1 ngay dưới cạnh dưới mã** hiển thị `ID:<id> XYZ(<x>,<y>,<z>)mm` (tọa độ 3D trong hệ gốc khớp vai Arm Base); **dòng 2 ngay dưới dòng tọa độ** hiển thị góc 3 khớp `B:<base> S:<sh> E:<el> deg` (hoặc `Joint: OUT OF RANGE` nếu ngoài tầm với).
  - Bỏ hoàn toàn các dòng text FPS, `QUALITY: ... (Sharp:... Luma:...) | Targets:...`, `(none) | Tags:... | Fruits:...` và dòng chân ảnh `ROBOT HARVESTER | READ-ONLY MONITOR` trên frame video; toàn bộ telemetry chi tiết (bao gồm FPS) vẫn giữ đầy đủ qua `/api/status`, `/api/targets`, `/api/qr` và các badge Web Dashboard.
- **Giám sát qua Wi-Fi & Cảnh báo sức khỏe 2 Camera qua UART1:**
  - Dashboard `http://rpi-harvester.local:5000/` luôn mở kể cả khi thi đấu (tự khóa lệnh điều khiển `HTTP 403` ngay khi `match_active == 1`), hiển thị song song 2 khung live stream, FPS, tag, QR, mô hình 3D IMU và các thẻ trạng thái hệ thống.
  - Theo tiêu chí ổn định (`INIT / OK / UNSTABLE / FAIL`), khi một hoặc cả 2 camera không kết nối được hoặc mất khung hình liên tiếp (`>= 10` frame), hệ thống không sập mà tự thử mở lại mỗi `3.0s` và gửi gói `0x11 MSG_VISION_HEALTH` (`1 Hz` + gửi ngay khi đổi trạng thái, xem [uart_protocol.md](uart_protocol.md)) sang `ESP32-S3` cũng như hiển thị cảnh báo trực tiếp trên Dashboard.
- **Endpoint debug, telemetry & điều khiển `STANDBY`:** `GET /api/status` (trạng thái hợp nhất 2 camera + UART ESP32 + chất lượng ảnh), `GET /api/sensors` (IMU/Odom 3D & telemetry), `GET /api/system/network` (IP/RSSI/`ArduinoOTA` ESP32-S3), `GET /api/targets` (danh sách `HarvestTarget` đã xếp hạng + `frame_quality`), `GET /api/apriltags`, `GET /api/qr`, `GET /snapshot_apriltag` (chụp tĩnh `1280×720` đa khung hình trả JSON hoặc `?format=jpg`), `GET /snapshot_targets` (chụp tĩnh `1280×720` hợp nhất AprilTag + CIE Lab). Các endpoint `POST` (`POST /api/drive/config`, `POST /api/drive/command`, `POST /api/system/git-sync`) **chỉ hoạt động khi `STANDBY` và tự khóa cứng `HTTP 403` khi `match_active == 1`**.
- **Hiệu chuẩn nội tham số `(K, dist)`:** Chạy `vision_rpi/calibrate_camera.py` (hỗ trợ `--interactive`, tự lọc outlier reprojection, lưu kèm `portrait_rotation` & `rms_px` vào `vision_rpi/calib_c930e.json`; file này nằm trong `.gitignore` nên được giữ nguyên khi đồng bộ GitHub).
- **CLI thực địa (`vision_rpi/apriltag_cli.py`):** Hỗ trợ 6 lệnh con `scan`, `fuse-scan`, `tune-lab`, `probe-dict`, `verify-hand-eye` và `generate-sheet` (xuất tờ AprilTag `35×35 mm` & bàn cờ `9×6` ô `25 mm` chuẩn 300 DPI).

## 5. Pipeline Mặc định (`24/12`): Thuần AprilTag & Các Tùy chọn Bổ trợ Dự phòng
- **Thuần AprilTag (`AprilTag-Only` — Mặc định trên live preview):** Giải mã `AprilTag 35×35 mm` (`APRILTAG_QUAD_DECIMATE = 2.0` + `cv2.cornerSubPix` full-res), tính trực tiếp tọa độ 3D trong hệ Camera/Robot/Arm và giải IK 3 khớp cho từng thẻ; hiển thị tọa độ `ID:<id> XYZ(...)mm` ngay dưới mã và góc các khớp `B:... S:... E:... deg` ngay dưới dòng tọa độ.
- **Xác nhận hình tròn cục bộ trên ROI (`Circle ROI Verification` — Tùy chọn `--enable-circle-verify`):** Dành cho quả châu cây thông `Ø80 mm` nếu cần xác nhận 2 lần (bề mặt nhung lì, kim tuyến, bóng gương phản chiếu nên **không phụ thuộc màu sắc**):
  - Sau khi `AprilTagDetector` giải mã tag và tính tọa độ 3D sơ bộ, `verify_circle_near_tag()` chiếu tâm dự kiến lên ảnh và dùng `cv2.HoughCircles` (`HOUGH_GRADIENT`, `CIRCLE_VERIFY_RADIUS_TOL = 0.35`, `CIRCLE_VERIFY_ROI_SCALE = 2.8`) trên ROI cục bộ quanh bán kính quang học kỳ vọng $r_{\text{exp}} = f_x \cdot 40 / Z_{\text{cam}}$ (áp `CLAHE` nhẹ + `GaussianBlur`) để xác nhận sự hiện diện của quả châu và tinh chỉnh tâm 3D (`source = "fused"`, `fruit_color = "circle"`, `fruit_verified = True`, giới hạn sai lệch an toàn `<= 75 mm`).
  - Khi không có AprilTag nào trong khung hình, bước kiểm tra hình tròn tốn `0.0 ms`; khi có AprilTag chỉ tốn `~1.5 ms/tag`. Nếu chỉ thấy tag mà chưa xác nhận được hình tròn đi kèm, trả về `source = "tag_only"` (`fruit_verified = False`).
- **Phân đoạn trái đỏ/vàng bằng CIE Lab (`fruit_detector.py` — Chế độ tùy chọn dự phòng):** Giữ lại làm chế độ dự phòng khi bật cờ `--enable-fruit` (mặc định tắt trên live preview `ENABLE_FRUIT_PREVIEW = False` để tiết kiệm `~48 ms/frame` CPU trên RPi 4B); vẫn hỗ trợ đầy đủ `VisionFusionEngine` (`fused`, `tag_only`, `fruit_only`), `CLAHE` kênh `L*`, tách nền lá thông, `OnnxYoloFruitDetector` và cấu hình tại `vision_rpi/fruit_lab_config.json`.
- **Đánh giá chất lượng khung hình (`analyze_frame_quality`):** Giám sát định kỳ (1/10 frame trên live preview để tối ưu CPU) độ nét (`laplacian_var`), độ sáng trung bình (`mean_luma`), tỷ lệ cháy sáng/tối (`OK | BLUR | DARK | GLARE`) qua `/api/status` & `/api/targets`.
- **Xếp hạng mục tiêu hái (`rank_harvest_targets`):** Ưu tiên `in_workspace == True` → không phải `opponent` → bậc tin cậy (`fused > tag_only > fruit_only`) → gần nhất theo bán kính ngang `radial_arm_xy_mm` → cao hơn theo `Z`.
- **Tối ưu preview & chụp tĩnh trên RPi 4B:** Live preview `640×480` chạy thuần AprilTag (`APRILTAG_QUAD_DECIMATE = 2.0`) đạt `CAM1: OK`; khi xe dừng `VISION & IK` (`/snapshot_targets`, `fuse-scan`), chụp tĩnh `1280×720` qua `N = 5` khung hình để lọc trung vị & đo độ rung `pose_jitter_mm`.
