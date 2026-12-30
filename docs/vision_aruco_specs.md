# Đặc tả Thị giác máy & Định vị 3D Thuần ArUco `DICT_4X4_100` (`vision_rpi`)

Tài liệu chuẩn hóa quy ước hệ trục Eye-to-Hand, thông số **ArUco `DICT_4X4_100`** khớp PDF `ArUco_A4_T1-T6_Qua10-99_Tieng_Viet.pdf` và mẫu thực tế cuối `28/12/2026` (cây `75×75 mm` `ID 1–6` **chưa chốt vị trí dán cụ thể**; trái mẫu bóng `30–40 mm` kèm thẻ nhựa trắng phủ bì **`16×16 mm` / ô đen ArUco `14×14 mm`, dao động `14–16 mm`**, `ID 10–99` gắn **phía trên khớp nam châm ở lại trên cây**), cấu hình động từ Web Dashboard (`vision_rpi/aruco_config.json` & `camera_pose_config.json`), hiệu chuẩn camera `Logitech C930e/C930c` (`1920×1080`) và kiểm tra tầm với EEZYbotARM MK2 v2 đồng bộ giữa `vision_rpi/` và mô hình CAD v2.

## 1. Thông số Mặc định ArUco `DICT_4X4_100` (Chuẩn PDF & Mẫu Thực tế `28/12/2026`) & Cấu hình Động
- **Hệ 2 camera thuần `cv2.aruco` (đã loại bỏ hoàn toàn QR, AprilTag và `pyzbar`):**
  - Danh sách họ mã hỗ trợ chỉnh sửa trên Dashboard (`SUPPORTED_ARUCO_DICTS`): `DICT_4X4_50`, `DICT_4X4_100`, `DICT_4X4_250`, `DICT_4X4_1000`, `DICT_5X5_50`, `DICT_5X5_100`, `DICT_5X5_250`, `DICT_5X5_1000`, `DICT_6X6_50`, `DICT_6X6_100`, `DICT_6X6_250`, `DICT_6X6_1000`, `DICT_7X7_50`, `DICT_7X7_100`, `DICT_7X7_250`, `DICT_7X7_1000`.
- **Bảng tham số mặc định (từ PDF chuẩn):**

| Tham số | Camera 1 (`cam1_fruit` — `Logitech C930e/c`) | Camera 2 (`cam2_tree` — `RPi V1.3 OV5647`) |
|---|---|---|
| `dict_name` | `DICT_4X4_100` | `DICT_4X4_100` |
| `marker_size_mm` | **`14.0`** *(ô đen `14×14 mm`, dao động `14–16 mm`; viền nhựa trắng phủ bì `16×16 mm`)* | **`75.0`** (`75 × 75 mm` — *chưa chốt vị trí dán cụ thể*) |
| `id_min` .. `id_max` | **`10` .. `99`** (`FRUIT_MARKER_IDS`) | **`1` .. `6`** (`TREE_MARKER_IDS`, nhãn `T1..T6`) |
| `corner_win_size` | `3` (`CORNER_REFINE_SUBPIX`) | `3` (`CORNER_REFINE_SUBPIX`) |
| `min_marker_perimeter_rate` | `0.01` | `0.02` |
| `error_correction_rate` | `0.4` | `0.4` |
| Tham số riêng | `max_reproj_error_px = 5.0`, `adaptiveThreshWinSizeMax = 43` | `confirm_frames = 2` (liên tiếp) |

- **Chỉnh sửa trực tiếp trên Web Dashboard (không cần sửa code / restart service):**
  - Giao diện `vision_rpi/dashboard.html` cung cấp panel **Cấu hình Mã ArUco 2 Camera** (chỉ mở ở `STANDBY`, tự khóa cứng **`HTTP 403`** khi `match_active == 1`).
  - `GET /api/aruco/config`: trả về cấu hình hiện hành (`config`), mặc định PDF (`defaults`), danh sách `supported_dicts` và đường dẫn `config_path`.
  - `POST /api/aruco/config`: hỗ trợ cập nhật từng phần/toàn bộ `cam1_fruit` và `cam2_tree` hoặc `{"reset_defaults": true}`. Backend validate chặt trước khi áp dụng **hot-reload thread-safe** vào `ArucoDetector.update_config()` và `TreeArucoCameraWorker.update_aruco_config()`, đồng thời lưu cục bộ vào `vision_rpi/aruco_config.json` (đã đưa vào `.gitignore` để không bị ghi đè khi đồng bộ GitHub).
- **Lưu ý thực địa (*quiet zone*, mẫu cuối `28/12/2026`):** Thẻ nhựa trắng in 3D phủ bì **`16×16 mm`**, ô vuông đen ArUco **`14×14 mm`** (có thể dao động **`14–16 mm`** giữa các thẻ; chỉnh nóng trên Dashboard `/api/aruco/config`). Vì khung nhựa trắng hơi bóng và viền mảnh (~`1 mm`/cạnh), bộ giải mã nâng **`ARUCO_ADAPTIVE_THRESH_MAX = 43`** (`adaptiveThreshWinSizeMax = 43`, step `4`) để bắt ổn định các mẫu như `ID 16` (xoài vàng) và `ID 18` (bí ngô cam).
- **Cấu trúc gắn thẻ cuối `28/12/2026`:** Từ trên xuống là `Dây xanh trên (cành)` → `Thẻ trắng 16 mm / ô đen ArUco 14 mm (14–16 mm)` → `Khớp nam châm hình trụ` → **`Nắp trụ dưới LÀ NAM CHÂM` đi chung với trái** + `dây xanh dưới (~30–50 mm)` → `Trái mẫu bóng 30–40 mm`. Do thẻ nằm **phía trên khớp nam châm nên ở lại trên cây sau khi hái** → **YOLO + Motion-Stereo là trục định vị 3D chính; TUYỆT ĐỐI không hái mù chỉ dựa vào ArUco**.
- **3 hệ bù lệch tâm mã–trái:**
  - `ARUCO_TO_FRUIT_OFFSET_MARKER_MM`: `(0.0, 0.0, 0.0)` mm — bù theo hệ tọa độ mặt mã (`+X_marker` phải, `+Y_marker` lên, `+Z_marker` hướng ra ngoài mặt mã).
  - `ARUCO_TO_FRUIT_OFFSET_CAM_MM`: `(0.0, 0.0, 0.0)` mm — bù theo hệ tọa độ Camera OpenCV.
  - `ARUCO_TO_FRUIT_OFFSET_ROBOT_MM`: **`(0.0, 0.0, -55.0)` mm** (mặc định fallback thuần ArUco theo thực đo 2 ảnh mẫu cuối `~45–68 mm` tâm mã → tâm trái theo trọng lực `-Z_robot`).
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
  - Camera `Logitech C930e/C930c`: `(0.0, +155.0, 1209.0)` mm (cao **`+1000 mm`** so với khớp đế $\theta_1$ tại `Z = 209 mm`), lắp xoay dọc Portrait (`CAM_DEFAULT_PORTRAIT_ROTATION = "90_cw"`, tương thích xoay `"90_ccw"`). Khi test camera đặt ngang trên bàn, giữ `CAM_PORTRAIT_ROTATION = "none"`.
  - Gốc khớp đế xoay $\theta_1$ cánh tay `EEZYbotARM MK2` (theo bảng D-H mới `30/12/2026`): `(0.0, +125.0, 209.0)` mm trên mặt sàn tầng 2 `merging.iam` (`Z_deck = 209 mm`). Thông số D-H thực tế: **`l1 = 70 mm, l2 = 85 mm, l3 = 600 mm, l4 = 300 mm, l5 = 100 mm`** (`ARM_L_GRIP_MM = 0 mm` đã gộp trong `l1, l5`, khớp vai tại `Z = 209 + 85 = 294 mm`, `R_w_max = 837.0 mm`, `d_w_min = 301.0 mm`).
- **Ma trận xoay danh định Camera OpenCV → Robot Base (khi ảnh đã dựng đứng):**
  - `+X_cv` (phải ảnh) → `-Y_robot`
  - `+Y_cv` (xuống ảnh) → `-Z_robot`
  - `+Z_cv` (trước ống kính) → `+X_robot`
  - Tọa độ mục tiêu giao cho bộ giải IK cánh tay là `fruit_arm_mm = P_fruit_robot - ARM_ORIGIN_ROBOT_MM`.
- **Biến đổi nội tham số `(K, dist)` khi xoay/đổi độ phân giải:**
  - `CameraCalibration.rotate()` biến đổi chính xác `(fx, fy, cx, cy, p1, p2)` cho `"90_cw"`, `"90_ccw"`, `"180"`.
  - `CameraCalibration.scale_to()` bảo toàn pixel vuông (`fx == fy`) khi chuyển giữa khung 16:9 (`1920×1080` / `1280×720`) và 4:3 center-crop (`640×480`) của `Logitech C930e/C930c`.
  - `default_c930e_calibration()` tính tiêu cự ước lượng theo cạnh ngắn `short_side = min(width, height)` (`fx = 736.0 * short_side / 720.0`) để không sai ở chế độ Portrait.

## 3. Kiểm tra Tầm với & Soft Limits MK2 (`check_arm_workspace`, `solve_arm_ik_mk2`, `solve_arm_fk_mk2`)
- **Thông số động học D-H mới (`30/12/2026`, đồng bộ với `firmware_esp32/include/arm_actuators.h` & `scripts/generate_kinematics_docx.py`):**
  - `ARM_DH_L1_MM = 70.0`, `ARM_DH_L2_MM = 85.0`, `ARM_L1_MM = 600.0` (`l3`), `ARM_L2_MM = 300.0` (`l4`), `ARM_DH_L5_MM = 100.0` (`l5`), `ARM_L_GRIP_MM = 0.0`.
  - `ARM_RW_MAX_MM = 837.0` (`0.93 × (600 + 300)`), `ARM_DW_MIN_MM = 301.0` (`|600 - 300| + 1`), `ARM_RW_MIN_MM = 105.0` (`> l5 = 100 mm`).
  - `ARM_LIFT_Z_MM = 25.0` (bước bắt buộc nhấc thẳng trục Z `+2,5 cm` tháo móc trước khi xoay đế).
  - `ARM_Z_MIN_ROBOT_MM = 180.0`, `ARM_Z_MAX_ROBOT_MM = 1250.0`.
  - **Homing đế xoay & Soft Limits khớp:** `HOME_BASE_DEG = -90.0°` (chạm công tắc `KW12-3` hướng ra phía ngoài xe; quay **`+90° CCW`** sẽ hướng thẳng **`0°`** vào phía cây `+X`), `SAFE_FOLD_BASE_DEG = -85.0°` (lùi `+5°` CCW để nhả công tắc), `θ_base ∈ [-92°, +200°]`, `θ_sh ∈ [-36°, +140°]`, `θ_fa ∈ [-115°, +70°]` (góc tuyệt đối cẳng tay MK2 `θ2 + θ3`), góc khuỷu trong `∈ [28°, 155°]`.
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
  - `GET`: `/`, `/video_feed`, `/video_feed_tree`, `/health`, `/api/status`, `/api/sensors`, `/api/system/network`, `/api/system/git-status`, `/api/targets`, `/api/aruco`, `/api/tree`, `/api/aruco/config`, `/api/camera/pose`, `/api/scan/latest`, `/snapshot_aruco` (chụp tĩnh `1920×1080` JSON hoặc `?format=jpg`), `/snapshot_targets`.
  - `POST` (**chỉ mở ở `STANDBY`, khóa cứng `HTTP 403` khi `match_active == 1`**): `/api/aruco/config`, `/api/camera/pose`, `/api/scan/trigger`, `/api/drive/config`, `/api/drive/command`, `/api/system/git-sync`.
- **Hiệu chuẩn nội tham số `(K, dist)`:** Chạy `vision_rpi/calibrate_camera.py --width 1920 --height 1080` (lưu vào `vision_rpi/calib_c930e.json`, nằm trong `.gitignore`).
- **CLI thực địa (`vision_rpi/aruco_cli.py`):** Hỗ trợ 8 lệnh con `scan`, `fuse-scan`, `tune-lab`, `probe-dict`, `verify-hand-eye`, `generate-sheet` (`--mode fruit|tree`, hỗ trợ `--chessboard`), `verify-tree-sheet` và `watch-tree`.

## 5. Pipeline Mặc định: Thuần ArUco & Các Tùy chọn Bổ trợ Dự phòng
- **Thuần ArUco (Mặc định):** Camera 1 (`aruco_detector.py`) giải mã ArUco trái (`DICT_4X4_100`, `15×15 mm`, `ID 10–99`) + `solvePnP` + IK 3 khớp; Camera 2 (`tree_aruco_camera.py`) giải mã ArUco cây (`DICT_4X4_100`, `75×75 mm`, `ID 1–6`, xác nhận liên tiếp `>= 2` khung).
- **Xác nhận hình tròn cục bộ trên ROI (`--enable-circle-verify`):** `verify_circle_near_marker()` + `build_targets_from_markers_with_circle_verify()` dùng `cv2.HoughCircles` không phụ thuộc màu trên ROI quanh mã (`source = "fused"` hoặc `"aruco_only"`).
- **Phân đoạn trái đỏ/vàng bằng CIE Lab (`fruit_detector.py`, tùy chọn `--enable-fruit`):** Mặc định tắt trên live preview (`ENABLE_FRUIT_PREVIEW = False`) để tối ưu CPU RPi 4B; hỗ trợ `VisionFusionEngine` (`fused`, `aruco_only`, `fruit_only`), `CLAHE`, `OnnxYoloFruitDetector` và `vision_rpi/fruit_lab_config.json`.
- **Đánh giá chất lượng khung hình (`analyze_frame_quality`):** Giám sát định kỳ (1/10 frame trên live preview) độ nét (`laplacian_var`), độ sáng (`mean_luma`) và trạng thái `OK | BLUR | DARK | GLARE`.
- **Xếp hạng mục tiêu hái (`rank_harvest_targets`):** Ưu tiên `in_workspace == True` → không phải `opponent` → bậc tin cậy (`fused > aruco_only > fruit_only`) → gần nhất theo `radial_arm_xy_mm` → cao hơn theo `Z`.

## 6. Pipeline Quét Trái Cốt lõi cho Trái Mẫu `30–40 mm` (Ý tưởng 1 v2 — `fruit_scan_pipeline.py`)
- **Bối cảnh thực tế cuối `28/12/2026` (từ `Sa_Ban_Sample/`, đợt chụp `27/12/2026` & 2 ảnh mẫu cuối):** **4 loại trái bóng `30–40 mm`** (`pumpkin` dẹt có múi `~38×25 mm`, `persimmon` `~35×34 mm`, `mango` thuôn `~28×42 mm`, và `bell_pepper` ớt chuông vàng `~32×40 mm` — xuất hiện ít hơn) treo dây xanh dưới **khớp nam châm hình trụ** (**nắp trụ dưới đi chung với trái là nam châm**, dây xanh `~30–50 mm`), còn thẻ nhựa trắng **`16×16 mm` / ô đen `ArUco 14×14 mm` (dao động `14–16 mm`)** nằm **phía trên khớp nam châm nên ở lại trên cây sau khi hái**. Chùm **cherry / berry đỏ trang trí** (`8–12 mm`) gắn chết trên cành là **nhiễu background** (không tính là trái hái).
- **Cấu hình độ cao, góc đặt camera & Căn vị trí mã cây động (`GET`/`POST /api/camera/pose` → `vision_rpi/camera_pose_config.json`):**
  - Mặc định **`Z_cam = 1209.0 mm`** (cao **`+1000 mm`** so với khớp đế $\theta_1$ tại `Z = 209 mm`, hỗ trợ chỉnh nóng **`[150, 1600] mm`**), `X_cam = 0.0 mm`, `Y_cam = 155.0 mm`, `pitch = +18.0°`, `roll = 0.0°`, `yaw = 0.0°`, **CHỐT `portrait_rotation = "90_cw"`** (gắn chữ `logitech` ở TRÊN, `HD 1080p` ở DƯỚI, chân kẹp bên PHẢI khi nhìn vào mặt ống kính), `stereo_step_mm = 150.0`, `stereo_num_stops = 3`, `burst_frames = 2`, `burst_interval_ms = 350`, `yolo_conf = 0.45`.
  - **Cấu hình động mã ArUco cây (do chưa chốt vị trí dán cụ thể từ BTC):** `tree_tag_to_stop1_mm = 0.0` (`[-400, 600] mm`), `tree_stop_final_offset_mm = -125.0` (`[-300, 300] mm`), và `tree_marker_to_index` hỗ trợ đủ `ID 1..6` (`{1:1, 2:2, 3:3, 4:1, 5:2, 6:3}` hoặc nhập chuỗi `"1:1,2:2,3:3,4:1,5:2,6:3"` trên Dashboard). Hot-reload thẳng xuống `HarvestFsmController.update_tree_config()` ở `STANDBY`, khóa cứng `HTTP 403` khi `match_active == 1`.
  - **Đồng bộ hình học FSM (`vision_config.py`, `fsm_harvest.py`):** **`HOME_BASE_DEG = -90.0°`** (+90° CCW hướng vào cây `0°`), **`SAFE_FOLD_BASE_DEG = -85.0°`** (`SCAN_PARK_POSE_DEG = (-85.0, 100.0, -40.0)` nhả công tắc `+5°`, tránh che C930c và tránh quệt tán `+X`); **`TREE_STOP_FINAL_OFFSET_MM = -125.0 mm`** (3 điểm dừng `-425 -> -275 -> -125 mm` đưa gốc tay `ARM_ORIGIN (+125 mm)` ngang tâm cây để với đủ cả 2 nửa tán).
  - Hot-reload `T_cam_to_robot` và `portrait_rotation` xuống `ArucoDetector`, `FruitDetector`, `VisionFusionEngine` và `FruitScanPipeline` không cần restart service; khóa cứng `HTTP 403` khi `match_active == 1`. File local nằm trong `.gitignore`.
- **Trục định vị 3D chính (`YOLO + OpenCV + 3-Point Forward-Only Motion-Stereo`):**
  1. **YOLO Smart 2-Crop ROI (`OnnxYoloFruitDetector.detect_2crop_roi`):** **CHỐT `NCNN FP16` ARM NEON (`fruit_yolo.ncnn.{param,bin}`, `5,31 MB`, `num_threads=2`, `~885 ms`/crop trên RPi 4B, khớp 100% ONNX; dự phòng `onnxruntime` FP32 `threads=2`, `ORT_SEQUENTIAL`, `allow_spinning=0`, `~944 ms`/crop)**, `imgsz=640`, Ultralytics letterbox padding `114` + unpad chuẩn, **CHỐT 1 lớp duy nhất `0=fruit`** (`FRUIT_SAMPLE_CLASSES = ("fruit",)`, gộp 4 loại trái mẫu; đường kính đại diện `Ø~35 mm`, giữ bảng `FRUIT_CLASS_SPECS` tương thích ngược). Chia ảnh gốc `1080×1920` thành 2 crop chồng lấn (trên/dưới) + NMS xuyên crop để giữ trái `30–40 mm` ở `930 mm` đạt `~19 px`.
  1b. **Live AI + ArUco Overlay trên Camera 1 (`camera_stream.py` + `dashboard.html`):** `LiveYoloOverlayWorker` chạy nền dùng chung `infer_lock` (tránh xung đột `onnxruntime`/`ncnn` với `/api/scan/trigger`), vẽ chồng đồng thời khung `fruit` + tâm OpenCV + nhãn `AI[ncnn]` lên live `/video_feed` (tự tạm dừng khi `match_active == 1`, bật/tắt qua `/api/yolo/live` khóa `HTTP 403` khi thi); sau mỗi lần quét lưu ảnh tĩnh `1080p` trên RAM tại `/api/scan/snapshot`.
  2. **Smart Burst + Pipelining nền:** Frame 1 mỗi điểm chạy YOLO 2-Crop; Frame 2 (cách `~350 ms`) chạy **OpenCV ROI centroid tracking (`< 15 ms`)** khử đung đưa dây treo (giảm 50% tải YOLO). Suy luận điểm `i` chạy nền trên thread riêng song song với lúc ESP32 nhích `+150 mm` (`~2.0s`).
  3. **OpenCV tinh chỉnh tâm & ROI ArUco cục bộ:** `refine_fruit_centroid_opencv()` loại điểm lóa bóng (`V > 240 & S < 45`), nền xanh lá thông (`H ∈ [35, 95]`), **dây treo xanh dương (`H ∈ [96, 135], S > 70, V > 45`) và nắp nam châm xám/trắng (`S < 38, V > 150`)** trong bbox YOLO; `detect_aruco_in_fruit_roi()` mở rộng vùng quét lên trên **`~3.15 × bh`** (bao trọn dây xanh `30–50 mm` + khớp nam châm) để kiểm chéo độ sâu **`|Z_stereo - Z_aruco| < 90 mm`** (`ARUCO_STEREO_DEPTH_VERIFY_TOL_MM = 90.0`, nới dung sai do ô đen ArUco dao động `14–16 mm`) và lấy ID khi đọc được.
  4. **3-Point Forward-Only Motion-Stereo (`-425 → -275 → -125 mm`) + IMU Short-Window Zero-Bias Derotation (`0x24 MSG_STEP_DONE`):** Chỉ nhích tiến `+ΔY` để khử backlash hộp số `JGB37-520`; bỏ bước nếu dính cờ `SLIP_SKEW_WARN`; dựng `R_12, t_12` từ `ΔY (0.1 mm)`, `Δyaw (0.01°)` zero-bias tại chỗ (Right-Handed Z-up: `+yaw = CCW`, `-yaw = CW`), `Δpitch/Δroll (0.1°)`; ghép cặp bằng **Hungarian + epipolar gate + 3D Tree-Cylinder gate `(X=630, R=380)` + size gate** rồi giải `DLT SVD` đa góc (`stereo_3v` / `stereo_2v`).
  5. **Mục tiêu Class-Aware & Thứ tự hái:** Cộng lệch điểm ngắm `z_aim_offset_mm` (mặc định **`fruit: -3.0 mm`**; giữ tương thích ngược `pumpkin: -4`, `persimmon: -3`, `mango: -3`, `bell_pepper: -3 mm`), kiểm tra `check_clamshell_detach_workspace()` cho quỹ đạo kéo xiên xuống-lùi `(-ΔR=-30, -ΔZ=-55 mm)` (`0x44 CMD_ARM_LINEAR`, giảm xuống `(-40, -25 mm)` nếu trái thấp `< 320 mm`), và xếp hạng cứng **`in_workspace` → `DƯỚI → TRÊN (Z tăng)` → `NGOÀI → TRONG (X tăng)`**.
- **5 nhóm Dataset thu thập (`vision_rpi/collect_dataset.py` + `POST /api/dataset/capture` lưu RAM `/tmp/`):**
  1. `A1_tree_fruits` (`150–300` ảnh `1080×1920`, `--rotate 90_cw`, đủ 3 tầng cao, cự ly `350–930 mm`).
  2. `A2_aruco_magnet_light` (`60–120` ảnh trái kèm thẻ `ArUco 15×15 mm` + nam châm, đa ánh sáng).
  3. `A3_hard_negatives` (`50–100` ảnh label rỗng: berry đỏ trang trí, tuyết trắng, nam châm/ArUco lẻ, nền sân/thùng).
  4. `B_verify_3d_gt` (`5–8` bộ × 3 điểm `-150/0/+150 mm` × 2 burst kèm tọa độ đo thước tay `(X, Y, Z)` thật).
  5. `C_cam2_ov5647` (`15–30` ảnh hoặc `2–4` clip `5s` trong khe ray `200 mm`, bật 20 LED 5V, thẻ `ArUco 75×75 mm ID 1–6`).
- **Lưu ý trạng thái mở:** Cơ cấu thùng chứa / giao trái vào ống `Ø250 mm` và mốc `MATCH_CUTOFF_SEC = 230` vẫn giữ mở, chưa chốt đổi trong phiên này.
