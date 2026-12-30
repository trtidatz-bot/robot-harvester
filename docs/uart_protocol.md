# Đặc tả Giao thức UART1 Cứng (`RPi 4B <-> ESP32-S3`) & Trạng thái Hệ thống

- **Phạm vi:** Liên kết giao tiếp hai chiều theo thời gian thực giữa **Raspberry Pi 4 Model B** (Thị giác kép + FSM *Look-then-Move*) và **ESP32-S3-DevKitC-1 N8R2** (Chấp hành + Cảm biến). *(Trạng thái hệ thống hiển thị tập trung trên Web Dashboard `http://rpi-harvester.local:5000/` & Serial ESP32; dùng `3× công tắc hành trình KW12-3` cho Homing và `1× MG996R` tại hàm kẹp.)*
- **Trạng thái:** **ĐÃ KHÓA CHUẨN (Gate 1 SSOT)** — đồng bộ giữa `docs/wiring_architecture.md`, `vision_rpi/uart_health.py`, và `firmware_esp32/include/uart_protocol.h`.

---

## 1. Lớp Vật lý & Kết nối Phần cứng (`UART1`)

| Thông số | Raspberry Pi 4B (`A4`) | ESP32-S3-DevKitC-1 (`1.03`) | Ghi chú |
|---|---|---|---|
| **Cổng UART** | `/dev/serial0` → `/dev/ttyAMA0` (PL011) | `UART1` phần cứng | Tuyệt đối **không dùng cáp USB** nối giữa Pi và ESP32 |
| **Chân TX → RX** | `J8 Pin 8` (`GPIO14 / TXD0`, `3.3V`) | `GPIO18` (`RPI_UART_RX`, `3.3V`) | Cắm thẳng (dùng chung nguồn `WH-468 5V 5A`) |
| **Chân RX ← TX** | `J8 Pin 10` (`GPIO15 / RXD0`, `3.3V`) | `GPIO17` (`RPI_UART_TX`, `3.3V`) | Rút giắc khỏi RPi khi cắm USB nạp ESP32 |
| **Mass tham chiếu** | `J8 Pin 6` (`GND`) | `GND` (Star Ground) | Đầu nối `1×3P` + giắc khóa `JST-XH 4P` |
| **Thông số Baud** | **`115200 bps`**, `8N1` (no parity, 1 stop) | **`115200 bps`**, `8N1` | Hardware flow control: **None** |

---

## 2. Khung Bản tin Nhị phân (Binary Frame Format)

Mọi trường số nhiều byte sử dụng chuẩn **Little-Endian (`<`)**.

| Offset | Trường | Kích thước | Giá trị / Ý nghĩa |
|---|---|---:|---|
| `0` | `SOF0` | `1 byte` | `0xAA` (byte đồng bộ đầu khung 1) |
| `1` | `SOF1` | `1 byte` | `0x55` (byte đồng bộ đầu khung 2) |
| `2` | `SEQ` | `1 byte` | Số thứ tự gói tin (`0..255`, tự tăng vòng tròn) |
| `3` | `MSG_TYPE` | `1 byte` | Mã loại bản tin (`0x01..0xFF`) |
| `4` | `LEN` | `1 byte` | Độ dài `PAYLOAD` (`0..64` bytes) |
| `5` | `PAYLOAD` | `LEN bytes` | Dữ liệu bản tin |
| `5 + LEN` | `CRC16_L` | `1 byte` | Byte thấp của `CRC16` (`CRC & 0xFF`) |
| `6 + LEN` | `CRC16_H` | `1 byte` | Byte cao của `CRC16` (`(CRC >> 8) & 0xFF`) |

- **Thuật toán kiểm lỗi:** **`CRC-16/CCITT-FALSE`**
  - Đa thức: `0x1021`
  - Giá trị khởi tạo (`init`): `0xFFFF`
  - `xorout`: `0x0000`, `refin = False`, `refout = False`
  - Phạm vi tính CRC: `[SEQ, MSG_TYPE, LEN, PAYLOAD[0 .. LEN-1]]` (không tính 2 byte `SOF` và 2 byte `CRC16`).
  - Vector kiểm chuẩn: chuỗi ASCII `"123456789"` cho ra `0x29B1`.
- **Tổng chiều dài 1 khung:** `7 + LEN` bytes (tối đa `71` bytes).

---

## 3. Cơ chế ACK/NACK, Heartbeat & Timeout Cứng

| Tham số | Giá trị chuẩn | Hành vi áp dụng |
|---|---:|---|
| **Bản tin `MSG_ACK` (`0x01`)** | Payload `2 bytes` | `<BB`: `(ack_seq, ack_msg_type)` xác nhận nhận đúng CRC |
| **Bản tin `MSG_NACK` (`0x02`)** | Payload `2 bytes` | `<BB`: `(nack_seq, err_code)` — `0x01=CRC`, `0x02=LEN`, `0x03=UNSUPPORTED`, `0x04=LOCKED`, `0x05=SOFT_LIMIT` |
| **Timeout chờ `ACK`** | **`100 ms`** | Áp dụng cho các gói điều khiển (`CMD_*`) hoặc gói yêu cầu xác nhận |
| **Số lần gửi lại (`Retry`)** | **`3` lần** | Sau 3 lần không nhận `ACK`, chuyển trạng thái cảnh báo mất đồng bộ |
| **Chu kỳ Heartbeat / Health** | **`1000 ms` (`1 Hz`)** | RPi gửi `MSG_VISION_HEALTH` mỗi `1.0s` (và **gửi ngay lập tức** nếu trạng thái camera đổi); ESP32 gửi `MSG_ESP_TELEMETRY` phản hồi |
| **Timeout mất kết nối UART** | **`3000 ms`** | Nếu `> 3.0s` không nhận khung hợp lệ từ RPi, ESP32 đánh dấu `rpi_connected = false` (báo `RPi: LOST UART!` qua log Serial & cờ trạng thái); ngược lại RPi đánh dấu `esp32_connected = false` trên Web Dashboard |

---

## 4. Bảng Mã Bản tin (Message Types)

| `MSG_TYPE` | Tên gói | Hướng | Payload | Mô tả |
|---:|---|---|---:|---|
| `0x01` | `MSG_ACK` | Hai chiều | `2B` (`<BB`) | `ack_seq`, `ack_msg_type` |
| `0x02` | `MSG_NACK` | Hai chiều | `2B` (`<BB`) | `nack_seq`, `err_code` |
| `0x10` | `MSG_HEARTBEAT` | Hai chiều | `0..4B` | Gói giữ nhịp dự phòng (rỗng hoặc `uptime_s`) |
| `0x11` | `MSG_VISION_HEALTH` | RPi → ESP32 | **`12B`** (`<BBHHBBBBH`) | Trạng thái 2 camera, FPS, số ArUco trái, ID ArUco cây, FSM state |
| `0x21` | `MSG_ESP_TELEMETRY` | ESP32 → RPi (`1 Hz` / `5 Hz` khi tay chạy) | **`10B`** (`<BHBhhh`) | Trạng thái trận đấu `230s`, mã lỗi HW (đẩy ngay khi đổi `hw_err_mask`), góc ước lượng 3 khớp cánh tay |
| `0x22` | `MSG_IMU_ODOM` | ESP32 → RPi (`5 Hz`) | **`34B`** (`<hhhhhhhhhhhiiHBB`) | Góc Euler MPU6050, Accel/Gyro, vận tốc & quãng đường 2 bánh, cờ E-Stop / settled |
| `0x23` | `MSG_NET_STATUS` | ESP32 → RPi (`0.5 Hz` / on-change) | **`10B`** (`<BB4sbbH`) | Trạng thái Wi-Fi, IPv4, RSSI, cờ sẵn sàng/khóa `ArduinoOTA` |
| `0x24` | `MSG_STEP_DONE` | ESP32 → RPi (on-event) | **`16B`** (`<ihhhhHBB`) | Chốt bước nhích Motion-Stereo: `ΔY` (`0.1 mm`), `ΔL−ΔR`, `Δyaw` (`0.01°` zero-bias), `Δpitch`/`Δroll` (`0.1°`) |
| `0x25` | `MSG_ARM_DONE` | ESP32 → RPi (on-event) | **`12B`** (`<BBhhhHBB`) | Sự kiện kết thúc/ngắt lệnh cánh tay (`0x40/0x41/0x43/0x44`), kèm góc cuối, thời lượng & cờ trạng thái |
| `0x30` | `CMD_DRIVE` | RPi → ESP32 | **`6B`** (`<hHBB`) | Đặt vận tốc mục tiêu / giới hạn quãng đường / mode (`DRIVE_STEP_DIST=5`) / cờ vi sai & giữ hướng |
| `0x31` | `CMD_STOP` | RPi → ESP32 | **`2B`** (`<BB`) | Phanh dừng / Soft E-Stop / Clear E-Stop / `STOP_ARM_ONLY` |
| `0x32` | `CMD_SET_SPEED_CFG` | RPi → ESP32 | **`6B`** (`<HBBH`) | Cấu hình vận tốc chuẩn từ Web (`mm/s`), `max_pwm <= 80%`, `diff_ratio` |
| `0x40` | `CMD_ARM_MOVE` | RPi → ESP32 | **`8B`** (`<hhhH`) | Gửi góc mục tiêu `(theta_base, theta_sh, theta_el)` kèm Soft Limit |
| `0x41` | `CMD_GRIPPER` | RPi → ESP32 | **`2B`** (`<BB`) | Đóng/mở `MG996R` ngàm kẹp (Ramp `3°/20ms`, hỗ trợ `GRIP_CLOSE_SOFT_RELAX` & nhấc Z `+25 mm`) |
| `0x43` | `CMD_ARM_HOME` | RPi → ESP32 | **`1B`** (`<B`) | Chạy chu trình Homing `3× KW12-3` (`Khuỷu -> Vai -> Đế -90°`) & gập tay `SAFE_FOLD (-85°, 100°, -40°)` |
| `0x44` | `CMD_ARM_LINEAR` | RPi → ESP32 | **`8B`** (`<hhHBB`) | Di chuyển tuyến tính `(ΔR, ΔZ)` khóa cứng `Base` (Pre-Check nguyên tử `<= 32` điểm) |

### 4.1. Chi tiết `0x11 MSG_VISION_HEALTH` (`12 bytes`, struct `<BBHHBBBBH`)

| Offset | Tên trường | Kiểu | Đơn vị / Giá trị |
|---:|---|---|---|
| `0` | `cam_main_status` | `uint8` | Camera 1 (`Logitech C930e` USB): `0=INIT`, `1=OK`, `2=UNSTABLE`, `3=FAIL` |
| `1` | `cam_tree_status` | `uint8` | Camera 2 (`RPi V1.3 OV5647` CSI): `0=INIT`, `1=OK`, `2=UNSTABLE`, `3=FAIL` |
| `2..3` | `cam_main_fps_x10` | `uint16` | FPS Camera 1 nhân `10` (VD: `300` = `30.0 fps`) |
| `4..5` | `cam_tree_fps_x10` | `uint16` | FPS Camera 2 nhân `10` (VD: `300` = `30.0 fps`) |
| `6` | `fruit_aruco_count` | `uint8` | Số lượng **`ArUco` trái `15×15 mm` (`DICT_4X4_100`, `ID 10–99`)** đang nhận diện (`0..255`) |
| `7` | `tree_aruco_id` | `uint8` | ID cây **`ArUco 75×75 mm` (`DICT_4X4_100`, `ID 1–6`)** gần nhất (`0` nếu chưa đọc được cây nào) |
| `8` | `fsm_state` | `uint8` | `0=BOOT`, `1=READY`, `2=CRUISE`, `3=STOP_AT_TREE`, `4=VISION_IK`, `5=PICK_DEPOSIT`, `6=CUTOFF_RETURN`, `7=DONE`, `255=FAULT` |
| `9` | `vision_flags` | `uint8` | Bitmask cờ cảnh báo:<br>• `bit0 (0x01)`: `CAM_MAIN_ERR`<br>• `bit1 (0x02)`: `CAM_TREE_ERR`<br>• `bit2 (0x04)`: `CAM_MAIN_UNSTABLE`<br>• `bit3 (0x08)`: `CAM_TREE_UNSTABLE`<br>• `bit4 (0x10)`: `STREAM_ACTIVE` (HTTP MJPEG live monitor đang chạy) |
| `10..11` | `uptime_s` | `uint16` | Thời gian chạy dịch vụ thị giác (giây, bão hòa tại `65535`) |

> **Tiêu chí ổn định camera phía RPi (`vision_rpi/`):**
> - `INIT (0)`: Đang khởi tạo thiết bị (chưa quá thời gian chờ khởi động).
> - `OK (1)`: Đọc khung hình liên tục, FPS $\ge$ ngưỡng tối thiểu (`C930e >= 10.0 fps`, `OV5647 >= 15.0 fps`).
> - `UNSTABLE (2)`: Kết nối mở được nhưng FPS sụt dưới ngưỡng ổn định hoặc rớt `1..9` khung hình liên tiếp.
> - `FAIL (3)`: Không tìm thấy thiết bị, lỗi mở camera lúc khởi động hoặc rớt $\ge 10$ khung hình liên tiếp (`CAM_MAX_CONSECUTIVE_FAILS = 10`). Khi `FAIL`, RPi không crash mà tự thử kết nối lại mỗi `3.0s` và gửi trạng thái qua `0x11 MSG_VISION_HEALTH` để báo ngay lên Web Dashboard `http://rpi-harvester.local:5000/` & Serial ESP32.

### 4.2. Chi tiết `0x21 MSG_ESP_TELEMETRY` (`10 bytes`, struct `<BHBhhh`)

Phát định kỳ `1 Hz` khi rảnh, tự nâng lên **`5 Hz` (`200 ms`)** khi cánh tay đang chạy/homing/linear, và **đẩy ngay on-change** khi nhấn `LA16-11 Start`, khi `hw_err_mask` thay đổi (phản hồi `3× KW12-3` tức thời) hoặc khi `ARM_BUSY` chuyển `1 → 0`.

| Offset | Tên trường | Kiểu | Đơn vị / Giá trị |
|---:|---|---|---|
| `0` | `match_active` | `uint8` | `0 = STANDBY` (cho phép OTA), `1 = RUNNING` (đã nhấn `LA16-11 Start`, khóa OTA, chạy bộ đếm `230s`) |
| `1..2` | `match_elapsed_s` | `uint16` | Thời gian đã trôi qua từ khi bấm `LA16-11 Start` (giây) |
| `3` | `hw_err_mask` | `uint8` | `bit0=LIMIT_BASE (0x01)`, `bit1=LIMIT_SHLD (0x02)`, `bit2=LIMIT_ELBW (0x04)`, `bit3=HOME_TIMEOUT (0x08)`, `bit4=I2C_BUS (0x10)` |
| `4..5` | `arm_base_deg_x10` | `int16` | Góc khớp Đế xoay ước lượng từ bước (`độ × 10`) |
| `6..7` | `arm_sh_deg_x10` | `int16` | Góc khớp Vai ước lượng từ bước (`độ × 10`) |
| `8..9` | `arm_el_deg_x10` | `int16` | Góc khớp Khuỷu ước lượng từ bước (`độ × 10`) |

### 4.3. Chi tiết `0x22 MSG_IMU_ODOM` (`34 bytes`, struct `<hhhhhhhhhhhiiHBB`)

| Offset | Tên trường | Kiểu | Đơn vị / Giá trị |
|---:|---|---|---|
| `0..5` | `roll_deg_x10`, `pitch_deg_x10`, `yaw_deg_x10` | `3× int16` | Góc nghiêng/hướng MPU6050 (`độ × 10`) |
| `6..11` | `ax_mg`, `ay_mg`, `az_mg` | `3× int16` | Gia tốc 3 trục (`milli-g`) |
| `12..17` | `gx_dps_x10`, `gy_dps_x10`, `gz_dps_x10` | `3× int16` | Vận tốc góc Gyro (`độ/giây × 10`) |
| `18..21` | `left_vel_mm_s`, `right_vel_mm_s` | `2× int16` | Vận tốc đo từ 2 encoder `PCNT` (`mm/s`) |
| `22..29` | `left_dist_mm`, `right_dist_mm` | `2× int32` | Quãng đường tích lũy 2 bánh (`mm`) |
| `30..31` | `target_speed_mm_s` | `uint16` | Vận tốc đặt hiện hành (`mm/s`) |
| `32` | `flags` | `uint8` | `bit0=IMU_OK (0x01)`, `bit1=IN_CURVE_180 (0x02)`, `bit2=ESTOP_LATCHED (0x04)`, `bit3=DRIVE_ACTIVE (0x08)`, `bit4=DRIVE_SETTLED (0x10)`, `bit5=SLIP_SKEW_WARN (0x20)`, `bit6=ARM_BUSY (0x40)`, `bit7=ARM_HOMED (0x80)` *(đẩy ngay on-change khi `ARM_BUSY` chuyển `1 → 0`)* |
| `33` | `pwm_pct` | `uint8` | Đỉnh `%PWM` thực xuất ra IBT-2 (`0..80`, khóa cứng `<= 80%`) |

### 4.4. Chi tiết `0x23 MSG_NET_STATUS` (`10 bytes`, struct `<BB4sbbH`)

| Offset | Tên trường | Kiểu | Đơn vị / Giá trị |
|---:|---|---|---|
| `0` | `wifi_state` | `uint8` | `0=OFF`, `1=CONNECTING`, `2=STA_CONNECTED`, `3=AP_FALLBACK`, `4=OTA_IN_PROGRESS` |
| `1` | `ota_flags` | `uint8` | Bitmask cờ OTA/AP:<br>• `bit0 (0x01)`: `OTA_READY` (`ArduinoOTA` đang lắng nghe ở `STANDBY`)<br>• `bit1 (0x02)`: `OTA_LOCKED_MATCH` (`match_active == 1`, OTA & AP đều bị khóa)<br>• `bit2 (0x04)`: `OTA_AUTH_ENABLED` (đã bật mật khẩu xác thực OTA)<br>• `bit3 (0x08)`: `AP_RESCUE_ACTIVE` (đang phát SoftAP cứu hộ khi không có Wi-Fi/Hotspot ngoài) |
| `2..5` | `ip_v4` | `4× uint8` | 4 octet IPv4 thô `a.b.c.d` (`0.0.0.0` nếu chưa có IP) |
| `6` | `rssi_dbm` | `int8` | Cường độ tín hiệu Wi-Fi (dBm) khi STA kết nối (`0` khi ngắt/AP) |
| `7` | `wifi_profile_idx` | `int8` | Chỉ số profile Wi-Fi đang nối (`0..N`, `-1` nếu chưa nối/AP) |
| `8..9` | `ota_port` | `uint16` | Cổng TCP lắng nghe `ArduinoOTA` (mặc định `3232`) |

### 4.4A. Chi tiết `0x24 MSG_STEP_DONE` (`16 bytes`, struct `<ihhhhHBB`)

Đẩy tức thời ngay khi hoàn tất pha `SETTLING` của lệnh `CMD_DRIVE(mode = 5 DRIVE_STEP_DIST)` phục vụ **Motion-Stereo 3D dọc ray** (`-150 → 0 → +150 mm`, chỉ nhích tiến `+ΔY`).

| Offset | Tên trường | Kiểu | Đơn vị / Giá trị |
|---:|---|---|---|
| `0..3` | `delta_y_mm_x10` | `int32` | Quãng đường tiến thực tế trung bình 2 bánh (`0.1 mm`, VD: `1502` = `150.2 mm`) |
| `4..5` | `delta_lr_diff_mm_x10` | `int16` | Chênh lệch quãng đường `ΔL − ΔR` (`0.1 mm`, phát hiện trượt/lệch ngang) |
| `6..7` | `delta_yaw_deg_x100` | `int16` | Tích phân gyro Z trong đúng cửa sổ nhích sau zero-bias tại chỗ `150 ms`, tắt deadband `0.4 dps` (`0.01°`) |
| `8..9` | `delta_pitch_deg_x10` | `int16` | Biến thiên góc pitch trong cửa sổ nhích (`0.1°`) |
| `10..11` | `delta_roll_deg_x10` | `int16` | Biến thiên góc roll trong cửa sổ nhích (`0.1°`) |
| `12..13` | `settle_ms` | `uint16` | Thời gian chờ ổn định rung sau khi dừng (ms) |
| `14` | `cmd_seq` | `uint8` | Số `SEQ` của gói `CMD_DRIVE(DRIVE_STEP_DIST)` tương ứng |
| `15` | `status_flags` | `uint8` | Bitmask trạng thái:<br>• `bit0 (0x01)`: `SETTLED` (đã dừng ổn định)<br>• `bit1 (0x02)`: `SLIP_SKEW_WARN` (`|ΔL − ΔR| > 4.0 mm`)<br>• `bit2 (0x04)`: `GYRO_BIAS_OK` (zero-bias tại chỗ hợp lệ)<br>• `bit3 (0x08)`: `TIMEOUT_STOP` (hết thời gian chờ settle/di chuyển) |

> **Quy ước dấu `delta_yaw_deg` (SSOT Right-Handed Z-up):** `+yaw` = quay ngược chiều kim đồng hồ **CCW** (rẽ trái `-X`), `-yaw` = quay cùng chiều kim đồng hồ **CW** (rẽ phải `+X`). Hằng `IMU_YAW_SIGN = +1.0f` trong `firmware_esp32/src/imu_mpu6050.cpp` khớp trực tiếp với `_rot_zyx()` trong `vision_rpi/fruit_scan_pipeline.py` (đổi thành `-1.0f` nếu lắp úp mạch MPU6050).

### 4.4B. Chi tiết `0x25 MSG_ARM_DONE` (`12 bytes`, struct `<BBhhhHBB`)

Phát tức thời từ ESP32 → RPi mỗi khi kết thúc (hoặc bị ngắt) một lệnh cánh tay/kẹp (`0x40`, `0x41`, `0x43`, `0x44`). Với `CMD_ARM_HOME(HOME_ALL_AND_FOLD)` chỉ phát sau khi hoàn tất cả pha `HomingStage::FOLDING` về `SAFE_FOLD (-85°, 100°, -40°)`.

| Offset | Tên trường | Kiểu | Đơn vị / Giá trị |
|---:|---|---|---|
| `0` | `cmd_seq` | `uint8` | Số `SEQ` của gói lệnh tương ứng |
| `1` | `cmd_type` | `uint8` | `0x40=CMD_ARM_MOVE`, `0x41=CMD_GRIPPER`, `0x43=CMD_ARM_HOME`, `0x44=CMD_ARM_LINEAR` |
| `2..3` | `arm_base_deg_x10` | `int16` | Góc Đế xoay cuối cùng (`độ × 10`) |
| `4..5` | `arm_sh_deg_x10` | `int16` | Góc Vai cuối cùng (`độ × 10`) |
| `6..7` | `arm_el_deg_x10` | `int16` | Góc Khuỷu cuối cùng (`độ × 10`) |
| `8..9` | `duration_ms` | `uint16` | Thời lượng thực thi lệnh (ms, bão hòa `65535`) |
| `10` | `status_flags` | `uint8` | Bitmask:<br>• `bit0 (0x01)`: `OK`<br>• `bit1 (0x02)`: `HOMED`<br>• `bit2 (0x04)`: `LIMIT_HIT`<br>• `bit3 (0x08)`: `TIMEOUT`<br>• `bit4 (0x10)`: `ABORTED`<br>• `bit5 (0x20)`: `GRIP_RELAXED` |
| `11` | `grip_angle_deg` | `uint8` | Góc servo `MG996R` hiện hành (`0..180°`) |

### 4.5. Chi tiết các gói Lệnh điều khiển (`0x30..0x44`, tự khóa lệnh tay từ Web khi `match_active == 1`)

| Gói | Struct | Payload | Chi tiết các trường |
|---|---|---|---|
| `0x30 CMD_DRIVE` | `<hHBB` | **`6B`** | `speed_mm_s` (`int16`), `max_dist_mm` (`uint16`, `0`=chạy liên tục; `DRIVE_STEP_DIST` bắt buộc `> 0`), `mode` (`0=STOP, 1=CRUISE_PID, 2=SLOW_TREE, 3=TEST_FWD, 4=TEST_REV, 5=DRIVE_STEP_DIST`), `flags` (`bit0=use_imu_curve_diff`, `bit1=HEADING_HOLD (0x02)`) |
| `0x31 CMD_STOP` | `<BB` | **`2B`** | `reason` (`0=NORMAL_BRAKE`, `1=SOFT_ESTOP`, `2=CLEAR_ESTOP`, `3=STOP_ARM_ONLY` — hủy quỹ đạo tay/linear/homing, **GIỮ `PIN_STEP_EN=LOW`** giữ phanh tĩnh chống sập tay, không mở kẹp, không chốt `ESTOP_LATCHED`, không dừng xe), `reserved` |
| `0x32 CMD_SET_SPEED_CFG` | `<HBBH` | **`6B`** | `cruise_speed_mm_s` (`uint16`, `0..800`), `max_pwm_pct` (`uint8`, clamp `<= 80`), `reserved` (`uint8`), `diff_ratio_x1000` (`uint16`, mặc định `1520`) |
| `0x40 CMD_ARM_MOVE` | `<hhhH` | **`8B`** | `base_deg_x10`, `sh_deg_x10`, `el_deg_x10` (`3× int16`), `speed_pct` (`uint16`). Khi `ARM_HOMED == 1` kiểm tra chặt Soft Limit + `el_inter ∈ [28°, 155°]`. Khi `ARM_HOMED == 0` **và** `match_active == 0` (`STANDBY`): chỉ cho phép **Unhomed Bench Jog** đúng 1 trục `|Δθ| <= 15°`, tự kẹp tốc độ `<= 25%` (dùng `setAxisRelativeDeg` trên trục chưa Home); khi `match_active == 1` cấm tuyệt đối (`NACK_ERR_LOCKED`). Timeout RPi mặc định: `max(10.0, 10.0 × 50 / speed_pct) s`. |
| `0x41 CMD_GRIPPER` | `<BB` | **`2B`** | `action` (`0=OPEN`, `1=CLOSE`, `2=CLOSE_AND_LIFT_25MM`, `3=GRIP_CLOSE_SOFT_RELAX` — Servo Ramp `3°/20ms` → giữ nén `250ms` → nhả `5°` → cắt PWM `duty=0` coast sau `10s`; bật bảo vệ `10s coast` cho cả `1/2/3`), `angle_deg` (`0..180`, `0`=dùng mặc định) |
| `0x43 CMD_ARM_HOME` | `<B` | **`1B`** | `action` (`0=HOME_ALL_AND_FOLD`, `1=HOME_BASE_ONLY`, `2=HOME_SHLD_ONLY`, `3=HOME_ELBW_ONLY`, `4=FOLD_ONLY`). Có **Coupled Lift 1:1** trong `CLEARANCE` (Vai+Khuỷu cùng `+110°`), **`PRE_STAGE`** `(30°, -60°)` khi re-home từ `sh > 40°`, giới hạn lùi **`HOME_MAX_BACKOFF_DEG = 10°`**, đặt cờ `ARM_DONE_TIMEOUT \| ARM_DONE_ABORTED (0x18)` khi timeout, xóa `ARM_HOMED` khi `PIN_STEP_EN=HIGH`. Timeout RPi: **`55.0s`** (`action=0`), **`22.0s`** (`1/2/3`), **`12.0s`** (`4`). |
| `0x44 CMD_ARM_LINEAR` | `<hhHBB` | **`8B`** | `delta_r_mm_x10` (`int16`), `delta_z_mm_x10` (`int16`), `speed_mm_s` (`uint16`, `20..250`, `0→80`), `step_mm` (`uint8`, `2..20`, `0→4`), `flags` (`uint8`, `0=STRICT_PRECHECK`). Khóa cứng `Base`, tối đa `32` waypoint tĩnh, Pre-Check nguyên tử toàn bộ `R_w >= 15 mm`, `301.0 <= d_w <= 837.0 mm`, chống đảo nhánh & nhảy góc `> 12°/đoạn`. |

---

## 5. Hiển thị Trạng thái Hệ thống trên Web Dashboard (`http://rpi-harvester.local:5000/`)

Toàn bộ trạng thái sức khỏe 2 camera (`INIT / OK / UNSTABLE / FAIL`), FPS, số `ArUco` trái (`ID 10–99`), `tree_aruco_id` (cây `ArUco 75×75 mm`, `ID 1–6`), cấu hình động ArUco (`GET`/`POST /api/aruco/config`, khóa `HTTP 403` khi `match_active == 1`), **cấu hình độ cao/góc đặt camera, tư thế chờ quét Camera 1 & kiểm thử quét trái 3D** (`GET`/`POST /api/camera/pose`, `GET /api/scan/latest`, `POST /api/scan/trigger`, khóa `HTTP 403` khi `match_active == 1`), **Panel Hiệu chuẩn Homing `3× KW12-3` & Jog Tay** (`POST /api/arm/home` [hỗ trợ `0..4`, tên trục và `"scan_park"`], `POST /api/arm/move` [tuyệt đối khi `ARM_HOMED==1` & Unhomed Bench Jog `1 trục <= 15°, <= 25%` khi `ARM_HOMED==0` ở `STANDBY`], `POST /api/arm/stop` [`STOP_ARM_ONLY=3`], `POST /api/arm/gripper`; mã HTTP chuẩn: `423` khi E-Stop khóa / `LOCKED`, `409` khi chưa Home hoặc bận, `400` khi `SOFT_LIMIT`, `504` khi timeout, và **khóa cứng `HTTP 403` khi `match_active == 1`**), mã lỗi phần cứng `hw_err_mask`, góc ước lượng 3 khớp cánh tay, trạng thái `3× KW12-3`, mô hình `MPU6050 3D`, đồng hồ trận `230s` và **trạng thái mạng/IP/`ArduinoOTA` của ESP32-S3 + RPi 4B** (`GET /api/system/network` Read-Only) được hiển thị trực tiếp qua các thẻ trạng thái trên Web Dashboard `http://rpi-harvester.local:5000/` (`/api/status`, `/api/sensors` [bổ sung object `"arm"`], `/api/aruco`, `/api/tree`, `/api/aruco/config`, `/api/camera/pose`, `/api/scan/latest`, `/api/system/network`) và Serial debug của ESP32-S3 (bổ sung phím `U` nhả lực stepper `EN=HIGH` ở `STANDBY` để đo góc thủ công).
