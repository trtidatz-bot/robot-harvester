# Firmware ESP32-S3 (`firmware_esp32`)

Mã nguồn nhúng C++ (Arduino / PlatformIO) chạy trên **`ESP32-S3-DevKitC-1 N8R2` (44 chân)** theo chuẩn SSOT tại [docs/wiring_architecture.md](../docs/wiring_architecture.md) và [docs/uart_protocol.md](../docs/uart_protocol.md), chịu trách nhiệm điều khiển chấp hành thời gian thực, đọc cảm biến và giao tiếp `UART1` với Raspberry Pi 4B *(hiển thị trạng thái lên Web Dashboard `http://thha.local:5000/`)*.

## 1. Quy hoạch GPIO (`24/36 GPIO` sạch)
- **Đang sử dụng (`24` GPIO):**
  - Cầu H `2× IBT-2` (`PWM 20 kHz <= 80%`): `GPIO4, GPIO5, GPIO6, GPIO7`.
  - Encoder `2× JGB37-520` (`PCNT0/1`, `3.3V`): `GPIO10, GPIO11, GPIO12, GPIO13`.
  - Giao tiếp `UART1` (`115200 bps` tới RPi 4B): `GPIO17 (TX)`, `GPIO18 (RX)`.
  - Bus `Wire` (`I2C0 400 kHz` — `MPU6050 0x68`): `GPIO8 (SDA)`, `GPIO9 (SCL)`.
  - `3× Công tắc hành trình KW12-3` (`NC -> GND` với `INPUT_PULLUP`): `GPIO1 (LIMIT_BASE)`, `GPIO2 (LIMIT_SHLD)`, `GPIO19 (LIMIT_ELBW)`.
  - Nút Start `LA16-11` (`NO -> GND`, `INPUT_PULLUP`): `GPIO0`.
  - `1× Servo MG996R` (`PWM 50 Hz`, nguồn riêng `6.00V`): `GPIO14` (Ngàm kẹp chữ C).
  - `3× DRV8825` (`1/16`, cắm zin đế `1.07`): `GPIO42/41` (Đế xoay), `GPIO40/39` (Khớp Vai), `GPIO47/38` (Khớp Khuỷu), `GPIO48 (STEP_EN)` chung.
- **Tắt USB OTG (`GPIO19/20`):** Bắt buộc build với `-DARDUINO_USB_MODE=0 -DARDUINO_USB_CDC_ON_BOOT=0` cho `GPIO19 (LIMIT_ELBW)` và dán băng keo che cổng USB OTG.
- **Cấm tuyệt đối (PSRAM Quad SPI nội bộ):** `GPIO35`, `GPIO36`, `GPIO37`.
- **Giữ trống (`UART0` debug/nạp cứu hộ & Strapping):** `GPIO43`, `GPIO44`, `GPIO45`, `GPIO46`.
- **Dự phòng (`NC`):** `GPIO3`, `GPIO15`, `GPIO16`, `GPIO20`, `GPIO21`.

## 2. Cấu trúc thư mục PlatformIO
```text
firmware_esp32/
├── platformio.ini            # Cấu hình env esp32s3 (USB OTG disabled)
├── include/
│   ├── pinout.h              # Khai báo 24 GPIO sạch, giới hạn PWM 80%, hằng số I2C/UART/230s
│   ├── uart_protocol.h       # Struct đóng gói packed + static_assert, CRC-16/CCITT-FALSE, parser
│   ├── safety_ui.h           # Quản lý nút Start LA16-11 (230s, giữ 3s reset STANDBY) & E-Stop
│   ├── imu_mpu6050.h         # Driver thanh ghi MPU6050 (0x68), lọc bù 0.98/0.02, phát hiện cua 180°
│   ├── drive_control.h       # PCNT0/PCNT1 + PWM 20 kHz (khóa <=80%) + PID 20 ms bù cua 180°
│   ├── sensors_arm.h         # Đọc 3× công tắc hành trình KW12-3 (debounce 20ms, an toàn bo trần)
│   └── arm_actuators.h       # 3× NEMA17 trapezoidal (Soft Limit v2), 2-stage Homing, 1× MG996R (+25mm)
└── src/
    ├── safety_ui.cpp         # Debounce LA16-11 50ms, cắt cứng E-Stop (drive=0, STEP_EN=HIGH)
    ├── imu_mpu6050.cpp       # Tự probe mỗi 3000ms nếu chưa cắm, calib gyro 50 mẫu non-blocking
    ├── drive_control.cpp     # Tương thích LEDC/PCNT cả Arduino-ESP32 v2 và v3
    ├── sensors_arm.cpp       # Theo dõi limit_ever_closed chống báo lỗi giả khi chưa gắn KW12-3
    ├── arm_actuators.cpp     # FSM Homing 2 pha (Khuỷu->Vai->Đế), đóng kẹp + nhấc Z +25mm
    └── main.cpp              # Vòng lặp non-blocking: UART1 (0x21 10B @1Hz, 0x22 34B @5Hz), OTA Standby
```

## 3. Luồng vận hành & An toàn
- **Giám sát & Điều khiển qua `UART1` (`GPIO17/18 @ 115200 bps`):**
  - ESP32-S3 nhận `0x11 MSG_VISION_HEALTH` và các lệnh `CMD_DRIVE (0x30)`, `CMD_STOP (0x31)`, `CMD_SET_SPEED_CFG (0x32)`, `CMD_ARM_MOVE (0x40)`, `CMD_GRIPPER (0x41)`, `CMD_ARM_HOME (0x43)` kèm `CRC-16/CCITT-FALSE` và phản hồi `MSG_ACK` / `MSG_NACK` (`NACK_ERR_LOCKED`, `NACK_ERR_SOFT_LIMIT`).
  - Phát `0x22 MSG_IMU_ODOM` (`34 bytes`) ở tần số **`5 Hz` (`200 ms`)** và `0x21 MSG_ESP_TELEMETRY` (`10 bytes`) ở tần số **`1 Hz` (`1000 ms`)**.
  - Nếu mất kết nối UART1 `> 3000 ms` sau khi đã nối trong lúc đang chạy trận (`match_active`) hoặc đang chạy bánh (`drive_active`), ESP32 tự chốt **E-Stop**.
- **Nút Start `LA16-11` (`GPIO0`) & Bộ đếm `230s`:**
  - Khi ở `STANDBY`, nhấn `LA16-11` (debounce `50 ms`) chuyển sang `RUNNING`, khóa `ArduinoOTA` và đếm tới mốc cắt `MATCH_CUTOFF_SEC = 230` (trong `300s`).
  - Khi đang test muốn hủy: **nhấn giữ `LA16-11` liên tục `>= 3000 ms`** để reset về `STANDBY`.
- **Bảo vệ động cơ & Stepper:**
  - `PIN_STEP_EN (GPIO48)` luôn kéo `HIGH` khi boot và khi chốt E-Stop.
  - Khóa cứng `MAX_DRIVE_PWM_RATIO = 0.80f` (`<= 80%`) ở tầng xuất PWM cuối cùng cho `2× JGB37-520` (12V) chạy từ nguồn 4S (`14.8V`).

## 4. Hướng dẫn cắm linh kiện & Test nhanh ngay (Plug-and-Play)
Mọi cảm biến/công tắc chưa gắn (`MPU6050`, `3× KW12-3`, `RPi UART1`) đều tự động bỏ qua an toàn khi test bo trần, không treo vòng `loop()` và không chốt E-Stop giả:
1. **Nạp & mở Serial Monitor (`115200 bps` trên `UART0`):**
   ```bash
   cd firmware_esp32
   pio run -t upload
   pio device monitor -b 115200
   ```
2. **Test Start & Reset `STANDBY`:**
   - Nhấn nút `LA16-11` (`GPIO0`) → `match=1`, bộ đếm giây chạy (`P` trên Serial Monitor để xem trạng thái).
   - Nhấn giữ `LA16-11` `>= 3s` (hoặc gõ `R` trên Serial Monitor) → quay lại `STANDBY`.
3. **Test E-Stop phần mềm:**
   - Gõ `E` trên Serial Monitor (hoặc gửi `CMD_STOP(STOP_SOFT_ESTOP)` qua UART1) → `estop=1`, cắt PWM 2 bánh về `0%` và kéo `GPIO48 (STEP_EN) = HIGH`.
   - Gõ `C` (hoặc gửi `CMD_STOP(STOP_CLEAR_ESTOP)`) → gỡ chốt `estop=0`.
4. **Test 2 bánh (`IBT-2` + `Encoder`):**
   - Nối `IBT-2` (`R_EN/L_EN = 3.3V`, `GPIO4..7`), đặt xe lên giá đỡ cho bánh quay tự do.
   - Gõ `F` (tiến `250 mm/s`), `B` (lùi `250 mm/s`), `X` (dừng) rồi gõ `P` kiểm tra `velL/R`, `distL/R`, `pwm <= 80%`.
5. **Test `MPU6050 (0x68)` trên `Wire (GPIO8/9)`:**
   - Cắm `GY-521` vào `5V_IN` + `GND` + `GPIO8/9`; hệ thống tự probe (kể cả cắm sau khi boot mỗi `3s`), calib gyro 50 mẫu, gõ `P` kiểm tra `imu_ok=1`, `R/P/Y`, `gz`, và cờ `curve=1` khi xoay ngang vượt `18 °/s`.
