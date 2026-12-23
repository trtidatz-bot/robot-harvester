# Firmware ESP32-S3 (`firmware_esp32`)

Mã nguồn nhúng C++ (Arduino / PlatformIO) chạy trên **`ESP32-S3-DevKitC-1 N8R2` (44 chân)** theo chuẩn SSOT tại [docs/wiring_architecture.md](../docs/wiring_architecture.md) và [docs/uart_protocol.md](../docs/uart_protocol.md), chịu trách nhiệm điều khiển chấp hành thời gian thực, đọc cảm biến và giao tiếp `UART1` với Raspberry Pi 4B *(hiển thị trạng thái lên Web Dashboard `http://rpi-harvester.local:5000/`)*.

## 1. Quy hoạch GPIO (`24/36 GPIO` sạch)
- **Đang sử dụng (`24` GPIO):**
  - Cầu H `2× IBT-2` (`PWM 20 kHz <= 80%`): `GPIO4, GPIO5, GPIO6, GPIO7`.
  - Encoder `2× JGB37-520` (`PCNT0/1`, `3.3V`): `GPIO10, GPIO11, GPIO12, GPIO13`.
  - Giao tiếp `UART1` (`115200 bps` tới RPi 4B): `GPIO17 (TX)`, `GPIO18 (RX)`.
  - Bus `Wire` (`I2C0 100 kHz` — `MPU6050 0x68`): `GPIO8 (SDA)`, `GPIO9 (SCL)`.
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
├── platformio.ini            # Cấu hình env esp32s3 & esp32s3_ota (default_8MB.csv, USB OTG disabled)
├── ota_local.ini.example     # Mẫu cấu hình IP / --auth ArduinoOTA cục bộ (gitignored)
├── setup_wifi_esp32.ps1      # Trình cấu hình Wi-Fi/Hotspot 2.4 GHz (ghi UTF-8 không BOM)
├── upload_ota.ps1            # Nạp không dây ArduinoOTA tự lấy IP qua RPi (-UsbFirstTime cho lần đầu)
├── include/
│   ├── pinout.h              # Khai báo 24 GPIO sạch, giới hạn PWM 80%, hằng số I2C/UART/230s
│   ├── uart_protocol.h       # Struct đóng gói packed + static_assert, CRC-16/CCITT-FALSE, parser
│   ├── safety_ui.h           # Quản lý nút Start LA16-11 (230s, giữ 3s reset STANDBY) & E-Stop
│   ├── imu_mpu6050.h         # Driver thanh ghi MPU6050 (0x68), lọc bù 0.98/0.02, phát hiện cua 180°
│   ├── drive_control.h       # PCNT0/PCNT1 + PWM 20 kHz (khóa <=80%) + PID 20 ms bù cua 180°
│   ├── sensors_arm.h         # Đọc 3× công tắc hành trình KW12-3 (debounce 20ms, an toàn bo trần)
│   ├── arm_actuators.h       # 3× NEMA17 trapezoidal (Soft Limit v2 + elbow interior), FK/IK lift +25mm
│   ├── ota_manager.h         # Quản lý multi-Wi-Fi/Hotspot 2.4 GHz, SoftAP rescue & ArduinoOTA
│   └── ota_secrets.h.example # Mẫu thông tin Wi-Fi/Hotspot (copy -> ota_secrets.h, gitignored)
└── src/
    ├── safety_ui.cpp         # Debounce LA16-11 50ms, cắt cứng E-Stop (drive=0, STEP_EN=HIGH)
    ├── imu_mpu6050.cpp       # Tự probe mỗi 3000ms nếu chưa cắm, calib gyro 50 mẫu non-blocking
    ├── drive_control.cpp     # Tương thích LEDC/PCNT cả Arduino-ESP32 v2 và v3
    ├── sensors_arm.cpp       # Theo dõi limit_ever_closed chống báo lỗi giả khi chưa gắn KW12-3
    ├── arm_actuators.cpp     # FSM Homing 2 pha (Khuỷu->Clearance->Vai->Đế), FK/IK nhấc Z +25mm
    ├── ota_manager.cpp       # Xoay profile Wi-Fi non-blocking, SoftAP 192.168.4.1, rollback chống brick
    └── main.cpp              # Vòng lặp non-blocking: UART1 (0x21 @1Hz, 0x22 @5Hz, 0x23 @0.5Hz), OTA
```

## 3. Luồng vận hành & An toàn
- **Giám sát & Điều khiển qua `UART1` (`GPIO17/18 @ 115200 bps`):**
  - ESP32-S3 nhận `0x11 MSG_VISION_HEALTH` và các lệnh `CMD_DRIVE (0x30)`, `CMD_STOP (0x31)`, `CMD_SET_SPEED_CFG (0x32)`, `CMD_ARM_MOVE (0x40)`, `CMD_GRIPPER (0x41)`, `CMD_ARM_HOME (0x43)` kèm `CRC-16/CCITT-FALSE` và phản hồi `MSG_ACK` / `MSG_NACK` (`NACK_ERR_LOCKED`, `NACK_ERR_SOFT_LIMIT`).
  - Phát `0x22 MSG_IMU_ODOM` (`34 bytes`) ở tần số **`5 Hz` (`200 ms`)**, `0x21 MSG_ESP_TELEMETRY` (`10 bytes`) ở tần số **`1 Hz` (`1000 ms`)** và `0x23 MSG_NET_STATUS` (`10 bytes`) ở **`0.5 Hz`** (hoặc ngay khi đổi trạng thái mạng/OTA).
  - Nếu mất kết nối UART1 `> 3000 ms` sau khi đã nối trong lúc đang chạy trận (`match_active`) hoặc đang chạy bánh (`drive_active`), ESP32 tự chốt **E-Stop**.
- **Nút Start `LA16-11` (`GPIO0`) & Bộ đếm `230s`:**
  - Khi ở `STANDBY`, nhấn `LA16-11` (debounce `50 ms`) chuyển sang `RUNNING`, khóa `ArduinoOTA` và đếm tới mốc cắt `MATCH_CUTOFF_SEC = 230` (trong `300s`).
  - Khi đang test muốn hủy: **nhấn giữ `LA16-11` liên tục `>= 3000 ms`** để reset về `STANDBY`.
- **Bảo vệ động cơ & Stepper:**
  - `PIN_STEP_EN (GPIO48)` luôn kéo `HIGH` khi boot và khi chốt E-Stop.
  - Khóa cứng `MAX_DRIVE_PWM_RATIO = 0.80f` (`<= 80%`) ở tầng xuất PWM cuối cùng cho `2× JGB37-520` (12V) chạy từ nguồn 4S (`14.8V`).

## 4. Quy trình nạp firmware (Zero-USB qua Wi-Fi / Hotspot + ArduinoOTA)

### 4.1. Nạp mồi lần đầu duy nhất qua USB-C `COM / UART`
1. Chạy `setup_wifi_esp32.ps1` (hoặc sao chép `include/ota_secrets.h.example` → `include/ota_secrets.h`, đã nằm trong `.gitignore`) để điền các mạng **Wi-Fi / Hotspot 2.4 GHz** theo thứ tự ưu tiên + `OTA_PASSWORD`.
2. (Tùy chọn) Sao chép `ota_local.ini.example` → `ota_local.ini` (gitignored) nếu muốn lưu IP & `--auth` cố định.
3. Cắm cáp vào cổng USB-C **`COM / UART`** (tuyệt đối không cắm cổng `USB` OTG):
   ```powershell
   powershell -ExecutionPolicy Bypass -File .\firmware_esp32\upload_ota.ps1 -UsbFirstTime
   # Hoặc chạy trực tiếp PlatformIO:
   python -m platformio run -d firmware_esp32 -e esp32s3 -t upload
   python -m platformio device monitor -d firmware_esp32 -b 115200
   ```
   *(Phân vùng mặc định đã nâng lên `default_8MB.csv` khớp module N8R2 8MB Flash, cho 2 slot OTA rộng rãi và tự xác nhận firmware hợp lệ sau `5s` chạy ổn định để hỗ trợ rollback.)*

### 4.2. Các lần cập nhật sau: nạp 100% không dây (`ArduinoOTA`)
- **Tự động lấy IP sống từ RPi Dashboard (tránh lỗi mDNS `.local` trên Hotspot):**
  ```powershell
  powershell -ExecutionPolicy Bypass -File .\firmware_esp32\upload_ota.ps1
  # Hoặc khi Hotspot không phân giải được rpi-harvester.local:
  powershell -ExecutionPolicy Bypass -File .\firmware_esp32\upload_ota.ps1 -RpiIp 192.168.137.20
  # Hoặc nạp trực tiếp bằng IP / SoftAP cứu hộ (192.168.4.1):
  powershell -ExecutionPolicy Bypass -File .\firmware_esp32\upload_ota.ps1 -TargetIp 192.168.4.1
  ```
- **Lưu ý an toàn & thực chiến Hotspot:**
  - ESP32-S3 **chỉ hỗ trợ Wi-Fi `2.4 GHz`** (iPhone bật *Maximize Compatibility*, Android chọn `2.4 GHz`).
  - `ota_manager` tự xoay profile Wi-Fi non-blocking (không `delay()`, không `WiFi.scanNetworks()`); nếu không bắt được mạng nào trong `STANDBY` sẽ tự bật **SoftAP cứu hộ** `ESP32-Harvester-OTA` (`192.168.4.1`) và **tự tắt ngay lập tức** khi bấm `LA16-11 Start` (`match_active == 1`).
  - Trạng thái Wi-Fi, IPv4, RSSI và cờ OTA được gửi lên RPi qua gói `0x23 MSG_NET_STATUS` (`10B`, `0.5 Hz` / khi đổi trạng thái) và hiển thị tại `http://rpi-harvester.local:5000/` (`GET /api/system/network`).
  - Trên Windows, chuyển Network Profile của Hotspot sang **Private** để tường lửa không chặn port ngược `3232`.

## 5. Hướng dẫn cắm linh kiện & Test nhanh ngay (Plug-and-Play)
Mọi cảm biến/công tắc chưa gắn (`MPU6050`, `3× KW12-3`, `RPi UART1`) đều tự động bỏ qua an toàn khi test bo trần, không treo vòng `loop()` và không chốt E-Stop giả:
1. **Kiểm tra trạng thái & Wi-Fi/OTA trên Serial Monitor (`115200 bps`):**
   - Gõ `P` để xem toàn bộ trạng thái robot, `W` để in `state`, `flags`, `IP`, `RSSI`, `profile`, `port`.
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
