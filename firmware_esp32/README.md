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
  - `1× Servo MG996R` (`PWM 50 Hz`, nguồn riêng `6.00V`): `GPIO14` (Ngàm kẹp chữ C / Clamshell).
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
│   ├── uart_protocol.h       # Struct đóng gói packed + static_assert (0x11..0x44), CRC-16, parser
│   ├── safety_ui.h           # Quản lý nút Start LA16-11 (230s, giữ 3s reset STANDBY) & E-Stop
│   ├── imu_mpu6050.h         # MPU6050 (0x68), đọc hợp nhất 100/200 Hz, IMU_YAW_SIGN=+1.0f, bus clear
│   ├── drive_control.h       # PCNT0/PCNT1 + PWM 20 kHz (<=80%) + PID + DRIVE_STEP_DIST + stiction cfg
│   ├── sensors_arm.h         # Đọc 3× công tắc hành trình KW12-3 (debounce 20ms, an toàn bo trần)
│   ├── arm_actuators.h       # 3× NEMA17, SAFE_FOLD=-90°, 0x44 LINEAR (<=32 điểm), MG996R Ramp/Relax/10s
│   ├── ota_manager.h         # Quản lý multi-Wi-Fi/Hotspot 2.4 GHz, SoftAP rescue & ArduinoOTA
│   └── ota_secrets.h.example # Mẫu thông tin Wi-Fi/Hotspot (copy -> ota_secrets.h, gitignored)
└── src/
    ├── safety_ui.cpp         # Debounce LA16-11 50ms, cắt cứng E-Stop (drive=0, STEP_EN=HIGH)
    ├── imu_mpu6050.cpp       # Gộp 1 lần đọc I2C (100/200 Hz), imuStepAbort(), phục hồi bus khi reprobe
    ├── drive_control.cpp     # Chặn max_dist_mm==0, imuStepAbort() trong driveStop, 0x24 MSG_STEP_DONE
    ├── sensors_arm.cpp       # Theo dõi limit_ever_closed chống báo lỗi giả khi chưa gắn KW12-3
    ├── arm_actuators.cpp     # HomingStage::FOLDING, 0x44 LINEAR nguyên tử, 0x25 MSG_ARM_DONE, MG996R
    ├── ota_manager.cpp       # Xoay profile Wi-Fi non-blocking, SoftAP 192.168.4.1, rollback chống brick
    └── main.cpp              # Vòng lặp non-blocking: interlock Drive<->Arm, STOP_ARM_ONLY=3, OTA
```

## 3. Luồng vận hành, Giao thức mới & An toàn
- **Giao thức `UART1` (`GPIO17/18 @ 115200 bps`, `CRC-16/CCITT-FALSE`):**
  - Nhận `0x11 MSG_VISION_HEALTH`, `0x30 CMD_DRIVE` (gồm `DRIVE_STEP_DIST=5` Motion-Stereo, trả `NACK_ERR_LEN` nếu `max_dist_mm==0`), `0x31 CMD_STOP` (bổ sung **`reason=3 STOP_ARM_ONLY`**: hủy chuyển động tay/linear/homing, **GIỮ `PIN_STEP_EN=LOW`** phanh tĩnh chống sập tay, không mở kẹp, không chốt `ESTOP_LATCHED`), `0x32 CMD_SET_SPEED_CFG`, `0x40 CMD_ARM_MOVE`, `0x41 CMD_GRIPPER` (bổ sung **`action=3 GRIP_CLOSE_SOFT_RELAX`**), `0x43 CMD_ARM_HOME`, và **`0x44 CMD_ARM_LINEAR` (`8B`, `<hhHBB`)**.
  - Phát `0x21 MSG_ESP_TELEMETRY` (`10B @ 1 Hz`, nâng `5 Hz` khi cánh tay chạy/homing & đẩy ngay khi đổi `hw_err_mask` / `ARM_BUSY` `1 → 0`), `0x22 MSG_IMU_ODOM` (`34B @ 5 Hz`, bổ sung **`bit6=ARM_BUSY (0x40)`, `bit7=ARM_HOMED (0x80)`**, đẩy ngay on-change khi `ARM_BUSY` chuyển `1 → 0`), `0x23 MSG_NET_STATUS` (`10B @ 0.5 Hz`), **`0x24 MSG_STEP_DONE` (`16B` on-event)** và **`0x25 MSG_ARM_DONE` (`12B` on-event)**.
  - **Console Serial USB bench (`115200 bps`):** `P` (in trạng thái + `lim=0xX` + góc `(B,S,E)`), `U` (nhả lực stepper `EN=HIGH` ở `STANDBY` qua `armReleaseSteppers()` để đẩy tay đo góc `HOME_*_DEG`), `H` (Homing), `E/C/R` (E-Stop/Clear/Standby), `F/B/X` (Drive), `W` (Wi-Fi/OTA).
  - **Khóa liên động `Drive ↔ Arm` tuyệt đối:** từ chối `NACK_ERR_LOCKED` cho mọi lệnh tay/kẹp khi `drive_active` và từ chối `CMD_DRIVE` khi `armIsBusy()`.
- **Chuyển động tuyến tính `0x44 CMD_ARM_LINEAR` & Bảo vệ `MG996R`:**
  - Khóa cứng `Base`, tối đa `32` waypoint tĩnh (`256B` RAM), Pre-Check nguyên tử toàn bộ (`R_w >= 15 mm`, `36 <= d_w <= 609.15 mm`, chống đảo nhánh `sin(el-sh)`, `|Δsh|, |Δel| <= 12°`, Soft Limit v2). Biên dạng hình thang toàn cục trên `S_total` trong `armStepTick()` (0 phép lượng giác, 0 dừng giữa các đoạn). Chạm `KW12-3` dừng đồng thời cả Vai và Khuỷu và phát `0x25(LIMIT_HIT | ABORTED)`.
  - **`MG996R` non-blocking (`20 ms`):** Ramp `3°/20ms` → `HOLD_PEAK` (`150 ms` cho `CLOSE`, `250 ms` cho `CLOSE_SOFT_RELAX`/`CLOSE_AND_LIFT_25MM`) → nhả `5°` về hướng mở → vào `RELAXED_HOLD` (chuyển `armIsGripperBusy() = false` ngay để lệnh kéo xiên `0x44` chạy được tức thì) → tự cắt PWM `duty=0` coast sau **`10000 ms`** chống nóng/cháy servo mà không thả rớt trái.
- **Tư thế gập an toàn `SAFE_FOLD = (-90°, 100°, -40°)` & `IMU_YAW_SIGN`:**
  - `Base = -90°` giúp đầu kẹp nằm gọn dọc `-Y` (không chìa `+315.5 mm` che C930c hay quệt tán `+X`); `HomingStage::FOLDING` chỉ bắn `0x25(OK | HOMED)` sau khi gập xong.
  - `imu_mpu6050.cpp` gộp đọc I2C 1 nơi (`100 Hz` thường / `200 Hz` khi `DRIVE_STEP_DIST`), `IMU_YAW_SIGN = +1.0f` (Right-Handed Z-up: `+yaw = CCW`, `-yaw = CW`), `imuStepAbort()` khi `driveStop()`, phục hồi bus `Wire` (`9 SCL`) ngay trong chu kỳ reprobe `3000 ms`.
- **Trạng thái build PlatformIO mới nhất:** `pio run -d firmware_esp32 -e esp32s3` → **`SUCCESS` (`RAM 16.9% = 55532B`, `Flash 32.0% = 1069126B`)**.
- **An toàn động cơ & Start `LA16-11` (`GPIO0`):**
  - `PIN_STEP_EN (GPIO48)` luôn kéo `HIGH` khi boot & E-Stop; khóa cứng `MAX_DRIVE_PWM_RATIO = 0.80f` (`<= 80%`); nhấn giữ `LA16-11 >= 3000 ms` reset về `STANDBY`; mất `UART1 > 3000 ms` khi đang chạy trận/bánh tự chốt E-Stop.

## 4. Quy trình nạp firmware (Zero-USB qua Wi-Fi / Hotspot + ArduinoOTA)
```powershell
# Lần đầu duy nhất qua USB-C COM/UART (tuyệt đối KHÔNG cắm cổng USB OTG)
powershell -ExecutionPolicy Bypass -File .\firmware_esp32\upload_ota.ps1 -UsbFirstTime
# Các lần sau nạp không dây qua Wi-Fi / Hotspot
powershell -ExecutionPolicy Bypass -File .\firmware_esp32\upload_ota.ps1
```
*(Phân vùng `default_8MB.csv`, tự tắt SoftAP cứu hộ `192.168.4.1` và khóa `ArduinoOTA` ngay khi nhấn `LA16-11 Start`.)*
