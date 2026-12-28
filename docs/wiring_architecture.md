# Kiến trúc Nối dây & Chốt Pinout Hệ thống — Robot Harvester

- **Dự án:** *Tiên phong Công nghệ năm 2026 – Robot Thu hoạch Thông minh* (môn *Kỹ thuật Robot 1*)
- **Trạng thái:** **ĐÃ PHẢN BIỆN CHÉO & CHỐT 100%** bởi 3 agent (`robotics-architect`, `esp32-firmware`, `rpi-vision-fsm`)
- **Tham chiếu nguồn:** [bom.md](bom.md) (bản 31 linh kiện đủ xài) · [PROJECT_CONTEXT.md](../PROJECT_CONTEXT.md) · [AGENTS.md](../AGENTS.md)

---

## 1. Kết quả Phản biện Chéo & 5 Quyết định Kỹ thuật Đã Khóa Cứng

1. **Chuyển `3× AS5600 + TCA9548A` sang `3× Công tắc hành trình KW12-3` & giữ gọn `1× MG996R`:**
   - Đã thay hoàn toàn `3× AS5600` + `TCA9548A` + bus `Wire1` (`I2C1`) bằng **`3× Công tắc hành trình KW12-3`** đấu kiểu **`NC -> GND` (`INPUT_PULLUP`)** vào đúng 3 chân `GPIO1` (Đế xoay), `GPIO2` (Vai) và `GPIO19` (Khuỷu) để chạy chu trình **Homing tự động** khi khởi động (`Khuỷu -> Vai -> Đế xoay`, chạm kép + lùi `3°`) và phát hiện đứt dây tức thì.
   - Hệ thống chỉ còn **1 bus I2C duy nhất (`Wire 100 kHz` tại `GPIO8/9`)** đọc `MPU6050 (0x68)` *(hạ xuống `100 kHz` Standard Mode + đi dây xoắn `SDA/SCL + GND` dài `~30–35 cm` từ mũi trước tầng 2 về ESP32 phía sau, tạm ngưng poll khi tay đang bước/homing)*. Toàn bộ trạng thái 2 camera, góc khớp ước lượng, trạng thái `3× KW12-3` và IMU 3D hiển thị trên Web Dashboard `http://rpi-harvester.local:5000/` *(đã gỡ `LCD 1602 I2C`, `2× VL53L1X`, `TCRT5000` và servo cửa xả `MG996R #2`)*.
2. **Tuân thủ tuyệt đối quy tắc chân `ESP32-S3-DevKitC-1 N8R2` (44 chân):**
   - **CẤM TUYỆT ĐỐI (`Octal/Quad PSRAM`):** `GPIO35`, `GPIO36`, `GPIO37` (và `GPIO26–GPIO34` ẩn trong module).
   - **GIỮ TRỐNG (`UART0` USB-C `COM` debug/nạp cứu hộ):** `GPIO43` (`U0TXD`), `GPIO44` (`U0RXD`).
   - **BỎ TRỐNG (`Strapping` rủi ro):** `GPIO45` (`VDD_SPI`), `GPIO46` (Boot/ROM Log).
   - **DỰ PHÒNG (`NC`, giải phóng do bỏ UART2, `MTS-102`, `TCRT5000` & `MG996R #2`):** `GPIO3`, `GPIO15`, `GPIO16`, `GPIO20`, `GPIO21`.
   - **Đủ 24 GPIO sạch-an toàn (0 hàn trở rời):** Gộp `IBT-2 R_EN/L_EN` lên `3.3V` (test cấp nguồn IBT-2 trước khi cắm ESP32 đảm bảo bánh đứng im); tắt USB OTG trên `GPIO19/20` (`-DARDUINO_USB_MODE=0 -DARDUINO_USB_CDC_ON_BOOT=0`) cho `GPIO19 (LIMIT_ELBW)` và dán băng keo bịt cổng `USB` OTG (chỉ nạp qua cổng `COM/UART`).
3. **Xử lý Đế driver `1.07` + `3× StepStick DRV8825 (1.06)` (0 cắt mạch · 0 hàn trở rời):**
   - Đổi `1.06` sang **`3× DRV8825 (8.2–45VDC, 2.5A, vi bước 1/16 hoặc 1/32)`** cắm zin 100% lên `3× Đế 1.07` (`VCC = 3.3V`, **KHÔNG cần cắt mạch đồng `RST–SLP`**, **KHÔNG cần trở `1kΩ` UART2**, **KHÔNG cần trở pull-up `10kΩ` trên `STEP_EN`** vì hộp số `1:14` / đai `1:3` giữ trục đứng yên lúc boot và `setup()` khởi tạo ngay).
   - **CẢNH BÁO CẮM ĐÚNG CHIỀU `DRV8825`:** Vít biến trở `Vref` của `DRV8825` nằm **phía chân `EN`** (ngược phía với `A4988`) — bắt buộc đối chiếu chữ `EN / DIR / VMOT / GND` trùng khớp 100% giữa `DRV8825` và đế `1.07` trước khi cắm nguồn! Chỉnh `Vref` không tải bằng VOM trước khi cắm dây motor.
4. **Cổng & Nguồn cho Raspberry Pi 4B (`A4`):**
   - Cấp `5.00V` từ `WH-468 (1.21)` vào cổng **USB-C** bằng dây `AWG18–20` ngắn (`≤ 30 cm`). Không cấp qua `Pin 2/4`.
   - `Logitech C930e/C930c (A1)` cắm cổng **USB 2.0 (đen)** + kẹp `2× hạt Ferrite 5mm (1.23)`.
   - `Camera RPi V1.3 OV5647 (1.10a)` cắm cổng **CSI-2 (`CAMERA`)** (cáp FFC `≤ 15–20 cm`, mặt đồng quay về phía **micro-HDMI**, mặt xanh quay về **Ethernet/USB**).
   - `2× Quạt vỏ nhôm (A4)` & `Mạch 20 LED MicroUSB 5V (1.10b)` đấu trực tiếp ra `WH-468 5V 5A`, tách khỏi Pi.
5. **Common Ground (Star Ground) & Giám sát Live 2 Camera (Read-Only):**
   - Toàn bộ Mass (`14.8V`, `6.00V`, `5.00V`, `3.3V`, RPi 4, ESP32-S3) quy về **1 điểm Star Ground** duy nhất gần cực âm pack pin 4S.
   - Giữ Wi-Fi bật mặc định ở chế độ **giám sát thụ động Read-Only** (luồng live 2 camera tại `http://rpi-harvester.local:5000/`, tự khóa `HTTP 403` mọi lệnh điều khiển khi `match_active == 1`). RPi 4B tự khởi chạy đồng thời 2 camera và gửi `0x11 MSG_VISION_HEALTH` qua UART1 ([uart_protocol.md](uart_protocol.md)) đồng bộ trạng thái với ESP32-S3.

---

## 2. Sơ đồ Khối Tổng quan (Mermaid — Phân màu Nguồn & Tín hiệu)

> **Quy ước màu dây trên sơ đồ:**
> - **Đỏ đậm (`14.8V`):** Động lực chính sau E-Stop (`1.17 -> 1.16 -> IBT-2 / DRV8825 / XL4016E1 / WH-468`)
> - **Cam (`6.00V`):** Nhánh 2 Servo (`XL4016E1 -> 1x MG996R kẹp`)
> - **Vàng đậm (`5.00V`):** Nhánh 3 Logic (`WH-468 -> RPi 4 USB-C / ESP32 5V / Quạt / LED / MPU6050`)
> - **Xanh dương (`3.3V`):** Rail logic 3.3V (`ESP32 3V3 -> Cảm biến / VCC Đế 1.07 / IBT-2 VCC`)
> - **Đen (`GND`):** Star Ground (Mass chung 1 điểm)
> - **Xanh lá (nét đứt):** Tín hiệu công suất/điều khiển (`PWM`, `PCNT`, `STEP/DIR/EN`, `GPIO`)
> - **Tím (nét đứt):** Truyền thông bus (`UART1 RPi`, `I2C Wire`)

```mermaid
flowchart LR
    %% ===== KHỐI 1: NGUỒN 3 NHÁNH =====
    BAT["1.17 Pack Pin 4S 14.8V + 1.18 Sạc 16.8V"] --> ESTOP["1.16 E-Stop LAY37-02ZS 22mm 2NC"]
    ESTOP --> RAIL14["Thanh cái 14.8V Nhánh 1 (Chừa gắn 2x2200uF+TVS)"]
    BAT -.-> SGND["STAR GROUND (Điểm Mass chung 0V)"]

    RAIL14 --> XL["1.20 Buck XL4016E1 (Chỉnh 6.00V)"]
    RAIL14 --> WH["1.21 Ổn áp WH-468 (Cố định 5.00V 5A)"]

    XL --> RAIL6["Thanh cái 6.00V Nhánh 2 (Chừa gắn 2200uF 25V)"]
    WH --> RAIL5["Thanh cái 5.00V Nhánh 3 (Chừa gắn 470uF+104)"]

    %% ===== KHỐI 2: THỊ GIÁC RPi 4 =====
    RAIL5 -->|"AWG18-20 USB-C"| RPI["A4 Raspberry Pi 4B 4GB + A5 MicroSD 32GB"]
    RAIL5 -->|"5.00V tách khỏi Pi"| FAN["A4 2x Quạt vỏ nhôm 5V"]
    RAIL5 -->|"5.00V tách khỏi Pi"| LED20["1.10b Mạch 20 LED 5V"]
    CAM_USB["A1 Logitech C930e + 1.23 2x Ferrite"] -.->|"USB 2.0 đen"| RPI
    CAM_CSI["1.10a Camera RPi V1.3 OV5647"] -.->|"CSI-2 FFC <=20cm"| RPI

    %% ===== KHỐI 5: MCU ESP32-S3 =====
    RAIL5 -->|"5V_IN"| ESP["1.03 ESP32-S3-DevKitC-1 N8R2"]
    ESP --> RAIL33["Rail 3.3V Logic (LDO ESP32)"]
    RPI <-.->|"UART1 3.3V Pin8/10 <-> GPIO18/17"| ESP

    %% ===== KHỐI 3: DI CHUYỂN BÁM RAY =====
    RAIL14 --> IBT["A3 2x Cầu H IBT-2 (VCC=3.3V, R/L_EN=3.3V)"]
    RAIL33 --> IBT
    ESP -.->|"GPIO4-7 PWM <=80%"| IBT
    IBT --> MOT["A2 2x JGB37-520 (12V)"]
    RAIL33 --> ENC["A2 2x Encoder Hall (3.3V)"]
    MOT --- ENC
    ENC -.->|"GPIO10-13 PCNT 3.3V"| ESP

    %% ===== KHỐI 4: CÁNH TAY & SERVO =====
    RAIL14 --> BASE["1.07 Đế + 1.06 3x DRV8825 (VCC=3.3V, CẮM ZIN)"]
    RAIL33 --> BASE
    ESP -.->|"STEP/DIR/EN (GPIO38-42,47,48)"| BASE
    BASE --> NEMA["1.04a Vai + 1.04b Khuỷu + 1.05 Đế xoay"]

    RAIL6 --> SRV["A6 1x Servo MG996R (Ngàm kẹp)"]
    ESP -.->|"GPIO14 PWM 50Hz"| SRV

    %% ===== KHỐI 5: CẢM BIẾN & UI =====
    RAIL5 --> MPU["A7 MPU6050 GY-521 (0x68)"]
    ESP <-.->|"Wire 100kHz GPIO8/9"| MPU

    LIM["1.09 3x KW12-3 (NC->GND)"] -.->|"GPIO1 / GPIO2 / GPIO19 (INPUT_PULLUP)"| ESP
    BTN["1.15 LA16-11 Nút Start"] -.->|"GPIO0 (NO->GND)"| ESP

    %% ===== STAR GROUND =====
    RAIL14 --- SGND
    XL --- SGND
    WH --- SGND
    RPI --- SGND
    ESP --- SGND
    IBT --- SGND
    BASE --- SGND
    SRV --- SGND

    %% ===== STYLE =====
    classDef p14 fill:#fee2e2,stroke:#dc2626,stroke-width:2px,color:#7f1d1d;
    classDef p6 fill:#ffedd5,stroke:#ea580c,stroke-width:2px,color:#7c2d12;
    classDef p5 fill:#fef9c3,stroke:#ca8a04,stroke-width:2px,color:#713f12;
    classDef p33 fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#1e3a8a;
    classDef mcu fill:#ede9fe,stroke:#7c3aed,stroke-width:2px,color:#4c1d95;
    classDef gnd fill:#1e293b,stroke:#0f172a,stroke-width:2px,color:#f8fafc;
    classDef act fill:#dcfce7,stroke:#16a34a,stroke-width:2px,color:#14532d;

    class BAT,ESTOP,RAIL14 p14;
    class XL,RAIL6 p6;
    class WH,RAIL5,FAN,LED20,MPU p5;
    class RAIL33,ENC p33;
    class RPI,ESP,CAM_USB,CAM_CSI,BTN,LIM mcu;
    class SGND gnd;
    class IBT,MOT,BASE,NEMA,SRV act;

    linkStyle 0,1,3,4,15,18,22,25 stroke:#dc2626,stroke-width:3px;
    linkStyle 5,26 stroke:#ea580c,stroke-width:3px;
    linkStyle 6,7,8,9,12,28 stroke:#ca8a04,stroke-width:2.5px;
    linkStyle 13,16,19,23 stroke:#2563eb,stroke-width:2px;
    linkStyle 2,32,33,34,35,36,37,38,39 stroke:#1e293b,stroke-width:2px;
    linkStyle 10,11,14,29 stroke:#7c3aed,stroke-width:2px,stroke-dasharray:5 3;
    linkStyle 17,20,21,24,27,30,31 stroke:#16a34a,stroke-width:2px,stroke-dasharray:5 3;
```

---

## 3. Phân nhóm Toàn bộ 31 Linh kiện BOM theo 6 Khối Chức năng

Tổng kiểm kê: **6 + 5 + 2 + 6 + 4 + 8 = 31 hạng mục** (khớp 100% [bom.md](bom.md)).

| Khối | Mã STT BOM | Tên linh kiện | SL | Nguồn cấp | Giao tiếp / Kết nối | Điểm Mass (GND) |
|---|---|---|---:|---|---|---|
| **1. Nguồn 3 nhánh & Dây (6)** | `1.17` | Pack Pin 4S Li-ion 21700 4000mAh 10C + BMS 40A | 1 | `14.8V` (`16.8V` đầy) | Giắc `XT60E-F` vào `E-Stop` | Star Ground gốc |
| | `1.18` | Adapter sạc 4S Li-ion 16.8V 2A *(đã bỏ BX100)* | 1 | Cổng sạc Pack 4S | Sạc pin giữa các lượt thi | Mass pack pin |
| | `1.16` | Nút dừng khẩn cấp E-Stop `LAY37-02ZS 22mm 2NC` (`660V 10A`) | 1 | Nối tiếp dây `+14.8V` | `NC1` cắt Nhánh 1, `NC2` cắt Nhánh 2+3 (hoặc `NC1 // NC2`) | Không đấu Mass |
| | `1.20` | Mạch Buck `XL4016E1 8A` (Nhánh 2) | 1 | Vào `14.8V` -> Ra `6.00V` | Khóa keo vít biến trở tại `6.00V` | Star Ground |
| | `1.21` | Mạch ổn áp cố định `WH-468 5V 5A` (Nhánh 3) | 1 | Vào `14.8V` -> Ra `5.00V` | Thanh cái phân phối `5V` sạch | Star Ground |
| | `1.23` | Dây AWG14–22, dây 2 lõi `KW12-3`, `XT60E-F`, `3× JST-XH 4P`, `4× bus 4P`, `2× Ferrite 5mm`, gen co | 1 | Phụ kiện dẫn dòng/lọc nhiễu | Dây `KW12-3`; Ferrite kẹp cáp USB cam | Star Ground |
| **2. Thị giác RPi 4 (5)** | `A4` | Raspberry Pi 4B 4GB + Vỏ nhôm 2 quạt | 1 | Pi: `USB-C 5V`; Quạt: `WH-468 5V` | Header J8 `Pin 6/8/10` UART `/dev/ttyAMA0` | Star Ground / J8 Pin 6 |
| | `A5` | Thẻ nhớ MicroSD 32GB (thẻ CHÍNH) | 1 | Khe MicroSD RPi 4 | RPi OS Lite 64-bit Trixie + `zram` 2GB (đã bỏ OverlayFS) | Trên bo RPi 4 |
| | `A1` | Webcam USB Logitech C930e/C930c | 1 | USB 2.0 RPi 4 (`5V`) | `/dev/v4l/by-id/...` (`MJPEG 640x480 @ 30fps` preview & chụp tĩnh `1920x1080` `ArUco ô đen 14x14 mm (14-16 mm, viền trắng 16 mm) ID 10-99`) + 2× Ferrite | Qua cáp USB RPi 4 |
| | `1.10a` | Camera RPi V1.3 `OV5647 5MP` (CSI) | 1 | Cáp FFC `3.3V` từ RPi 4 | Cổng `CSI-2 CAMERA`, cáp `≤ 15–20 cm` | Qua cáp FFC RPi 4 |
| | `1.10b` | Mạch 20 LED Siêu Sáng MicroUSB 5V | 1 | `WH-468 5.00V` (tách khỏi Pi) | Cấp nguồn cố định `5V` (dán tản sáng mờ) | Star Ground `WH-468` |
| **3. Di chuyển bám ray (2)** | `A3` | 2× Mạch cầu H `IBT-2` (BTS7960) | 2 | Động lực `14.8V`; Logic `3.3V` | `GPIO4–7` (`PWM <= 80%`), `R_EN/L_EN = 3.3V` | `B-` về Star Ground |
| | `A2` | 2× Động cơ DC `JGB37-520` có encoder | 2 | Pha từ `IBT-2` (`<=80%`); Hall `3.3V` | 4 kênh `A/B` về `GPIO10–13` (`PCNT0/1`) | GND về `3V3/Star GND` |
| **4. Cánh tay & Thùng chứa 3 làn (6)** | `1.04a` | NEMA 17 + Hộp số 1:14 (Khớp Vai) | 1 | `14.8V` qua `DRV8825 #1` | 4 dây pha `A+/A-/B+/B-` | — |
| | `1.04b` | NEMA 17 + Hộp số 1:14 (Khớp Khuỷu) | 1 | `14.8V` qua `DRV8825 #2` | 4 dây pha `A+/A-/B+/B-` | — |
| | `1.05` | NEMA 17 `17HS4401-22B` (Đế xoay) | 1 | `14.8V` qua `DRV8825 #0` | 4 dây pha `A+/A-/B+/B-` | — |
| | `1.06` | `3× Driver StepStick DRV8825` + tản nhiệt | 3 | `VMOT 14.8V`; logic `3.3V` | `STEP/DIR`, `STEP_EN` (`GPIO48`), chỉnh vít `Vref` | `GND` về Star Ground |
| | `1.07` | `3× Đế ra chân Stepper` (**cắm zin không cắt mạch**) | 3 | `14.8V` + `3.3V` | DIP `MS1/MS2/MS3` chọn `1/16` (`OFF/OFF/ON`) hoặc `1/32` | Star Ground |
| | `A6` | `1× Servo MG996R` (Ngàm kẹp chữ C — Có sẵn) | 1 | **ĐÚNG `6.00V`** (`XL4016E1`) | PWM 50Hz: `GPIO14` (Kẹp) | Star Ground `XL4016E1` |
| **5. MCU, Cảm biến & UI (4)** | `1.03` | `ESP32-S3-DevKitC-1 N8R2` (44 chân, bo tím) | 1 | `5V_IN` từ `WH-468` -> LDO `3.3V` | Trung tâm điều khiển 24 GPIO sạch (`5` NC) | Star Ground |
| | `A7` | Cảm biến IMU `GY-521 MPU6050` (Có sẵn) | 1 | `5.00V` từ `WH-468` (LDO nội) | Bus `Wire` (`100 kHz`, `0x68`), `GPIO8/9` | Star Ground |
| | `1.09` | `3× Công tắc hành trình KW12-3` (cần con lăn) | 3 | Kéo `GND` (`INPUT_PULLUP`) | Đấu `NC -> GND` vào `GPIO1 / GPIO2 / GPIO19` (Đế, Vai, Khuỷu) | Star Ground |
| | `1.15` | Nút Start `LA16-11` *(đã bỏ `MTS-102`)* | 1 | Kéo `GND` (`INPUT_PULLUP`) | `LA16-11` -> `GPIO0` *(giải phóng `GPIO3`)* | Star Ground |
| **6. Cơ khí không nối dây (8)** | `1.24` | Ốc inox M2/M2.5/M3/M4/M5 + Nyloc, cấy nhiệt M3/M4 | 1 | Không điện | Liên kết khung PETG & bắt `3× KW12-3` | — |
| | `2.01` | Bộ truyền đai GT2 (`20T`, `60T`, `2GT-280`) | 1 | Không điện | Truyền động Đế xoay 1:3 | — |
| | `2.02` | Vòng bi chà `51106` (30×47×11 mm) | 1 | Không điện | Đỡ tải mâm xoay EEZYbotARM MK2 | — |
| | `2.03` | Bạc đạn `6× 608ZZ + 10× 624ZZ` + trục inox | 1 | Không điện | Khớp quay cánh tay MK2 v2 | — |
| | `2.05` | In 3D PETG trọn gói (`~1.62 kg`, gồm 4 bánh D60) | 1 | Không điện | Khung 2 tầng (`merging.iam`, chờ thu nhỏ), trụ 470 mm, tay MK2 v2, thùng 3 làn (`Storage_Bin_3Lane`), tai gá `KW12-3`, vấu E-Stop | — |
| | `2.06` | `8× Vòng O-ring NBR` (`ID 54–56 mm`) | 8 | Không điện | Lồng đủ 2 rãnh/bánh 4 bánh PETG bám ray thép | — |
| | `2.07` | `2× Khớp nối đồng 6mm` + `2× 608ZZ` + `2× Vòng khóa trục 8mm` + `4× Long đền M8` | 1 | Không điện | Truyền lực JGB37-520 & cố định trục 2 bánh trước `Ø8×345 mm` | — |
| | `2.08` | Mút EVA, decal bóng, đối trọng thép | 1 | Không điện | Đệm vấu/ngàm, decal trơn thùng, đối trọng đáy *(đã bỏ keo AB)* | — |

---

## 4. Bảng Pinout Đầy đủ `ESP32-S3-DevKitC-1 N8R2 (44 Chân)`

- **Thống kê 36 GPIO trên header:** `24` GPIO đang dùng + `5` GPIO **DỰ PHÒNG (`NC`)** (`GPIO3`, `GPIO15`, `GPIO16`, `GPIO20`, `GPIO21`) + `2` GPIO giữ nguyên `UART0` (`GPIO43/44`) + `3` GPIO **CẤM** PSRAM (`GPIO35/36/37`) + `2` GPIO **BỎ TRỐNG** Strapping rủi ro (`GPIO45/46`) = **36 GPIO** (+ `8` chân nguồn/GND/RST = **44 chân**).

### 4.1. Header J1 (Cạnh trái — nhìn từ mặt trên, cổng USB quay xuống dưới)

| Pin | Chân / GPIO | Tên tín hiệu | Ngoại vi kết nối | Mức áp & Ghi chú kỹ thuật |
| :---: | :---: | :--- | :--- | :--- |
| `J1-1` | `3V3` | `3V3_OUT` | Rail nguồn logic `3.3V` | Cấp `2× IBT-2 VCC`, `3× Đế 1.07 VCC`, `2× Encoder` |
| `J1-2` | `3V3` | `3V3_OUT` | Rail nguồn logic `3.3V` | Chia dòng rail `3.3V` (KHÔNG cấp cho `MPU6050`) |
| `J1-3` | `RST` | `CHIP_PU` | Để trống (`NC`) | Chân Reset phần cứng nội bộ |
| `J1-4` | **`GPIO4`** | `L_RPWM` | `IBT-2` Trái (`A3`) — `RPWM` | `3.3V` PWM `20 kHz`, **khóa cứng `duty <= 80%`** *(cắm thẳng)* |
| `J1-5` | **`GPIO5`** | `L_LPWM` | `IBT-2` Trái (`A3`) — `LPWM` | `3.3V` PWM `20 kHz`, **khóa cứng `duty <= 80%`** *(cắm thẳng)* |
| `J1-6` | **`GPIO6`** | `R_RPWM` | `IBT-2` Phải (`A3`) — `RPWM` | `3.3V` PWM `20 kHz`, **khóa cứng `duty <= 80%`** *(cắm thẳng)* |
| `J1-7` | **`GPIO7`** | `R_LPWM` | `IBT-2` Phải (`A3`) — `LPWM` | `3.3V` PWM `20 kHz`, **khóa cứng `duty <= 80%`** *(cắm thẳng)* |
| `J1-8` | `GPIO15` | **`DỰ PHÒNG (NC)`** | — | *Giải phóng do đổi sang `DRV8825` (không dùng UART2)* |
| `J1-9` | `GPIO16` | **`DỰ PHÒNG (NC)`** | — | *Giải phóng do đổi sang `DRV8825` (không dùng UART2)* |
| `J1-10` | **`GPIO17`** | `RPI_UART_TX` | RPi 4 `Pin 10 (GPIO15 RXD0)` | `3.3V UART1 TX` — cắm thẳng dây `1×3P` *(rút khỏi RPi khi nạp USB ESP32)* |
| `J1-11` | **`GPIO18`** | `RPI_UART_RX` | RPi 4 `Pin 8 (GPIO14 TXD0)` | `3.3V UART1 RX` — cắm thẳng dây `1×3P` *(cùng nguồn `WH-468 5V`)* |
| `J1-12` | **`GPIO8`** | `I2C0_SDA` | Bus `Wire` (`100 kHz`) | `MPU6050 (0x68)` — dây xoắn `~30–35 cm` (xa dây `IBT-2/DRV8825`) |
| `J1-13` | `GPIO3` | **`DỰ PHÒNG (NC)`** | — | *Giải phóng do bỏ công tắc `MTS-102` (luôn bật giám sát camera)* |
| `J1-14` | `GPIO46` | **`BỎ TRỐNG (NC)`** | — | *Strapping Boot/ROM Log — KHÔNG nối dây* |
| `J1-15` | **`GPIO9`** | `I2C0_SCL` | Bus `Wire` (`100 kHz`) | Đồng bộ cùng `GPIO8` (xoắn cùng `GND`, không gắn thêm pull-up ngoài) |
| `J1-16` | **`GPIO10`** | `ENC_L_A` | Encoder Trái Kênh A (`A2`) | `PCNT Unit 0 Ch0` — **bắt buộc mức `3.3V`** (không đưa 5V!) |
| `J1-17` | **`GPIO11`** | `ENC_L_B` | Encoder Trái Kênh B (`A2`) | `PCNT Unit 0 Ch1` — **bắt buộc mức `3.3V`** |
| `J1-18` | **`GPIO12`** | `ENC_R_A` | Encoder Phải Kênh A (`A2`) | `PCNT Unit 1 Ch0` — **bắt buộc mức `3.3V`** |
| `J1-19` | **`GPIO13`** | `ENC_R_B` | Encoder Phải Kênh B (`A2`) | `PCNT Unit 1 Ch1` — **bắt buộc mức `3.3V`** |
| `J1-20` | **`GPIO14`** | `SERVO_GRIP` | `MG996R` Ngàm kẹp (`A6`) | Tín hiệu PWM 50 Hz `3.3V`; nguồn servo cấp riêng **`6.00V`** |
| `J1-21` | `5V` | `5V_IN` | Ngõ ra `WH-468 5V 5A` (`1.21`) | Cấp nguồn cho ESP32-S3 (rút nguồn pin trước khi cắm USB nạp code) |
| `J1-22` | `GND` | `GND` | Star Ground | Điểm quy Mass chung |

### 4.2. Header J3 (Cạnh phải — nhìn từ mặt trên, cổng USB quay xuống dưới)

| Pin | Chân / GPIO | Tên tín hiệu | Ngoại vi kết nối | Mức áp & Ghi chú kỹ thuật |
| :---: | :---: | :--- | :--- | :--- |
| `J3-1` | `GND` | `GND` | Star Ground | Mass chung |
| `J3-2` | `GPIO43` | `U0TXD` *(GIỮ NGUYÊN)* | Cổng USB-UART onboard | Dùng nạp firmware lần đầu & Serial debug — **KHÔNG đấu ngoài** |
| `J3-3` | `GPIO44` | `U0RXD` *(GIỮ NGUYÊN)* | Cổng USB-UART onboard | Dùng nạp firmware lần đầu & Serial debug — **KHÔNG đấu ngoài** |
| `J3-4` | **`GPIO1`** | `LIMIT_BASE` | `KW12-3 #0` Đế xoay (`1.09`) | Đấu `NC -> GND`, `INPUT_PULLUP` (`HIGH` khi kích/đứt dây) |
| `J3-5` | **`GPIO2`** | `LIMIT_SHLD` | `KW12-3 #1` Khớp Vai (`1.09`) | Đấu `NC -> GND`, `INPUT_PULLUP` (`HIGH` khi kích/đứt dây) |
| `J3-6` | **`GPIO42`** | `BASE_STEP` | `DRV8825 #0` Đế xoay | Xung `STEP` (`3.3V`, đai GT2 1:3) |
| `J3-7` | **`GPIO41`** | `BASE_DIR` | `DRV8825 #0` Đế xoay | Tín hiệu `DIR` (`3.3V`) |
| `J3-8` | **`GPIO40`** | `SHLD_STEP` | `DRV8825 #1` Khớp Vai | Xung `STEP` (`3.3V`, hộp số 1:14) |
| `J3-9` | **`GPIO39`** | `SHLD_DIR` | `DRV8825 #1` Khớp Vai | Tín hiệu `DIR` (`3.3V`) |
| `J3-10` | **`GPIO38`** | `ELBW_DIR` | `DRV8825 #2` Khớp Khuỷu | Tín hiệu `DIR` (tĩnh/chậm; sạch 100% trên board `v1.0`) |
| `J3-11` | `GPIO37` | **`CẤM TUYỆT ĐỐI`** | Chân PSRAM (giữ tương thích N16R8; N8R2 dùng 2MB Quad PSRAM) | **KHÔNG ĐƯỢC DÙNG** |
| `J3-12` | `GPIO36` | **`CẤM TUYỆT ĐỐI`** | Chân PSRAM (giữ tương thích N16R8; N8R2 dùng 2MB Quad PSRAM) | **KHÔNG ĐƯỢC DÙNG** |
| `J3-13` | `GPIO35` | **`CẤM TUYỆT ĐỐI`** | Chân PSRAM (giữ tương thích N16R8; N8R2 dùng 2MB Quad PSRAM) | **KHÔNG ĐƯỢC DÙNG** |
| `J3-14` | **`GPIO0`** | `BTN_START` | Nút Start `LA16-11` (`1.15`) | Tiếp điểm NO nối về `GND`, `INPUT_PULLUP`. **Không bấm giữ khi bật nguồn** |
| `J3-15` | `GPIO45` | **`BỎ TRỐNG (NC)`** | — | *Strapping `VDD_SPI` (`0=3.3V, 1=1.8V`) — TUYỆT ĐỐI BỎ TRỐNG* |
| `J3-16` | **`GPIO48`** | `STEP_EN` | `EN` chung `3× DRV8825` | Active LOW — cắm thẳng từ ESP32 (khởi tạo ngay đầu `setup()`; cắt pad RGB nếu muốn) |
| `J3-17` | **`GPIO47`** | `ELBW_STEP` | `DRV8825 #2` Khớp Khuỷu | Xung `STEP` (`3.3V`, chân sạch cho xung bước tốc độ cao) |
| `J3-18` | `GPIO21` | **`DỰ PHÒNG (NC)`** | — | *Giải phóng do bỏ servo cửa xả `MG996R #2`* |
| `J3-19` | `GPIO20` | **`DỰ PHÒNG (NC)`** | — | *Giải phóng do bỏ `TCRT5000`. Giữ tắt USB OTG & dán bịt cổng USB OTG* |
| `J3-20` | **`GPIO19`** | `LIMIT_ELBW` | `KW12-3 #2` Khớp Khuỷu (`1.09`) | Đấu `NC -> GND`, `INPUT_PULLUP` (`HIGH` khi kích/đứt dây). Tắt USB OTG |
| `J3-21` | `GND` | `GND` | Star Ground | Mass chung |
| `J3-22` | `GND` | `GND` | Star Ground | Mass chung |

### 4.3. Cấu hình `3× StepStick DRV8825 (1.06)` trên `3× Đế driver (1.07)` & Bus `I2C`

- **Cắm zin 100% (0 cắt mạch · 0 hàn trở rời):**
  - Cắm trực tiếp `3× DRV8825` lên `3× Đế 1.07` (**KHÔNG cần cắt mạch đồng `RST–SLP`**).
  - **CẢNH BÁO CHIỀU CẮM:** Vít biến trở `Vref` trên `DRV8825` nằm **phía chân `EN`** (ngược phía với `A4988`) — kiểm tra trùng khớp chữ `EN / DIR / VMOT / GND` trước khi cắm nguồn!
  - Công thức chỉnh dòng không tải (`R_sense = 0.1Ω`): $I_{\max} = 2 \times V_{\text{ref}}$ (đo que đỏ VOM trên vỏ vít biến trở, que đen tại `GND` khi **đã rút giắc motor**).

| Trục cánh tay | Vi bước khuyến nghị | DIP `MS1 / MS2 / MS3` | Chỉnh vít `Vref` (Dòng $I_{\max}$) | `STEP / DIR / EN` | Mạch `RST–SLP` |
|---|:---:|:---:|:---:|:---:|---|
| **Đế xoay** (`1.05` `17HS4401`) | **`1/16`** *(hoặc `1/32`)* | **`OFF / OFF / ON`** *(hoặc `ON/ON/ON`)* | **`0.35 – 0.40 V`** (`0.7–0.8A`) | `GPIO42 / 41 / 48` | **GIỮ NGUYÊN (KHÔNG CẮT)** |
| **Khớp Vai** (`1.04a` `1:14`) | **`1/16`** *(hoặc `1/32`)* | **`OFF / OFF / ON`** *(hoặc `ON/ON/ON`)* | **`0.40 – 0.45 V`** (`0.8–0.9A`) | `GPIO40 / 39 / 48` | **GIỮ NGUYÊN (KHÔNG CẮT)** |
| **Khớp Khuỷu** (`1.04b` `1:14`) | **`1/16`** *(hoặc `1/32`)* | **`OFF / OFF / ON`** *(hoặc `ON/ON/ON`)* | **`0.40 – 0.45 V`** (`0.8–0.9A`) | `GPIO47 / 38 / 48` | **GIỮ NGUYÊN (KHÔNG CẮT)** |

- **1 Bus I2C phần cứng (`Wire`) & 3 Công tắc hành trình (`KW12-3`):**

| Giao tiếp | Chân ESP32-S3 | Thông số | Thiết bị | Địa chỉ / Kiểu đấu | Nguồn cấp / Mức logic |
|---|---|---|---|---|---|
| **`Wire` (`I2C0`)** | `GPIO8 (SDA)`, `GPIO9 (SCL)` | `100 kHz` | `MPU6050 (GY-521)` | `0x68` (dây xoắn `~30–35 cm`) | **`5.00V`** (`WH-468`) — LDO nội kéo I2C lên `3.3V` |
| **Limit #0 (Đế)** | `GPIO1` + `GND` | `INPUT_PULLUP` | `KW12-3 #0` Đế xoay | **`NC -> GND`** | `3.3V` (`LOW`=đóng bình thường, `HIGH`=chạm/hở dây) |
| **Limit #1 (Vai)** | `GPIO2` + `GND` | `INPUT_PULLUP` | `KW12-3 #1` Khớp Vai | **`NC -> GND`** | `3.3V` (`LOW`=đóng bình thường, `HIGH`=chạm/hở dây) |
| **Limit #2 (Khuỷu)** | `GPIO19` + `GND` | `INPUT_PULLUP` | `KW12-3 #2` Khớp Khuỷu | **`NC -> GND`** | `3.3V` (`LOW`=đóng bình thường, `HIGH`=chạm/hở dây) |

---

## 5. Bảng Cổng kết nối & Header `Raspberry Pi 4 Model B (A4)`

### 5.1. Header J8 (40 chân) & Các cổng ngoại vi trên RPi 4B

| Cổng / Chân trên RPi 4B | Số chân / Vị trí vật lý | Chức năng & Tín hiệu | Kết nối tới | Ghi chú bắt buộc |
|---|---|---|---|---|
| **Header J8 — `Pin 6`** | Hàng chẵn, chân thứ 3 | `GND` (Mass tham chiếu UART) | `ESP32-S3 GND` | Dùng đầu cái `1x3P` liền khối tại `Pin 6-8-10` để không cắm lệch sang `Pin 4 (5V)` |
| **Header J8 — `Pin 8`** | Hàng chẵn, chân thứ 4 | `GPIO14 / TXD0` (`3.3V` PL011) | `ESP32-S3 GPIO18 (RX)` (cắm thẳng) | Đầu trung gian dùng `JST-XH 4P`: `[1:GND \| 2:TX_RPi \| 3:RX_RPi \| 4:NC]`. **Rút giắc khỏi RPi khi cắm USB nạp ESP32** |
| **Header J8 — `Pin 10`** | Hàng chẵn, chân thứ 5 | `GPIO15 / RXD0` (`3.3V` PL011) | `ESP32-S3 GPIO17 (TX)` (cắm thẳng) | Bọc gen co toàn bộ đầu bấm & dán băng keo cách điện 2 mép khe vỏ nhôm |
| **Header J8 — `Pin 2, 4`** | Hàng chẵn, chân 1–2 | `5V` *(KHÔNG DÙNG)* | Để trống & che cách điện | Cấp nguồn qua USB-C an toàn hơn |
| **Cổng `USB-C (PWR IN)`** | Cạnh hông nguồn | Cấp nguồn `5.00V` cho RPi 4B | Ngõ ra `WH-468 5V 5A` (`1.21`) | Dây lõi to **`AWG18–20` dài `≤ 30 cm`** (không dùng dây sạc mỏng `AWG24–28`) |
| **Cổng `USB 2.0` (Màu đen)** | 1 trong 2 cổng đen | `Logitech C930e/C930c` (`A1`) | Webcam chính Eye-to-Hand | Tránh cổng USB 3.0 xanh để không nhiễu Wi-Fi `2.4 GHz`; kẹp **`2× Ferrite 5mm`** |
| **Cổng `CSI-2 (CAMERA)`** | Giữa jack 3.5mm và `HDMI1` | `Camera RPi V1.3 OV5647` (`1.10a`) | Camera đọc ArUco cây khe ray `200 mm` | **KHÔNG** cắm nhầm cổng `DISPLAY`. Cáp FFC `≤ 15–20 cm`: **mặt đồng quay về HDMI1**, mặt xanh quay về Ethernet/USB |
| **Khe `MicroSD`** | Mặt dưới bo mạch | `Thẻ nhớ 32GB` (`A5`) | OS Lite 64-bit Trixie | Chừa khe thoáng trên gá PETG để rút thẻ backup nhanh |
| **Tách khỏi bo RPi 4B** | Đấu thẳng cầu đấu `WH-468` | `2× Quạt vỏ nhôm (A4)` + `20 LED 5V (1.10b)` | Ngõ ra `WH-468 5V 5A` (`1.21`) | **CẤM** lấy từ USB hoặc Pin 2/4 của Pi (tránh quá dòng 1.2A USB làm rớt cam) |

### 5.2. Dự toán dòng tải Nhánh 3 — `WH-468 5V 5A (1.21)`

| Thiết bị trên Nhánh 3 (`5.00V`) | Điểm cấp | Dòng chạy thực tế (Live Stream 2 Cam) | Dòng đỉnh (Khởi động / OTA Standby) |
|---|---|---:|---:|
| `RPi 4B (A4)` + `OV5647 (1.10a)` + `C930 (A1)` + Wi-Fi Stream | Cổng `USB-C` từ `WH-468` | `1.85 – 2.55 A` | `~2.80 A` |
| `2× Quạt vỏ nhôm 5V (A4)` | Trực tiếp `WH-468` | `0.30 – 0.50 A` | `~0.60 A` |
| `Mạch 20 LED 5V (1.10b)` | Trực tiếp `WH-468` | `0.40 – 0.70 A` | `~0.80 A` *(đo VOM kiểm tra)* |
| `ESP32-S3 (1.03)` + `MPU6050 (A7)` + Cảm biến `3.3V` | Trực tiếp `WH-468` | `0.25 – 0.40 A` | `~0.65 A` *(khi bật Wi-Fi OTA Standby)* |
| **Tổng Nhánh 3 (`WH-468 5V 5A`)** | — | **`~2.80 – 4.15 A`** | **`~4.85 A`** *(khuyến nghị `vcgencmd get_throttled` = `0x0`)* |

---

## 6. Danh mục Cảnh báo An toàn Điện Bắt buộc

### 6.1. Chống cháy chân `3.3V` của `ESP32-S3` & `RPi 4B`
- **Encoder `JGB37-520 (A2)`:** Cấp thẳng `VCC_ENC = 3.3V` từ ESP32 và test xoay bánh đọc xung trên `GPIO10–13`. *(Chỉ cần chia áp `1kΩ/2kΩ` nếu gặp loại Hall bắt buộc `5V`).*
- **`IBT-2 (A3)` & `Đế 1.07`:** Bắt buộc cấp `VCC = 3.3V` (lấy từ chân `3V3` ESP32-S3, **TUYỆT ĐỐI KHÔNG** cấp 5V vào `VCC` của 2 cụm này).
- **Bus I2C duy nhất thuần 3.3V:** Đã gỡ `AS5600/TCA9548A`, `LCD 1602 I2C` & `VL53L1X` nên chỉ còn 1 bus `Wire (GPIO8/9)` cho `MPU6050` (`3.3V`).
- **Chiều cắm `3× DRV8825` trên `Đế 1.07`:** **KHÔNG cắt mạch `RST–SLP`**, nhưng **BẮT BUỘC đối chiếu đúng chiều chân (`EN / DIR / VMOT / GND`)** vì vít `Vref` của `DRV8825` nằm phía chân `EN` (ngược với `A4988`).
- **Cổng USB OTG trên `ESP32-S3 N8R2`:** Dán băng keo che kín cổng `USB` (chỉ nạp dây qua cổng `COM/UART`), tránh cắm nhầm làm chập `GPIO19 (LIMIT_ELBW)`.

### 6.2. Quy tắc thi công "0 hàn trở rời" (Plug-and-Play an toàn)
- **`3× DRV8825`:** Bỏ `UART2` (`GPIO15/16`) và trở `1kΩ`; không cần trở pull-up `10kΩ` trên `STEP_EN (GPIO48)` vì hộp số `1:14`/đai `1:3` giữ trục đứng yên lúc boot và firmware kéo `STEP_EN` ngay đầu `setup()`.
- **`UART1` (`RPi 4 ↔ ESP32-S3`):** Cắm trực tiếp dây cái–cái `1×3P` vì cả hai dùng chung `WH-468 5V 5A` (bật/tắt cùng lúc). **Nhớ rút giắc UART1 khỏi RPi trước khi cắm cáp USB nạp ESP32.**
- **`IBT-2` (`A3`):** Test cấp nguồn riêng `IBT-2` khi chưa cắm dây tín hiệu từ ESP32 để xác nhận 2 bánh đứng im (nếu board đã có pull-down sẵn thì không cần hàn trở ngoài).

### 6.3. Vị trí chừa sẵn gắn bù Tụ hóa & TVS sau này (do đã bỏ `1.22` khỏi BOM)
> **LƯU Ý AN TOÀN:** `DRV8825` chịu áp tới **`45V`** (cao hơn nhiều so với `29V` của `TMC2209`), nên chịu xung back-EMF khi bấm `E-Stop` lúc cánh tay nâng cao an toàn hơn đáng kể. Tuy nhiên, **vẫn khuyến nghị gắn bổ sung cụm tụ bù sau lên cầu đấu domino** trước khi chạy thử tải nặng liên tục:
1. **Nhánh 1 (`14.8V` — sau nút `E-Stop`, sát cọc `VMOT–GND` của `3× DRV8825` & `2× IBT-2`):** Chừa sẵn cầu đấu domino vặn vít gắn song song **`2× tụ hóa 2200µF 35V (Low-ESR)` + `1× Diode TVS 1.5KE22CA` + `1× trở xả 1kΩ 2W`**.
2. **Nhánh 2 (`6.00V` — ngay ngõ ra `XL4016E1`, sát `1× MG996R`):** Chừa sẵn điểm đấu gắn song song **`1× tụ hóa 2200µF 25V` + `1× tụ gốm 104 (0.1µF)`** chống sụt áp khi servo siết/kẹt tải (`2–2,5A` đỉnh).
3. **Nhánh 3 (`5.00V` — ngay ngõ ra `WH-468`, cách USB-C RPi 4 & chân 5V ESP32 `≤ 5–10 cm`):** Chừa sẵn điểm đấu gắn song song **`1× tụ hóa 470–1000µF 16V` + `1× tụ gốm 104`** chống brownout reset.

### 6.4. Quy trình kiểm tra đồng hồ VOM bắt buộc (do đã bỏ cầu chì `1.19`)
1. **Đo thông mạch nguội (chưa cắm pin `XT60`):** Đo `(+)` và `(-)` trên từng thanh cái `14.8V`, `6.00V`, `5.00V`, `3.3V` — đảm bảo **không có bất kỳ nhánh nào thông mạch/chạm chập về `GND`**.
2. **Chỉnh áp `XL4016E1` & `Vref DRV8825` không tải:**
   - Rút giắc `1× MG996R`, cắm pin chỉnh biến trở `XL4016E1` đạt chính xác **`6.00V ± 0.05V`**, nhỏ keo khóa chết vít rồi mới cắm servo.
   - Chưa cắm giắc `3× NEMA 17`, cắm `3× DRV8825` đúng chiều lên đế `1.07` → đo vít `Vref` từng con đạt **`0.35–0.40V`** (Đế) và **`0.40–0.45V`** (Vai, Khuỷu) rồi mới tắt nguồn cắm dây motor.
3. **Kiểm tra `WH-468` & `3.3V` không tải:** Đo ngõ ra `WH-468` đạt **`4.95–5.15V`** trước khi cắm dây `USB-C` vào RPi 4B và chân `5V` vào `ESP32-S3`.
