# Tài liệu kỹ thuật (Docs)

Thư mục này lưu toàn bộ tài liệu thiết kế, thông số phần cứng và giao thức đã chốt của dự án **Robot Harvester** (*Tiên phong Công nghệ năm 2026 – Creative Robot Contest – Smart Harvesting Robot Challenge*).

## Tài liệu đã hoàn thiện trong `docs/`
- [contest_rules.md](contest_rules.md): Tóm tắt thể lệ chính thức, lịch trình (`26/11–10/12`, thi đấu `24/12`), khung thời gian, thang điểm $S = 10N_{\text{nhà}} + 15N_{\text{đối\_phương}} + B$, tiêu chí hòa 5 bậc và các quy định an toàn bắt buộc từ `Tiên phong Công nghệ năm 2026.pdf`.
- [sizing_methodology.md](sizing_methodology.md): Quy trình 20 bước tính toán và chốt thông số Bánh xe, Motor, Driver và hệ nguồn.
- [arena_specs.md](arena_specs.md): Số đo sa bàn cập nhật theo bản vẽ Slide 5–6 (`3980 × 1580 mm`, đoạn thẳng `2400 mm`, ray thép hộp `60×60` đặt bệt sàn `Z_rail_top = 60 mm`, không chân nâng, cây thông `Ø600` gắn `ArUco 75×75 mm ID 1–6`, trái `Ø80 + ArUco 15×15 mm ID 10–99`, giỏ `600×400 + ống Ø250` cách ray `300 mm`), chốt cứng hệ **bánh xe vẽ & in 3D PETG v2 (`D = 60 mm`, `D_flange = 100 mm`, `F_out = 186,0 mm`) + O-ring**, `L_wb = 180 mm`, cấu hình tay MK2 v2 (`L1 = 310 mm, L2 = 345 mm, L_grip = 105 mm`, `H_tower = 470 mm`, `Z_sh = 675 mm`) và thùng 3 làn dốc `14°`.
- [bom.md](bom.md) & [bom.csv](bom.csv): Bảng dự toán vật tư cấu hình đủ xài (giá thật & tồn kho đã kiểm chứng tại TP.HCM, 31 hạng mục sau khi chuyển `3× AS5600 + TCA9548A` sang `3× công tắc hành trình KW12-3`, chốt `ESP32-S3 N8R2`, `E-Stop LAY37-02ZS 2NC`, tổng PA chốt **`4.006.805 VNĐ`**, dự phòng **`2.993.195 VNĐ`** dưới trần 7 triệu).
- **Bộ tài liệu Pinout & Sơ đồ nối dây hoàn chỉnh (ĐÃ CHỐT 100% — `3× DRV8825`, 0 cắt mạch, 0 hàn trở rời):**
  - [wiring_architecture.md](wiring_architecture.md): Kiến trúc nối dây, sơ đồ Mermaid phân màu nguồn/tín hiệu, phân nhóm 31 linh kiện theo 6 khối, bảng Pinout `ESP32-S3-DevKitC-1 N8R2` (`24/36` GPIO sạch) & `Raspberry Pi 4B` và danh mục an toàn điện.
  - [wiring_checklist.txt](wiring_checklist.txt): Bản plaintext UTF-8 (`<= 100` ký tự/dòng) gồm sơ đồ ASCII và checklist đấu dây từng sợi để in kiểm tra mối hàn.
  - [wiring_diagram.html](wiring_diagram.html): Sơ đồ vector SVG phân màu điện áp, hình chân bo `ESP32-S3` trực quan, tối ưu in khổ A4/A3 ngang.
  - [wiring_tinkercad.html](wiring_tinkercad.html): Sơ đồ mô phỏng nối dây pin-to-pin tương tác kiểu Tinkercad Circuits (offline HTML+SVG+JS, lọc 5 lớp, highlight chống rối dây, Zoom/Pan).
- [uart_protocol.md](uart_protocol.md): Đặc tả giao thức **UART1 nhị phân cứng** (`115200 bps`, `CRC-16/CCITT-FALSE`, ACK/NACK, `0x11 MSG_VISION_HEALTH`, `0x21 MSG_ESP_TELEMETRY` 10B, `0x22 MSG_IMU_ODOM`, `0x23 MSG_NET_STATUS`, `0x30..0x41, 0x43 CMD_*`) và hiển thị trạng thái hệ thống trên Web Dashboard `http://rpi-harvester.local:5000/`.
- [vision_aruco_specs.md](vision_aruco_specs.md): Đặc tả thị giác máy thuần **ArUco `DICT_4X4_100`** (trái `15×15 mm` `ID 10–99` + `solvePnP` chụp tĩnh `1920×1080`, cây `75×75 mm` `ID 1–6` thuần `cv2.aruco`), cấu hình động trên Dashboard (`/api/aruco/config`), quy ước hệ trục Eye-to-Hand `Logitech C930e/c`, `OV5647` CSI (`640×480 @ 30fps`), kiểm tra tầm với & Soft Limit MK2 v2 và API Web Dashboard.

## Tài liệu kế hoạch tiếp theo (chưa tạo) & Tiến độ CAD/3D
- **Chưa tạo trong `docs/` (ưu tiên kế tiếp):**
  - Bài toán **động học thuận/ngược (FK/IK)** chi tiết hoàn chỉnh sau khi chốt đợt thu nhỏ CAD Inventor (`merging.iam`).
- **Tiến độ CAD/3D liên kết (`cad/` & `Inventor/`):** Đã hoàn tất bộ CAD tham chiếu v2 trên Autodesk Inventor 2027 ([inv_build_base_v2.py](../cad/scripts/inv_build_base_v2.py), [inv_build_arm_v2.py](../cad/scripts/inv_build_arm_v2.py), [inv_build_arm_mechanics_v2.py](../cad/scripts/inv_build_arm_mechanics_v2.py), [inv_build_assembly_v2.py](../cad/scripts/inv_build_assembly_v2.py)), mô phỏng 3D v2 ([simulate_arm_inventor_v2.py](../cad/scripts/simulate_arm_inventor_v2.py)) và Assembly [Robot_Harvester_Base_Arm.iam](../Inventor/Robot_Harvester_Base_Arm.iam); bản lắp ghép Base 2 tầng hiện hành tại [merging.iam](../merging.iam) (`515 × 300 mm`, `Z_deck ≈ 209 mm`) đã chốt xong cụm điện tử Base (chi tiết xem [PROJECT_CONTEXT.md](../PROJECT_CONTEXT.md)).
