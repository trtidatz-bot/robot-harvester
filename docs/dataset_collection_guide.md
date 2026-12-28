# Sổ tay Thu thập, Gán nhãn & Kiểm chứng 3D Dataset — Robot Harvester

> **Phiên bản:** v1.0 (Bản xem trước duyệt nội dung trước khi xuất PDF A4)  
> **Đối tượng:** Nhóm Robot Harvester — *Tiên phong Công nghệ năm 2026*  
> **Phần cứng chốt:** `Logitech C930c` (USB UVC, `1920×1080 MJPG`, `focus=30`, `calib_c930e.json RMS = 0.2452 px`) + `RPi V1.3 OV5647` (CSI-2, `640×480 @ 30fps`)  
> **Mô hình mục tiêu:** YOLOv8n / YOLO11n → ONNX FP32 (`opset=12`, `imgsz=640`, chạy bằng `onnxruntime-1.32.0` trên Raspberry Pi 4B)

---

## Chương 1. Mục tiêu, Bối cảnh Trái Mẫu `30–40 mm` & Nguyên lý Quang học

### 1.1. Bối cảnh thực tế từ `Sa_Ban_Sample/` & Đợt chụp `27/12/2026`
Khảo sát 23 ảnh/video mẫu và đợt chụp thực tế cho thấy có **4 loại trái bóng nhỏ `30–40 mm`** (ớt chuông vàng xuất hiện ít hơn nhiều) và thể lệ đồng giá `10 điểm/trái` → **CHỐT gộp 1 class duy nhất `0: fruit`** trong `dataset_yolo.yaml` (dùng `z_aim_offset_mm = -3.0 mm`):

| Class ID (`dataset_yolo.yaml`) | Các loại trái mẫu gộp chung | Đặc điểm hình thái | Kích thước ước lượng | Điểm ngắm `z_aim_offset_mm` |
|---:|---|---|---:|---:|
| **`0: fruit`** | `pumpkin` (bí ngô), `persimmon` (hồng), `mango` (xoài), `bell_pepper` (ớt chuông vàng) | Bí ngô dẹt cam bóng; hồng vàng–cam–đỏ có đài xanh; xoài vàng thuôn; ớt chuông vàng có múi (hiếm hơn) | `~28–42 mm` (đại diện `Ø~35 mm`) | **`-3.0 mm`** |

- **Cách treo (mẫu cuối `28/12/2026`):** Từ trên xuống gồm `Dây xanh trên (cành)` → **thẻ nhựa trắng phủ bì `16×16 mm` / ô vuông đen `ArUco 14×14 mm` (dao động `14–16 mm`, `DICT_4X4_100`, `ID 10–99`)** → **khớp nam châm hình trụ** → **`Nắp trụ dưới LÀ NAM CHÂM` đi chung với trái** + `dây xanh dưới (~30–50 mm)` → `Trái mẫu bóng 30–40 mm`. Thẻ **ở lại trên cây sau khi hái** và xoay `360°` tự do, lệch tâm động (`~45–68 mm` trên mặt phẳng đứng) → KHÔNG thể dùng duy nhất `solvePnP` thẻ ArUco để định vị 3D.
- **Nhiễu giữ nguyên trên cây (KHÔNG tính là trái hái):** Chùm quả **cherry / berry đỏ trang trí** (`8–12 mm`) gắn chết lên cành và bông tuyết trắng sẽ giữ nguyên khi thi đấu → **TUYỆT ĐỐI KHÔNG gán nhãn** (để file `.txt` rỗng trong `A3_hard_negatives`).

### 1.2. Vì sao BẮT BUỘC xoay dọc Camera `Portrait (90_cw)` & giữ `imgsz = 640`?
Tại độ cao camera **`Z_cam = 425 mm`** (dải thiết kế `400–450 mm`), góc ngẩng **`pitch = +18°`**, khoảng cách từ ray tới tán cây `X = 330..650 mm`:

| Chế độ đặt camera | VFOV đứng | Vùng Z thấy được tại mép tán `X = 330 mm` | Đánh giá |
|---|---:|---|---|
| Ngang (`none`, `1920×1080`) | `~52°` | `Z ≈ 380..760 mm` | **MẤT SẠCH** trái tầng cao `800–1150 mm` và tầng thấp `< 350 mm` |
| **Dọc (`90_cw`, `1080×1920`)** | **`~82°`** | **`Z = 285..974 mm`** (tới `1224 mm` tại `X = 480 mm`) | **ĐẠT** — phủ trọn cả cây `900 mm` lẫn `1200 mm` |

- **Quy ước chiều cầm / gắn `90_cw` ĐÃ CHỐT:** Nhìn thẳng vào mặt ống kính phải thấy chữ **`logitech` ở TRÊN**, **`HD 1080p` ở DƯỚI**, và **chân kẹp ở bên PHẢI**. Nhớ kiểm tra đã bóc sạch lớp **seal nilon** bảo vệ mặt kính ống kính trước khi chụp.
- **Độ chi tiết pixel trái xa nhất (`d ≈ 932 mm`):** Trái `30 mm` chỉ còn `30–35 px` trên ảnh gốc `1080×1920`. Pipeline dùng **Smart 2-Crop ROI** (chia 2 nửa trên/dưới chồng lấn) + **`imgsz = 640`** giúp giữ trái ở **`~19 px`** (đạt chuẩn P3 stride-8 của YOLO; nếu hạ về `512` tụt còn `15 px` dễ sót trái bị lá che).
- **Khóa nét bắt buộc `focus = 30`:** Đúng giá trị đã dùng khi hiệu chuẩn thật `vision_rpi/calib_c930e.json` (`fx = 1161.88`, `fy = 1165.75`, `fx/fy = 0.9967`, `RMS = 0.2452 px`). **Không cần calib lại** khi xoay `90_cw` vì code tự biến đổi `(fx, fy, cx, cy, p1, p2)`.

```mermaid
flowchart LR
    A["Chụp 5 nhóm Dataset<br/>(A1, A2, A3, B, C)"] --> B["Gán nhãn YOLO<br/>(0/1/2, A3 rỗng)"]
    B --> C["Chia Train/Val 80/20<br/>(theo phiên/góc)"]
    C --> D["Train YOLOv8n/11n<br/>(imgsz=640, flipud=0)"]
    D --> E["Xuất ONNX FP32<br/>(export_yolo_onnx.py)"]
    E --> F["Deploy RPi 4B<br/>(onnxruntime-1.32.0)"]
    A --> G["Nhóm B: Đo thước 3D GT<br/>(KHÔNG đưa vào train)"]
    G --> H["Kiểm chứng sai số<br/>Motion-Stereo &lt; ±15 mm"]
```

---

## Chương 2. Chuẩn bị Thiết bị, Bố trí Bàn chụp & Khởi chạy Công cụ

### 2.1. Checklist chuẩn bị trước khi bấm máy (6 mục)
- [ ] **1. Gắn `Logitech C930c`** vào laptop Windows (cổng USB trực tiếp, `index = 1`; kiểm tra không mở Zoom/Teams/Camera App chiếm cổng).
- [ ] **2. Xoay dọc thân camera theo đúng chiều `90_cw` đã chốt:** nhìn thẳng vào mặt ống kính thấy chữ **`logitech` ở TRÊN**, `HD 1080p` ở DƯỚI, chân kẹp bên **PHẢI**; đặt cố định ở độ cao **`400–450 mm`** so với mặt sàn giả lập (đỉnh ray `Z = 60 mm`). Kiểm tra **đã bóc sạch seal nilon** trên mặt kính ống kính.
- [ ] **3. Lau sạch mặt kính ống kính** bằng khăn vi sợi (tránh quầng sáng giả lên quả bóng).
- [ ] **4. Dán thước dây / thước kẻ thẳng dài `>= 400 mm`** trên bàn song song với mặt tán cây, đánh dấu sẵn 3 vạch **`-150 mm`**, **`0 mm`**, **`+150 mm`** phục vụ trượt góc ngang (và nhóm `B_verify_3d_gt`).
- [ ] **5. Chuẩn bị cây thông thật** treo đầy đủ các loại trái mẫu (bí ngô, hồng, xoài, ớt chuông vàng — gộp thành `0: fruit`), chùm cherry/berry đỏ trang trí, tuyết trắng, thẻ nhựa trắng `16×16 mm` / ô đen `ArUco 14×14 mm (14–16 mm)` gắn phía trên khớp nam châm (**nắp dưới là nam châm** + dây xanh `30–50 mm`).
- [ ] **6. Chuẩn bị đèn chiếu phụ (nếu có)** để tạo đủ 3 điều kiện ánh sáng cho nhóm `A2` (đèn phòng bình thường, đèn rọi tạo lóa bóng, ánh sáng yếu/ngược sáng).

### 2.2. Chạy công cụ `collect_dataset.py` trên Windows Laptop (nhóm A1, A2, A3, B)
Mở PowerShell tại thư mục gốc dự án:

```powershell
python vision_rpi/collect_dataset.py --index 1 --rotate 90_cw --focus 30 --out dataset_raw
```

**Bảng phím tắt trực quan trong cửa sổ Preview:**

| Phím | Chức năng | Ghi chú sử dụng |
|---|---|---|
| **`1`** | Chọn nhóm `A1_tree_fruits` | Trái trên cây (gộp `0: fruit`), 3 tầng cao, 3 cự ly |
| **`2`** | Chọn nhóm `A2_aruco_magnet_light` | Bộ treo cuối: thẻ trắng `16 mm` / ô đen ArUco `14–16 mm` trên khớp nam châm + dây xanh `30–50 mm` + trái bóng `30–40 mm`, đa ánh sáng |
| **`3`** | Chọn nhóm `A3_hard_negatives` | Nền KHÔNG có trái (berry đỏ, tuyết, nam châm lẻ, thùng màu) |
| **`4`** | Chọn nhóm `B_verify_3d_gt` | Tự khóa `Auto-Burst`; mỗi lần nhấn `SPACE` chụp 2 ảnh burst cách `350 ms` |
| **`SPACE`** | Chụp tay | Khuyên dùng khi căn đúng góc/độ cao hoặc chụp nhóm `4` |
| **`A`** | Bật/tắt `Auto-Burst (0.7s)` | Tự **BỎ QUA** khung mờ (`BLUR`), cháy sáng (`GLARE`), tối (`DARK`) |
| **`R`** | Xoay khung preview | Giữ đúng **`90_cw`** suốt phiên chụp |
| **`N`** | Tạo bộ 3D GT mới (`set_XX`) | Dùng khi đang ở nhóm `4` |
| **`Q` / `ESC`** | Kết thúc | Tự sinh/cập nhật `manifest.csv` và `dataset_yolo.yaml` |

**Đọc nhanh HUD chất lượng ảnh trên màn hình:**
- `OK` (chữ xanh lá): đạt độ nét & ánh sáng → chụp thoải mái.
- `BLUR` (chữ cam): đang rung tay/trái đung đưa mạnh → giữ yên `0.5s` rồi chụp lại.
- `GLARE` / `DARK`: lóa đèn trực diện hoặc thiếu sáng → chỉnh lại góc đèn, tránh quay thẳng vào bóng đèn.

### 2.3. Chụp trực tiếp trên RPi 4B Web Dashboard (bắt buộc cho nhóm C — `OV5647`)
1. Mở **`http://rpi-harvester.local:5000/`** (ở chế độ `STANDBY`).
2. Kéo xuống thẻ **FSM Look-then-Move, Homing sẵn & Thu thập Dataset (RAM `/tmp`)**.
3. Dùng nút **Chụp Cam2 (OV5647)** (hoặc **Chụp Cam1 (A1 Trái)** / **Chụp Cam1 (A3 Negative)** khi đã gắn lên xe thật). Ảnh được lưu hoàn toàn trên **RAM `/tmp/robot_dataset`** (không ghi mòn thẻ MicroSD).
4. Bấm **Tải Dataset (.zip)** để tải toàn bộ ảnh về laptop và gộp chung thư mục.

---

## Chương 3. Đặc tả Chi tiết 5 Nhóm Dữ liệu Bắt buộc (+ Nhóm D Thực địa)

### 3.1. Bảng tổng quan định mức (~15–20 phút chụp)

| Nhóm | Thư mục lưu | Định mức | Đưa vào Train YOLO? | Mục đích chính |
|---|---|---:|:---:|---|
| **A1** | `A1_tree_fruits/` | **150 – 300 ảnh** | **Có** | Học nhận diện 1 lớp `0: fruit` ở mọi cự ly, tầng cao & góc che khuất |
| **A2** | `A2_aruco_magnet_light/` | **60 – 120 ảnh** | **Có** | Chống rối bởi thẻ ArUco xoay `360°`, nam châm & lóa sáng vỏ bóng |
| **A3** | `A3_hard_negatives/` | **50 – 100 ảnh** | **Có (label `.txt` rỗng)** | Triệt tiêu báo giả từ chùm cherry/berry đỏ, tuyết trắng & thùng màu |
| **B** | `B_verify_3d_gt/` | **5 – 8 bộ (`30–48 ảnh`)** | **KHÔNG** | Kiểm chứng sai số 3D Motion-Stereo `< ±15 mm` & dấu trục |
| **C** | `C_cam2_ov5647/` | **15 – 30 ảnh** *(hoặc 2–4 clip 5s)* | **KHÔNG** | Kiểm chứng Cam 2 đọc `ArUco 75×75 mm (ID 1–6)` trong khe ray `200 mm` |
| **D** *(tùy chọn)* | `D_arena_finetune/` | **15 – 20 ảnh** | Fine-tune 10 epoch | Chỉnh màu theo đèn nhà thi đấu thật trước giờ thi |

> **Định mức instance tối thiểu:** tổng số nhãn bbox lớp **`0: fruit`** nên đạt tối thiểu **`>= 500` instances** (dùng `dataset_clean/dataset_yolo.yaml` đã lọc & chia sẵn `images/train`, `images/val`).

### 3.2. Ma trận chụp Nhóm `A1_tree_fruits` (150 – 300 ảnh)

| Yếu tố | Phân bố mục tiêu | Hướng dẫn thao tác |
|---|---|---|
| **Khoảng cách camera → trái** | **25%** gần (`350–450 mm`) · **50%** trung bình (`450–700 mm`) · **25%** xa (`700–930 mm`) | Dịch chân máy 3 mốc khoảng cách so với tâm tán cây |
| **Tầng cao độ trái (`Z`)** | **30%** thấp (`250–500 mm`) · **40%** giữa (`500–800 mm`) · **30%** cao (`800–1150 mm`) | **Quan trọng:** ở tầng cao, ngẩng máy **`35–55°`** để có đủ ảnh thấy **đáy quả** |
| **Vị trí ngang dọc ray** | 3 vị trí đều nhau: **`-150 mm` / `0 mm` / `+150 mm`** | Mô phỏng đúng 3 góc nhìn của Motion-Stereo |
| **Độ che khuất** | ~60% nhìn rõ toàn phần · ~40% bị cành/lá thông hoặc dây che **`10–40%`** | Treo xen sâu vào tán trong, không chỉ treo mặt ngoài |
| **Xoay quả** | Đủ mặt trước, nghiêng trái/phải, thấy rõ đài lá xanh (hồng), múi (bí ngô), dáng thuôn (xoài) | Xoay nhẹ trái/cây giữa mỗi lượt chụp Auto-Burst |

### 3.3. Nhóm `A2_aruco_magnet_light` (60 – 120 ảnh)
- **Tập trung 20–40 ảnh cho mỗi điều kiện ánh sáng:**
  1. **Sáng trắng chuẩn phòng:** giống điều kiện đèn huỳnh quang/LED bình thường.
  2. **Lóa bóng trực diện (Specular glare):** chiếu đèn bàn/đèn điện thoại hơi xiên để tạo đốm trắng bóng trên vỏ nhựa của quả.
  3. **Ánh sáng yếu / ngược sáng nhẹ:** tắt bớt đèn hoặc chụp lệch về phía cửa sổ/đèn sau tán cây.
- **Xoay thẻ `ArUco 14–16 mm` (viền trắng `16 mm`):** Chụp bộ treo cuối đầy đủ (thẻ ở trên khớp nam châm, nắp dưới nam châm + dây xanh `30–50 mm` + trái bóng `30–40 mm`), cả lúc thẻ quay chính diện, nghiêng cạnh `45–75°`, úp mặt sau trắng, đung đưa lệch hẳn sang bên.

### 3.4. Nhóm `A3_hard_negatives` (50 – 100 ảnh — BẮT BUỘC)
**Tuyệt đối không để sót trái thật (`fruit`: bí ngô, hồng, xoài, ớt chuông vàng) lọt vào khung ảnh nhóm này!**

| Loại nền dễ gây nhầm | Số lượng gợi ý | Lý do |
|---|---:|---|
| Cây thông trống có **chùm quả cherry / berry đỏ trang trí** & tuyết trắng | `20–35 ảnh` | Cherry/berry đỏ rất giống màu nóng của trái thật ở cự ly xa |
| **Đã giật trái — chỉ còn thẻ ArUco + nam châm + dây xanh trên cây** | `15–25 ảnh` | **Bắt buộc (`28/12/2026`):** vì thẻ ở lại trên cây sau khi hái, ngăn model nhận nhầm thẻ/nam châm lẻ là quả |
| **Ray thép, nền sàn, thùng đỏ / xanh / vàng, ngàm kẹp** | `15–30 ảnh` | Tránh báo giả khi quay camera ngang thùng giao trái/mép sân |
| **Bàn tay người hoặc vật bóng màu cam/vàng** | `5–15 ảnh` | Tăng độ bền vững khi có thay đổi nền lúc test/thi |

### 3.5. Quy trình Nhóm `B_verify_3d_gt` (5 – 8 bộ — KHÔNG đưa vào Train)
Dùng để kiểm chứng trực tiếp hàm `triangulate_stereo_views()` & dấu trục `camera_pose_to_matrix()` trước khi cho cánh tay chạy thật:
1. Gắn cố định 1–3 trái mẫu lên cây tại 3 mức cao độ (**thấp `~350 mm`**, **giữa `~650 mm`**, **cao `~1050 mm`**).
2. Đặt camera trên ray thước tại vạch **`-150 mm`** (so với tâm chuẩn `0`), hướng vuông góc vào cây.
3. Nhấn phím **`4`** trong `collect_dataset.py` → nhấn **`SPACE`** tại vạch `-150 mm` (tool tự chụp 2 khung burst `stop0_minus150mm`).
4. **Trượt thẳng đúng `+150 mm`** tới vạch `0 mm` (KHÔNG xoay yaw/pitch) → nhấn **`SPACE`** (`stop1_0mm`).
5. **Trượt thẳng đúng `+150 mm`** tới vạch `+150 mm` → nhấn **`SPACE`** (`stop2_plus150mm`). Xong 1 bộ (`set_01`), tool tự tạo sẵn file `ground_truth.json` và tăng sang `set_02`.
6. **Điền tọa độ đo thước tay (`±2 mm`)** theo hệ Robot Base tại vị trí dừng cuối:
   - `X_robot`: khoảng cách vuông góc từ tim đường trượt camera (trục xe) sang tâm trái (`+X` hướng về phía cây, thường `350–650 mm`).
   - `Y_robot`: lệch dọc ray so với tâm camera ở điểm dừng cuối (`+Y` theo chiều trượt tới).
   - `Z_robot`: chiều cao từ mặt sàn (`Z = 0`) tới tâm trái (`mm`).
7. **Tiêu chuẩn đạt trước khi cho tay gắp thật:** Sai số trung vị 3D `|P_est - P_gt| < ±15 mm` ở cả 3 tầng cao (khớp dư biên khe mở gầu Clamshell `65–75 mm`).

### 3.6. Nhóm `C_cam2_ov5647` (15 – 30 ảnh — Không train AI)
- Đặt cụm **`Camera RPi V1.3 OV5647` + thanh `20 LED 5V`** đúng trong khe ray `200 mm` ở cao độ thực tế.
- Đặt 6 thẻ **`ArUco 75×75 mm` (`DICT_4X4_100`, `ID 1–6`)** giữa khe ray.
- Chụp trên Dashboard (`http://rpi-harvester.local:5000/`) trong cả 2 trạng thái:
  - **Tĩnh** tại đúng tâm thẻ (`6–12 ảnh`, mỗi thẻ 1–2 ảnh).
  - **Động** đẩy trượt tay với vận tốc `150–250 mm/s` (`10–18 ảnh`, kiểm tra nhòe chuyển động & độ sáng đèn LED).

### 3.7. Phương án Thu thập 2 Đợt (Chụp ngay khi CHƯA có thẻ ArUco → Bổ sung sau khi in thẻ)
Vì **YOLO + OpenCV + Motion-Stereo** là trục định vị 3D chính (còn `ArUco 15×15 mm` là lớp phụ trợ kiểm chéo), bạn **không cần chờ in xong thẻ ArUco** mới bắt đầu chụp.

| Đợt | Điều kiện | Khối lượng chụp | Công việc gán nhãn & Train |
|---|---|---|---|
| **Đợt 1** *(làm ngay hôm nay — ~85% khối lượng)* | **Chưa cần thẻ ArUco thật** | • Trọn vẹn **`A1_tree_fruits`** (`150–300 ảnh`), **`A3_hard_negatives`** (`50–100 ảnh`: berry đỏ, tuyết, dây/nam châm, thùng màu), **`B_verify_3d_gt`** (`5–8 bộ` đo thước 3D), **`C_cam2_ov5647`** (`15–30 ảnh`).<br>• Với **`A2`**: cắt tạm vài **mảnh giấy trắng cứng `~18×18 mm` tô nét bút lông đen** luồn vào dây sát quả để giả lập che khuất cục bộ + chụp đủ 3 chế độ ánh sáng (thường / lóa bóng / tối nhẹ). | Gán nhãn & train ngay bản **YOLO v1 (`best_v1.pt`)** → xuất ONNX kiểm chứng 3D trên RPi 4B luôn (giữ nguyên toàn bộ ảnh Đợt 1!). |
| **Đợt 2** *(khi đã in & gắn thẻ `ArUco 14–16 mm` thật — chỉ ~5 phút)* | Đã có thẻ ArUco thật (`16 mm` phủ bì, ô đen `14–16 mm`) trên khớp nam châm | • Chụp bổ sung **`40–60 ảnh`** trái theo bộ treo cuối (thẻ ở trên khớp nam châm, nắp dưới nam châm + dây xanh `30–50 mm`, xoay `0–360°`) vào `A2_aruco_magnet_light/`.<br>• Chụp bổ sung **`15–25 ảnh`** trạng thái **đã giật trái, chỉ còn thẻ ArUco + nam châm trên cây** vào `A3_hard_negatives/`. | Gộp vào bộ ảnh Đợt 1 và **fine-tune `20–30` epoch từ `best_v1.pt`**, đồng thời đo tỷ lệ đọc `detect_aruco_in_fruit_roi()` thực tế ở `400–930 mm`. |

**Lệnh fine-tune nhanh Đợt 2 từ `best_v1.pt`:**
```bash
yolo detect train data=dataset_clean/dataset_yolo.yaml model=runs/detect/train_v1/weights/best.pt \
  imgsz=640 epochs=30 lr0=0.002 batch=16 flipud=0.0 close_mosaic=10
```

---

## Chương 4. Quy tắc Gán nhãn YOLO, Chia Train/Val & Checklist QA

### 4.1. Quy tắc vẽ Bounding Box (ĐÚNG vs SAI)
- **Công cụ gợi ý:** Roboflow / CVAT / LabelImg (xuất định dạng **YOLO v8 / Ultralytics `.txt`**).
- **Mapping Class ID khóa cứng (khớp `vision_config.py`):** **`0 = fruit`** (gộp 4 loại trái mẫu: bí ngô, hồng, xoài, ớt chuông vàng). Dùng sẵn **`dataset_clean/dataset_yolo.yaml`** đã lọc sạch & chia sẵn `images/train`, `images/val`, kèm sẵn file `.txt` rỗng cho toàn bộ ảnh `A3_hard_negatives`.

| NÊN LÀM (DO) | TUYỆT ĐỐI TRÁNH (DON'T) |
|---|---|
| Vẽ bbox **ôm sát phần thân quả** (sai số viền `<= 2 px`), gán lớp **`0: fruit`** | Kéo bbox trùm lên **dây treo, khớp nam châm hoặc thẻ ArUco** |
| **Gán nhãn cả quả bị che `10–40%`** (chỉ vẽ phần nhìn thấy) | Bỏ sót quả nhỏ ở tầng cao hoặc xa (`700–930 mm`) |
| Với quả hồng, lấy sát thân quả + đài lá dính sát trên đỉnh | Vẽ box lên **chùm quả cherry / berry đỏ trang trí** |
| Ảnh nhóm `A3_hard_negatives`: giữ file `.txt` **rỗng hoàn toàn (0 byte)** | Xóa ảnh `A3` khỏi tập train (sẽ làm mất tác dụng chống báo giả!) |

### 4.2. Quy tắc chia `Train / Val (80% / 20%)`
- **Chia theo phiên chụp (`session_id`) / góc cây / độ cao**, **KHÔNG chia ngẫu nhiên (random split)** các khung ảnh liên tiếp của cùng 1 đợt Auto-Burst (tránh *data leakage* làm mAP giả cao nhưng chạy thật sai). Script `scripts/clean_dataset_raw.py` đã tự chia sẵn vào `dataset_clean/images/train` và `dataset_clean/images/val`.
- **Kiểm tra tách biệt:** Toàn bộ thư mục `B_verify_3d_gt/` và `C_cam2_ov5647/` **TUYỆT ĐỐI nằm ngoài** `images/train` và `images/val`.

### 4.3. Checklist QA trước khi bấm Train
- [ ] Mọi ảnh trong `images/train` & `images/val` đúng chiều dọc `1080×1920` (không có ảnh bị xoay ngang `1920×1080` lẫn vào).
- [ ] Kiểm tra `dataset_clean/dataset_yolo.yaml` đúng **1 lớp `0: fruit`**.
- [ ] Tổng số lượng nhãn lớp `0: fruit` **`>= 500` instances**.
- [ ] `15–30%` tổng ảnh train là ảnh `A3_hard_negatives` với file `.txt` rỗng (`0 byte`).
- [ ] Mở ngẫu nhiên `20` ảnh đã vẽ bbox kiểm tra không trùm dây treo/thẻ ArUco và không dính chùm cherry/berry đỏ trang trí.

---

## Chương 5. Quy trình Train, Xuất ONNX FP32 & Triển khai lên RPi 4B

### 5.1. Cấu hình Train gợi ý (tối ưu trái nhỏ `30–40 mm` trên Colab / GPU)
```bash
yolo detect train data=dataset_clean/dataset_yolo.yaml model=yolo11n.pt \
  imgsz=640 epochs=120 batch=16 patience=30 \
  flipud=0.0 fliplr=0.5 degrees=10.0 scale=0.35 \
  hsv_h=0.015 hsv_s=0.5 hsv_v=0.4 close_mosaic=15
```
- **Lưu ý quan trọng:**
  - **`flipud=0.0`**: KHÔNG lật ngược trên–dưới (đài lá quả hồng & dây treo luôn nằm phía trên quả!).
  - **`close_mosaic=15`**: Tắt mosaic 15 epoch cuối để model học chuẩn kích thước & bối cảnh thật.
  - Mục tiêu đánh giá trên tập Val: **`mAP@0.5 >= 0.90`**, **`Precision >= 0.92`**, kiểm tra trực quan **0 báo giả** trên ảnh berry đỏ.

### 5.2. Xuất sang ONNX FP32 & Triển khai lên Raspberry Pi 4B
```powershell
# 1. Xuất .pt -> .onnx FP32 (opset=12, imgsz=640) và benchmark latency cục bộ
python vision_rpi/export_yolo_onnx.py --weights best.pt --out vision_rpi/models/fruit_yolo.onnx --imgsz 640 --opset 12

# 2. Chép model sang RPi 4B (thư mục models đã được .gitignore bảo vệ)
ssh rpi-harvester "mkdir -p /home/admin/robot_harvester/vision_rpi/models"
scp vision_rpi/models/fruit_yolo.onnx rpi-harvester:/home/admin/robot_harvester/vision_rpi/models/

# 3. Benchmark tốc độ suy luận thực tế trên RPi 4B (onnxruntime-1.32.0, 4 threads)
ssh rpi-harvester "/home/admin/robot_venv/bin/python /home/admin/robot_harvester/vision_rpi/export_yolo_onnx.py --benchmark-only --out /home/admin/robot_harvester/vision_rpi/models/fruit_yolo.onnx"
```
4. Mở **`http://rpi-harvester.local:5000/`**, kiểm tra/nhập đường dẫn `yolo_model_path = "/home/admin/robot_harvester/vision_rpi/models/fruit_yolo.onnx"` (cấu hình `portrait_rotation = "90_cw"`, `Z_cam = 425`), bấm **Lưu & Áp dụng**, rồi bấm **Quét Motion-Stereo 3 điểm** để xác nhận kết quả thực tế.

---

## Phụ lục A. Phiếu Checklist Thực địa & Bảng Ghi Tọa độ Đo Thước 3D

*(In trang này mang theo khi chụp dataset & kiểm chứng trên bàn ray)*

### A.1. Nhật ký thu thập nhanh
- **Ngày chụp:** `____ / ____ / 2026` · **Người chụp:** `________________` · **Camera:** `Logitech C930c (focus=30, 90_cw)`
- **Nhiệt độ màu / ánh sáng phòng:** `________________` · **Độ cao camera đo thật `Z_cam`:** `________ mm`
- [ ] `A1_tree_fruits`: `_______ / 300 ảnh`
- [ ] `A2_aruco_magnet_light`: `_______ / 120 ảnh` (đủ 3 chế độ đèn)
- [ ] `A3_hard_negatives`: `_______ / 100 ảnh` (0 trái thật trong khung)
- [ ] `B_verify_3d_gt`: `_______ / 8 bộ` (`-150 → 0 → +150 mm`)
- [ ] `C_cam2_ov5647`: `_______ / 30 ảnh` (trong khe ray `200 mm`, bật `20 LED 5V`)

### A.2. Bảng ghi Ground-Truth đo thước tay (`B_verify_3d_gt`)

| Bộ (`set_XX`) | Tầng cao | Loại trái / ID | `X_gt` (mm) | `Y_gt` (mm) | `Z_gt` (mm) | `P_est` (mm) | Sai số (mm) | Đạt (`< ±15`) |
|---|---|---|---:|---:|---:|---|---:|:---:|
| `set_01` | Thấp `~350` | | | | | | | `[ ]` |
| `set_02` | Giữa `~650` | | | | | | | `[ ]` |
| `set_03` | Cao `~1050` | | | | | | | `[ ]` |
| `set_04` | | | | | | | | `[ ]` |
| `set_05` | | | | | | | | `[ ]` |
| `set_06` | | | | | | | | `[ ]` |
| `set_07` | | | | | | | | `[ ]` |
| `set_08` | | | | | | | | `[ ]` |
