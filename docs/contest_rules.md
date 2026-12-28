# Thể lệ & Thông số Cuộc thi Chính thức (`contest_rules.md`)

- **Cuộc thi:** **Tiên phong Công nghệ năm 2026 – Robot Thu hoạch Thông minh** (*Creative Robot Contest – Smart Harvesting Robot Challenge*, học phần *Kỹ thuật Robot 1*).
- **Nguồn tài liệu:** Tổng hợp từ bản giới thiệu chính thức [Tiên phong Công nghệ năm 2026.pdf](../Tiên%20phong%20Công%20nghệ%20năm%202026.pdf) (Slide 1–15) và đối chiếu với [Rules_CREATIVE ROBOT CONTEST.pdf](../Rules_CREATIVE%20ROBOT%20CONTEST.pdf), file CAD [Sa_Ban_Sample.ipt](../Inventor/Sa_Ban_Sample.ipt).
- **Tài liệu liên kết:** [arena_specs.md](arena_specs.md) · [bom.md](bom.md) · [PROJECT_CONTEXT.md](../PROJECT_CONTEXT.md) · [AGENTS.md](../AGENTS.md)

---

## 1. Thông tin chung, Lịch trình & Đội hình

| Hạng mục | Thông tin chính thức (`Tiên phong Công nghệ năm 2026.pdf`) | Ghi chú |
|---|---|---|
| **Tên cuộc thi** | Tiên phong Công nghệ năm 2026 – Robot Thu hoạch Thông minh | *Creative Robot Contest – Smart Harvesting Robot Challenge* |
| **Đăng ký chính thức** | **26/11 – trước 10/12** *(đã xác nhận)* | Hoàn tất đăng ký & nộp kích thước phủ bì robot **trước 10/12** |
| **Thi đấu dự kiến** | **24/12** | Mốc hoàn thiện & kiểm thử toàn hệ thống |
| **Quy mô đội thi** | **Tối đa 06 sinh viên / đội** | Phù hợp với cơ cấu 6 thành viên hiện tại của đội |

---

## 2. Thông số Sa bàn & Đối tượng (Slide 5–6) và Đối chiếu tài liệu cũ

### 2.1. Thông số mới trích xuất từ bản vẽ Slide 5–6
- **Kích thước phủ bì vòng ray:** **`3980 × 1580 mm`** (2 đoạn ray thẳng **`2400 mm = 2 × 1200 mm`**, cung cua mép ngoài **`R790`** → `2400 + 2×790 = 3980 mm`).
- **Kết cấu đường ray (`Inventor/Sa_Ban_Sample.ipt`):**
  - **Mặt lăn (`Z = 0..60 mm`, KHÔNG có chân nâng ray):** Thép hộp **`60 × 60 mm`** đặt bệt trực tiếp trên sàn (`Z_rail_top = 60 mm`), khe lọt lòng giữa 2 ray **`200 mm`**, khoảng cách tim–tim **`260 mm`**, bề rộng lòng trong chữ O **`940 mm`**, `R_in_outer = 530 mm`, `R_in_inner = 470 mm`, `R_out_outer = 790 mm`, khe hở trên thanh giằng ngang `≥ 30 mm`. *(Khác minh họa khung 2 tầng trong Slide 6, sa bàn thực tế đã xác nhận không có chân nâng ray.)*
- **Bố trí cây thông & khoang ray (Slide 5):**
  - Đoạn thẳng chia làm **3 ô đặt 3 cây thông** (ô giữa lọt lòng **`690 mm`**, bước giữa các thanh giằng ngang **`750 mm`**).
  - Đường kính tán mỗi cây: **`Ø600 mm`** (bán kính tán `300 mm`), chiều cao **`H = 900 / 1200 mm`**.
  - Khoảng cách ngang từ tâm robot (giữa 2 ray) tới tâm cây = `630 mm`; tới mép ngoài tán cây = `330 mm`; tới tâm trái sát mép tán ≈ **`350–390 mm`**.
- **Trái cây & Tag nhận diện:**
  - Số lượng chính thức: **3 cây/sân × 5 trái/cây = 15 trái sân nhà** (màu đỏ/vàng), **treo ngẫu nhiên** trên cây `H = 900 / 1200 mm`.
  - *Theo PDF gốc:* trái **`Ø80 mm`**, mỗi trái treo kèm **`ArUco (15 × 15 mm)`**. **Cập nhật mẫu thực tế cuối (`28/12/2026`):** **4 loại trái bóng `30–40 mm`** (bí ngô, hồng, xoài, ớt chuông vàng) treo bằng **dây xanh `~30–50 mm`** dưới **khớp nam châm hình trụ** (**nắp trụ dưới đi chung với trái là nam châm**); thẻ nhựa trắng phủ bì **`16×16 mm` / ô đen ArUco `14×14 mm` (dao động `14–16 mm`, `DICT_4X4_100`, `ID 10–99`)** gắn **phía trên khớp nam châm nên ở lại trên cây sau khi hái**.
- **Thẻ định danh cây:** 6 thẻ **`ArUco (75 × 75 mm)`** chuẩn **`DICT_4X4_100` (`ID 1–6`, `T1..T6`)** dự kiến đặt giữa khe `200 mm` của 2 thanh ray — **`[CHƯA CHỐT VỊ TRÍ DÁN CỤ THỂ]`** (chỉ cung cấp thông tin định vị cây; cấu hình căn dừng chỉnh nóng trên `/api/camera/pose`).
- **Bố trí 2 sân đối kháng:** Hai sân đặt **kế bên nhau** *(không có đường ray nối giữa 2 sân)* → mỗi đội chạy độc lập trên vòng ray chữ O sân nhà.
- **Giỏ / Thùng tiếp nhận trái tại điểm xuất phát:**
  - Kết cấu: **`Thùng đỏ / xanh (600 × 400 mm) + ống trụ Ø250 mm`** canh giữa chiều dài ray; **chiều cao miệng ống tạm chốt theo `Inventor/Sa_Ban_Sample.ipt` là `Z = 400 mm` từ mặt sàn (`340 mm` trên đỉnh ray `Z = 60 mm`)**.
  - Khoảng cách ngang: Mép gần của thùng cách mép ngoài ray ngoài **`300 mm`** → mép gần ống trụ `Ø250` cách mép ngoài ray ngoài **`375 mm`** (cách tâm xe **`535 mm`**), tâm ống trụ `Ø250` cách mép ngoài ray ngoài **`500 mm`** (cách tâm xe **`660 mm`**).

### 2.2. Bảng đối chiếu điểm mới & mâu thuẫn với tài liệu cũ

| Hạng mục | Tài liệu cũ (`Rules` + bản CAD sơ khai) | Trạng thái chốt hiện tại (`Slide 5–6` + `Sa_Ban_Sample.ipt` + Xác nhận đội) | Đánh giá & Hướng xử lý |
|---|---|---|---|
| **Chiều dài phủ bì & đoạn thẳng ray** | `3850 × 1580 mm` (`L_straight = 2270 mm`, `C_mid ≈ 8,50 m`) | **`3980 × 1580 mm`** (`L_straight = 2400 mm`, `C_mid ≈ 8,76 m`) | File `Inventor/Sa_Ban_Sample.ipt` hiện đã khớp `3980 × 1580 mm`; vẫn tham số hóa quãng đường trong firmware/vision |
| **Tiết diện ray, khe `200`, `R790`, vi sai cua** | `60×60 mm`, khe `200 mm`, `R_c_in = 500`, `R_c_out = 760`, tỷ số `1,520` | **Giữ nguyên** (`60×60`, khe `200`, `R530`, `R790`, tim–tim `260`) | Hệ bánh gờ nông `D60 + O-ring` và tỷ số vi sai `1,520` giữ nguyên |
| **Chân đỡ đường ray** | Đặt bệt sàn gạch | **ĐÃ XÁC NHẬN: Không có chân nâng ray**, ray `60×60` đặt trực tiếp trên sàn (`Z_rail_top = 60 mm`) | Khớp `Inventor/Sa_Ban_Sample.ipt`; bỏ bước quy đổi chiều cao chân nâng ray |
| **Số lượng cây & chiều cao cây** | **4 cây** cao **~1 m** (`20 trái`/sân nhà) | **Đã chốt: 3 cây thông** `Ø600`, **`H = 900 / 1200 mm`**, **trái treo ngẫu nhiên** (**15 trái**/sân nhà) | Bỏ phương án 4 cây; thị giác & IK tham số hóa cho cả 2 cỡ cây `900/1200 mm` |
| **Đường kính trái & Tag** | Giả định `D = 50–70 mm`, không đề cập Tag | *PDF:* **`Ø80 mm` + `ArUco 15×15 mm`**. **Thực tế cuối `28/12/2026`:** **trái bóng `30–40 mm`**, nắp trụ dưới **là nam châm** + dây xanh `30–50 mm`, thẻ trắng **`16 mm` / ô đen `14 mm` (`14–16 mm`, `ID 10–99`)** nằm trên khớp nam châm (**ở lại trên cây**) | **YOLO + Motion-Stereo là trục định vị 3D chính**; fallback `ARUCO_TO_FRUIT_OFFSET_ROBOT_MM = (0, 0, -55) mm`; kiểm tra dính chùm nam châm trong thùng |
| **Vai trò & vị trí thẻ định danh cây** | Giả định dưới gốc cây | **6 thẻ `ArUco 75×75 mm` (`DICT_4X4_100`, `ID 1–6`, `T1..T6`)** — **chưa chốt vị trí dán cụ thể** | `Camera RPi V1.3 (OV5647)` thuần `cv2.aruco`, tham số căn dừng `tree_tag_to_stop1_mm` / `tree_stop_final_offset_mm` / `tree_marker_to_index` chỉnh động qua `/api/camera/pose` |
| **Bố trí 2 sân thi đấu** | Để mở khả năng kết nối sang sân đối phương | **Hai sân đặt kế bên nhau, không nối ray** | Tập trung 100% sân nhà (**tối đa 15 trái**), đặt Soft Limit không vươn chạm sân bạn |
| **Giỏ nhận trái tại điểm xuất phát** | Chưa có kích thước, giả định đặt sát mép ngoài ray | **Thùng `600×400` + ống trụ `Ø250`** (tạm lấy miệng **`Z = 400 mm`** theo `Sa_Ban_Sample.ipt`), mép thùng cách ray **`300 mm`** | Tâm ống cách tâm xe `660 mm`, cấm phóng trái; tay MK2 v2 gắp từng trái từ `Storage_Bin_3Lane` thả vào miệng ống `Ø250 mm` (`Z = 400 mm`) |

---

## 3. Yêu cầu Kỹ thuật Bắt buộc đối với Robot

| Phân hệ | Yêu cầu từ Thể lệ (Slide 7–10 & `Rules`) | Áp dụng cho hệ thống Robot Harvester |
|---|---|---|
| **Robot di động** | Di chuyển trên ray chữ O (đội tự chọn hướng); khởi động, dừng, đổi hướng và dừng ổn định khi thao tác; kích thước **đăng ký trước**; khối lượng **phù hợp khả năng chịu tải của đường ray** | Chạy 1 chiều cùng chiều kim đồng hồ; `4×` bánh xe tự vẽ CAD & in 3D PETG v2 (`D60mm`, vành gờ `D_flange = 100 mm`, dày dọc trục `7,0 mm`, sâu hướng kính `20 mm`, rộng `74 mm`, `F_out = 186,0 mm`; *sẽ rà lại biên ôm cua khi thu nhỏ Inventor*) lồng `8×` vòng O-ring NBR (kèm đối trọng thép đáy khung); ray đặt trực tiếp trên sàn (`Z = 0..60 mm`, không có chân nâng) |
| **Cánh tay & Cơ cấu thu hoạch** | Bắt buộc có cánh tay hoặc cơ cấu thao tác (kẹp, móc/kéo, đẩy kết hợp hứng hoặc hút nếu an toàn); không bắt buộc tay công nghiệp nhiều DoF (`2–4 DoF` là phù hợp), thể hiện kiến thức *Robotics 1* (động học, truyền động, không gian làm việc, điều khiển) | EEZYbotARM MK2 (`3 DoF` + servo kẹp `MG996R` = 4 cơ cấu chấp hành), có tháo móc an toàn trục Z `+2,5 cm` và kiểm soát Soft Limit |
| **Thị giác máy & AI** | Nhận dạng trái bằng **thị giác máy hoặc AI** là **bắt buộc** (màu sắc, hình dạng, ngưỡng màu, ROI, OpenCV, YOLO, CNN... không bắt buộc học sâu); nhận biết vị trí cây bằng **mã định danh** hoặc cơ chế định vị được BTC chấp thuận | Kết hợp `Camera RPi V1.3 (OV5647 5MP, CSI)` thuần `cv2.aruco` (đọc `ArUco 75×75 mm` `ID 1–6` trong khe `200 mm`) + `Logitech C930e/C930c` (chụp tĩnh `1920×1080` quét `ArUco 15×15 mm` `ID 10–99` `solvePnP`; tùy chọn dự phòng `--enable-fruit` CIE Lab / YOLOv8n) |
| **Thùng chứa & Giao trái** | Bắt buộc có thùng chứa tích hợp giữ trái ổn định, hạn chế rơi khi chạy/cua; đủ dung tích và cho phép giao trái vào giỏ tại điểm xuất phát theo quy trình đã đăng ký | Thùng 3 làn `Storage_Bin_3Lane` chứa **15–20 trái `Ø80 mm`** (không cửa xả); khi về đích cánh tay MK2 gắp từng trái từ thùng thả vào miệng ống `Ø250 mm` |

---

## 4. Chu trình Thi đấu, Thời gian & Điều kiện Trái Hợp lệ

### 4.1. Một chu trình thu hoạch hoàn chỉnh (6 bước)
1. **Xuất phát** tại vị trí quy định (điểm xuất phát có giỏ/ống `Ø250` bên ngoài ray).
2. **Di chuyển trên ray**, đọc mã ArUco cây (`75×75 mm`, `ID 1–6`) xác định ID cây và phía tiếp cận.
3. **Nhận dạng trái** bằng thị giác máy / AI và xác định tọa độ mục tiêu.
4. **Tiếp cận và thu hoạch** bằng cánh tay và cơ cấu kẹp/móc/đẩy.
5. **Đưa trái vào thùng chứa** gắn trên robot, giữ ổn định khi di chuyển.
6. **Quay về điểm xuất phát**, chuyển trái từ robot vào **giỏ / ống trụ `Ø250` quy định**.

### 4.2. Khung thời gian một lượt thi đấu (2 đội thi đồng thời)

| Giai đoạn | Thời lượng đề xuất | Ghi chú vận hành |
|---|---:|---|
| Kiểm tra kỹ thuật & bố trí robot | **3 phút** | Trọng tài kiểm tra robot, pin, dây, nút E-Stop; BTC bố trí trái ngẫu nhiên |
| **Thời gian thi đấu chính thức** | **5 phút (300 giây)** | `MATCH_TIMER_CUTOFF` ở **230s (3 phút 50 giây)** để kịp về đích và cho cánh tay gắp từng trái thả vào ống `Ø250 mm` |
| Xử lý sự cố (nếu có) | **Tối đa 1 phút** | Chỉ thực hiện khi có quyết định dừng của trọng tài |
| Thu hồi robot, kiểm đếm & chuẩn bị lượt sau | **2–3 phút** | Trọng tài xác nhận xuất xứ từng trái trong giỏ và lập biên bản |

> **Chu trình cuối trận:** Chu trình đã bắt đầu trước hiệu lệnh kết thúc thực hiện theo quy định công bố trước trận.

### 4.3. Điều kiện để một trái được tính điểm (Đủ cả 5 điều kiện)
1. Trái **đã rời khỏi vị trí gắn trên cây**.
2. Trái **được giữ trong thùng chứa** hoặc cơ cấu vận chuyển của robot.
3. Trái **được giao vào giỏ tại điểm xuất phát** đúng quy định.
4. Trái **không bị hư hỏng** do hành vi vi phạm luật thi đấu.
5. Trái **được trọng tài xác nhận khu vực xuất xứ** (tính theo khu vực gắn ban đầu).

> **Lưu ý quan trọng:** Trái rơi trên mặt sa bàn, rơi dọc đường ray hoặc còn nằm trên thùng robot chưa giao vào giỏ khi kết thúc = **0 điểm**.

---

## 5. Cách Tính điểm & Xác định Đội thắng

### 5.1. Công thức và Thang điểm
$$S = 10 \times N_{\text{nhà}} + 15 \times N_{\text{đối\_phương}} + B$$

| Hạng mục thành tích | Điểm | Ghi chú áp dụng |
|---|---:|---|
| Mỗi trái hợp lệ giao từ **khu vực của đội** ($N_{\text{nhà}}$) | **10 điểm/trái** | **Tối đa 15 trái (`150đ`)** trên 3 cây sân nhà (tổng tối đa **`175đ`** gồm `25đ` thưởng) |
| Mỗi trái hợp lệ giao từ **khu vực đối phương** ($N_{\text{đối\_phương}}$) | **15 điểm/trái** | Không áp dụng do **2 sân đặt kế bên nhau, không nối ray** |
| Hoàn thành chu trình và trở về đúng quy định | **+10 điểm** | Thưởng 1 lần/lượt |
| Vận hành hoàn toàn tự động, không can thiệp thủ công | **+10 điểm** | Thưởng 1 lần/lượt sau khi trọng tài xác nhận |
| Nhận dạng và định vị mục tiêu hoạt động thực tế | **+5 điểm** | Thưởng 1 lần/lượt sau khi trọng tài xác nhận |
| Trái rơi ngoài thùng và không được giao | **0 điểm** | Không tính điểm cho trái rơi |

- Điểm thưởng $B$ tối đa là **25 điểm** (`10 + 10 + 5`), không cộng trùng cho cùng một thành tích.

### 5.2. Thứ tự phân định đội thắng (Tie-breaker 5 bậc)
1. **Tổng điểm $S$ cao hơn**.
2. Nếu bằng điểm: **nhiều trái hợp lệ đã giao hơn**.
3. Nếu vẫn bằng: **nhiều trái hợp lệ từ khu vực đối phương hơn**.
4. Nếu vẫn bằng: **thời gian hoàn thành chu trình giao trái cuối cùng nhanh hơn**.
5. Nếu chưa phân định: **thi phụ** với bố trí trái mới.

- **Nguyên tắc chống tranh chấp:** Xuất xứ trái tính theo khu vực gắn ban đầu; mỗi trái chỉ tính cho **1 đội và 1 lần**; **cấm lấy trái từ giỏ đối phương**.

---

## 6. Quy định An toàn & Hành vi Không được phép (Slide 14)

### 6.1. Yêu cầu bắt buộc phải bảo đảm
- **Pin DC an toàn**; toàn bộ dây điện, khớp nối và bộ phận chuyển động phải được **cố định chắc chắn**.
- Phải có **nút dừng khẩn cấp (E-Stop)** hoặc phương án ngắt nguồn **dễ tiếp cận**.
- Cánh tay hoạt động **trong vùng an toàn**, tránh va chạm với người vận hành, sa bàn hoặc robot đối phương.

### 6.2. Các hành vi KHÔNG được phép
- **CẤM** sử dụng **lưỡi cắt sắc**, **cơ cấu phóng trái**, vật liệu dễ cháy hoặc cơ cấu gây nguy hiểm.
- **CẤM** chạm vào robot khi đang thi, trừ khi trọng tài yêu cầu dừng để xử lý sự cố.
- **CẤM** cản trở, phá hoại hoặc gây nhiễu **camera, mã ArUco/định danh, cảm biến và hệ thống điều khiển** của đối thủ (thể lệ gốc **không cấm Wi-Fi**, nhưng để bảo toàn `+10đ` tự động hóa và đúng luật chống can thiệp thủ công, Wi-Fi chỉ dùng ở chế độ **giám sát thụ động Read-Only** — xem live 2 camera & telemetry, tuyệt đối không gửi lệnh điều khiển từ xa trong khi thi).
- **CẤM** làm rơi, phá hoặc di chuyển trái nhằm ngăn đối thủ thu hoạch.
- Trọng tài có quyền **dừng lượt thi ngay lập tức** khi có nguy hiểm hoặc khi robot làm thay đổi vị trí cây, mã ArUco, thiết bị sa bàn.

---

## 7. Trạng thái Thông số Sa bàn & Các Hạng mục Còn Mở Trước Khi Xuất STL Cuối

- **Đã chốt / tạm chốt:**
  - **3 cây thông/sân** (`Ø600 mm`, có khả năng có cả cây `H = 900 mm` và `1200 mm`, **15 trái `Ø80 mm` treo ngẫu nhiên**), **2 sân đặt kế bên nhau (không nối ray)**, **hạn đăng ký trước `10/12`**.
  - **Không có chân nâng ray** (`Z_rail_top = 60 mm` đặt trực tiếp trên sàn); **miệng ống trụ `Ø250 mm`** tạm lấy theo `Inventor/Sa_Ban_Sample.ipt` là **`Z = 400 mm` từ mặt sàn (`340 mm` trên đỉnh ray)**.
  - **Đã chốt chuẩn mã `ArUco DICT_4X4_100` & mẫu trái cuối `28/12/2026`:** cây **`75×75 mm` (`ID 1–6`, `T1..T6`)** (**chưa chốt vị trí dán cụ thể** từ BTC); trái mẫu bóng **`30–40 mm`** (PDF gốc `Ø80 mm`), **nắp trụ dưới đi chung với trái là nam châm** + dây xanh `30–50 mm`, thẻ nhựa trắng phủ bì **`16×16 mm` / ô đen ArUco `14×14 mm` (dao động `14–16 mm`, `ID 10–99`)** nằm trên khớp nam châm (**ở lại trên cây sau khi hái**).
- **Còn mở cần chốt thêm:**
  1. **Vị trí dán cụ thể mã `ArUco 75×75 mm` cây (`ID 1–6`):** Ngay khi BTC công bố, nhập `tree_tag_to_stop1_mm`, `tree_stop_final_offset_mm`, `tree_marker_to_index` trên Dashboard `/api/camera/pose` và chỉnh góc gá `Cam 2 OV5647`.
  2. **Thùng chứa `Storage_Bin_3Lane` chống dính chùm nam châm & kiểm thử kéo tách dây xanh:** Test thả nhiều trái có nắp nam châm + dây xanh `30–50 mm` trên dốc `14°` và kiểm thử hành trình kéo xiên `(-ΔR, -ΔZ)` trừ độ chùng dây.
  3. **Hiệu chỉnh tinh `ARUCO_TO_FRUIT_OFFSET` / kích thước thực từng đợt in mã (`14–16 mm`):** Đã tạm chốt mặc định `marker_size_mm = 14.0`, `ARUCO_TO_FRUIT_OFFSET_ROBOT_MM = (0, 0, -55) mm`; cập nhật tiếp sau đợt thu nhỏ CAD Inventor (`merging.iam`, *chưa chỉnh sửa CAD*; trục bánh trước `Ø8×345 mm` đã chốt bằng `4× long đền nhỏ M8` + `2× IC37256`).
