# Thông số Sa bàn Thực tế & Thiết kế Cơ khí Chuẩn (`arena_specs.md`)

- **Nguồn dữ liệu:** Đối chiếu giữa bản vẽ kỹ thuật chính thức trong [Tiên phong Công nghệ năm 2026.pdf](../Tiên%20phong%20Công%20nghệ%20năm%202026.pdf) (Slide 5–6), file CAD mẫu [Sa_Ban_Sample.ipt](../Inventor/Sa_Ban_Sample.ipt) và thể lệ chính thức [contest_rules.md](contest_rules.md).
- **Đơn vị chuẩn:** Chiều dài tính bằng `mm` (hoặc `cm` / `m` có ghi rõ), góc tính bằng `độ` (`°`).
- **Tài liệu liên kết:** [contest_rules.md](contest_rules.md) · [bom.md](bom.md) · [bom.csv](bom.csv) · [PROJECT_CONTEXT.md](../PROJECT_CONTEXT.md) · [AGENTS.md](../AGENTS.md)

---

## 1. Thông số hình học đường ray chữ O (Đã cập nhật theo Slide 5–6 & Đối chiếu CAD)

| Thông số | Ký hiệu | Giá trị chuẩn mới | Đối chiếu & Ghi chú kỹ thuật (`Slide 5–6` vs `Sa_Ban_Sample.ipt`) |
|---|---|---:|---|
| Kích thước phủ bì vòng ray (Dài × Rộng) | $L_{\text{total}} \times W_{\text{total}}$ | **3980 × 1580 mm** | Slide 5 & bản hiện tại [Sa_Ban_Sample.ipt](../Inventor/Sa_Ban_Sample.ipt): $2400 + 2 \times 790 = 3980\text{ mm}$ *(bản CAD sơ khai cũ là `3850 × 1580 mm`)* |
| Chiều dài đoạn ray thẳng | $L_{\text{straight}}$ | **2400 mm (`2 × 1200 mm`)** | Tăng `+130 mm` so với `2270 mm` ở bản sơ khai cũ; file `Inventor/Sa_Ban_Sample.ipt` hiện tại đã cập nhật đúng `2400 mm` — **vẫn tham số hóa trong config** |
| Tiết diện thép hộp ray (mặt lăn) | $b_{\text{rail}} \times h_{\text{rail}}$ | **60 × 60 mm** | Khớp 100% giữa Slide 5 và CAD mẫu `Sa_Ban_Sample.ipt` (đặt bệt sàn, không có chân nâng) |
| Khoảng cách lọt lòng giữa 2 thanh ray | $G_{\text{clear}}$ | **200 mm** | Khớp 100% giữa Slide 5 và CAD mẫu `Sa_Ban_Sample.ipt` |
| Khoảng cách tim–tim giữa 2 thanh ray (Track Gauge) | $G_{\text{center}}$ | **260 mm** | $G_{\text{center}} = G_{\text{clear}} + b_{\text{rail}} = 200 + 60 = 260\text{ mm}$ |
| Bề rộng lòng trong chữ O (giữa 2 mép trong ray trong) | $W_{\text{inner}}$ | **940 mm** | Khớp $2 \times R_{\text{in,inner}} = 2 \times 470 = 940\text{ mm}$ |
| Phân ô khoang cây trên đoạn thẳng | — | **3 ô (`690 mm` / bước `750 mm`)** | 4 thanh giằng ngang chia đoạn thẳng thành 3 khoang đặt 3 cây thông |
| Bán kính mép trong cùng ray trong | $R_{\text{in,inner}}$ | **470 mm** | Bán kính cong nhỏ nhất ở khúc cua chữ O (`530 - 60 = 470 mm`) |
| Bán kính tim ray trong | $R_{c,\text{in}}$ | **500 mm** | $470 + 60/2 = 500\text{ mm}$ |
| Bán kính mép ngoài ray trong | $R_{\text{in,outer}}$ | **530 mm** | Ghi trực tiếp `R530` trên Slide 5 |
| Bán kính mép trong ray ngoài | $R_{\text{out,inner}}$ | **730 mm** | $530 + 200 = 730\text{ mm}$ |
| Bán kính tim ray ngoài | $R_{c,\text{out}}$ | **760 mm** | $730 + 60/2 = 760\text{ mm}$ |
| Bán kính mép ngoài cùng ray ngoài | $R_{\text{out,outer}}$ | **790 mm** | Ghi trực tiếp `R790` trên Slide 5–6 ($d_0/2 = 1580/2$) |
| Bán kính quỹ đạo tâm robot | $R_{\text{mid}}$ | **630 mm** | $(R_{c,\text{in}} + R_{c,\text{out}}) / 2 = (500 + 760)/2 = 630\text{ mm}$ |
| Chu vi 1 vòng quỹ đạo tâm robot | $C_{\text{mid}}$ | **~8.758 mm (~8,76 m)** | $C_{\text{mid}} = 2 \times 2400 + 2\pi \times 630 \approx 8758{,}4\text{ mm}$ *(CAD cũ `~8,50 m`)* |
| **Tỷ số vận tốc vi sai cua 180°** | $v_{\text{ngoài}} / v_{\text{trong}}$ | **1,520** | $R_{c,\text{out}} / R_{c,\text{in}} = 760 / 500 = 1{,}520$ *(giữ nguyên; khai báo dạng hằng số cấu hình để tinh chỉnh thực địa)* |
| **Kết cấu đặt ray & chân nâng (ĐÃ XÁC NHẬN)** | $Z_{\text{rail\_top}}$ | **Đặt bệt sàn (`Z = 0..60 mm`), KHÔNG có chân nâng ray** | **Đội đã xác nhận:** sa bàn thực tế **không có chân nâng ray** (`Z_rail_top = 60 mm` từ mặt sàn, khớp hoàn toàn với `Inventor/Sa_Ban_Sample.ipt`: ray `60×60` đặt trực tiếp trên sàn, 3 cây tại `Y = -735 / 0 / +735 mm` cao `900 / 1200 / 900 mm`) |
| **Khe hở phía trên thanh giằng ngang nối 2 ray** | $h_{\text{brace}}$ | **30 mm** *(đo theo CAD mẫu)* | Theo `Inventor/Sa_Ban_Sample.ipt` là `30 mm` từ đỉnh ray xuống mặt trên giằng |

> **Kiểm chứng hiện trường bắt buộc trước khi xuất STL cuối:** Dùng thước cặp và thước dây đo lại bề rộng thép hộp thực tế (`60×60 mm`), khe `200 mm`, chiều dài đoạn thẳng (`2400 mm`) và vị trí thực tế của giằng ngang (`h_brace ≥ 30 mm`). *(Không còn hạng mục đo chân nâng ray.)*

---

## 1A. Thông số Cây, Trái, Thẻ ArUco Cây & Giỏ đựng trái (Đã cập nhật theo Slide 5 & Xác nhận đội thi)

| Hạng mục | Giá trị chính thức | Suy diễn hình học phục vụ Robotics 1 |
|---|---|---|
| **Số lượng, loại cây & bố trí 2 sân** | **ĐÃ CHỐT: 3 cây thông/sân** (`Ø600 mm`, `H = 900 / 1200 mm`); **2 sân đặt kế bên nhau, không nối ray** | Tổng **15 trái sân nhà**; giữ Soft Limit không cho tay vươn chạm khu vực sân bạn |
| **Khoảng cách ngang tới cây (tính từ tâm xe)** | Tâm xe → tâm cây = **`630 mm`**; tới mép tán = **`330 mm`** | Khoảng cách ngang từ tâm xe tới **tâm trái** gần mép tán ≈ **`350–390 mm`** |
| **Trái cây & Tag nhận diện** | *PDF gốc:* 5 trái/cây (đỏ/vàng), `Ø80 mm`, `ArUco 15×15 mm`. **Mẫu thực tế cuối (`28/12/2026`):** **trái bóng `30–40 mm`** (bí ngô, hồng, xoài, ớt chuông vàng), treo dây xanh **`30–50 mm`** dưới **khớp nam châm hình trụ** (**nắp trụ dưới đi chung với trái là nam châm**); thẻ nhựa trắng phủ bì **`16×16 mm` / ô đen `ArUco 14×14 mm` (dao động `14–16 mm`, `DICT_4X4_100`, `ID 10–99`)** nằm **phía trên khớp nam châm (ở lại trên cây sau khi hái)** | Ngàm kẹp Clamshell mở hẹp `60°` (`65–75 mm`) lót mút EVA bám bề mặt bóng; **YOLO + Motion-Stereo là trục định vị 3D chính** (thẻ ở lại trên cây nên tuyệt đối không hái mù chỉ theo ArUco; fallback offset `Z = -55 mm`) |
| **Vị trí & vai trò thẻ ArUco cây** | **6 thẻ `ArUco 75 × 75 mm` (`DICT_4X4_100`, `ID 1–6`, `T1..T6`)** dự kiến giữa khe `200 mm` — **`[CHƯA CHỐT VỊ TRÍ DÁN CỤ THỂ]`** | `Camera RPi V1.3 (OV5647 5MP, CSI)` thuần `cv2.aruco` (gá nên chỉnh góc linh hoạt), cấu hình động `tree_tag_to_stop1_mm`, `tree_stop_final_offset_mm`, `tree_marker_to_index` (`1..6`) qua Dashboard `/api/camera/pose` |
| **Giỏ đựng trái (tại điểm xuất phát)** | **`Thùng đỏ/xanh (600 × 400 mm) + ống trụ Ø250 mm`** canh giữa ray; mép gần thùng cách mép ngoài ray ngoài **`300 mm`**; **cao độ miệng ống tạm lấy theo `Inventor/Sa_Ban_Sample.ipt` = `Z = 400 mm` từ mặt sàn** (`340 mm` trên đỉnh ray) | Mép gần ống `Ø250` cách mép ngoài ray **`375 mm`** (**cách tâm xe `535 mm`**); tâm ống `Ø250` cách mép ngoài ray **`500 mm`** (**cách tâm xe `660 mm`**); cánh tay MK2 v2 gắp từng trái từ `Storage_Bin_3Lane` thả trực tiếp vào miệng ống trụ `Ø250 mm` (`Z = 400 mm`) |

---

## 2. Trạng thái các thông số sa bàn (`[TẠM CHỐT THEO INVENTOR]` & `[CHƯA CHỐT]`)

| Hạng mục thông số | Trạng thái | Giá trị / Giả định đang áp dụng | Ghi chú cơ khí, thị giác & BOM |
|---|---|---|---|
| **Cao độ Z mặt ray & miệng ống trụ `Ø250 mm`** | `[ĐÃ XÁC NHẬN / TẠM CHỐT THEO INVENTOR]` | **Không có chân nâng ray** (ray đặt bệt sàn `Z_rail_top = 60 mm`); miệng ống `Ø250` tạm chốt theo `Inventor/Sa_Ban_Sample.ipt`: **`Z = 400 mm` từ mặt sàn (`340 mm` trên đỉnh ray)** | Giữ mục in 3D `2.05` ở trạng thái tạm tính; thùng chứa v2 (`Storage_Bin_3Lane.ipt`, `300×167×250 mm`, 3 làn dốc `14°`, không cửa xả) phối hợp tay MK2 v2 (`L1=310, L2=345, L_grip=105`) gập sâu `θ2 = -112°` gắp từng trái giao trực tiếp vào ống `Ø250 mm` |
| **Cao độ treo trái (`H = 900/1200 mm`), cụm thẻ `ArUco 14–16 mm` & nắp nam châm** | `[ĐÃ CHỐT MẪU CUỐI 28/12/2026]` | Trái mẫu bóng **`30–40 mm`** (PDF gốc `Ø80 mm`), dây xanh `30–50 mm`, **nắp trụ dưới đi chung với trái là nam châm**, thẻ trắng phủ bì **`16×16 mm` / ô đen `14×14 mm` (dao động `14–16 mm`)** nằm trên khớp nam châm ở lại trên cây; fallback **`ARUCO_TO_FRUIT_OFFSET_ROBOT_MM = (0, 0, -55) mm`** | Kiểm thử thực địa hành trình kéo xiên `(-ΔR, -ΔZ)` trừ độ chùng dây xanh/võng cành và **nguy cơ dính chùm nam châm trong thùng 3 làn `Storage_Bin_3Lane`** |
| **Họ mã `ArUco` & vị trí dán thẻ cây** | `[ĐÃ CHỐT HỌ MÃ / CHƯA CHỐT VỊ TRÍ DÁN THẺ CÂY]` | **`DICT_4X4_100`**: cây **`75×75 mm` (`ID 1–6`, `T1..T6`)** (**chưa chốt vị trí dán cụ thể** từ BTC); trái **`14×14 mm` (`14–16 mm`, viền trắng `16 mm`, `ID 10–99`)** | `Camera RPi V1.3 (OV5647 5MP, CSI)` + 20 LED đọc thuần `cv2.aruco` (gá chỉnh góc linh hoạt); tham số căn dừng cây chỉnh nóng trên `/api/camera/pose` |

---

## 3. Phân tích cơ khí, bám ray & động học (`robotics-architect`)

### 3.1. Chốt cứng Hệ bánh xe & Dẫn hướng ray (Mục `2.06` & `2.07`)
- **Điều kiện quyết định:** Khe hở phía trên thanh giằng ngang đo được từ `Sa_Ban_Sample.ipt` là **`h_brace = 30 mm`** (ray thép hộp `60 × 60 mm` đặt bệt trực tiếp trên sàn `Z = 0..60 mm`, không có chân nâng ray), đảm bảo khoảng thoáng cho gờ bánh (`F_out = 186,0 mm` trên bản CAD v2). Do đó giữ nguyên **CHỐT CỨNG kiểu dáng bánh xe gờ trong** (loại bỏ phương án bánh phẳng + 4 con lăn `608ZZ` tỳ mặt ngoài ray).
- **Thông số bánh xe chốt — Tự vẽ CAD Inventor v2 & In 3D PETG (`2.05` + `2.06`):**
  - `4× Bánh xe` **tự vẽ CAD & in 3D thuần PETG** (`BackWheel.ipt` / `FrontWheel.ipt` đã cập nhật qua `inv_update_wheels_f186.py`: infill `50–60%` gyroid/grid, `4–5 perimeters`, hốc trục lục giác khớp nối đồng `6 mm` ở 2 bánh sau và ổ ép bạc đạn `608ZZ` ở 2 bánh trước).
  - Đường kính mặt lăn tiêu chuẩn: **`D = 60,0 mm`** (tổng bề rộng bánh `74,0 mm` giữ nguyên để khớp trục/ốc `M4×65`, có 2 rãnh O-ring/bánh trên mặt lăn).
  - Đường kính vành gờ trong (`D_flange`): **`100,0 mm`**, gờ dày **`7,0 mm`** (`FLANGE_OUTER_Z_OFFSET_MM = 67,0 mm`).
  - Bọc **vòng O-ring cao su NBR** (`ID 55,0 × CS 3,5 mm`, `OD 62,0 mm` tại [O_Ring_NBR_55x3.5.ipt](../Inventor/O_Ring_NBR_55x3.5.ipt)) vào rãnh mặt lăn (`BOM 2.06` đã chốt đủ `8× O-ring NBR`, gá 2 rãnh/bánh) để tăng ma sát bám trên ray thép sơn, đồng thời giữ bề mặt gờ PETG trơn để giảm ma sát cọ thành khi ôm cua 180°. **Tăng đối trọng thép ở đáy khung (`2.08`)** để bù trọng lượng do bánh in 3D PETG nhẹ hơn bánh kim loại.
  - **Khoảng cách phủ bì hai mặt gờ trong (`F_out`):** Đã chốt và cập nhật trực tiếp trong CAD v2 ở **`186,0 mm`** bên trong khe lọt lòng `200 mm` → tổng khe rơ ngang **`14,0 mm`** (`7,0 mm` mỗi bên) giúp bù góc vào cua `α_in` và dung sai hàn của đường ray thép.
  - **Thông số bánh xe, trục trước & gá motor đã đồng bộ CAD v2:**
    - `BackWheel.ipt` / `FrontWheel.ipt` giữ chiều dài **`74,0 mm`** (phủ bì 2 bánh **`320,0 mm`**, `F_out = 186,0 mm`, `Z_axle = 91,0 mm`).
    - Ốc **`M4×65`** (`Screw_M4x65.ipt`) tạm thời **giữ nguyên** khớp theo chiều dài bánh xe `74 mm`.
    - Trục thép **`Ø8`** (`Front_Axle_Shaft_8mm.ipt`, `Ø8.0 × 345.0 mm`, `X = -172,5 .. +172,5 mm`) cố định 2 bánh trước **ĐÃ CHỐT**:
      - **Đệm trong chống chạm Base:** Lắp **`4×` long đền phẳng nhỏ inox M8** (`Washer_M8_14x1.5.ipt`: `ID 8,4 × OD 14,0 × 1,5 mm`, bắt buộc `OD ≤ 16 mm < 18,9 mm` để chỉ tỳ vào ca trong `Ø12,1 mm` của `608ZZ`, không cạ ca ngoài hay mặt nhựa bánh), chồng **`2× = 3,0 mm`/bên** lấp khít khe hở `3,0 mm` giữa vách hốc bánh Base (`|X| = 83,0 mm`) và ca trong `608ZZ` (`|X| = 86,0 mm`).
      - **Chặn ngoài chống tuột:** Lắp **`2×` Vòng khóa trục vít me 8mm** (`Shaft_Collar_8mm.ipt`, mã Thegioiic `IC37256`, `ID 8,0 × OD 14,0 × 7,0 mm`, vít lục giác chìm `M4`) tại `|X| = 160,2..167,2 mm` (chừa khe rơ quay `0,2 mm` sát mặt ngoài bánh `|X| = 160,0 mm`; đầu trục còn dư `5,3 mm`/đầu ngậm trọn vít M4). Khuyến nghị nhỏ keo khóa ren **Loctite xanh** hoặc mài phẳng nhẹ điểm tỳ vít M4 trên trục `Ø8` để chống lỏng khi rung.
    - **`2× Gá kim loại động cơ 37mm`** (`JGB37_520_Mount.ipt`, mẫu HShop.vn thép 3 mm) **đã có sẵn (`0 VNĐ`)**, không cần bổ sung mua mới vào BOM.
- **Chốt phụ kiện trục (`2.07` — đủ xài):** **`2× khớp nối lục giác đồng 6mm`** (cho 2 bánh sau `JGB37-520`) + **`2× bạc đạn 608ZZ`** + **`2× vòng khóa trục vít me 8mm` (`IC37256`)** + **`4× long đền phẳng nhỏ inox M8`** (cố định hoàn chỉnh cụm 2 bánh trước trên trục thép `Ø8 mm`, bỏ `2× 608ZZ` dự phòng và bỏ 4 con lăn tỳ ngoài).

### 3.2. Chốt Chiều dài cơ sở (`L_wb`) & Kiểm tra ôm cua `R_in_inner = 470 mm`
Với cấu hình 4 bánh cố định (không khớp chuyển hướng bogie), góc tấn (angle of attack) của gờ bánh tại mỗi trục trên mép ngoài ray trong ($R = R_{\text{in,outer}} = 530\text{ mm}$) là $\alpha_{\text{in}} = \arctan\!\left(\frac{L_{\text{wb}}/2}{530}\right)$. Theo bánh xe CAD v2 hiện hành (`D = 60,0 mm`, `D_flange = 100,0 mm`, bề dày gờ dọc trục `7,0 mm`, chiều sâu gờ hướng kính $h_f = (100 - 60)/2 = \mathbf{20{,}0\text{ mm}}$), chiều dài dây cung gờ ngập sâu dưới đỉnh ray là $c = 2\sqrt{50^2 - 30^2} = \mathbf{80{,}0\text{ mm}}$, độ mở rộng hiệu dụng do góc nghiêng là $\Delta w_{\text{in}} = c \sin\alpha_{\text{in}}$, và độ võng dây cung (sagitta) trên tim ray trong ($R_{c,\text{in}} = 500\text{ mm}$) là $s_{\text{in}} = R_{c,\text{in}} - \sqrt{R_{c,\text{in}}^2 - (L_{\text{wb}}/2)^2}$:

| Chiều dài cơ sở $L_{\text{wb}}$ | Góc tấn ray trong $\alpha_{\text{in}}$ | Mở rộng dây cung gờ $\Delta w_{\text{in}}$ (`D_f=100`) | Độ võng tim ray trong $s_{\text{in}}$ | Đánh giá khả năng ôm cua & gá linh kiện (khe rơ `14,0 mm`) |
|---:|---:|---:|---:|---|
| `160 mm` | `8,6°` | **`11,9 mm`** | `6,4 mm` | Dư `2,1 mm` so với khe rơ `14,0 mm` — ôm cua nhẹ hơn nhưng bụng khung chật |
| **`180 mm` (CHỐT)** | **`9,6°`** | **`13,4 mm`** | `8,2 mm` | **Sát biên (`dư 0,6 mm`):** khe rơ `F_out = 186,0 mm` đạt `14,0 mm` (`> 13,4 mm`), cần kiểm tra thực tế khi ray hàn lệch |
| `200 mm` (Giới hạn trên) | `10,7°` | **`14,8 mm`** | `10,1 mm` | **Vượt khe rơ `14,0 mm`** với `D_flange = 100 mm` — nguy cơ cạ gờ mạnh |
| `220 mm` | `11,7°` | **`16,3 mm`** | `12,3 mm` | **Kẹt cua `R470`** nếu giữ nguyên `D_flange = 100 mm` |

> **Khuyến nghị cho đợt thu nhỏ CAD Inventor sắp tới:** Cân nhắc giảm `D_flange` xuống `80–84 mm` (`h_f = 10–12 mm`, $c \approx 52{,}9\text{–}58{,}8\text{ mm}$) hoặc rút `L_wb` về `160–170 mm` để tăng biên thoáng ôm cua `R470` lên `3–5 mm` (chưa chỉnh sửa file `.ipt` trong phiên này).

- **Lợi thế chống lật từ Track Gauge `260 mm`:** Tim–tim 2 ray rộng `260 mm` (rộng hơn giả định cũ `200 mm`) giúp tăng cánh tay đòn chống lật ngang thêm **`+30%`** (từ `100 mm` lên **`130 mm`** từ tâm xe ra tim ray trong).

### 3.3. Kiểm tra Trụ nâng, Khâu tay EEZYbotARM MK2 v2 & Bước nhấc Z `+2,5 cm`
Cộng dồn cao độ từ mặt sàn theo hệ CAD & mô phỏng v2 gốc ([inv_build_assembly_v2.py](../cad/scripts/inv_build_assembly_v2.py) & [simulate_arm_inventor_v2.py](../cad/scripts/simulate_arm_inventor_v2.py): cao độ bụng khung `Z_belly = 64 mm`, mặt sàn trên `Z_deck = 150 mm`, trụ nâng `H_tower = 470 mm` ghép 2 đoạn `235 + 235 mm` tại `(X = 0, Y = +125)`, vòng bi `51106` nâng đáy mâm xoay lên `Z = 625 mm`, tâm khớp vai trên Hub `HUB_SHOULDER_Z = 50 mm`):
$$Z_{\text{shoulder}} = 150 + 470 + 5 + 50 = \mathbf{675\text{ mm}}\;(\text{tính từ mặt sàn})$$

> **Cập nhật CAD Base 2 tầng hiện hành (`merging.iam` — *đang có lịch trình thu nhỏ thêm, chưa chỉnh sửa CAD*):** Cụm Base mới hiện rộng **`515 × 300 mm`** gồm 2 tầng nội bộ (`Floor_Two_Front/Back`), quy chiếu theo tâm trục bánh `Z_axle = 91 mm` cho `Z_belly ≈ 67,5 mm` (`+7,5 mm` trên đỉnh ray `60 mm`) và mặt sàn trên **`Z_deck ≈ 209 mm`** (tăng **`+59 mm`** so với `150 mm` của bản 1 tầng v2). Nếu giữ nguyên trụ `470 mm` trên `Z_deck ≈ 209 mm` thì `Z_shoulder` sẽ tăng lên `~734 mm`; **sau khi hoàn tất đợt thu nhỏ Inventor sắp tới** mới quyết định rút trụ còn `~410 mm` để giữ `Z_shoulder = 675 mm` hay cập nhật `ARM_ORIGIN_ROBOT_MM` / `CAM_POS_ROBOT_MM` tương ứng.

- **Lý do nâng cấp từ v1 (`H_tower = 400 mm`, `L1 = 250 mm`, `L2 = 280 mm`, $Z_{\text{shoulder}} = 570\text{ mm}$) lên v2:** Cấu hình v1 vừa chạm ngưỡng `0,93` khi vươn hái trái cao trên cây `H = 1200 mm` kèm bước nhấc Z `+25 mm` và chưa gập đủ sâu vào thùng chứa đặt trên mặt sàn sau xe.
- **Cấu hình v2 ĐÃ CHỐT & LẮP HOÀN CHỈNH TRÊN INVENTOR 2027:** Trụ nâng **`H_tower = 470 mm` (`235 × 2`)**, 2 khâu **`L1 = 310 mm`, `L2 = 345 mm`**, cổ tay & ngàm kẹp chữ C tới tâm trái **`L_grip = 105 mm`**:
  - Tầm với cổ tay tối đa (hệ số an toàn tránh singularity `0,93`): $R_{w,\max} = 0{,}93 \times (310 + 345) = \mathbf{609{,}15\text{ mm}}$ (`0,95` đạt `622,25 mm`).
  - **Tầm với đầu kẹp theo các cao độ trái thực tế trên cây `H = 900 / 1200 mm`:**
    - Tại **$Z = 500\text{ mm}$**: $R_{\text{tip}} = \sqrt{609{,}15^2 - (-175)^2} + 105 \approx \mathbf{688\text{ mm}}$.
    - Tại **$Z = 725\text{ mm}$**: $R_{\text{tip}} = \sqrt{609{,}15^2 - 50^2} + 105 \approx \mathbf{712\text{ mm}}$.
    - Tại **$Z = 950\text{ mm}$**: $R_{\text{tip}} = \sqrt{609{,}15^2 - 275^2} + 105 \approx \mathbf{648\text{ mm}}$.
    - Tại **$Z = 1150\text{ mm}$** *(sau bước nhấc Z `+25 mm` lên `1175 mm`, $\Delta Z = 500\text{ mm}$)*: $R_{\text{tip}} = \sqrt{609{,}15^2 - 500^2} + 105 \approx \mathbf{453\text{ mm}}$ *(vượt dư biên tâm trái `350–390 mm` kể cả trên cây `H = 1200 mm`)*.
  - **Soft Limits v2 (đồng bộ `simulate_arm_inventor_v2.py`):** $\theta_{\text{base}} \in [-185^\circ, +185^\circ]$, $\theta_1 \in [-36^\circ, +140^\circ]$, $\theta_2 \in [-115^\circ, +70^\circ]$ (cho phép gập sâu `-112°` xuống lấy/thả trái ở thùng 3 làn), góc khuỷu trong $\in [28^\circ, 155^\circ]$.
- **Kiểm tra mô-men động học:** Tải đầu kẹp + trái `Ø80` + lực rút móc `~0,35–0,40 kg` và tay PETG `L1=310 / L2=345` rỗng rãnh stadium; cả khớp Vai (`1.04a`) và khớp Khuỷu (`1.04b`) dùng `NEMA 17 + hộp số hành tinh 1:14` (`~4 N·m`), truyền động khuỷu qua `Arm_Elbow_Drive_Crank_75` + `Arm_Elbow_Pushrod_310`, đế xoay truyền qua đai GT2 `1:3` (`20T → 60T`, `2GT-280`) đặt gọn trong lòng trụ trên, lấy mốc gốc bằng **`3× công tắc hành trình KW12-3`** (`NC -> GND`, Homing tuần tự `Khuỷu -> Vai -> Đế xoay`).
- **Ngàm kẹp trái (`Gripper_Jaw_C_Curved.ipt`):** Biên dạng chữ C mở rộng tới `105–115 mm` (lót mút EVA tăng ma sát **bắt buộc** vì trái mẫu `30–40 mm` thực tế rất bóng/trơn), chế độ Clamshell mở hẹp `60°` (`65–75 mm`) tránh gạt lá thông. *(Cần test hành trình kéo xiên `(-ΔR, -ΔZ)` trừ độ chùng dây xanh `30–50 mm` và độ võng cành thông để tách dứt khoát khớp nam châm.)*

### 3.4. Thùng chứa 3 làn v2 (`Storage_Bin_3Lane.ipt`), Gá Camera & Dự toán In 3D PETG (`2.05`)
> **CẢNH BÁO CƠ KHÍ MỚI (`28/12/2026` — Bắt buộc xử lý khi chốt thùng & gá Cam 2):**
> 1. **Nguy cơ DÍNH CHÙM NAM CHÂM & VƯỚNG DÂY XANH trong thùng `Storage_Bin_3Lane`:** Nắp trụ dưới đi chung với trái sau khi hái **là nam châm** kèm đuôi dây xanh `~30–50 mm`. Khi nhiều trái rơi chung 1 làn dốc `14°`, chúng có thể **hút dính thành chùm / móc dây** → không tự lăn xuống cuối làn và dễ kéo dính `2–3` trái rơi ra ngoài khi tay MK2 gắp thả vào ống `Ø250 mm`. Cần test thả thực tế hoặc cân nhắc thiết kế ngăn chia / tăng góc dốc / lót khử dính khi chốt CAD thùng.
> 2. **Gá `Camera 2 (OV5647)` chỉnh góc linh hoạt:** Vì **chưa chốt vị trí dán mã `ArUco 75×75 mm` cây** (dưới sàn khe ray `200 mm` hay dán đứng bên hông/chân cây), giá đỡ Cam 2 cần thiết kế khớp xoay chỉnh góc và giữ cáp CSI dư `15–20 cm`.
- **Thùng chứa v2 & Quy trình gắp từng trái vào ống `Ø250 mm`:**
  - Bản CAD v2 đã hoàn thiện **`Storage_Bin_3Lane.ipt`** (`300 × 167 × 250 mm`, đặt trên 1/3 sau khung xe tại `Y = -250..-83 mm`, `Z = 150..400 mm` theo Base 1 tầng; *tọa độ `Z` giữ tạm tính chờ đồng bộ sau đợt thu nhỏ `merging.iam`*): gồm **3 làn dốc `14°`** (dán decal trơn) tự dồn trái về mặt trước `+Y` có 3 vòm lấy trái (sức chứa **15–20 trái `Ø80 mm`**), **không dùng cửa xả hay servo xả riêng**.
  - Do thể lệ **CẤM cơ cấu phóng trái**, khi về đích (`MATCH_TIMER_CUTOFF = 230s`, dư `70s` xử lý giao trái), tay MK2 v2 (`L1 = 310, L2 = 345, L_grip = 105 mm`, `1× MG996R` kẹp) gập sâu `θ2 = -112°` lần lượt gắp từng trái từ 3 vòm thùng xoay ra thả trực tiếp vào miệng **ống trụ `Ø250 mm`** (`Z = 400 mm` theo `Sa_Ban_Sample.ipt`).
- **Vị trí gá Camera v2:**
  - **Camera chính Eye-to-Hand (`Logitech C930e/C930c`):** Gắn xoay dọc Portrait (`90°`) tại `(-115, +155, 620)` (*tọa độ `Z` giữ tạm tính theo Base v2 chờ đồng bộ sau đợt thu nhỏ `merging.iam`*) hướng sang cây `+X`.
  - **Camera đọc ArUco cây (`Camera RPi V1.3 OV5647 5MP` CSI + `20 LED 5V`):** Đã nâng vào hốc đáy khoang mũi trước `Base_Chassis_Front` trong `merging.iam` (cao hơn mặt đỉnh ray `~1,5 mm`, thoáng giằng `30 mm`), nhìn xuống khe `200 mm` giữa 2 thanh ray, khóa phơi sáng qua `picamera2` (`640×480 @ 30fps`) — **đã định vị và setup xong ở ngoài**.
- **Ghi chú cập nhật nhựa PETG (`2.05`) & bạc đạn (`2.03`):** Bản BOM gốc tạm tính `~1,62 kg` (`~47h`, `742.000đ`) trên khung v1 nhỏ hơn (`400 mm` trụ, `L1=250/L2=280`); **sau đợt thu nhỏ CAD Inventor sắp tới** mới chốt STL cuối cùng và bấm lại cân nặng/giờ máy thực tế trên slicer gửi `3Dmeo.vn`. *(Đã chốt đủ `10× 624ZZ` trong `2.03` và `8× O-ring NBR` trong `2.06`.)*
