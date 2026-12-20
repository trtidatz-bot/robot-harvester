# Quy trình Tính toán & Chọn Bánh xe, Motor, Driver (`sizing_methodology.md`)

- **Dự án:** **Robot Harvester** (*Tiên phong Công nghệ năm 2026 – Robot Thu hoạch Thông minh*, môn *Kỹ thuật Robot 1*).
- **Mục đích:** Chuẩn hóa trình tự 20 bước tính toán từ ràng buộc sa bàn (ngoài) vào hệ truyền động & điện tử (trong) để chốt thông số **Bánh xe → Motor → Driver → Nguồn**.
- **Đơn vị chuẩn:** Chiều dài (`mm` / `m`), khối lượng (`kg`), vận tốc (`m/s` hoặc `RPM`), mô-men (`N·m`), điện áp (`V`), dòng điện (`A`).
- **Tài liệu liên kết:** [arena_specs.md](arena_specs.md) · [contest_rules.md](contest_rules.md) · [bom.md](bom.md) · [wiring_architecture.md](wiring_architecture.md) · [PROJECT_CONTEXT.md](../PROJECT_CONTEXT.md)

---

## Giai đoạn 1: Khóa Ràng buộc Đầu vào (Đề bài & Sa bàn)

1. **Đo thông số đường chạy / bề mặt:**
   - Xác định loại bề mặt (ray thép hộp sơn, sàn gạch...), hệ số ma sát lăn & trượt ($\mu$).
   - Chốt hình học đường chạy: tiết diện ray ($b_{\text{rail}} \times h_{\text{rail}}$), khe hở lọt lòng ($G_{\text{clear}}$), khoảng cách tim–tim ($G_{\text{center}}$), khe hở thanh giằng ngang ($h_{\text{brace}}$) và bán kính cua nhỏ nhất ($R_{\min}$).
2. **Xác định yêu cầu hiệu năng (Performance Specs):**
   - **Hệ di chuyển:** Vận tốc tối đa ($v_{\max}$), thời gian tăng/giảm tốc ($t_{\text{acc}} \Rightarrow a_{\max}$), độ dốc (nếu có) và tổng thời gian thi đấu (ví dụ: 5 phút, `MATCH_TIMER_CUTOFF = 230s`).
   - **Hệ cánh tay:** Tọa độ vùng làm việc ($X, Y, Z$), khối lượng vật gắp ($m_{\text{vật}}$), lực thao tác (lực kẹp, lực rút/tháo móc) và thời gian hoàn thành 1 chu trình hái.
3. **Ước lượng tổng khối lượng robot ($M_{\text{tổng}}$):**
   - Cộng sơ bộ khối lượng khung gầm, pin, mạch điện, cánh tay, thùng chứa và tải trái tối đa để làm đầu vào cho vòng tính đầu tiên.

---

## Giai đoạn 2: Xác định & Chốt Bánh xe (Hệ Di chuyển)

4. **Chọn kiểu dẫn hướng & biên dạng bánh:**
   - Quyết định dùng **bánh có gờ** (gờ trong/ngoài) hay **bánh phẳng + con lăn tỳ** dựa trên khe hở thanh giằng ($h_{\text{brace}}$) và bề rộng mặt ray.
   - Tính chiều sâu gờ ($h_f$) và khe rơ ngang tổng để đảm bảo thoáng giằng và không kẹt khi vào cua.
5. **Chốt Đường kính bánh ($D$) & Chiều dài cơ sở ($L_{\text{wb}}$):**
   - Kiểm tra góc tấn ($\alpha$), độ mở rộng dây cung gờ ($\Delta w$) và độ võng dây cung ($s$) trên cung cua nhỏ nhất $R_{\min}$ để tránh leo ray hoặc cạ gờ:
     $$\alpha = \arctan\!\left(\frac{L_{\text{wb}}/2}{R}\right) \quad ; \quad s = R - \sqrt{R^2 - (L_{\text{wb}}/2)^2}$$
   - Kiểm tra khoảng sáng gầm và cao độ sàn khung xe.
6. **Chọn vật liệu mặt lăn & kiểm tra độ bám:**
   - Chọn vật liệu tiếp xúc (cao su, PU, hoặc bánh in 3D PETG lồng vòng O-ring NBR) sao cho lực bám lớn hơn lực kéo yêu cầu, chống trượt quay khi gia tốc/phanh:
     $$F_{\text{bám}} = \mu \cdot N > F_{\text{kéo}}$$
7. **Chốt cấu hình dẫn động & khớp nối trục:**
   - Chọn số bánh chủ động ($n_{\text{bánh\_chủ\_động}}$: 2 bánh sau hoặc 4 bánh), tính tỷ số vận tốc vi sai khi vào cua ($v_{\text{ngoài}}/v_{\text{trong}} = R_{c,\text{out}}/R_{c,\text{in}}$).
   - Chốt bạc đạn cho bánh bị động (ví dụ `608ZZ`) và khớp nối trục cho bánh chủ động (ví dụ khớp nối lục giác đồng `6 mm`).

---

## Giai đoạn 3: Tính toán & Chốt Motor

### 3.1. Motor Di chuyển (DC Encoder / BLDC)

8. **Tính Lực kéo & Mô-men yêu cầu tại bánh xe:**
   - Tổng lực cản và lực gia tốc:
     $$F_{\text{tổng}} = F_{\text{ma\_sát}} + M_{\text{tổng}} \cdot a_{\max} + F_{\text{dốc}}$$
   - Mô-men cần thiết trên mỗi bánh chủ động (chọn hệ số an toàn $SF = 1{,}5 - 2{,}0$):
     $$\tau_{\text{bánh}} = \frac{F_{\text{tổng}} \cdot (D/2)}{n_{\text{bánh\_chủ\_động}}} \times SF$$
9. **Tính Tốc độ quay yêu cầu ($\text{RPM}$):**
   $$\text{RPM}_{\text{yêu\_cầu}} = \frac{v_{\max}}{\pi \cdot D} \times 60$$
   *(Nhân thêm tỷ số vi sai cua cho bánh ngoài khi tính tốc độ tối đa).*
10. **Chọn mã Motor & Tỷ số hộp số:**
    - Chọn motor có mô-men định mức $\ge \tau_{\text{bánh}}$ tại đúng tốc độ $\text{RPM}_{\text{yêu\_cầu}}$.
    - Kiểm tra điện áp định mức (`12V` / `24V`) và độ phân giải encoder (`PPR`) để chạy vòng lặp PID mượt.

### 3.2. Motor Cánh tay (Stepper / Servo)

11. **Vẽ CAD, Giải Động học (FK/IK) & Kiểm tra Vùng làm việc:**
    - Chốt chiều dài các khâu ($L_1, L_2$), chiều cao trụ nâng ($H_{\text{tower}}$) và giới hạn góc mềm (*Soft Limit*).
    - Kiểm tra tránh điểm kỳ dị (*singularity*) ở mọi biên tầm với (bao gồm bước nhấc thẳng trục Z tháo móc).
12. **Quy hoạch Quỹ đạo (Vận tốc $\omega_{\max}$ & Gia tốc góc $\alpha_{\max}$):**
    - Chọn biên dạng **S-curve** hoặc **hình thang (Trapezoidal)** để đạt thời gian chu trình yêu cầu mà không gây giật cơ khí.
13. **Tính Động lực học & Mô-men xoắn tại từng khớp:**
    - Xuất khối lượng ($m_i$), tọa độ trọng tâm ($r_i$) và mô-men quán tính ($I_i$) từ file CAD ở **tư thế bất lợi nhất** (vươn ngang tối đa mang tải).
    - Tính mô-men thiết kế tại khớp (với Stepper chọn $SF = 1{,}5 - 2{,}0$ để chống trượt bước):
      $$\tau_{\text{khớp}} = \left(\tau_{\text{tĩnh}} + I_{\text{tổng}} \cdot \alpha_{\max} + \tau_{\text{ma\_sát}}\right) \times SF$$
14. **Chọn Tỷ số truyền ($i$) & Mã Motor:**
    - Quy đổi mô-men và tốc độ về trục motor qua tỷ số truyền $i$ và hiệu suất $\eta$:
      $$\tau_{\text{motor}} = \frac{\tau_{\text{khớp}}}{i \cdot \eta} \quad ; \quad \omega_{\text{motor}} = \omega_{\text{khớp}} \cdot i$$
    - Đối chiếu **đường cong Mô-men – Tốc độ (Pull-out Torque Curve)** trên datasheet motor bước.
    - Kiểm tra độ phân giải góc ở đầu kẹp (sai số tính bằng `mm`), tỷ số quán tính tải quy đổi ($I_{\text{tải}}/i^2$) và nhiệt độ vỏ motor so với vật liệu gá (ví dụ PETG cần giữ $< 60^\circ\text{C}$).

---

## Giai đoạn 4: Xác định & Chốt Driver

15. **Kiểm tra Điện áp làm việc & Chống xung ngược (Back-EMF):**
    - Điện áp chịu đựng tối đa của Driver ($V_{\max}$) phải dư an toàn so với điện áp pin sạc đầy (ví dụ pin 4S đầy `16.8V` $\Rightarrow$ ưu tiên Driver chịu `27V–45V` để không cháy mạch khi phanh gấp hoặc bấm E-Stop).
16. **Kiểm tra Dòng định mức & Dòng đỉnh (Peak / Stall Current):**
    - **Cầu H (DC Motor):** Dòng liên tục $>$ dòng tải thực tế; dòng đỉnh chịu được dòng kẹt trục (*stall current*).
    - **Stepper Driver:** Dòng tối đa $>$ dòng pha cài đặt ($I_{\text{rms}}$), hỗ trợ vi bước cần thiết (`1/16`, `1/32`) và có cơ chế chỉnh dòng phù hợp (`Vref` hoặc UART).
17. **Kiểm tra Tần số xung & Giao tiếp với Vi điều khiển (MCU):**
    - Tính tần số xung tối đa cho từng trục Stepper:
      $$f_{\text{step}} = \frac{\text{RPM}_{\max}}{60} \times 200 \times \text{Microstep}$$
    - Đảm bảo MCU phát kịp xung đồng thời cho tất cả các trục; kiểm tra mức logic (`3.3V` vs `5V`), số chân GPIO khả dụng và phương án tản nhiệt.
18. **Chốt Hệ nguồn đi kèm:**
    - Cộng tổng dòng đỉnh của tất cả Driver, Servo và Logic để chốt dung lượng Pin, dòng xả (`C-rate`), BMS, mạch Buck/ổn áp tách nhánh độc lập và linh kiện bảo vệ (E-Stop, tụ lọc nguồn, TVS).

---

## Giai đoạn 5: Kiểm chứng Chéo & Hoàn thiện

19. **Tính Ổn định Chống lật (Tipping Moment):**
    - Tính mô-men lật ngang khi cánh tay vươn tối đa sang phía mục tiêu trên bề rộng tim ray ($G_{\text{center}}$).
    - Xác định chính xác khối lượng và vị trí đặt **đối trọng thép** ở mép ngoài đáy khung để xe không bị nhấc bánh.
20. **Vòng lặp kiểm tra khối lượng thực tế (Iteration Check):**
    - Thay khối lượng thực tế của toàn bộ bánh xe, motor, driver, pin và đối trọng vừa chốt vào lại **Bước 3**.
    - Nếu tổng khối lượng chênh lệch **$> 15\%$** so với ước lượng ban đầu, tính lại nhanh **Bước 8** và **Bước 13** để xác nhận hệ số an toàn $SF$ vẫn đạt chuẩn.

---

## Tóm tắt Quy trình Nhanh

| Giai đoạn | Đầu vào chính | Đầu ra bắt buộc chốt |
|---|---|---|
| **1. Ràng buộc** | Sa bàn, thể lệ, tải trọng | $R_{\min}, G_{\text{center}}, h_{\text{brace}}, v_{\max}, a_{\max}, M_{\text{tổng}}$ |
| **2. Bánh xe** | Hình học ray, ma sát | Kiểu gờ, $D$, $L_{\text{wb}}$, vật liệu bám, tỷ số vi sai |
| **3. Motor** | Lực kéo, FK/IK, CAD ($m_i, I_i$) | $\tau_{\text{bánh}}$, $\tau_{\text{khớp}}$, tỷ số truyền $i$, mã Motor |
| **4. Driver & Nguồn** | Áp pin, dòng đỉnh, $f_{\text{step}}$ | Mã Driver, `Vref`/PWM limit, Pin/BMS/Buck |
| **5. Kiểm chứng** | Tổng khối lượng thực tế | Đối trọng chống lật, xác nhận lại $SF \ge 1{,}5$ |