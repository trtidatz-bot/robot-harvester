"""
Lô 3 (8 chi tiết): Tự động vẽ trực quan nhóm Bộ điều khiển, Driver, Nguồn & Giao diện
trên Autodesk Inventor 2027.
16. RPi4B_Aluminum_DualFan      (BOM A4)
17. MCU_ESP32_S3_N8R2           (BOM 1.03)
19. Driver_DRV8825_With_Shield  (BOM 1.06 + 1.07)
20. Driver_IBT2_BTS7960         (BOM A3)
21. Buck_XL4016E1_8A            (BOM 1.20)
22. Regulator_WH468_5V5A        (BOM 1.21)
24. Button_EStop_22mm           (BOM 1.16)
25. Button_Start_LA16_11        (BOM 1.15)
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Any

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from inv_common import (  # noqa: E402
    apply_appearance,
    cut_box,
    cut_cyl_holes_xy,
    extrude_box,
    extrude_cyl,
    finalize_part,
    set_iso_view,
)
from inventor_bridge import (  # noqa: E402
    add_user_param,
    connect_inventor,
    ensure_cad_dirs,
    new_part_mm,
    step_refresh,
)


def build_rpi4_aluminum_dualfan(inv: Any) -> dict[str, Any]:
    """16. Raspberry Pi 4B + Vỏ nhôm 2 quạt (88 x 60 x 28 mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    case_l, case_w, case_h = 88.0, 60.0, 25.0
    fan_h = 3.0

    add_user_param(cd, "Case_Length", case_l, "Chiều dài vỏ nhôm RPi 4B (mm)")
    add_user_param(cd, "Case_Width", case_w, "Bề rộng vỏ nhôm RPi 4B (mm)")
    add_user_param(cd, "Total_Height", case_h + fan_h, "Chiều cao phủ bì kèm 2 quạt (mm)")

    set_iso_view(inv)
    extrude_box(inv, cd, -case_l / 2, case_l / 2, -case_w / 2, case_w / 2, 0.0, case_h)
    extrude_cyl(inv, cd, -16.0, 0.0, 25.0, case_h, case_h + fan_h)
    extrude_cyl(inv, cd, +16.0, 0.0, 25.0, case_h, case_h + fan_h)
    holes = [(-29.0, -24.5, 3.0), (+29.0, -24.5, 3.0), (-29.0, +24.5, 3.0), (+29.0, +24.5, 3.0)]
    cut_cyl_holes_xy(inv, cd, holes)
    apply_appearance(inv, doc, ["Dark Gray", "Smooth - Black", "Aluminum - Anodized Black", "Black"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    return finalize_part(inv, doc, "RPi4B_Aluminum_DualFan", (case_l, case_w, case_h + fan_h))


def build_esp32_s3_n8r2(inv: Any) -> dict[str, Any]:
    """17. ESP32-S3-DevKitC N8R2 44 chân (69 x 28 x 13.2 mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    pcb_l, pcb_w = 69.0, 28.0

    add_user_param(cd, "Board_Length", pcb_l, "Chiều dài board ESP32-S3 N8R2 (mm)")
    add_user_param(cd, "Board_Width", pcb_w, "Bề rộng board ESP32-S3 N8R2 (mm)")

    set_iso_view(inv)
    # 2 dãy chân cắm header phía dưới (Z = 0..8.4)
    extrude_box(inv, cd, -28.0, +28.0, -13.95, -11.45, 0.0, 8.4)
    extrude_box(inv, cd, -28.0, +28.0, +11.45, +13.95, 0.0, 8.4)
    # PCB chính (Z = 8.4..10.0)
    extrude_box(inv, cd, -pcb_l / 2, pcb_l / 2, -pcb_w / 2, pcb_w / 2, 8.4, 10.0)
    # Module RF WROOM-1 phía đầu trước
    extrude_box(inv, cd, +8.0, +33.5, -9.0, +9.0, 10.0, 13.2)
    # 2 cổng USB-C đầu sau
    extrude_box(inv, cd, -34.5, -25.5, -10.5, -3.0, 10.0, 13.2)
    extrude_box(inv, cd, -34.5, -25.5, +3.0, +10.5, 10.0, 13.2)
    apply_appearance(inv, doc, ["Smooth - Black", "Plastic - Matte (Black)", "Dark Gray"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    return finalize_part(inv, doc, "MCU_ESP32_S3_N8R2", (pcb_l, pcb_w, 13.2))


def build_drv8825_with_shield(inv: Any) -> dict[str, Any]:
    """19. Cụm DRV8825 cắm zin lên Đế ra chân 1.07 (42 x 42 x 22 mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    size = 42.0

    add_user_param(cd, "Shield_Size", size, "Kích thước đế ra chân 1.07 (mm)")
    add_user_param(cd, "Total_Height", 22.0, "Chiều cao tổng kèm tản nhiệt DRV8825 (mm)")

    set_iso_view(inv)
    extrude_box(inv, cd, -size / 2, size / 2, -size / 2, size / 2, 0.0, 1.6)
    extrude_box(inv, cd, -17.0, +17.0, -15.0, +15.0, 1.6, 15.0)
    extrude_box(inv, cd, -10.0, +10.0, -7.5, +7.5, 15.0, 17.0)
    extrude_box(inv, cd, -4.5, +4.5, -4.5, +4.5, 17.0, 22.0)
    holes = [(-17.5, -17.5, 3.2), (+17.5, -17.5, 3.2), (-17.5, +17.5, 3.2), (+17.5, +17.5, 3.2)]
    cut_cyl_holes_xy(inv, cd, holes)
    apply_appearance(inv, doc, ["Smooth - Black", "Purple", "Dark Gray"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    return finalize_part(inv, doc, "Driver_DRV8825_With_Shield", (size, size, 22.0))


def build_ibt2_bts7960(inv: Any) -> dict[str, Any]:
    """20. Mạch cầu H công suất IBT-2 BTS7960 (50 x 50 x 42 mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    size = 50.0

    add_user_param(cd, "Board_Size", size, "Kích thước mạch cầu H IBT-2 (mm)")
    add_user_param(cd, "Total_Height", 42.0, "Chiều cao tổng IBT-2 (mm)")

    set_iso_view(inv)
    # Tản nhiệt nhôm bên dưới (Z = 0..26) có cắt 3 rãnh thoáng ở đáy
    extrude_box(inv, cd, -size / 2, size / 2, -size / 2, size / 2, 0.0, 26.0)
    for rx in (-14.0, 0.0, +14.0):
        cut_box(inv, cd, rx - 3.5, rx + 3.5, -25.0, +25.0, 0.0, 14.0)
    # PCB (Z = 26..28) và cụm domino/tụ mặt trên (Z = 28..42)
    extrude_box(inv, cd, -size / 2, size / 2, -size / 2, size / 2, 26.0, 28.0)
    extrude_box(inv, cd, -21.0, +21.0, -18.0, +18.0, 28.0, 42.0)
    holes = [(-21.0, -21.0, 3.5), (+21.0, -21.0, 3.5), (-21.0, +21.0, 3.5), (+21.0, +21.0, 3.5)]
    cut_cyl_holes_xy(inv, cd, holes)
    apply_appearance(inv, doc, ["Aluminum - Flat", "Silver", "Dark Gray"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    return finalize_part(inv, doc, "Driver_IBT2_BTS7960", (size, size, 42.0))


def build_xl4016e1_8a(inv: Any) -> dict[str, Any]:
    """21. Mạch hạ áp Buck XL4016E1 8A 250W V2 (61 x 41 x 27 mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    pcb_l, pcb_w = 61.0, 41.0

    add_user_param(cd, "PCB_Length", pcb_l, "Chiều dài mạch XL4016E1 (mm)")
    add_user_param(cd, "PCB_Width", pcb_w, "Chiều rộng mạch XL4016E1 (mm)")

    set_iso_view(inv)
    extrude_box(inv, cd, -pcb_l / 2, pcb_l / 2, -pcb_w / 2, pcb_w / 2, 0.0, 2.0)
    # 2 khối tản nhiệt nhôm 12 x 35 x 25 mm
    extrude_box(inv, cd, -22.0, -10.0, -17.5, +17.5, 2.0, 27.0)
    extrude_box(inv, cd, +10.0, +22.0, -17.5, +17.5, 2.0, 27.0)
    # Cuộn cảm xuyến + 2 domino
    extrude_cyl(inv, cd, 0.0, +4.0, 18.0, 2.0, 18.0)
    extrude_box(inv, cd, -30.5, -20.5, -9.0, +9.0, 2.0, 12.0)
    extrude_box(inv, cd, +20.5, +30.5, -9.0, +9.0, 2.0, 12.0)
    holes = [(-27.0, -17.0, 3.2), (+27.0, -17.0, 3.2), (-27.0, +17.0, 3.2), (+27.0, +17.0, 3.2)]
    cut_cyl_holes_xy(inv, cd, holes)
    apply_appearance(inv, doc, ["Blue", "Dark Blue", "Aluminum - Flat"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    return finalize_part(inv, doc, "Buck_XL4016E1_8A", (pcb_l, pcb_w, 27.0))


def build_wh468_5v5a(inv: Any) -> dict[str, Any]:
    """22. Mạch ổn áp cố định WH-468 5V 5A (45 x 31 x 16 mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    pcb_l, pcb_w = 45.0, 31.0

    add_user_param(cd, "PCB_Length", pcb_l, "Chiều dài mạch WH-468 (mm)")
    add_user_param(cd, "PCB_Width", pcb_w, "Chiều rộng mạch WH-468 (mm)")

    set_iso_view(inv)
    extrude_box(inv, cd, -pcb_l / 2, pcb_l / 2, -pcb_w / 2, pcb_w / 2, 0.0, 1.6)
    extrude_box(inv, cd, -15.0, +15.0, -12.0, +12.0, 1.6, 16.0)
    holes = [(-19.0, -12.0, 3.2), (+19.0, -12.0, 3.2), (-19.0, +12.0, 3.2), (+19.0, +12.0, 3.2)]
    cut_cyl_holes_xy(inv, cd, holes)
    apply_appearance(inv, doc, ["Green", "Dark Green", "Blue"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    return finalize_part(inv, doc, "Regulator_WH468_5V5A", (pcb_l, pcb_w, 16.0))


def build_estop_22mm(inv: Any) -> dict[str, Any]:
    """24. Nút dừng khẩn cấp LAY37-02ZS nấm đỏ 22 mm 2NC 660V 10A (Z=0 mặt bảng)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition

    add_user_param(cd, "Panel_Cutout_D", 22.0, "Đường kính lỗ khoét mặt bảng (mm)")
    add_user_param(cd, "Mushroom_D", 40.0, "Đường kính nấm đỏ E-Stop (mm)")

    set_iso_view(inv)
    # Khối tiếp điểm phía sau bảng (Z = -42..-12) + cổ ren Ø22 (Z = -12..0)
    extrude_box(inv, cd, -19.0, +19.0, -15.0, +15.0, -42.0, -12.0)
    extrude_cyl(inv, cd, 0.0, 0.0, 22.0, -12.0, 0.0)
    # Cổ nút Ø28 (Z = 0..8) + nấm đỏ Ø40 (Z = 8..26)
    extrude_cyl(inv, cd, 0.0, 0.0, 28.0, 0.0, 8.0)
    extrude_cyl(inv, cd, 0.0, 0.0, 40.0, 8.0, 26.0)
    apply_appearance(inv, doc, ["Red", "Smooth - Red", "Plastic - Matte (Red)"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    return finalize_part(inv, doc, "Button_EStop_22mm", (40.0, 40.0, 68.0))


def build_start_la16_11(inv: Any) -> dict[str, Any]:
    """25. Nút nhấn Start LA16-11 lỗ 16 mm (Z=0 mặt bảng)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition

    add_user_param(cd, "Panel_Cutout_D", 16.0, "Đường kính lỗ khoét LA16-11 (mm)")

    set_iso_view(inv)
    extrude_cyl(inv, cd, 0.0, 0.0, 16.0, -28.0, 0.0)
    extrude_box(inv, cd, -9.0, +9.0, -9.0, +9.0, 0.0, 10.0)
    apply_appearance(inv, doc, ["ABS (White)", "White", "Smooth - White"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    return finalize_part(inv, doc, "Button_Start_LA16_11", (18.0, 18.0, 38.0))


def main() -> int:
    ensure_cad_dirs()
    print("=== LÔ 3: VẼ 8 LINH KIỆN ĐIỆN TỬ, NGUỒN & GIAO DIỆN TRÊN INVENTOR 2027 (100% MM) ===")
    inv = connect_inventor(visible=True, launch_if_closed=True)
    builders = [
        build_rpi4_aluminum_dualfan,
        build_esp32_s3_n8r2,
        build_drv8825_with_shield,
        build_ibt2_bts7960,
        build_xl4016e1_8a,
        build_wh468_5v5a,
        # Đã bỏ build_lcd1602_i2c & Switch_MTS102 khỏi BOM chính thức
        build_estop_22mm,
        build_start_la16_11,
    ]
    results = [fn(inv) for fn in builders]
    print(f"Hoàn tất Lô 3: {len(results)}/{len(builders)} chi tiết đạt chuẩn.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
