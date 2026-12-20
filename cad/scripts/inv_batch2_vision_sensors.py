"""
Lô 2 (3 chi tiết): Tự động vẽ trực quan nhóm Camera & Cảm biến trên Autodesk Inventor 2027.
9.  Cam_RPi_OV5647      (BOM 1.10a)
10. LED_20_MicroUSB_5V  (BOM 1.10b)
14. Sensor_MPU6050      (GY-521, BOM 1.12)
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


def build_cam_ov5647(inv: Any) -> dict[str, Any]:
    """9. Camera RPi V1.3 (OV5647 5MP, 25 x 24 mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    pcb_w, pcb_h, pcb_t = 25.0, 24.0, 1.6

    add_user_param(cd, "PCB_Width", pcb_w, "Bề rộng PCB OV5647 (mm)")
    add_user_param(cd, "PCB_Height", pcb_h, "Chiều cao PCB OV5647 (mm)")

    set_iso_view(inv)
    extrude_box(inv, cd, -pcb_w / 2, pcb_w / 2, -pcb_h / 2, pcb_h / 2, 0.0, pcb_t)
    # Cụm cảm biến + lens ở chính giữa hơi dịch lên trên
    extrude_box(inv, cd, -4.25, +4.25, -2.25, +6.25, pcb_t, 7.6)
    extrude_cyl(inv, cd, 0.0, +2.0, 7.5, 7.6, 10.1)
    # Giắc cáp FFC CSI ở mép dưới (Y = -12..-6.5)
    extrude_box(inv, cd, -10.0, +10.0, -12.0, -6.5, -2.5, 0.0)
    holes = [
        (-10.5, +9.5, 2.2),
        (+10.5, +9.5, 2.2),
        (-10.5, -3.0, 2.2),
        (+10.5, -3.0, 2.2),
    ]
    cut_cyl_holes_xy(inv, cd, holes)
    apply_appearance(inv, doc, ["Green", "Plastic - Matte (Green)", "Dark Green", "Smooth - Green"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    return finalize_part(inv, doc, "Cam_RPi_OV5647", (pcb_w, pcb_h, 12.6))


def build_led_20_microusb(inv: Any) -> dict[str, Any]:
    """10. Mạch 20 LED Siêu Sáng MicroUSB 5V (56.8 x 38.2 mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    pcb_l, pcb_w, pcb_t = 56.8, 38.2, 1.6

    add_user_param(cd, "PCB_Length", pcb_l, "Chiều dài mạch 20 LED (mm)")
    add_user_param(cd, "PCB_Width", pcb_w, "Chiều rộng mạch 20 LED (mm)")

    set_iso_view(inv)
    extrude_box(inv, cd, -pcb_l / 2, pcb_l / 2, -pcb_w / 2, pcb_w / 2, 0.0, pcb_t)
    extrude_box(inv, cd, -22.0, +22.0, -13.0, +13.0, pcb_t, 2.8)
    extrude_box(inv, cd, -pcb_l / 2, -pcb_l / 2 + 7.5, -2.75, +2.75, pcb_t, 4.6)
    holes = [
        (-25.0, -15.5, 3.2),
        (+25.0, -15.5, 3.2),
        (-25.0, +15.5, 3.2),
        (+25.0, +15.5, 3.2),
    ]
    cut_cyl_holes_xy(inv, cd, holes)
    apply_appearance(inv, doc, ["ABS (White)", "White", "Aluminum - Flat"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    return finalize_part(inv, doc, "LED_20_MicroUSB_5V", (pcb_l, pcb_w, 4.6))


def build_sensor_mpu6050(inv: Any) -> dict[str, Any]:
    """14. Cảm biến IMU GY-521 MPU6050 (20.5 x 15.8 mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    pcb_l, pcb_w, pcb_t = 20.5, 15.8, 1.6

    add_user_param(cd, "PCB_Length", pcb_l, "Chiều dài GY-521 (mm)")
    add_user_param(cd, "PCB_Width", pcb_w, "Chiều rộng GY-521 (mm)")

    set_iso_view(inv)
    extrude_box(inv, cd, -pcb_l / 2, pcb_l / 2, -pcb_w / 2, pcb_w / 2, 0.0, pcb_t)
    extrude_box(inv, cd, -2.0, +2.0, -2.0, +2.0, pcb_t, 2.6)
    extrude_box(inv, cd, -10.0, +10.0, -pcb_w / 2, -pcb_w / 2 + 2.5, pcb_t, 4.0)
    cut_cyl_holes_xy(inv, cd, [(-7.6, +4.5, 3.2), (+7.6, +4.5, 3.2)])
    apply_appearance(inv, doc, ["Blue", "Dark Blue", "Smooth - Blue"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    return finalize_part(inv, doc, "Sensor_MPU6050", (pcb_l, pcb_w, 4.0))


def main() -> int:
    ensure_cad_dirs()
    print("=== LÔ 2: VẼ 3 LINH KIỆN CAMERA & CẢM BIẾN TRÊN INVENTOR 2027 (100% MM) ===")
    inv = connect_inventor(visible=True, launch_if_closed=True)
    builders = [
        build_cam_ov5647,
        build_led_20_microusb,
        build_sensor_mpu6050,
    ]
    results = [fn(inv) for fn in builders]
    print(f"Hoàn tất Lô 2: {len(results)}/{len(builders)} chi tiết đạt chuẩn.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
