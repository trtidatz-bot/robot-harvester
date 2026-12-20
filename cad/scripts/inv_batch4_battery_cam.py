"""
Lô 4 (2 chi tiết cuối): Tự động vẽ trực quan Pack Pin 4S 21700 & Webcam Logitech C930e
trên Autodesk Inventor 2027 (100% đơn vị mm).
27. Battery_4S_21700    (Pack Pin 4S Li-ion 21700 4000mAh + BMS 4S 40A, BOM 1.17)
28. Cam_Logitech_C930e  (Webcam USB Logitech C930e/C930c, BOM A1)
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
    cut_cyl_holes_at_z,
    extrude_box,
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


def build_battery_4s_21700(inv: Any) -> dict[str, Any]:
    """27. Pack Pin 4S Li-ion 21700 4000mAh + BMS 4S 40A (84 x 72 x 24 mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    pack_w, pack_l, cell_h, bms_h = 84.0, 72.0, 22.0, 2.0

    add_user_param(cd, "Pack_Width", pack_w, "Bề rộng pack 4 cell 21700 (mm)")
    add_user_param(cd, "Pack_Length", pack_l, "Chiều dài pack 21700 (mm)")
    add_user_param(cd, "Pack_Height", cell_h + bms_h, "Chiều cao tổng kèm BMS 4S (mm)")

    set_iso_view(inv)
    # Khối 4 cell bọc PVC (Z = 0..22.0) + mạch BMS 4S 40A phía trên (Z = 22.0..24.0)
    extrude_box(inv, cd, -pack_w / 2, pack_w / 2, -pack_l / 2, pack_l / 2, 0.0, cell_h)
    extrude_box(inv, cd, -37.0, +37.0, -12.0, +12.0, cell_h, cell_h + bms_h)
    apply_appearance(inv, doc, ["Blue", "Dark Blue", "Smooth - Blue"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    return finalize_part(inv, doc, "Battery_4S_21700", (pack_w, pack_l, cell_h + bms_h))


def build_cam_logitech_c930e(inv: Any) -> dict[str, Any]:
    """28. Webcam USB Logitech C930e/C930c (94 x 71 x 43 mm gồm chân kẹp)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    cam_w, clip_d, total_h = 94.0, 71.0, 43.0

    add_user_param(cd, "Cam_Width", cam_w, "Chiều ngang đầu camera Logitech C930e (mm)")
    add_user_param(cd, "Cam_Depth_WithClip", clip_d, "Chiều sâu tính cả chân kẹp gập (mm)")
    add_user_param(cd, "Cam_Total_Height", total_h, "Chiều cao tổng tính cả chân kẹp (mm)")

    set_iso_view(inv)
    # Chân kẹp gập (Z = 0..8.0)
    extrude_box(inv, cd, -18.0, +18.0, 0.0, clip_d, 0.0, 8.0)
    # Cổ bản lề (Z = 8.0..14.0)
    extrude_box(inv, cd, -15.0, +15.0, 5.0, 19.0, 8.0, 14.0)
    # Đầu camera chính (Z = 14.0..43.0)
    extrude_box(inv, cd, -cam_w / 2, cam_w / 2, 0.0, 24.0, 14.0, total_h)
    # Lỗ ren 1/4"-20 (Ø6.35 mm, sâu 6 mm) dưới đáy chân đế để bắt gá Eye-to-Hand
    cut_cyl_holes_at_z(inv, cd, 0.0, [(0.0, 12.0, 6.35)], depth_mm=6.0, inward_negative_z=False)
    apply_appearance(inv, doc, ["Smooth - Black", "Plastic - Matte (Black)", "Dark Gray"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    return finalize_part(inv, doc, "Cam_Logitech_C930e", (cam_w, clip_d, total_h))


def main() -> int:
    ensure_cad_dirs()
    print("=== LÔ 4: VẼ 2 LINH KIỆN CUỐI (PIN 4S & LOGITECH C930E) TRÊN INVENTOR 2027 (100% MM) ===")
    inv = connect_inventor(visible=True, launch_if_closed=True)
    builders = [build_battery_4s_21700, build_cam_logitech_c930e]
    results = [fn(inv) for fn in builders]
    print(f"Hoàn tất Lô 4: {len(results)}/{len(builders)} chi tiết đạt chuẩn.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
