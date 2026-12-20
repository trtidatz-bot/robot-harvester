"""
Lô 1 (8 chi tiết): Tự động vẽ trực quan nhóm Cơ khí & Động cơ trên Autodesk Inventor 2027.
1. NEMA17_Planetary_1_14   (42HS4013A4-XG14, BOM 1.04a/b)
2. NEMA17_17HS4401         (17HS4401-22B, BOM 1.05)
3. Servo_MG996R            (BOM 1.08)
4. GT2_Pulley_20T          (BOM 2.01)
5. GT2_Pulley_60T          (BOM 2.01)
6. GT2_Belt_280            (Đai vòng kín 2GT-280, BOM 2.01)
7. Thrust_Bearing_51106    (30x47x11 mm, BOM 2.02)
8. Bearing_624ZZ           (4x13x5 mm, BOM 2.03)
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Any

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from inv_common import (  # noqa: E402
    apply_appearance,
    cut_cyl_holes_at_z,
    cut_cyl_holes_xy,
    draw_closed_polygon_2d,
    extrude_annulus,
    extrude_box,
    extrude_cyl,
    finalize_part,
    get_xy_plane_at,
    set_iso_view,
)
from inventor_bridge import (  # noqa: E402
    K_CUT_OPERATION,
    K_JOIN_OPERATION,
    K_POSITIVE_EXTENT_DIRECTION,
    _db_len,
    add_user_param,
    connect_inventor,
    ensure_cad_dirs,
    new_part_mm,
    step_refresh,
)


def build_nema17_planetary(inv: Any) -> dict[str, Any]:
    """1. NEMA 17 + Hộp số hành tinh 1:14 (42HS4013A4-XG14)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    flange = 42.3
    motor_l, gear_l = 40.0, 34.0
    boss_d, boss_h = 22.0, 2.0
    shaft_d, shaft_l = 8.0, 20.0
    pcd_half = 15.5

    add_user_param(cd, "Flange_Size", flange, "Mặt bích NEMA 17 (mm)")
    add_user_param(cd, "Motor_Length", motor_l, "Thân motor 42HS4013A4 (mm)")
    add_user_param(cd, "Gearbox_Length", gear_l, "Hộp số hành tinh 1:14 (mm)")
    add_user_param(cd, "Shaft_Diameter", shaft_d, "Trục ra hộp số (mm)")
    add_user_param(cd, "Shaft_Length", shaft_l, "Chiều dài trục ra (mm)")

    set_iso_view(inv)
    extrude_box(inv, cd, -flange / 2, flange / 2, -flange / 2, flange / 2, -motor_l - gear_l, -gear_l)
    extrude_box(inv, cd, -flange / 2, flange / 2, -flange / 2, flange / 2, -gear_l, 0.0)
    extrude_cyl(inv, cd, 0.0, 0.0, boss_d, 0.0, boss_h)
    extrude_cyl(inv, cd, 0.0, 0.0, shaft_d, 0.0, shaft_l)
    m3_holes = [
        (-pcd_half, -pcd_half, 3.0),
        (+pcd_half, -pcd_half, 3.0),
        (-pcd_half, +pcd_half, 3.0),
        (+pcd_half, +pcd_half, 3.0),
    ]
    cut_cyl_holes_at_z(inv, cd, 0.0, m3_holes, depth_mm=5.0, inward_negative_z=True)
    apply_appearance(inv, doc, ["Steel - Black Oxide", "Smooth - Black", "Dark Gray", "Black"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    return finalize_part(inv, doc, "NEMA17_Planetary_1_14", (flange, flange, motor_l + gear_l + shaft_l))


def build_nema17_17hs4401(inv: Any) -> dict[str, Any]:
    """2. NEMA 17 17HS4401-22B (42.3 x 42.3 x 40 mm, trục Ø5 mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    flange = 42.3
    motor_l = 40.0
    boss_d, boss_h = 22.0, 2.0
    shaft_d, shaft_l = 5.0, 24.0
    pcd_half = 15.5

    add_user_param(cd, "Flange_Size", flange, "Mặt bích NEMA 17 (mm)")
    add_user_param(cd, "Motor_Length", motor_l, "Chiều dài thân 17HS4401 (mm)")
    add_user_param(cd, "Shaft_Diameter", shaft_d, "Đường kính trục (mm)")
    add_user_param(cd, "Shaft_Length", shaft_l, "Chiều dài trục (mm)")

    set_iso_view(inv)
    extrude_box(inv, cd, -flange / 2, flange / 2, -flange / 2, flange / 2, -motor_l, 0.0)
    extrude_cyl(inv, cd, 0.0, 0.0, boss_d, 0.0, boss_h)
    extrude_cyl(inv, cd, 0.0, 0.0, shaft_d, 0.0, shaft_l)
    m3_holes = [
        (-pcd_half, -pcd_half, 3.0),
        (+pcd_half, -pcd_half, 3.0),
        (-pcd_half, +pcd_half, 3.0),
        (+pcd_half, +pcd_half, 3.0),
    ]
    cut_cyl_holes_at_z(inv, cd, 0.0, m3_holes, depth_mm=4.5, inward_negative_z=True)
    apply_appearance(inv, doc, ["Smooth - Black", "Dark Gray", "Black"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    return finalize_part(inv, doc, "NEMA17_17HS4401", (flange, flange, motor_l + shaft_l))


def build_servo_mg996r(inv: Any) -> dict[str, Any]:
    """3. Servo MG996R (40 x 20 x 43 mm, tai gá 54.5 mm, trục Ø6 mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    body_l, body_w, body_h = 40.0, 20.0, 43.0
    tab_l, tab_t, tab_z0 = 54.5, 2.5, 27.5
    shaft_x, shaft_d, shaft_h = 10.0, 6.0, 5.0

    add_user_param(cd, "Body_Length", body_l, "Chiều dài thân servo (mm)")
    add_user_param(cd, "Body_Width", body_w, "Bề rộng thân servo (mm)")
    add_user_param(cd, "Body_Height", body_h, "Chiều cao thân servo (mm)")
    add_user_param(cd, "Tab_Span", tab_l, "Phủ bì 2 tai bắt ốc (mm)")

    set_iso_view(inv)
    extrude_box(inv, cd, -body_l / 2, body_l / 2, -body_w / 2, body_w / 2, 0.0, body_h)
    extrude_box(inv, cd, -tab_l / 2, tab_l / 2, -body_w / 2, body_w / 2, tab_z0, tab_z0 + tab_t)
    extrude_cyl(inv, cd, shaft_x, 0.0, shaft_d, body_h, body_h + shaft_h)
    tab_holes = [
        (-24.75, -5.0, 4.2),
        (-24.75, +5.0, 4.2),
        (+24.75, -5.0, 4.2),
        (+24.75, +5.0, 4.2),
    ]
    cut_cyl_holes_xy(inv, cd, tab_holes)
    apply_appearance(inv, doc, ["Plastic - Matte (Black)", "Smooth - Black", "Black", "Dark Gray"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    return finalize_part(inv, doc, "Servo_MG996R", (tab_l, body_w, body_h + shaft_h))


def build_gt2_pulley_20t(inv: Any) -> dict[str, Any]:
    """4. Puly GT2 20T lỗ trục 5 mm (OD gờ 16 mm, cao 16 mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    flange_d, tooth_d, bore_d, total_h = 16.0, 12.2, 5.0, 16.0

    add_user_param(cd, "Flange_OD", flange_d, "Đường kính gờ/cổ puly 20T (mm)")
    add_user_param(cd, "Tooth_OD", tooth_d, "Đường kính phần răng GT2 20T (mm)")
    add_user_param(cd, "Bore_D", bore_d, "Lỗ trục puly (mm)")
    add_user_param(cd, "Total_Height", total_h, "Chiều cao tổng puly 20T (mm)")

    set_iso_view(inv)
    extrude_cyl(inv, cd, 0.0, 0.0, flange_d, 0.0, 8.5)
    extrude_cyl(inv, cd, 0.0, 0.0, tooth_d, 8.5, 15.0)
    extrude_cyl(inv, cd, 0.0, 0.0, flange_d, 15.0, total_h)
    cut_cyl_holes_xy(inv, cd, [(0.0, 0.0, bore_d)])
    apply_appearance(inv, doc, ["Aluminum - Polished", "Aluminum - Flat", "Steel - Polished"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    return finalize_part(inv, doc, "GT2_Pulley_20T", (flange_d, flange_d, total_h))


def build_gt2_pulley_60t(inv: Any) -> dict[str, Any]:
    """5. Puly GT2 60T lỗ trục 5 mm (OD gờ 42 mm, cao 18 mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    hub_d, flange_d, tooth_d, bore_d, total_h = 22.0, 42.0, 37.7, 5.0, 18.0

    add_user_param(cd, "Hub_OD", hub_d, "Đường kính cổ boss puly 60T (mm)")
    add_user_param(cd, "Flange_OD", flange_d, "Đường kính gờ puly 60T (mm)")
    add_user_param(cd, "Tooth_OD", tooth_d, "Đường kính phần răng GT2 60T (mm)")
    add_user_param(cd, "Bore_D", bore_d, "Lỗ trục puly (mm)")
    add_user_param(cd, "Total_Height", total_h, "Chiều cao tổng puly 60T (mm)")

    set_iso_view(inv)
    extrude_cyl(inv, cd, 0.0, 0.0, hub_d, 0.0, 8.5)
    extrude_cyl(inv, cd, 0.0, 0.0, flange_d, 8.5, 10.0)
    extrude_cyl(inv, cd, 0.0, 0.0, tooth_d, 10.0, 16.5)
    extrude_cyl(inv, cd, 0.0, 0.0, flange_d, 16.5, total_h)
    cut_cyl_holes_xy(inv, cd, [(0.0, 0.0, bore_d)])
    apply_appearance(inv, doc, ["Aluminum - Polished", "Aluminum - Flat", "Steel - Polished"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    return finalize_part(inv, doc, "GT2_Pulley_60T", (flange_d, flange_d, total_h))


def build_gt2_belt_280(inv: Any) -> dict[str, Any]:
    """6. Đai vòng kín 2GT-280 bản 6 mm, dựng tại khoảng cách tâm chuẩn C = 99.2 mm."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    c_dist = 99.2
    r1_pitch, r2_pitch = 6.366, 19.099
    belt_t, belt_w = 1.4, 6.0
    r1_out, r2_out = r1_pitch + belt_t / 2.0, r2_pitch + belt_t / 2.0
    r1_in, r2_in = r1_pitch - belt_t / 2.0, r2_pitch - belt_t / 2.0

    add_user_param(cd, "Center_Distance", c_dist, "Khoảng cách tâm 20T-60T (mm)")
    add_user_param(cd, "Belt_Thickness", belt_t, "Độ dày dây đai GT2 (mm)")
    add_user_param(cd, "Belt_Width", belt_w, "Bản rộng dây đai (mm)")

    sin_a = (r2_pitch - r1_pitch) / c_dist
    cos_a = math.sqrt(1.0 - sin_a * sin_a)

    set_iso_view(inv)
    # Khối bao ngoài: 2 trụ ngoài + hình thang tiếp tuyến nối 4 tiếp điểm ngoài
    extrude_cyl(inv, cd, 0.0, 0.0, 2.0 * r1_out, 0.0, belt_w)
    extrude_cyl(inv, cd, c_dist, 0.0, 2.0 * r2_out, 0.0, belt_w)

    outer_quad = [
        (-r1_out * sin_a, +r1_out * cos_a),
        (c_dist - r2_out * sin_a, +r2_out * cos_a),
        (c_dist - r2_out * sin_a, -r2_out * cos_a),
        (-r1_out * sin_a, -r1_out * cos_a),
    ]
    sk_out = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_closed_polygon_2d(inv, sk_out, outer_quad)
    ext_out = cd.Features.ExtrudeFeatures.CreateExtrudeDefinition(
        sk_out.Profiles.AddForSolid(), K_JOIN_OPERATION
    )
    ext_out.SetDistanceExtent(_db_len(belt_w), K_POSITIVE_EXTENT_DIRECTION)
    cd.Features.ExtrudeFeatures.Add(ext_out)

    # Cắt rỗng bên trong: cắt 2 lỗ tròn trong + hình thang tiếp tuyến trong
    cut_cyl_holes_xy(inv, cd, [(0.0, 0.0, 2.0 * r1_in), (c_dist, 0.0, 2.0 * r2_in)])
    inner_quad = [
        (-r1_in * sin_a, +r1_in * cos_a),
        (c_dist - r2_in * sin_a, +r2_in * cos_a),
        (c_dist - r2_in * sin_a, -r2_in * cos_a),
        (-r1_in * sin_a, -r1_in * cos_a),
    ]
    sk_in = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_closed_polygon_2d(inv, sk_in, inner_quad)
    ext_in = cd.Features.ExtrudeFeatures.CreateExtrudeDefinition(
        sk_in.Profiles.AddForSolid(), K_CUT_OPERATION
    )
    ext_in.SetThroughAllExtent(K_POSITIVE_EXTENT_DIRECTION)
    cd.Features.ExtrudeFeatures.Add(ext_in)

    apply_appearance(inv, doc, ["Rubber - Black", "Rubber, Black", "Smooth - Black", "Black"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    exp_x = r1_out + c_dist + r2_out
    exp_y = 2.0 * r2_out
    return finalize_part(inv, doc, "GT2_Belt_280", (exp_x, exp_y, belt_w), tol_mm=0.5)


def build_thrust_bearing_51106(inv: Any) -> dict[str, Any]:
    """7. Vòng bi chà mâm xoay 51106 (30 x 47 x 11 mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    id_mm, od_mm, h_mm = 30.0, 47.0, 11.0

    add_user_param(cd, "Bearing_ID", id_mm, "Lỗ trong vòng bi chà 51106 (mm)")
    add_user_param(cd, "Bearing_OD", od_mm, "Đường kính ngoài 51106 (mm)")
    add_user_param(cd, "Bearing_Height", h_mm, "Chiều cao tổng 51106 (mm)")

    set_iso_view(inv)
    extrude_annulus(inv, cd, 0.0, 0.0, od_mm, id_mm, 0.0, 3.2)
    extrude_annulus(inv, cd, 0.0, 0.0, 45.0, 32.0, 3.2, 7.8)
    extrude_annulus(inv, cd, 0.0, 0.0, od_mm, id_mm, 7.8, h_mm)
    apply_appearance(inv, doc, ["Steel - Polished", "Steel, Polished", "Stainless Steel"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    return finalize_part(inv, doc, "Thrust_Bearing_51106", (od_mm, od_mm, h_mm))


def build_bearing_624zz(inv: Any) -> dict[str, Any]:
    """8. Bạc đạn 624ZZ (4 x 13 x 5 mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    id_mm, od_mm, w_mm = 4.0, 13.0, 5.0

    add_user_param(cd, "Bearing_ID", id_mm, "Lỗ trục 624ZZ (mm)")
    add_user_param(cd, "Bearing_OD", od_mm, "Đường kính ngoài 624ZZ (mm)")
    add_user_param(cd, "Bearing_Width", w_mm, "Bề dày 624ZZ (mm)")

    set_iso_view(inv)
    extrude_annulus(inv, cd, 0.0, 0.0, od_mm, 10.6, -w_mm / 2, +w_mm / 2)
    extrude_annulus(inv, cd, 0.0, 0.0, 6.8, id_mm, -w_mm / 2, +w_mm / 2)
    extrude_annulus(inv, cd, 0.0, 0.0, 10.9, 6.5, -w_mm / 2 + 0.35, +w_mm / 2 - 0.35)
    apply_appearance(inv, doc, ["Steel - Polished", "Steel, Polished", "Stainless Steel"])
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    return finalize_part(inv, doc, "Bearing_624ZZ", (od_mm, od_mm, w_mm))


def main() -> int:
    ensure_cad_dirs()
    print("=== LÔ 1: VẼ 8 LINH KIỆN CƠ KHÍ & ĐỘNG CƠ TRÊN INVENTOR 2027 (100% MM) ===")
    inv = connect_inventor(visible=True, launch_if_closed=True)
    builders = [
        build_nema17_planetary,
        build_nema17_17hs4401,
        build_servo_mg996r,
        build_gt2_pulley_20t,
        build_gt2_pulley_60t,
        build_gt2_belt_280,
        build_thrust_bearing_51106,
        build_bearing_624zz,
    ]
    results = [fn(inv) for fn in builders]
    print(f"Hoàn tất Lô 1: {len(results)}/{len(builders)} chi tiết đạt chuẩn.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
