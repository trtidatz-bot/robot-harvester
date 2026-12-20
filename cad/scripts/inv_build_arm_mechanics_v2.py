"""
Dựng đầy đủ các chi tiết cơ khí truyền động, khớp nối và trục chốt
của cụm cánh tay EEZYbotARM MK2 trên Autodesk Inventor 2027 (100% đơn vị mm):

1.  Arm_Shoulder_Drive_Coupler.ipt : Khớp nối trục Ø8 Motor Vai -> Arm_Link1_Upper_310
2.  Arm_Elbow_Drive_Crank_75.ipt   : Tay đòn chủ động 75 mm trên trục Ø8 Motor Khuỷu
3.  Arm_Elbow_Pushrod_310.ipt      : Thanh truyền đẩy khuỷu L1 = 310 mm (+ 2x 624ZZ)
4.  Arm_Elbow_Rocker_35.ipt        : Khớp bẩy trung gian 35 mm giữ phương đứng bình hành tại khuỷu
5.  Gripper_Servo_Horn_1Arm.ipt    : Tay đòn servo MG996R (R = 14 mm)
6.  Gripper_Drive_Yoke.ipt         : Con trượt chữ T (Scotch Yoke) chia lực đều 2 ngàm kẹp
7.  Gripper_Push_Link.ipt          : Thanh kéo truyền động ngàm kẹp (L = 18 mm)
8.  Arm_Pin_8mm_30 / _46 / _32     : Trục chốt thép inox Ø8 mm cho các khớp chính
9.  Arm_Pin_4mm_18 / Arm_Pin_3mm_16: Chốt inox Ø4 mm (bình hành) & Ø3 mm (ngàm kẹp)
"""

from __future__ import annotations

import argparse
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
    extrude_box,
    extrude_cyl,
    get_xy_plane_at,
    set_iso_view,
)
from inv_curve_helpers import (  # noqa: E402
    apply_petg_appearance,
    draw_dogbone_link_2d,
    draw_rounded_rect_2d,
    draw_stadium_slot_2d,
    extrude_sketch_at_z,
    get_xz_plane_at,
    get_yz_plane_at,
    verify_and_export_part,
)
from inventor_bridge import (  # noqa: E402
    K_CUT_OPERATION,
    K_POSITIVE_EXTENT_DIRECTION,
    add_circle,
    add_user_param,
    connect_inventor,
    ensure_cad_dirs,
    new_part_mm,
    pt3d,
)

B608_OD = 22.2
B608_D = 7.2
B624_OD = 13.2
B624_D = 5.2
M3_CLEAR_D = 3.4
SHAFT_8_FIT = 8.1
SHAFT_4_CLEAR = 4.2


def build_shoulder_drive_coupler(inv: Any) -> dict[str, Any]:
    """1. Khớp nối trục Motor Vai (Ø8 -> Link1), cao 26 mm (dy = +5..+31)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    add_user_param(cd, "Flange_OD", 38.0, "Đường kính bích nối Link1 (mm)")
    add_user_param(cd, "Coupler_Height", 26.0, "Chiều cao khớp nối (mm)")
    set_iso_view(inv)

    extrude_cyl(inv, cd, 0.0, 0.0, 38.0, 0.0, 6.0)
    extrude_cyl(inv, cd, 0.0, 0.0, 22.0, 6.0, 26.0)

    coupler_holes = [
        (0.0, 0.0, SHAFT_8_FIT),
        (0.0, +13.0, M3_CLEAR_D),
        (+13.0 * math.cos(math.radians(30)), -13.0 * math.sin(math.radians(30)), M3_CLEAR_D),
        (-13.0 * math.cos(math.radians(30)), -13.0 * math.sin(math.radians(30)), M3_CLEAR_D),
    ]
    cut_cyl_holes_xy(inv, cd, coupler_holes)

    # Lỗ vít hãm M3 xuyên ngang cổ trục tại Z = 20 mm
    sk_set = cd.Sketches.Add(get_yz_plane_at(cd, 11.0))
    ps = sk_set.ModelToSketchSpace(pt3d(inv, 11.0, 0.0, 20.0))
    add_circle(sk_set, ps.X * 10.0, ps.Y * 10.0, 3.1)
    extrude_sketch_at_z(cd, sk_set, 12.0, op=K_CUT_OPERATION, symmetric=True)

    apply_petg_appearance(inv, doc, "gray")
    return verify_and_export_part(inv, doc, "Arm_Shoulder_Drive_Coupler", (38.0, 38.0, 26.0), tol_mm=1.0)


def build_elbow_drive_crank_75(inv: Any) -> dict[str, Any]:
    """2. Tay đòn chủ động khuỷu dài 75 mm gắn trục Ø8 Motor 2."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    crank_len = 75.0
    add_user_param(cd, "Crank_Length", crank_len, "Chiều dài tâm-tâm tay đòn khuỷu (mm)")
    set_iso_view(inv)

    sk = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_dogbone_link_2d(inv, sk, 0.0, 0.0, 16.0, -crank_len, 0.0, 11.0)
    extrude_sketch_at_z(cd, sk, 7.5)
    # Cổ hub kẹp trục motor cao 9.5 mm (dy = -31..-21.5)
    extrude_cyl(inv, cd, 0.0, 0.0, 22.0, 0.0, 9.5)

    # Rãnh giảm nhẹ ở giữa thân
    sk_sl = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_stadium_slot_2d(inv, sk_sl, -52.0, 0.0, -26.0, 0.0, 4.0)
    extrude_sketch_at_z(cd, sk_sl, 8.0, op=K_CUT_OPERATION, through_all=True)

    cut_cyl_holes_xy(inv, cd, [(0.0, 0.0, SHAFT_8_FIT), (-crank_len, 0.0, SHAFT_4_CLEAR)])
    cut_cyl_holes_at_z(inv, cd, 7.5, [(-crank_len, 0.0, B624_OD)], depth_mm=B624_D)

    # Lỗ vít hãm M3 tại Z = 5 mm từ mặt trên cổ
    sk_set = cd.Sketches.Add(get_xz_plane_at(cd, 11.0))
    ps = sk_set.ModelToSketchSpace(pt3d(inv, 0.0, 11.0, 5.0))
    add_circle(sk_set, ps.X * 10.0, ps.Y * 10.0, 3.1)
    extrude_sketch_at_z(cd, sk_set, 12.0, op=K_CUT_OPERATION, symmetric=True)

    apply_petg_appearance(inv, doc, "orange")
    return verify_and_export_part(inv, doc, "Arm_Elbow_Drive_Crank_75", (102.0, 32.0, 9.5), tol_mm=1.0)


def build_elbow_pushrod_310(inv: Any) -> dict[str, Any]:
    """3. Thanh truyền đẩy khuỷu L1 = 310 mm nối Drive Crank -> Link2 cổ ngỗng."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    length_mm, rod_t = 310.0, 6.0
    add_user_param(cd, "Pushrod_Length", length_mm, "Chiều dài tâm-tâm thanh đẩy khuỷu (mm)")
    set_iso_view(inv)

    sk = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_dogbone_link_2d(inv, sk, 0.0, 0.0, 11.0, length_mm, 0.0, 11.0)
    extrude_sketch_at_z(cd, sk, rod_t)

    sk_sl = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    step = (length_mm - 60.0) / 4.0
    for i in range(4):
        xc = 30.0 + (i + 0.5) * step
        draw_stadium_slot_2d(inv, sk_sl, xc - 14.0, 0.0, xc + 14.0, 0.0, 3.5)
    extrude_sketch_at_z(cd, sk_sl, rod_t, op=K_CUT_OPERATION, through_all=True)

    cut_cyl_holes_xy(inv, cd, [(0.0, 0.0, SHAFT_4_CLEAR), (length_mm, 0.0, SHAFT_4_CLEAR)])
    cut_cyl_holes_at_z(inv, cd, rod_t, [(0.0, 0.0, B624_OD), (length_mm, 0.0, B624_OD)], depth_mm=4.5)

    apply_petg_appearance(inv, doc, "gray")
    return verify_and_export_part(inv, doc, "Arm_Elbow_Pushrod_310", (length_mm + 22.0, 22.0, rod_t), tol_mm=1.0)


def build_elbow_rocker_35(inv: Any) -> dict[str, Any]:
    """4. Khớp bẩy bình hành trung gian 35 mm tại khuỷu (lỗ 608ZZ + lỗ 624ZZ + 2 lỗ M3 phụ)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    rock_t = 7.0
    add_user_param(cd, "Para_Offset", 35.0, "Khoảng cách offset bình hành (mm)")
    set_iso_view(inv)

    sk = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_dogbone_link_2d(inv, sk, 0.0, 0.0, 15.0, 0.0, 35.0, 10.5)
    extrude_sketch_at_z(cd, sk, rock_t)

    # Tai ngang phụ ở Y = +18 mm (2 lỗ M3 tại +-9.5, +18)
    extrude_box(inv, cd, -14.0, +14.0, 14.0, 22.0, 0.0, rock_t)

    cut_cyl_holes_xy(
        inv, cd,
        [(0.0, 0.0, 8.2), (0.0, 35.0, SHAFT_4_CLEAR), (-9.5, 18.0, M3_CLEAR_D), (+9.5, 18.0, M3_CLEAR_D)],
    )
    cut_cyl_holes_at_z(inv, cd, rock_t, [(0.0, 0.0, B608_OD)], depth_mm=rock_t)
    cut_cyl_holes_at_z(inv, cd, rock_t, [(0.0, 35.0, B624_OD)], depth_mm=5.2)

    apply_petg_appearance(inv, doc, "gray")
    return verify_and_export_part(inv, doc, "Arm_Elbow_Rocker_35", (30.0, 60.5, rock_t), tol_mm=1.0)


def build_gripper_servo_horn_1arm(inv: Any) -> dict[str, Any]:
    """5. Tay đòn servo MG996R R = 15 mm (dày 2.5 mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    set_iso_view(inv)

    sk = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_dogbone_link_2d(inv, sk, 0.0, 0.0, 6.5, 15.0, 0.0, 4.5)
    extrude_sketch_at_z(cd, sk, 2.5)
    cut_cyl_holes_xy(inv, cd, [(0.0, 0.0, 5.9), (15.0, 0.0, 3.2)])

    apply_petg_appearance(inv, doc, "gray")
    return verify_and_export_part(inv, doc, "Gripper_Servo_Horn_1Arm", (26.0, 13.0, 2.5), tol_mm=0.6)


def build_gripper_drive_yoke(inv: Any) -> dict[str, Any]:
    """6. Con trượt chữ T (Scotch Yoke) chia lực đối xứng 2 ngàm kẹp (dày 2.8 mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    set_iso_view(inv)

    sk_bar = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_dogbone_link_2d(inv, sk_bar, 0.0, -5.0, 4.5, 0.0, +5.0, 4.5)
    extrude_sketch_at_z(cd, sk_bar, 2.8)

    sk_t = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_dogbone_link_2d(inv, sk_t, 0.0, 0.0, 4.5, +8.0, 0.0, 4.5)
    extrude_sketch_at_z(cd, sk_t, 2.8)

    sk_slot = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_stadium_slot_2d(inv, sk_slot, +5.0, -2.5, +5.0, +2.5, 1.65)
    extrude_sketch_at_z(cd, sk_slot, 2.8, op=K_CUT_OPERATION, through_all=True)

    cut_cyl_holes_xy(inv, cd, [(0.0, -5.0, 3.2), (0.0, +5.0, 3.2)])
    apply_petg_appearance(inv, doc, "orange")
    return verify_and_export_part(inv, doc, "Gripper_Drive_Yoke", (17.0, 19.0, 2.8), tol_mm=0.8)


def build_gripper_push_link(inv: Any) -> dict[str, Any]:
    """7. Thanh kéo truyền động ngàm kẹp (L = 18 mm, dày 2.5 mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    set_iso_view(inv)

    sk = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_dogbone_link_2d(inv, sk, 0.0, 0.0, 4.0, 18.0, 0.0, 4.0)
    extrude_sketch_at_z(cd, sk, 2.5)
    cut_cyl_holes_xy(inv, cd, [(0.0, 0.0, 3.2), (18.0, 0.0, 3.2)])

    apply_petg_appearance(inv, doc, "gray")
    return verify_and_export_part(inv, doc, "Gripper_Push_Link", (26.0, 8.0, 2.5), tol_mm=0.6)


def _build_steel_pin(inv: Any, name: str, d_mm: float, length_mm: float) -> dict[str, Any]:
    """Trục chốt thép inox (Z = 0..length_mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    add_user_param(cd, "Pin_Diameter", d_mm, "Đường kính trục chốt (mm)")
    add_user_param(cd, "Pin_Length", length_mm, "Chiều dài trục chốt (mm)")
    set_iso_view(inv)

    extrude_cyl(inv, cd, 0.0, 0.0, d_mm, 0.0, length_mm)
    apply_appearance(inv, doc, ["Steel - Polished", "Stainless Steel", "Chrome - Polished"])
    return verify_and_export_part(inv, doc, name, (d_mm, d_mm, length_mm), tol_mm=0.3)


def main() -> int:
    parser = argparse.ArgumentParser(description="Dựng chi tiết truyền động & cảm biến cánh tay MK2.")
    parser.add_argument("--only", type=str, default="", help="Lọc chi tiết theo tên.")
    args = parser.parse_args()

    ensure_cad_dirs()
    print("=== DỰNG 13 CHI TIẾT TRUYỀN ĐỘNG & CHỐT TRỤC CÁNH TAY MK2 ===")
    inv = connect_inventor(visible=True, launch_if_closed=True)
    builders = [
        ("Arm_Shoulder_Drive_Coupler", build_shoulder_drive_coupler),
        ("Arm_Elbow_Drive_Crank_75", build_elbow_drive_crank_75),
        ("Arm_Elbow_Pushrod_310", build_elbow_pushrod_310),
        ("Arm_Elbow_Rocker_35", build_elbow_rocker_35),
        ("Gripper_Servo_Horn_1Arm", build_gripper_servo_horn_1arm),
        ("Gripper_Drive_Yoke", build_gripper_drive_yoke),
        ("Gripper_Push_Link", build_gripper_push_link),
        ("Arm_Pin_8mm_30", lambda i: _build_steel_pin(i, "Arm_Pin_8mm_30", 8.0, 30.0)),
        ("Arm_Pin_8mm_40", lambda i: _build_steel_pin(i, "Arm_Pin_8mm_40", 8.0, 40.0)),
        ("Arm_Pin_8mm_46", lambda i: _build_steel_pin(i, "Arm_Pin_8mm_46", 8.0, 46.0)),
        ("Arm_Pin_8mm_32", lambda i: _build_steel_pin(i, "Arm_Pin_8mm_32", 8.0, 32.0)),
        ("Arm_Pin_4mm_18", lambda i: _build_steel_pin(i, "Arm_Pin_4mm_18", 4.0, 18.0)),
        ("Arm_Pin_3mm_16", lambda i: _build_steel_pin(i, "Arm_Pin_3mm_16", 3.0, 16.0)),
    ]
    selected = [(n, fn) for n, fn in builders if not args.only or args.only.lower() in n.lower()]
    results = [fn(inv) for _, fn in selected]
    print(f"\nHoàn tất cụm truyền động cánh tay: {len(results)}/{len(selected)} chi tiết đạt chuẩn Inventor 2027.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
