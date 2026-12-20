"""
Tự động dựng trọn bộ 9 chi tiết Trụ nâng & Cánh tay EEZYbotARM MK2 thế hệ mới
trên Autodesk Inventor 2027 (100% đơn vị mm):
  - H_tower = 470 mm (2 đoạn 235 + 235 mm) -> Z_sh = 150 + 470 + 55 = 675 mm tại (X=0, Y=+125)
  - L1 = 310 mm, L2 = 345 mm (gập sâu theta2 = -112 deg), L_grip = 105 mm (ngàm chữ C Ø80 mm)

Danh sách 9 chi tiết:
1. Tower_Lower_235.ipt          (140 x 140 x 235 mm, 4 gân cung lõm, 4 cửa sổ stadium)
2. Tower_Upper_235.ipt          (235 mm + cánh gá motor GT2 C=99.2 mm có rãnh trượt stadium)
3. Arm_Turntable_Shoulder_Hub.ipt (Mâm xoay Ø108 + 2 má vòm R28 NEMA17 1:14, Z_sh=55 mm)
4. Arm_Link1_Upper_310.ipt      (L1=310 mm dogbone thuôn cong, 5 rãnh stadium, hốc 608ZZ/624ZZ)
5. Arm_Link2_Forearm_345.ipt    (L2=345 mm dogbone + càng cổ ngỗng 75 mm, 6 rãnh stadium)
6. Arm_Parallelogram_Rod_310.ipt (Thanh bình hành 310 mm dogbone mảnh + 624ZZ)
7. Arm_Parallelogram_Rod_345.ipt (Thanh bình hành 345 mm dogbone mảnh + 624ZZ)
8. Arm_Wrist_Gripper_105.ipt    (Khung cổ tay L_grip=105 mm, gá MG996R hàm kẹp)
9. Gripper_Jaw_C_Curved.ipt     (Ngàm chữ C lưỡi liềm cong R47/R57 ôm trái Ø80 mm + EVA)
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
    cut_cyl_holes_at_z,
    cut_cyl_holes_xy,
    extrude_annulus,
    extrude_box,
    extrude_cyl,
    get_xy_plane_at,
    set_iso_view,
)
from inv_curve_helpers import (  # noqa: E402
    add_arc_3pt_endpoints,
    apply_petg_appearance,
    draw_c_jaw_2d,
    draw_concave_gusset_3d_pts,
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
    K_JOIN_OPERATION,
    K_NEGATIVE_EXTENT_DIRECTION,
    K_POSITIVE_EXTENT_DIRECTION,
    K_SYMMETRIC_EXTENT_DIRECTION,
    _db_len,
    add_circle,
    add_user_param,
    connect_inventor,
    ensure_cad_dirs,
    new_part_mm,
    pt2d,
    pt3d,
    step_refresh,
)

# ==============================================================================
# THÔNG SỐ THAM SỐ HÓA TRỤ & CÁNH TAY MK2 (100% ĐƠN VỊ MM)
# ==============================================================================

TOWER_SECTION = 110.0
TOWER_HALF = TOWER_SECTION / 2.0      # 55.0
TOWER_SEG_H = 235.0                   # 235 + 235 = 470 mm
GT2_CENTER_DIST = 99.2                # Khoảng cách tâm 20T-60T (đai 2GT-280)

HUB_SHOULDER_Z = 50.0                 # Hub ngồi trên 51106 tại Z=625 -> Z_sh = 625 + 50 = 675 mm
L1_MM = 310.0
L2_MM = 345.0
L_GRIP_MM = 105.0
PARA_OFFSET = 35.0

# Dung sai PETG (Mục 5 cad-inventor)
B608_OD = 22.2
B608_D = 7.2
B624_OD = 13.2
B624_D = 5.2
B51106_OD = 47.2
B51106_ID = 30.4
M4_CLEAR_D = 4.4
M3_CLEAR_D = 3.4
M3_INSERT_D = 4.1
SHAFT_8_D = 8.2
SHAFT_4_D = 4.2


def _cut_tower_stadium_windows(inv: Any, cd: Any, z_bot: float, z_top: float) -> None:
    """Khoét 4 cửa sổ giảm trọng lượng hình bầu dục stadium xuyên 2 hướng X và Y."""
    r_win = 13.0
    z0 = z_bot + r_win
    z1 = z_top - r_win

    # Cắt xuyên theo trục X (vẽ trên YZ Plane tại X=0)
    sk_yz = cd.Sketches.Add(get_yz_plane_at(cd, 0.0))
    p1 = sk_yz.ModelToSketchSpace(pt3d(inv, 0.0, 0.0, z0))
    p2 = sk_yz.ModelToSketchSpace(pt3d(inv, 0.0, 0.0, z1))
    draw_stadium_slot_2d(inv, sk_yz, p1.X * 10.0, p1.Y * 10.0, p2.X * 10.0, p2.Y * 10.0, r_win)
    extrude_sketch_at_z(cd, sk_yz, 120.0, op=K_CUT_OPERATION, symmetric=True, through_all=True)

    # Cắt xuyên theo trục Y (vẽ trên XZ Plane tại Y=0)
    sk_xz = cd.Sketches.Add(get_xz_plane_at(cd, 0.0))
    q1 = sk_xz.ModelToSketchSpace(pt3d(inv, 0.0, 0.0, z0))
    q2 = sk_xz.ModelToSketchSpace(pt3d(inv, 0.0, 0.0, z1))
    draw_stadium_slot_2d(inv, sk_xz, q1.X * 10.0, q1.Y * 10.0, q2.X * 10.0, q2.Y * 10.0, r_win)
    extrude_sketch_at_z(cd, sk_xz, 120.0, op=K_CUT_OPERATION, symmetric=True, through_all=True)


def build_tower_lower_235(inv: Any) -> dict[str, Any]:
    """1. Tower_Lower_235.ipt (140 x 140 x 235 mm, 4 gân cung lõm, 4 cửa sổ stadium)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition

    add_user_param(cd, "Tower_Segment_H", TOWER_SEG_H, "Chiều cao đoạn trụ dưới (mm)")
    add_user_param(cd, "Tower_Width", TOWER_SECTION, "Kích thước cột trụ 110x110 mm")

    set_iso_view(inv)

    # 1) Bích đáy 140x140x8 mm (bo góc R14) & bích đỉnh 130x130x8 mm (bo góc R12)
    sk_bot = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_rounded_rect_2d(inv, sk_bot, -70.0, +70.0, -70.0, +70.0, 14.0)
    extrude_sketch_at_z(cd, sk_bot, 8.0)

    sk_col = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_rounded_rect_2d(inv, sk_col, -TOWER_HALF, +TOWER_HALF, -TOWER_HALF, +TOWER_HALF, 12.0)
    extrude_sketch_at_z(cd, sk_col, TOWER_SEG_H)

    sk_top = cd.Sketches.Add(get_xy_plane_at(cd, TOWER_SEG_H - 8.0))
    draw_rounded_rect_2d(inv, sk_top, -65.0, +65.0, -65.0, +65.0, 12.0)
    extrude_sketch_at_z(cd, sk_top, 8.0)

    # 2) Khoang rỗng xuyên tâm cột (92x92 mm bo R8 -> vách dày 9 mm, lỗ đáy Ø46..92)
    sk_bore = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_rounded_rect_2d(inv, sk_bore, -46.0, +46.0, -46.0, +46.0, 8.0)
    extrude_sketch_at_z(cd, sk_bore, TOWER_SEG_H, op=K_CUT_OPERATION, through_all=True)

    # 3) 4 gân tăng cứng cung lõm ở chân trụ (Z = 8..68, nhô ra Y/X = +-55..+-68)
    sk_gy = cd.Sketches.Add(get_yz_plane_at(cd, 0.0))
    draw_concave_gusset_3d_pts(inv, sk_gy, (0, +55, 8), (0, +68, 8), (0, +55, 68), 0.25)
    draw_concave_gusset_3d_pts(inv, sk_gy, (0, -55, 8), (0, -68, 8), (0, -55, 68), 0.25)
    extrude_sketch_at_z(cd, sk_gy, 8.0, symmetric=True)

    sk_gx = cd.Sketches.Add(get_xz_plane_at(cd, 0.0))
    draw_concave_gusset_3d_pts(inv, sk_gx, (+55, 0, 8), (+68, 0, 8), (+55, 0, 68), 0.25)
    draw_concave_gusset_3d_pts(inv, sk_gx, (-55, 0, 8), (-68, 0, 8), (-55, 0, 68), 0.25)
    extrude_sketch_at_z(cd, sk_gx, 8.0, symmetric=True)

    # 4) 4 cửa sổ stadium + lỗ bulông M4 đáy (124x124) và đỉnh (116x116)
    _cut_tower_stadium_windows(inv, cd, 85.0, 185.0)
    bot_holes = [
        (-62.0, -62.0, M4_CLEAR_D), (+62.0, -62.0, M4_CLEAR_D),
        (-62.0, +62.0, M4_CLEAR_D), (+62.0, +62.0, M4_CLEAR_D),
        (-62.0, 0.0, M4_CLEAR_D), (+62.0, 0.0, M4_CLEAR_D),
        (0.0, -62.0, M4_CLEAR_D), (0.0, +62.0, M4_CLEAR_D),
    ]
    cut_cyl_holes_at_z(inv, cd, 8.0, bot_holes, depth_mm=10.0, inward_negative_z=True)

    top_holes = [
        (-58.0, -58.0, M4_CLEAR_D), (+58.0, -58.0, M4_CLEAR_D),
        (-58.0, +58.0, M4_CLEAR_D), (+58.0, +58.0, M4_CLEAR_D),
        (-58.0, 0.0, M4_CLEAR_D), (+58.0, 0.0, M4_CLEAR_D),
        (0.0, -58.0, M4_CLEAR_D), (0.0, +58.0, M4_CLEAR_D),
    ]
    cut_cyl_holes_at_z(inv, cd, TOWER_SEG_H, top_holes, depth_mm=10.0, inward_negative_z=True)

    apply_petg_appearance(inv, doc, "dark")
    return verify_and_export_part(inv, doc, "Tower_Lower_235", (140.0, 140.0, TOWER_SEG_H), tol_mm=1.0)


def build_tower_upper_235(inv: Any) -> dict[str, Any]:
    """2. Tower_Upper_235.ipt (235 mm cao, hốc vòng bi chà 51106 + cánh gá NEMA 17 GT2 C=99.2 mm)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition

    add_user_param(cd, "Tower_Segment_H", TOWER_SEG_H, "Chiều cao đoạn trụ trên (mm)")
    add_user_param(cd, "GT2_Center_Distance", GT2_CENTER_DIST, "Khoảng cách tâm đai GT2 20T-60T (mm)")

    set_iso_view(inv)

    # 1) Bích đáy 130x130x8 + thân cột 110x110 (Z=0..235)
    sk_bot = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_rounded_rect_2d(inv, sk_bot, -65.0, +65.0, -65.0, +65.0, 12.0)
    extrude_sketch_at_z(cd, sk_bot, 8.0)

    sk_col = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_rounded_rect_2d(inv, sk_col, -TOWER_HALF, +TOWER_HALF, -TOWER_HALF, +TOWER_HALF, 12.0)
    extrude_sketch_at_z(cd, sk_col, TOWER_SEG_H)

    # Khoét rỗng phần thân cột phía dưới mặt đỉnh (Z = 0..220), chừa nóc dày 15 mm (Z=220..235)
    sk_bore = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_rounded_rect_2d(inv, sk_bore, -46.0, +46.0, -46.0, +46.0, 8.0)
    extrude_sketch_at_z(cd, sk_bore, TOWER_SEG_H - 15.0, op=K_CUT_OPERATION)

    # 2) Cánh vươn dogbone gá NEMA 17 17HS4401 về phía -Y (bắt đầu từ Y=-50 ngoài lòng trụ tới Y=-99.2, Z_local = 191..197)
    sk_wing = cd.Sketches.Add(get_xy_plane_at(cd, 191.0))
    draw_dogbone_link_2d(inv, sk_wing, 0.0, -50.0, 28.0, 0.0, -GT2_CENTER_DIST, 28.0)
    extrude_sketch_at_z(cd, sk_wing, 6.0)

    # Gân đỡ cung lõm dưới cánh vươn motor xoay (dừng tại Y=-77 để hở 1 mm với thân motor 17HS4401)
    sk_wg = cd.Sketches.Add(get_yz_plane_at(cd, 0.0))
    draw_concave_gusset_3d_pts(
        inv, sk_wg, (0, -55, 191.0), (0, -77.0, 191.0), (0, -55, 145.0), 0.22
    )
    extrude_sketch_at_z(cd, sk_wg, 8.0, symmetric=True)

    # Cửa sổ ngang xuyên vách -Y cho dây đai 2GT-280 (Z_local = 197..218 -> Z_world = 582..603)
    sk_belt_win = cd.Sketches.Add(get_xz_plane_at(cd, -38.0))
    p_bw1 = sk_belt_win.ModelToSketchSpace(pt3d(inv, -26.0, -38.0, 197.0))
    p_bw2 = sk_belt_win.ModelToSketchSpace(pt3d(inv, +26.0, -38.0, 218.0))
    draw_rounded_rect_2d(
        inv, sk_belt_win,
        min(p_bw1.X, p_bw2.X) * 10.0, max(p_bw1.X, p_bw2.X) * 10.0,
        min(p_bw1.Y, p_bw2.Y) * 10.0, max(p_bw1.Y, p_bw2.Y) * 10.0,
        3.0,
    )
    # Cắt xuyên qua vách -Y (Y = -55..-46) bằng cách đùn từ Y=-38 theo hướng -Y (-30 mm)
    extrude_sketch_at_z(cd, sk_belt_win, -30.0, op=K_CUT_OPERATION)

    # Cầu tăng cứng bên trong lòng trụ (Z_local = 179.3..184.3 -> Z_world = 564.3..569.3)
    extrude_box(inv, cd, -46.0, +46.0, -12.0, +12.0, 179.3, 184.3)
    cut_cyl_holes_at_z(
        inv, cd, 184.3,
        [(-8.0, -8.0, M3_CLEAR_D), (+8.0, -8.0, M3_CLEAR_D), (-8.0, +8.0, M3_CLEAR_D), (+8.0, +8.0, M3_CLEAR_D)],
        depth_mm=6.0, inward_negative_z=True,
    )

    # 3) Hốc ép vòng bi chà 51106 (Ø47.2 x 6.0 mm) ở đỉnh Z=235 + lỗ tâm Ø30.4 mm xuyên nóc
    cut_cyl_holes_at_z(inv, cd, TOWER_SEG_H, [(0.0, 0.0, B51106_OD)], depth_mm=6.0, inward_negative_z=True)
    cut_cyl_holes_at_z(inv, cd, TOWER_SEG_H, [(0.0, 0.0, B51106_ID)], depth_mm=20.0, inward_negative_z=True)

    # Lỗ định tâm motor Ø22.5 mm & 4 rãnh trượt stadium căng đai GT2 quanh tâm (0, -99.2) qua tai gá Z=191..197
    cut_cyl_holes_at_z(
        inv, cd, 197.0, [(0.0, -GT2_CENTER_DIST, 22.5)], depth_mm=8.0, inward_negative_z=True
    )
    sk_slots = cd.Sketches.Add(get_xy_plane_at(cd, 197.0))
    for sx in (-15.5, +15.5):
        for sy in (-GT2_CENTER_DIST - 15.5, -GT2_CENTER_DIST + 15.5):
            draw_stadium_slot_2d(inv, sk_slots, sx, sy - 3.0, sx, sy + 3.0, 1.7)
    extrude_sketch_at_z(cd, sk_slots, -8.0, op=K_CUT_OPERATION)

    # 4 cửa sổ stadium + lỗ M4 mặt bích đáy (116x116)
    _cut_tower_stadium_windows(inv, cd, 55.0, 145.0)
    bot_holes = [
        (-58.0, -58.0, M4_CLEAR_D), (+58.0, -58.0, M4_CLEAR_D),
        (-58.0, +58.0, M4_CLEAR_D), (+58.0, +58.0, M4_CLEAR_D),
        (-58.0, 0.0, M4_CLEAR_D), (+58.0, 0.0, M4_CLEAR_D),
        (0.0, -58.0, M4_CLEAR_D), (0.0, +58.0, M4_CLEAR_D),
    ]
    cut_cyl_holes_at_z(inv, cd, 8.0, bot_holes, depth_mm=10.0, inward_negative_z=True)

    apply_petg_appearance(inv, doc, "dark")
    # Phủ bì Y: từ -99.2 - 28 = -127.2 đến +55 (+65 bích) -> ~192.2 mm
    return verify_and_export_part(inv, doc, "Tower_Upper_235", (130.0, 192.2, TOWER_SEG_H), tol_mm=1.5)


def build_turntable_hub(inv: Any) -> dict[str, Any]:
    """
    3. Arm_Turntable_Shoulder_Hub.ipt (Mâm xoay Ø108 + 2 má vòm R28 NEMA 17 1:14,
       trục khớp Vai tại Z_local = 55 mm -> Z_world = 675 mm, trục xoay dọc theo Y).
    """
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition

    add_user_param(cd, "Hub_Disk_D", 108.0, "Đường kính đĩa mâm xoay (mm)")
    add_user_param(cd, "Shoulder_Axis_Z", HUB_SHOULDER_Z, "Cao độ tâm trục Vai trên đỉnh trụ (mm)")
    add_user_param(cd, "Cheek_Gap", 64.0, "Khoảng hở giữa 2 má gối (mm)")

    set_iso_view(inv)

    # 1) Đĩa mâm xoay Ø108 x 12 mm (Z = 0..12, ngồi tại Z_world = 625)
    #    + cổ trục dưới Ø29.6 (Z = -24.5..0) + trục tâm Ø4.95 (Z = -45.0..-24.5) bắt GT2 60T
    extrude_cyl(inv, cd, 0.0, 0.0, 108.0, 0.0, 12.0)
    extrude_cyl(inv, cd, 0.0, 0.0, 29.6, -24.5, 0.0)
    extrude_cyl(inv, cd, 0.0, 0.0, 4.95, -45.0, -24.5)
    # 4 lỗ M3 bắt mặt bích puly 60T (R = 14 mm) xuyên cổ trục dưới
    cut_cyl_holes_at_z(
        inv, cd, -24.5,
        [(-14.0, 0.0, M3_CLEAR_D), (+14.0, 0.0, M3_CLEAR_D), (0.0, -14.0, M3_CLEAR_D), (0.0, +14.0, M3_CLEAR_D)],
        depth_mm=18.0, inward_negative_z=False
    )

    # 2) Hai má đứng lượn vòm bán nguyệt R28 tại tâm (X=0, Z=50) nằm ở Y = -42..-32 và Y = +32..+42
    for y0, direction in ((+32.0, K_POSITIVE_EXTENT_DIRECTION), (-32.0, K_NEGATIVE_EXTENT_DIRECTION)):
        sk_ch = cd.Sketches.Add(get_xz_plane_at(cd, y0))
        # Vẽ mặt cắt má: đáy (-40, 10) -> (+40, 10) -> lên (+28, 50) -> vòm bán nguyệt R28 qua (0, 78) -> (-28, 50) -> đáy
        p_bl = sk_ch.ModelToSketchSpace(pt3d(inv, -40.0, y0, 10.0))
        p_br = sk_ch.ModelToSketchSpace(pt3d(inv, +40.0, y0, 10.0))
        p_mr = sk_ch.ModelToSketchSpace(pt3d(inv, +28.0, y0, HUB_SHOULDER_Z))
        p_top = sk_ch.ModelToSketchSpace(pt3d(inv, 0.0, y0, HUB_SHOULDER_Z + 28.0))
        p_ml = sk_ch.ModelToSketchSpace(pt3d(inv, -28.0, y0, HUB_SHOULDER_Z))

        _, skpt_r, skpt_l = add_arc_3pt_endpoints(sk_ch, p_mr, p_top, p_ml)
        l_bot = sk_ch.SketchLines.AddByTwoPoints(p_bl, p_br)
        sk_ch.SketchLines.AddByTwoPoints(l_bot.EndSketchPoint, skpt_r)
        sk_ch.SketchLines.AddByTwoPoints(skpt_l, l_bot.StartSketchPoint)

        prof_c = sk_ch.Profiles.AddForSolid()
        ext_c = cd.Features.ExtrudeFeatures.CreateExtrudeDefinition(prof_c, K_JOIN_OPERATION)
        ext_c.SetDistanceExtent(_db_len(10.0), direction)
        cd.Features.ExtrudeFeatures.Add(ext_c)

    # Cầu nối ngang giữa 2 má + 2 vấu chặn cơ khí E-Stop (lót EVA 6 mm)
    extrude_box(inv, cd, -40.0, -24.0, -32.0, +32.0, 10.0, 26.0)
    extrude_box(inv, cd, +24.0, +40.0, -32.0, +32.0, 10.0, 26.0)

    # Vấu tai bình hành cố định trên đỉnh má +Y vươn sang Y = +13..+42 tại (X = 0, Z = HUB_SHOULDER_Z + 35 = 85 mm)
    # Thoáng hoàn toàn phía trên Motor Vai (Z <= 50 + 21.15 = 71.15 mm)
    sk_para = cd.Sketches.Add(get_xz_plane_at(cd, 13.0))
    q_b0 = sk_para.ModelToSketchSpace(pt3d(inv, -12.0, 13.0, HUB_SHOULDER_Z + 23.0))
    q_b1 = sk_para.ModelToSketchSpace(pt3d(inv, +12.0, 13.0, HUB_SHOULDER_Z + 23.0))
    q_t1 = sk_para.ModelToSketchSpace(pt3d(inv, +10.5, 13.0, HUB_SHOULDER_Z + 35.0))
    q_top = sk_para.ModelToSketchSpace(pt3d(inv, 0.0, 13.0, HUB_SHOULDER_Z + 45.5))
    q_t0 = sk_para.ModelToSketchSpace(pt3d(inv, -10.5, 13.0, HUB_SHOULDER_Z + 35.0))
    _, s_tr, s_tl = add_arc_3pt_endpoints(sk_para, q_t1, q_top, q_t0)
    lb_p = sk_para.SketchLines.AddByTwoPoints(q_b0, q_b1)
    sk_para.SketchLines.AddByTwoPoints(lb_p.EndSketchPoint, s_tr)
    sk_para.SketchLines.AddByTwoPoints(s_tl, lb_p.StartSketchPoint)
    ext_p = cd.Features.ExtrudeFeatures.CreateExtrudeDefinition(
        sk_para.Profiles.AddForSolid(), K_JOIN_OPERATION
    )
    ext_p.SetDistanceExtent(_db_len(29.0), K_POSITIVE_EXTENT_DIRECTION)
    cd.Features.ExtrudeFeatures.Add(ext_p)

    # Cắt hốc hở tại Y = +13..+20 (lưu giữ bản má 7 mm ở Y = +13..+20, còn Y = +20..+32 cắt gọn để không vướng)
    # Thực tế bản Y=+13..+20 dày 7 mm nối ra má Y=+32..+42 ở Z=73..80 là đủ cứng; cắt bớt bụng Y=+20..+32 không cần thiết ở phần dưới không sao, giữ nguyên khối + khoét lỗ chốt Ø4.2 & hốc 624ZZ
    # Khoét lỗ chốt Ø4.2 & hốc 624ZZ từ Y=+13 hướng +Y (+30 mm / +5.2 mm)
    sk_ph = cd.Sketches.Add(get_xz_plane_at(cd, 13.0))
    ph_c = sk_ph.ModelToSketchSpace(pt3d(inv, 0.0, 13.0, HUB_SHOULDER_Z + 35.0))
    add_circle(sk_ph, ph_c.X * 10.0, ph_c.Y * 10.0, SHAFT_4_D)
    extrude_sketch_at_z(cd, sk_ph, 30.0, op=K_CUT_OPERATION)

    sk_pb = cd.Sketches.Add(get_xz_plane_at(cd, 13.0))
    pb_c = sk_pb.ModelToSketchSpace(pt3d(inv, 0.0, 13.0, HUB_SHOULDER_Z + 35.0))
    add_circle(sk_pb, pb_c.X * 10.0, pb_c.Y * 10.0, B624_OD)
    extrude_sketch_at_z(cd, sk_pb, B624_D, op=K_CUT_OPERATION)

    # Khoét lỗ định tâm hộp số NEMA 17 (Ø22.4 mm) + 4 lỗ M3 (31x31 mm) xuyên 2 má tại (X=0, Z=50)
    sk_nema = cd.Sketches.Add(get_xz_plane_at(cd, 0.0))
    pc = sk_nema.ModelToSketchSpace(pt3d(inv, 0.0, 0.0, HUB_SHOULDER_Z))
    add_circle(sk_nema, pc.X * 10.0, pc.Y * 10.0, 22.4)
    for dx in (-15.5, +15.5):
        for dz in (-15.5, +15.5):
            pm = sk_nema.ModelToSketchSpace(pt3d(inv, dx, 0.0, HUB_SHOULDER_Z + dz))
            add_circle(sk_nema, pm.X * 10.0, pm.Y * 10.0, M3_CLEAR_D)
    extrude_sketch_at_z(cd, sk_nema, 120.0, op=K_CUT_OPERATION, symmetric=True, through_all=True)

    # 2 lỗ M3 trên cầu nối đáy trước tại (-32, -16, 26) và (+32, -16, 26) (giữ sẵn lỗ chờ phụ kiện / KW12-3 Vai)
    cut_cyl_holes_at_z(inv, cd, 26.0, [(-32.0, -16.0, M3_CLEAR_D), (+32.0, -16.0, M3_CLEAR_D)], depth_mm=16.0, inward_negative_z=True)

    apply_petg_appearance(inv, doc, "gray")
    # Z từ -45.0 đến 50+45.5=95.5 -> 140.5 mm; X/Y đường kính mâm 108 mm
    return verify_and_export_part(inv, doc, "Arm_Turntable_Shoulder_Hub", (108.0, 108.0, 140.5), tol_mm=1.5)


def build_arm_link1_310(inv: Any) -> dict[str, Any]:
    """4. Arm_Link1_Upper_310.ipt (L1 = 310 mm, dogbone thuôn cong + tai bình hành + 5 rãnh stadium)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition

    link_t = 10.0
    add_user_param(cd, "Link1_Length", L1_MM, "Chiều dài tâm-tâm khâu Vai (mm)")
    add_user_param(cd, "Link_Thickness", link_t, "Bề dày bản khâu (mm)")

    set_iso_view(inv)

    # 1) Thân chính dogbone nối (0,0, R=20) -> (310, 0, R=17)
    #    (Đã bỏ tai bình hành sai chỗ trên Link1; điểm tựa cố định nằm trên Arm_Turntable_Shoulder_Hub)
    sk_main = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_dogbone_link_2d(inv, sk_main, 0.0, 0.0, 20.0, L1_MM, 0.0, 17.0)
    extrude_sketch_at_z(cd, sk_main, link_t)

    # 2) 5 rãnh giảm trọng lượng hình bầu dục stadium dọc thân
    sk_slots = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    for i in range(5):
        xc = 52.0 + i * 52.0
        r_s = 5.5 - i * 0.3
        draw_stadium_slot_2d(inv, sk_slots, xc - 13.0, 0.0, xc + 13.0, 0.0, r_s)
    extrude_sketch_at_z(cd, sk_slots, link_t, op=K_CUT_OPERATION, through_all=True)

    # 3) Lỗ trục Ø8.2 ở 2 đầu + 3 lỗ M3 (R=13 mm) bắt khớp nối Arm_Shoulder_Drive_Coupler tại (0, 0)
    #    + hốc ép bạc đạn 608ZZ ở đầu khuỷu (310, 0)
    coupler_holes = [
        (0.0, +13.0, M3_CLEAR_D),
        (+13.0 * math.cos(math.radians(30)), -13.0 * math.sin(math.radians(30)), M3_CLEAR_D),
        (-13.0 * math.cos(math.radians(30)), -13.0 * math.sin(math.radians(30)), M3_CLEAR_D),
    ]
    cut_cyl_holes_xy(inv, cd, [(0.0, 0.0, SHAFT_8_D), (L1_MM, 0.0, SHAFT_8_D)] + coupler_holes)
    cut_cyl_holes_at_z(inv, cd, link_t, [(L1_MM, 0.0, B608_OD)], depth_mm=B608_D)

    apply_petg_appearance(inv, doc, "orange")
    # X: -20 .. 327 (347 mm), Y: -20 .. +20 (40 mm), Z: 10 mm
    return verify_and_export_part(inv, doc, "Arm_Link1_Upper_310", (347.0, 40.0, link_t), tol_mm=1.0)


def build_arm_link2_345(inv: Any) -> dict[str, Any]:
    """5. Arm_Link2_Forearm_345.ipt (L2 = 345 mm + càng cổ ngỗng sau 75 mm gập -112°, 6 rãnh stadium)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition

    link_t = 10.0
    crank_len = 75.0
    crank_ang = math.radians(15.0)
    cx_crank = -crank_len * math.cos(crank_ang)
    cy_crank = +crank_len * math.sin(crank_ang)

    add_user_param(cd, "Link2_Length", L2_MM, "Chiều dài tâm-tâm cẳng tay (mm)")
    add_user_param(cd, "Crank_Arm_Length", crank_len, "Cánh tay đòn cổ ngỗng sau (mm)")

    set_iso_view(inv)

    # 1) Thân chính dogbone thuôn từ (0, 0, R=18) -> (345, 0, R=15)
    sk_main = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_dogbone_link_2d(inv, sk_main, 0.0, 0.0, 18.0, L2_MM, 0.0, 15.0)
    extrude_sketch_at_z(cd, sk_main, link_t)

    # 2) Càng cổ ngỗng sau nghiêng 15° để gập sâu theta2 = -112 deg gắp thùng
    sk_cr = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_dogbone_link_2d(inv, sk_cr, 0.0, 0.0, 16.0, cx_crank, cy_crank, 12.0)
    extrude_sketch_at_z(cd, sk_cr, link_t)

    # 3) 6 rãnh stadium dọc thân
    sk_slots = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    for i in range(6):
        xc = 50.0 + i * 49.0
        r_s = 5.0 - i * 0.25
        draw_stadium_slot_2d(inv, sk_slots, xc - 12.0, 0.0, xc + 12.0, 0.0, r_s)
    extrude_sketch_at_z(cd, sk_slots, link_t, op=K_CUT_OPERATION, through_all=True)

    # 4) Lỗ trục & hốc bạc đạn (bỏ tai bình hành trên Link2 — dùng Elbow_Rocker_35 + tai Wrist)
    cut_cyl_holes_xy(
        inv, cd,
        [(0.0, 0.0, SHAFT_8_D), (L2_MM, 0.0, SHAFT_8_D), (cx_crank, cy_crank, SHAFT_4_D)],
    )
    cut_cyl_holes_at_z(inv, cd, link_t, [(0.0, 0.0, B608_OD), (L2_MM, 0.0, B608_OD)], depth_mm=B608_D)
    cut_cyl_holes_at_z(inv, cd, link_t, [(cx_crank, cy_crank, B624_OD)], depth_mm=B624_D)

    apply_petg_appearance(inv, doc, "orange")
    # X: (cx_crank - 12) = -84.4 .. (345 + 15) = 360 -> 444.4 mm; Y: -18 .. +32 -> 50 mm
    return verify_and_export_part(inv, doc, "Arm_Link2_Forearm_345", (444.4, 50.0, link_t), tol_mm=2.0)


def _build_parallelogram_rod(inv: Any, name: str, length_mm: float) -> dict[str, Any]:
    """6 & 7. Thanh giằng song song giữ phương ngang đầu kẹp (dogbone mảnh + hốc 624ZZ)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    rod_t = 6.0

    add_user_param(cd, "Rod_Length", length_mm, "Chiều dài tâm-tâm thanh bình hành (mm)")
    set_iso_view(inv)

    sk_rod = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_dogbone_link_2d(inv, sk_rod, 0.0, 0.0, 11.0, length_mm, 0.0, 11.0)
    extrude_sketch_at_z(cd, sk_rod, rod_t)

    # Rãnh nhẹ stadium dọc thân
    sk_slots = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    n_slots = 4 if length_mm < 330 else 5
    step = (length_mm - 60.0) / n_slots
    for i in range(n_slots):
        xc = 30.0 + (i + 0.5) * step
        draw_stadium_slot_2d(inv, sk_slots, xc - 14.0, 0.0, xc + 14.0, 0.0, 3.5)
    extrude_sketch_at_z(cd, sk_slots, rod_t, op=K_CUT_OPERATION, through_all=True)

    cut_cyl_holes_xy(inv, cd, [(0.0, 0.0, SHAFT_4_D), (length_mm, 0.0, SHAFT_4_D)])
    cut_cyl_holes_at_z(inv, cd, rod_t, [(0.0, 0.0, B624_OD), (length_mm, 0.0, B624_OD)], depth_mm=4.5)

    apply_petg_appearance(inv, doc, "gray")
    return verify_and_export_part(inv, doc, name, (length_mm + 22.0, 22.0, rod_t), tol_mm=1.0)


def build_wrist_gripper_105(inv: Any) -> dict[str, Any]:
    """8. Arm_Wrist_Gripper_105.ipt (Cổ tay ngang L_grip=105 mm tới tâm trái Ø80, gá MG996R hàm kẹp)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition

    add_user_param(cd, "L_Grip_To_Fruit", L_GRIP_MM, "Khoảng cách trục cổ tay tới tâm trái Ø80 (mm)")
    set_iso_view(inv)

    # 1) Thân cổ tay bo cong lượn tròn (X = -16..+66, Y = -26..+26, Z = 0..24)
    sk_body = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_rounded_rect_2d(inv, sk_body, -16.0, +66.0, -26.0, +26.0, 14.0)
    extrude_sketch_at_z(cd, sk_body, 24.0)

    # Tai bình hành trên cổ tay (0, +35) -> nổi lên cùng mặt Z=0..24
    sk_ear = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_dogbone_link_2d(inv, sk_ear, 0.0, 0.0, 13.0, 0.0, PARA_OFFSET, 11.0)
    extrude_sketch_at_z(cd, sk_ear, 24.0)

    # 2) Khoét rãnh chữ U thoáng cho 2 ngàm & thanh đẩy ở nửa -Y (X = +16..+70, Y = -32..+32, Z = 13.0..22.0)
    sk_slot = cd.Sketches.Add(get_xy_plane_at(cd, 13.0))
    draw_rounded_rect_2d(inv, sk_slot, 16.0, 70.0, -32.0, +32.0, 4.0)
    extrude_sketch_at_z(cd, sk_slot, 9.0, op=K_CUT_OPERATION)

    # Hốc lắp Servo MG996R (40.4 x 20.4 mm) ở nửa +Y (Z = 0.0..13.0) để servo hướng ra phía +Y, tránh Link2 (-Y)
    sk_srv = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_rounded_rect_2d(inv, sk_srv, 10.0, 50.4, -10.2, +10.2, 2.0)
    extrude_sketch_at_z(cd, sk_srv, 13.0, op=K_CUT_OPERATION)

    # 3) Lỗ trục cổ tay (0, 0), tai bình hành (0, +35), 2 trục xoay ngàm (+58, +-19), 4 lỗ gá MG996R
    holes = [
        (0.0, 0.0, SHAFT_8_D),
        (0.0, PARA_OFFSET, SHAFT_4_D),
        (58.0, -19.0, 3.2),
        (58.0, +19.0, 3.2),
        (5.5, -5.0, 3.4), (5.5, +5.0, 3.4),
        (55.0, -5.0, 3.4), (55.0, +5.0, 3.4),
    ]
    cut_cyl_holes_xy(inv, cd, holes)
    cut_cyl_holes_at_z(inv, cd, 24.0, [(0.0, 0.0, B608_OD)], depth_mm=B608_D)
    cut_cyl_holes_at_z(inv, cd, 0.0, [(0.0, PARA_OFFSET, B624_OD)], depth_mm=B624_D, inward_negative_z=False)

    apply_petg_appearance(inv, doc, "gray")
    # X: -16 .. +66 -> 82 mm; Y: -26 .. +46 -> 72 mm; Z: 24 mm (đã bỏ gờ gá VL53L1X #2)
    return verify_and_export_part(inv, doc, "Arm_Wrist_Gripper_105", (82.0, 72.0, 24.0), tol_mm=1.0)


def build_gripper_jaw_c_curved(inv: Any) -> dict[str, Any]:
    """
    9. Gripper_Jaw_C_Curved.ipt (Ngàm chữ C hình lưỡi liềm cong tròn R47/R57 ôm trái Ø80 mm + mút EVA 5 mm).
    Đặt tâm trái mục tiêu tại (X = +47.0, Y = 0), gốc trục xoay ngàm tại (0, 0).
    """
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    jaw_t = 3.0

    add_user_param(cd, "Jaw_Inner_R", 47.0, "Bán kính cong trong ngàm chữ C trước lót EVA (mm)")
    add_user_param(cd, "Jaw_Outer_R", 57.0, "Bán kính cong ngoài ngàm chữ C (mm)")
    add_user_param(cd, "Jaw_Thickness", jaw_t, "Bề dày bản ngàm (mm)")

    set_iso_view(inv)

    # 1) Lưỡi liềm cong ôm nửa dưới trái Ø80 (tâm trái tại X=47, Y=0 -> r_in=47 -> đi qua gốc (0, 0)!)
    sk_jaw = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_c_jaw_2d(inv, sk_jaw, 47.0, 0.0, 47.0, 57.0, -180.0, -48.0)
    extrude_sketch_at_z(cd, sk_jaw, jaw_t)

    # 2) Khớp gốc tròn R11 tại (0, 0) + tay đòn dẫn động dài 22 mm hướng sang (-22, 0)
    sk_hub = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_dogbone_link_2d(inv, sk_hub, 0.0, 0.0, 11.0, -22.0, 0.0, 7.0)
    extrude_sketch_at_z(cd, sk_hub, jaw_t)

    cut_cyl_holes_xy(inv, cd, [(0.0, 0.0, SHAFT_4_D), (-22.0, 0.0, 3.2)])

    apply_petg_appearance(inv, doc, "orange")
    # X: -29 .. 47 + 57*cos(48) = 85.1 (hoặc +104 nếu hết -48 -> 85.14) -> ~114.1 mm; Y: -57 .. +11 -> ~68 mm
    bbox = verify_and_export_part(inv, doc, "Gripper_Jaw_C_Curved", (114.1, 68.0, jaw_t), tol_mm=2.5)
    return bbox


def main() -> int:
    parser = argparse.ArgumentParser(description="Dựng 9 chi tiết Trụ & Cánh tay MK2 trên Inventor 2027.")
    parser.add_argument("--only", type=str, default="", help="Chỉ dựng 1 chi tiết theo tên gần đúng (vd: Gripper_Jaw).")
    args = parser.parse_args()

    ensure_cad_dirs()
    print("=== DỰNG 9 CHI TIẾT TRỤ NÂNG & CÁNH TAY MK2 (H_tower=470, L1=310, L2=345, Lg=105) ===")
    inv = connect_inventor(visible=True, launch_if_closed=True)
    builders = [
        ("Tower_Lower_235", build_tower_lower_235),
        ("Tower_Upper_235", build_tower_upper_235),
        ("Arm_Turntable_Shoulder_Hub", build_turntable_hub),
        ("Arm_Link1_Upper_310", build_arm_link1_310),
        ("Arm_Link2_Forearm_345", build_arm_link2_345),
        ("Arm_Parallelogram_Rod_310", lambda i: _build_parallelogram_rod(i, "Arm_Parallelogram_Rod_310", L1_MM)),
        ("Arm_Parallelogram_Rod_345", lambda i: _build_parallelogram_rod(i, "Arm_Parallelogram_Rod_345", L2_MM)),
        ("Arm_Wrist_Gripper_105", build_wrist_gripper_105),
        ("Gripper_Jaw_C_Curved", build_gripper_jaw_c_curved),
    ]
    selected = [(n, fn) for n, fn in builders if not args.only or args.only.lower() in n.lower()]
    results = [fn(inv) for _, fn in selected]
    print(f"\nHoàn tất cụm Trụ & Cánh tay: {len(results)}/{len(selected)} chi tiết đạt chuẩn Inventor 2027.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
