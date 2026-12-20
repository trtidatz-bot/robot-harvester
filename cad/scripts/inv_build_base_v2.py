"""
Tự động dựng trọn bộ 5 chi tiết cụm Base mới (500 x 300 mm, Z_belly = 64 mm, Z_deck = 150 mm,
chia mặt trên 1/3 Thùng chứa + 2/3 Cánh tay) trên Autodesk Inventor 2027 (100% đơn vị mm):

1. Base_Chassis_Front.ipt  (270 x 300 x 81 mm: mũi bo R25, vòm bánh R54, hốc đối trọng, cam QR, RPi4/ESP32)
2. Base_Chassis_Rear.ipt   (230 x 300 x 81 mm: đuôi bo R25, vòm bánh R54, gá 2x JGB37-520, pin 4S, IBT-2, DRV8825)
3. Base_Deck_Arm_2_3.ipt   (333 x 300 x 5 mm : mặt sàn 2/3 khu vực trụ tay, cột cam C930e, E-Stop/Start — đã bỏ lỗ LCD 1602 & MTS-102)
4. Base_Deck_Bin_1_3.ipt   (167 x 300 x 5 mm : mặt sàn 1/3 khu vực thùng chứa, lưới lỗ chờ M4)
5. Storage_Bin_3Lane.ipt   (167 x 300 x 250 mm: thùng 3 làn dốc 14 độ tự dồn trái, 3 vòm lấy trái mặt trước +Y)
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Any

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from inv_common import (  # noqa: E402
    cut_cyl_holes_at_z,
    cut_cyl_holes_xy,
    extrude_box,
    get_xy_plane_at,
    set_iso_view,
)
from inv_curve_helpers import (  # noqa: E402
    add_arc_3pt_endpoints,
    apply_petg_appearance,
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
    _db_len,
    add_circle,
    add_user_param,
    connect_inventor,
    ensure_cad_dirs,
    new_part_mm,
    pt3d,
    step_refresh,
)

# ==============================================================================
# THÔNG SỐ THAM SỐ HÓA CỤM BASE (100% ĐƠN VỊ MM)
# ==============================================================================

BASE_W = 300.0
BASE_HALF_W = BASE_W / 2.0        # 150.0
Y_REAR = -250.0
Y_FRONT = +250.0
Y_CHASSIS_SPLIT = -20.0           # Chia 2 mảnh khung dưới <= 270 mm
Y_DECK_SPLIT = -83.0              # Chia mặt trên 1/3 Thùng (-250..-83) và 2/3 Cánh tay (-83..+250)

Z_BELLY = 64.0                    # +4 mm cao hơn đỉnh ray Z=60 mm
FLOOR_T = 7.0                     # Sàn bụng (Z_local=0..7 -> Z_world=64..71)
CHASSIS_H = 81.0                  # Chiều cao khung dưới (Z_world=64..145)
DECK_T = 5.0                      # Sàn trên (Z_world=145..150)
WALL_T = 5.0
CORNER_R = 25.0

L_WB = 180.0
Y_FRONT_AXLE = +90.0
Y_REAR_AXLE = -90.0
Z_AXLE_LOCAL = 27.0               # Z_world = 64 + 27 = 91 mm
WHEEL_ARCH_R = 54.0               # Thoáng vành gờ Ø100 mm (R=50 + 4 mm khe hở)
FENDER_INNER_X = 78.0             # Mặt trong vách hốc bánh (tường dày 5 mm -> |X|=78..83)
FENDER_OUTER_X = 83.0

# Lỗ dung sai PETG
M4_CLEAR_D = 4.4
M4_INSERT_D = 5.3
M3_CLEAR_D = 3.4
M3_INSERT_D = 4.1
M2_PILOT_D = 2.2
FRONT_AXLE_D = 8.2


def _cut_wheel_arches_yz(inv: Any, cd: Any, y_axle: float, fender_wall_x: float) -> None:
    """
    Cắt 2 vòm hốc bánh bán kính R54 mm tại (Y = y_axle, Z_local = 27 mm)
    ở hai bên ngoài |X| >= fender_wall_x, tạo hốc bánh cong chuẩn.
    """
    for side in (-1.0, +1.0):
        x_start = side * fender_wall_x
        plane = get_yz_plane_at(cd, x_start)
        sk = cd.Sketches.Add(plane)
        # Vẽ cung tròn bán nguyệt từ (y_axle - R, -5) lên vòng đỉnh rồi xuống (y_axle + R, -5)
        r = WHEEL_ARCH_R
        p_bl = sk.ModelToSketchSpace(pt3d(inv, x_start, y_axle - r, -4.0))
        p_top = sk.ModelToSketchSpace(pt3d(inv, x_start, y_axle, Z_AXLE_LOCAL + r))
        p_br = sk.ModelToSketchSpace(pt3d(inv, x_start, y_axle + r, -4.0))
        p_arc_l = sk.ModelToSketchSpace(pt3d(inv, x_start, y_axle - r, Z_AXLE_LOCAL))
        p_arc_r = sk.ModelToSketchSpace(pt3d(inv, x_start, y_axle + r, Z_AXLE_LOCAL))

        _, skpt_l, skpt_r = add_arc_3pt_endpoints(sk, p_arc_l, p_top, p_arc_r)
        l_up = sk.SketchLines.AddByTwoPoints(p_bl, skpt_l)
        l_dn = sk.SketchLines.AddByTwoPoints(skpt_r, p_br)
        sk.SketchLines.AddByTwoPoints(l_dn.EndSketchPoint, l_up.StartSketchPoint)

        prof = sk.Profiles.AddForSolid()
        ext_def = cd.Features.ExtrudeFeatures.CreateExtrudeDefinition(prof, K_CUT_OPERATION)
        # Đùn cắt hướng ra ngoài thân xe (side * +80 mm)
        from inventor_bridge import K_NEGATIVE_EXTENT_DIRECTION, K_POSITIVE_EXTENT_DIRECTION

        direction = K_POSITIVE_EXTENT_DIRECTION if side > 0 else K_NEGATIVE_EXTENT_DIRECTION
        ext_def.SetDistanceExtent(_db_len(80.0), direction)
        cd.Features.ExtrudeFeatures.Add(ext_def)


def _cut_outer_wall_vents(inv: Any, cd: Any, y_centers: list[float], z_mid: float = 48.0) -> None:
    """Khoét các khe tản nhiệt hình bầu dục stadium ở 2 thành ngoài X = +-150."""
    from inventor_bridge import K_NEGATIVE_EXTENT_DIRECTION, K_POSITIVE_EXTENT_DIRECTION

    for side in (-1.0, +1.0):
        x_plane = side * (BASE_HALF_W - 10.0)
        plane = get_yz_plane_at(cd, x_plane)
        sk = cd.Sketches.Add(plane)
        for yc in y_centers:
            p1 = sk.ModelToSketchSpace(pt3d(inv, x_plane, yc - 13.0, z_mid))
            p2 = sk.ModelToSketchSpace(pt3d(inv, x_plane, yc + 13.0, z_mid))
            draw_stadium_slot_2d(inv, sk, p1.X * 10.0, p1.Y * 10.0, p2.X * 10.0, p2.Y * 10.0, 4.5)
        prof = sk.Profiles.AddForSolid()
        ext_def = cd.Features.ExtrudeFeatures.CreateExtrudeDefinition(prof, K_CUT_OPERATION)
        direction = K_POSITIVE_EXTENT_DIRECTION if side > 0 else K_NEGATIVE_EXTENT_DIRECTION
        ext_def.SetDistanceExtent(_db_len(18.0), direction)
        cd.Features.ExtrudeFeatures.Add(ext_def)


def build_base_chassis_front(inv: Any) -> dict[str, Any]:
    """1. Base_Chassis_Front.ipt (300 x 270 x 81 mm, Y = -20 .. +250, Z_world = 64 .. 145)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition

    add_user_param(cd, "Chassis_Width", BASE_W, "Bề rộng thân khung (mm)")
    add_user_param(cd, "Front_Length", Y_FRONT - Y_CHASSIS_SPLIT, "Chiều dài nửa trước (mm)")
    add_user_param(cd, "Chassis_Height", CHASSIS_H, "Chiều cao khoang bụng (mm)")
    add_user_param(cd, "Z_World_Offset", Z_BELLY, "Cao độ đáy bụng so với sàn (mm)")

    set_iso_view(inv)

    # 1) Thân bao ngoài bo 2 góc mũi trước R25 (phía sau Y=-20 giữ vuông phẳng mặt ghép)
    sk_outer = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_rounded_rect_2d(inv, sk_outer, -BASE_HALF_W, +BASE_HALF_W, Y_CHASSIS_SPLIT, Y_FRONT, CORNER_R)
    # Làm vuông 2 góc ghép phía Y=-20 bằng cách đùn thêm 1 dải 25mm ở Y=-20..+5
    extrude_sketch_at_z(cd, sk_outer, CHASSIS_H)
    extrude_box(inv, cd, -BASE_HALF_W, +BASE_HALF_W, Y_CHASSIS_SPLIT, Y_CHASSIS_SPLIT + 26.0, 0.0, CHASSIS_H)
    step_refresh(inv, doc, fit=True, pause_sec=0.3)

    # 2) Khoét khoang điện tử kín bên trong (Z = 7 .. 81), chừa vách ghép Y=-20..-12 dày 8 mm
    sk_cav = cd.Sketches.Add(get_xy_plane_at(cd, CHASSIS_H))
    draw_rounded_rect_2d(
        inv,
        sk_cav,
        -(BASE_HALF_W - WALL_T),
        +(BASE_HALF_W - WALL_T),
        Y_CHASSIS_SPLIT + 8.0,
        Y_FRONT - WALL_T,
        CORNER_R - WALL_T,
    )
    extrude_sketch_at_z(cd, sk_cav, -(CHASSIS_H - FLOOR_T), op=K_CUT_OPERATION)

    # 3) Đắp khối vách hốc bánh trước (|X|=78..150, Y=32..148) để khoang bụng kín 100%, rồi cắt vòm bánh R54
    for side in (-1.0, +1.0):
        x0, x1 = (side * FENDER_INNER_X, side * BASE_HALF_W)
        if x0 > x1:
            x0, x1 = x1, x0
        extrude_box(inv, cd, x0, x1, Y_FRONT_AXLE - 58.0, Y_FRONT_AXLE + 58.0, 0.0, CHASSIS_H)
    _cut_wheel_arches_yz(inv, cd, Y_FRONT_AXLE, FENDER_OUTER_X)

    # Gối bạc đạn trục trước Ø8.2 mm xuyên qua 2 vách hốc bánh |X|=70..83 tại (Y=+90, Z=27)
    for side in (-1.0, +1.0):
        x0, x1 = (side * 70.0, side * FENDER_OUTER_X)
        if x0 > x1:
            x0, x1 = x1, x0
        extrude_box(inv, cd, x0, x1, Y_FRONT_AXLE - 14.0, Y_FRONT_AXLE + 14.0, FLOOR_T, 45.0)
    plane_ax = get_yz_plane_at(cd, 0.0)
    sk_ax = cd.Sketches.Add(plane_ax)
    p_ax = sk_ax.ModelToSketchSpace(pt3d(inv, 0.0, Y_FRONT_AXLE, Z_AXLE_LOCAL))
    add_circle(sk_ax, p_ax.X * 10.0, p_ax.Y * 10.0, FRONT_AXLE_D)
    extrude_sketch_at_z(cd, sk_ax, 100.0, op=K_CUT_OPERATION, symmetric=True, through_all=True)
    step_refresh(inv, doc, fit=True, pause_sec=0.3)

    # 4) Cửa sổ đáy bo tròn cho Camera QR OV5647 + 20 LED (Y = 160..210, X = -32..+32)
    sk_qr = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_rounded_rect_2d(inv, sk_qr, -32.0, +32.0, 160.0, 210.0, 8.0)
    extrude_sketch_at_z(cd, sk_qr, FLOOR_T + 2.0, op=K_CUT_OPERATION)

    # Hốc đối trọng thép 0.8 kg chính giữa đáy bụng (X = -38..+38, Y = 15..115, viền cao 16 mm)
    extrude_box(inv, cd, -43.0, +43.0, 10.0, 120.0, FLOOR_T, FLOOR_T + 14.0)
    sk_cw = cd.Sketches.Add(get_xy_plane_at(cd, FLOOR_T + 14.0))
    draw_rounded_rect_2d(inv, sk_cw, -38.0, +38.0, 15.0, 115.0, 5.0)
    extrude_sketch_at_z(cd, sk_cw, -14.0, op=K_CUT_OPERATION)

    # Khe tản nhiệt stadium hai bên hông mũi trước (Y = 185, 215)
    _cut_outer_wall_vents(inv, cd, [185.0], z_mid=46.0)

    # Lỗ cấy nhiệt M3 cho RPi4B (Y=+100, lệch X=-95? RPi4B 88x60 vừa lọt X=-72..+72 tại Y=+128!), ESP32-S3, OV5647
    insert_holes = [
        # RPi 4B vỏ nhôm (58 x 49 mm tại X = -38, Y = +130 -> nằm gọn giữa 2 hốc bánh X=-78..+78!)
        (-38.0 - 29.0, 130.0 - 24.5, M3_INSERT_D),
        (-38.0 + 29.0, 130.0 - 24.5, M3_INSERT_D),
        (-38.0 - 29.0, 130.0 + 24.5, M3_INSERT_D),
        (-38.0 + 29.0, 130.0 + 24.5, M3_INSERT_D),
        # OV5647 (21 x 12.5 mm quanh cửa sổ QR)
        (-10.5, 165.0, M2_PILOT_D),
        (+10.5, 165.0, M2_PILOT_D),
        (-10.5, 177.5, M2_PILOT_D),
        (+10.5, 177.5, M2_PILOT_D),
        # 20 LED MicroUSB (50 x 31 mm)
        (-25.0, 194.5, M3_INSERT_D),
        (+25.0, 194.5, M3_INSERT_D),
        (-25.0, 225.5, M3_INSERT_D),
        (+25.0, 225.5, M3_INSERT_D),
    ]
    cut_cyl_holes_at_z(inv, cd, FLOOR_T, insert_holes, depth_mm=5.0, inward_negative_z=True)

    # Lỗ M4 trên mép trên tường (Z=81) để bắt Base_Deck_Arm_2_3
    deck_mount_holes = [
        (-142.0, -5.0, M4_INSERT_D),
        (+142.0, -5.0, M4_INSERT_D),
        (-142.0, 180.0, M4_INSERT_D),
        (+142.0, 180.0, M4_INSERT_D),
        (-70.0, 240.0, M4_INSERT_D),
        (+70.0, 240.0, M4_INSERT_D),
    ]
    cut_cyl_holes_at_z(inv, cd, CHASSIS_H, deck_mount_holes, depth_mm=9.0, inward_negative_z=True)

    # 6 lỗ bulông M4 ngang tại vách ghép Y = -20 mm
    plane_split = get_xz_plane_at(cd, Y_CHASSIS_SPLIT)
    sk_split = cd.Sketches.Add(plane_split)
    for sx in (-110.0, -55.0, +55.0, +110.0):
        for sz in (22.0, 62.0):
            p = sk_split.ModelToSketchSpace(pt3d(inv, sx, Y_CHASSIS_SPLIT, sz))
            add_circle(sk_split, p.X * 10.0, p.Y * 10.0, M4_CLEAR_D)
    prof_s = sk_split.Profiles.AddForSolid()
    ext_s = cd.Features.ExtrudeFeatures.CreateExtrudeDefinition(prof_s, K_CUT_OPERATION)
    from inventor_bridge import K_NEGATIVE_EXTENT_DIRECTION, K_POSITIVE_EXTENT_DIRECTION

    # Khoét xuyên vách 8 mm ở Y=-20..-12 (pháp tuyến XZ Plane là +Y -> Positive)
    ext_s.SetDistanceExtent(_db_len(14.0), K_POSITIVE_EXTENT_DIRECTION)
    cd.Features.ExtrudeFeatures.Add(ext_s)

    apply_petg_appearance(inv, doc, "dark")
    return verify_and_export_part(inv, doc, "Base_Chassis_Front", (300.0, 270.0, CHASSIS_H), tol_mm=1.0)


def build_base_chassis_rear(inv: Any) -> dict[str, Any]:
    """2. Base_Chassis_Rear.ipt (300 x 230 x 81 mm, Y = -250 .. -20, Z_world = 64 .. 145)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition

    add_user_param(cd, "Chassis_Width", BASE_W, "Bề rộng thân khung (mm)")
    add_user_param(cd, "Rear_Length", Y_CHASSIS_SPLIT - Y_REAR, "Chiều dài nửa sau (mm)")
    add_user_param(cd, "Chassis_Height", CHASSIS_H, "Chiều cao khoang bụng (mm)")
    add_user_param(cd, "Z_World_Offset", Z_BELLY, "Cao độ đáy bụng so với sàn (mm)")

    set_iso_view(inv)

    # 1) Thân bao ngoài bo 2 góc sau R25 (phía trước Y=-20 giữ vuông phẳng mặt ghép)
    sk_outer = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_rounded_rect_2d(inv, sk_outer, -BASE_HALF_W, +BASE_HALF_W, Y_REAR, Y_CHASSIS_SPLIT, CORNER_R)
    extrude_sketch_at_z(cd, sk_outer, CHASSIS_H)
    extrude_box(inv, cd, -BASE_HALF_W, +BASE_HALF_W, Y_CHASSIS_SPLIT - 26.0, Y_CHASSIS_SPLIT, 0.0, CHASSIS_H)

    # 2) Khoét khoang điện tử kín bên trong (Z = 7..81), chừa vách ghép Y=-28..-20 dày 8 mm
    sk_cav = cd.Sketches.Add(get_xy_plane_at(cd, CHASSIS_H))
    draw_rounded_rect_2d(
        inv,
        sk_cav,
        -(BASE_HALF_W - WALL_T),
        +(BASE_HALF_W - WALL_T),
        Y_REAR + WALL_T,
        Y_CHASSIS_SPLIT - 8.0,
        CORNER_R - WALL_T,
    )
    extrude_sketch_at_z(cd, sk_cav, -(CHASSIS_H - FLOOR_T), op=K_CUT_OPERATION)

    # 3) Đắp khối vách hốc bánh sau (|X|=78..150, Y=-148..-32) và cắt vòm bánh R54 tại Y=-90
    for side in (-1.0, +1.0):
        x0, x1 = (side * FENDER_INNER_X, side * BASE_HALF_W)
        if x0 > x1:
            x0, x1 = x1, x0
        extrude_box(inv, cd, x0, x1, Y_REAR_AXLE - 58.0, Y_REAR_AXLE + 58.0, 0.0, CHASSIS_H)
    _cut_wheel_arches_yz(inv, cd, Y_REAR_AXLE, FENDER_OUTER_X)

    # Cắt 2 lỗ tròn Ø15 mm cho khớp nối đồng MoiNoi xuyên qua vách hốc bánh |X|=78..83 tại (Y=-90, Z=27)
    plane_ax = get_yz_plane_at(cd, 0.0)
    sk_ax = cd.Sketches.Add(plane_ax)
    p_ax = sk_ax.ModelToSketchSpace(pt3d(inv, 0.0, Y_REAR_AXLE, Z_AXLE_LOCAL))
    add_circle(sk_ax, p_ax.X * 10.0, p_ax.Y * 10.0, 16.0)
    extrude_sketch_at_z(cd, sk_ax, 100.0, op=K_CUT_OPERATION, symmetric=True, through_all=True)

    # 4) Gờ định vị hốc Pack Pin 4S 21700 (84 x 72 mm) tại chính giữa sau (X=0, Y=-195)
    extrude_box(inv, cd, -46.0, +46.0, -236.0, -154.0, FLOOR_T, FLOOR_T + 12.0)
    sk_bat = cd.Sketches.Add(get_xy_plane_at(cd, FLOOR_T + 12.0))
    draw_rounded_rect_2d(inv, sk_bat, -42.5, +42.5, -232.0, -158.0, 4.0)
    extrude_sketch_at_z(cd, sk_bat, -12.0, op=K_CUT_OPERATION)

    # Khe tản nhiệt stadium hai bên hông đuôi sau (Y = -195)
    _cut_outer_wall_vents(inv, cd, [-195.0], z_mid=46.0)

    # Lỗ cấy nhiệt M3 trên sàn đáy Z=7 cho 2x JGB37_520_Mount (30 x 24 mm) & 2x IBT-2 & XL4016E1 & WH468
    floor_inserts = [
        # JGB37_520_Mount Trái (X = -56, Y = -90)
        (-71.0, Y_REAR_AXLE - 12.0, M3_INSERT_D),
        (-41.0, Y_REAR_AXLE - 12.0, M3_INSERT_D),
        (-71.0, Y_REAR_AXLE + 12.0, M3_INSERT_D),
        (-41.0, Y_REAR_AXLE + 12.0, M3_INSERT_D),
        # JGB37_520_Mount Phải (X = +56, Y = -90)
        (+41.0, Y_REAR_AXLE - 12.0, M3_INSERT_D),
        (+71.0, Y_REAR_AXLE - 12.0, M3_INSERT_D),
        (+41.0, Y_REAR_AXLE + 12.0, M3_INSERT_D),
        (+71.0, Y_REAR_AXLE + 12.0, M3_INSERT_D),
        # 2x IBT-2 (42 x 42 mm tại X = +-105, Y = -195)
        (-126.0, -216.0, M3_INSERT_D),
        (-84.0, -216.0, M3_INSERT_D),
        (-126.0, -174.0, M3_INSERT_D),
        (-84.0, -174.0, M3_INSERT_D),
        (+84.0, -216.0, M3_INSERT_D),
        (+126.0, -216.0, M3_INSERT_D),
        (+84.0, -174.0, M3_INSERT_D),
        (+126.0, -174.0, M3_INSERT_D),
        # 3x DRV8825 + Shield (X = -48 / 0 / +48, Y = -52)
        (-65.5, -69.5, M3_INSERT_D),
        (-30.5, -69.5, M3_INSERT_D),
        (-17.5, -34.5, M3_INSERT_D),
        (+17.5, -34.5, M3_INSERT_D),
        (+30.5, -69.5, M3_INSERT_D),
        (+65.5, -69.5, M3_INSERT_D),
    ]
    cut_cyl_holes_at_z(inv, cd, FLOOR_T, floor_inserts, depth_mm=5.0, inward_negative_z=True)

    # Lỗ cấy nhiệt M4 trên viền đỉnh Z=81 cho Base_Deck_Bin_1_3 & Base_Deck_Arm_2_3
    top_inserts = [
        (-142.0, -35.0, M4_INSERT_D),
        (+142.0, -35.0, M4_INSERT_D),
        (-142.0, -165.0, M4_INSERT_D),
        (+142.0, -165.0, M4_INSERT_D),
        (-70.0, -240.0, M4_INSERT_D),
        (+70.0, -240.0, M4_INSERT_D),
    ]
    cut_cyl_holes_at_z(inv, cd, CHASSIS_H, top_inserts, depth_mm=9.0, inward_negative_z=True)

    # 8 lỗ bulông M4 ngang tại vách ghép Y = -20 mm (cắt về -Y khớp Base_Chassis_Front)
    plane_split_r = get_xz_plane_at(cd, Y_CHASSIS_SPLIT)
    sk_split_r = cd.Sketches.Add(plane_split_r)
    for sx in (-110.0, -55.0, +55.0, +110.0):
        for sz in (22.0, 62.0):
            p = sk_split_r.ModelToSketchSpace(pt3d(inv, sx, Y_CHASSIS_SPLIT, sz))
            add_circle(sk_split_r, p.X * 10.0, p.Y * 10.0, M4_CLEAR_D)
    prof_sr = sk_split_r.Profiles.AddForSolid()
    ext_sr = cd.Features.ExtrudeFeatures.CreateExtrudeDefinition(prof_sr, K_CUT_OPERATION)
    from inventor_bridge import K_NEGATIVE_EXTENT_DIRECTION

    ext_sr.SetDistanceExtent(_db_len(14.0), K_NEGATIVE_EXTENT_DIRECTION)
    cd.Features.ExtrudeFeatures.Add(ext_sr)

    apply_petg_appearance(inv, doc, "dark")
    return verify_and_export_part(inv, doc, "Base_Chassis_Rear", (300.0, 230.0, CHASSIS_H), tol_mm=1.0)


def build_base_deck_arm_2_3(inv: Any) -> dict[str, Any]:
    """3. Base_Deck_Arm_2_3.ipt (300 x 333 x 5 mm, Y = -83 .. +250, Z_world = 145 .. 150)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition

    add_user_param(cd, "Deck_Width", BASE_W, "Bề rộng sàn 2/3 (mm)")
    add_user_param(cd, "Deck_Length", Y_FRONT - Y_DECK_SPLIT, "Chiều dài sàn 2/3 cánh tay (mm)")
    add_user_param(cd, "Deck_Thickness", DECK_T, "Bề dày tấm sàn (mm)")

    set_iso_view(inv)

    # Tấm sàn chính bo 2 góc trước R25 (mép sau Y=-83 nối phẳng với khu 1/3)
    sk_base = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_rounded_rect_2d(inv, sk_base, -BASE_HALF_W, +BASE_HALF_W, Y_DECK_SPLIT, Y_FRONT, CORNER_R)
    extrude_sketch_at_z(cd, sk_base, DECK_T)
    extrude_box(inv, cd, -BASE_HALF_W, +BASE_HALF_W, Y_DECK_SPLIT, Y_DECK_SPLIT + 26.0, 0.0, DECK_T)

    # 2 ô khoét giảm trọng lượng dạng stadium ở nửa sau khu 2/3 (hai bên vùng xoay trụ)
    sk_cut = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_stadium_slot_2d(inv, sk_cut, -95.0, -45.0, -40.0, -45.0, 14.0)
    draw_stadium_slot_2d(inv, sk_cut, +40.0, -45.0, +95.0, -45.0, 14.0)
    # Lỗ luồn dây trung tâm trụ nâng tại (X=0, Y=+125)
    add_circle(sk_cut, 0.0, 125.0, 46.0)
    # Đã bỏ cửa sổ mũi cho màn hình LCD 1602 (giữ mặt sàn liền khối)
    extrude_sketch_at_z(cd, sk_cut, DECK_T, op=K_CUT_OPERATION, through_all=True)

    # Lỗ xuyên suốt: 8x M4 bắt chân trụ (0, +125), nút E-Stop Ø22.2, Start LA16-11 Ø16.2, Cam C930e, viền M4 (đã bỏ 4x M3 LCD 1602)
    holes = [
        # Chân trụ nâng 140x140 (lỗ 124x124 quanh tâm (0, 125))
        (-62.0, 125.0 - 62.0, M4_CLEAR_D),
        (+62.0, 125.0 - 62.0, M4_CLEAR_D),
        (-62.0, 125.0 + 62.0, M4_CLEAR_D),
        (+62.0, 125.0 + 62.0, M4_CLEAR_D),
        (-62.0, 125.0, M4_CLEAR_D),
        (+62.0, 125.0, M4_CLEAR_D),
        (0.0, 125.0 - 62.0, M4_CLEAR_D),
        (0.0, 125.0 + 62.0, M4_CLEAR_D),
        # Gá cột Camera Logitech C930e (-115, +155)
        (-130.0, 140.0, M4_CLEAR_D),
        (-100.0, 140.0, M4_CLEAR_D),
        (-130.0, 170.0, M4_CLEAR_D),
        (-100.0, 170.0, M4_CLEAR_D),
        # Nút E-Stop Ø22.2, Start LA16-11 Ø16.2 tại mũi trước (đã bỏ 4x M3 LCD 1602)
        (-105.0, 222.0, 22.2),
        (-45.0, 222.0, 16.2),
        # Lỗ viền M4 xuống Base_Chassis_Front & Rear
        (-142.0, -35.0, M4_CLEAR_D),
        (+142.0, -35.0, M4_CLEAR_D),
        (-142.0, -5.0, M4_CLEAR_D),
        (+142.0, -5.0, M4_CLEAR_D),
        (-142.0, 180.0, M4_CLEAR_D),
        (+142.0, 180.0, M4_CLEAR_D),
        (-70.0, 240.0, M4_CLEAR_D),
        (+70.0, 240.0, M4_CLEAR_D),
    ]
    cut_cyl_holes_xy(inv, cd, holes)

    apply_petg_appearance(inv, doc, "gray")
    return verify_and_export_part(
        inv, doc, "Base_Deck_Arm_2_3", (300.0, Y_FRONT - Y_DECK_SPLIT, DECK_T), tol_mm=1.0
    )


def build_base_deck_bin_1_3(inv: Any) -> dict[str, Any]:
    """4. Base_Deck_Bin_1_3.ipt (300 x 167 x 5 mm, Y = -250 .. -83, Z_world = 145 .. 150)."""
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition

    add_user_param(cd, "Deck_Width", BASE_W, "Bề rộng sàn 1/3 (mm)")
    add_user_param(cd, "Deck_Length", Y_DECK_SPLIT - Y_REAR, "Chiều dài sàn 1/3 thùng chứa (mm)")
    add_user_param(cd, "Deck_Thickness", DECK_T, "Bề dày tấm sàn (mm)")

    set_iso_view(inv)

    sk_base = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_rounded_rect_2d(inv, sk_base, -BASE_HALF_W, +BASE_HALF_W, Y_REAR, Y_DECK_SPLIT, CORNER_R)
    extrude_sketch_at_z(cd, sk_base, DECK_T)
    extrude_box(inv, cd, -BASE_HALF_W, +BASE_HALF_W, Y_DECK_SPLIT - 26.0, Y_DECK_SPLIT, 0.0, DECK_T)

    # Lưới lỗ chờ M4 (40 x 40 mm) + lỗ bắt xuống khung sau (đã bỏ rãnh luồn dây TCRT5000)

    holes: list[tuple[float, float, float]] = [
        (-142.0, -165.0, M4_CLEAR_D),
        (+142.0, -165.0, M4_CLEAR_D),
        (-70.0, -240.0, M4_CLEAR_D),
        (+70.0, -240.0, M4_CLEAR_D),
    ]
    for gx in (-120.0, -80.0, -40.0, 0.0, +40.0, +80.0, +120.0):
        for gy in (-210.0, -170.0, -130.0):
            holes.append((gx, gy, M4_CLEAR_D))
    cut_cyl_holes_xy(inv, cd, holes)

    apply_petg_appearance(inv, doc, "gray")
    return verify_and_export_part(
        inv, doc, "Base_Deck_Bin_1_3", (300.0, Y_DECK_SPLIT - Y_REAR, DECK_T), tol_mm=1.0
    )


def build_storage_bin_3lane(inv: Any) -> dict[str, Any]:
    """
    5. Storage_Bin_3Lane.ipt (300 x 167 x 250 mm, Y = -250 .. -83, Z_world = 150 .. 400):
    Thùng 3 làn dốc 14° tự dồn trái về mặt trước +Y, có 3 vòm chữ U cong R44 lấy trái bằng cánh tay.
    """
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition

    bin_h = 250.0
    wall_t = 4.0
    add_user_param(cd, "Bin_Width", BASE_W, "Bề rộng thùng 3 làn (mm)")
    add_user_param(cd, "Bin_Length", Y_DECK_SPLIT - Y_REAR, "Chiều dài thùng 1/3 base (mm)")
    add_user_param(cd, "Bin_Height", bin_h, "Chiều cao tổng thùng chứa (mm)")

    set_iso_view(inv)

    # 1) Khối bao ngoài bo góc sau R25 và bo góc trước R12
    sk_out = cd.Sketches.Add(get_xy_plane_at(cd, 0.0))
    draw_rounded_rect_2d(inv, sk_out, -BASE_HALF_W, +BASE_HALF_W, Y_REAR, Y_DECK_SPLIT, 14.0)
    extrude_sketch_at_z(cd, sk_out, bin_h)

    # 2) Khoét 3 làn song song rộng 92 mm/làn (tâm X = -96, 0, +96 mm), vách ngăn 4 mm, đáy cơ sở Z=8
    sk_lanes = cd.Sketches.Add(get_xy_plane_at(cd, bin_h))
    for cx in (-96.0, 0.0, +96.0):
        draw_rounded_rect_2d(
            inv, sk_lanes, cx - 46.0, cx + 46.0, Y_REAR + wall_t, Y_DECK_SPLIT - wall_t, 8.0
        )
    extrude_sketch_at_z(cd, sk_lanes, -(bin_h - 8.0), op=K_CUT_OPERATION)

    # 3) Đắp sàn dốc 14° (cao Z=45 ở mép sau Y=-246 dốc xuống Z=8 ở mép trước Y=-87) cho mỗi làn
    plane_slope = get_yz_plane_at(cd, 0.0)
    sk_slope = cd.Sketches.Add(plane_slope)
    p1 = sk_slope.ModelToSketchSpace(pt3d(inv, 0.0, Y_REAR + wall_t, 8.0))
    p2 = sk_slope.ModelToSketchSpace(pt3d(inv, 0.0, Y_DECK_SPLIT - wall_t, 8.0))
    p3 = sk_slope.ModelToSketchSpace(pt3d(inv, 0.0, Y_REAR + wall_t, 45.0))
    l1 = sk_slope.SketchLines.AddByTwoPoints(p1, p2)
    l2 = sk_slope.SketchLines.AddByTwoPoints(l1.EndSketchPoint, p3)
    sk_slope.SketchLines.AddByTwoPoints(l2.EndSketchPoint, l1.StartSketchPoint)
    prof_sl = sk_slope.Profiles.AddForSolid()
    ext_sl = cd.Features.ExtrudeFeatures.CreateExtrudeDefinition(prof_sl, K_JOIN_OPERATION)
    ext_sl.SetDistanceExtent(_db_len(BASE_W - 2.0 * wall_t), 20995)  # Symmetric
    cd.Features.ExtrudeFeatures.Add(ext_sl)

    # 4) Cắt 3 vòm chữ U cong R44 ở mặt trước (+Y) từ Z = 32 mm lên đỉnh Z = 255 mm
    # Giữ gờ chặn thấp 24 mm (Z=8..32) chống rơi trái khi cua, thoáng hoàn toàn cho ngàm ngang gắp!
    plane_front = get_xz_plane_at(cd, Y_DECK_SPLIT + 2.0)
    sk_u = cd.Sketches.Add(plane_front)
    for cx in (-96.0, 0.0, +96.0):
        r_u = 43.0
        p_tl = sk_u.ModelToSketchSpace(pt3d(inv, cx - r_u, Y_DECK_SPLIT + 2.0, bin_h + 4.0))
        p_bl = sk_u.ModelToSketchSpace(pt3d(inv, cx - r_u, Y_DECK_SPLIT + 2.0, 32.0 + r_u))
        p_bot = sk_u.ModelToSketchSpace(pt3d(inv, cx, Y_DECK_SPLIT + 2.0, 32.0))
        p_br = sk_u.ModelToSketchSpace(pt3d(inv, cx + r_u, Y_DECK_SPLIT + 2.0, 32.0 + r_u))
        p_tr = sk_u.ModelToSketchSpace(pt3d(inv, cx + r_u, Y_DECK_SPLIT + 2.0, bin_h + 4.0))

        _, skpt_bl, skpt_br = add_arc_3pt_endpoints(sk_u, p_bl, p_bot, p_br)
        l_l = sk_u.SketchLines.AddByTwoPoints(p_tl, skpt_bl)
        l_r = sk_u.SketchLines.AddByTwoPoints(skpt_br, p_tr)
        sk_u.SketchLines.AddByTwoPoints(l_r.EndSketchPoint, l_l.StartSketchPoint)
    prof_u = sk_u.Profiles.AddForSolid()
    ext_u = cd.Features.ExtrudeFeatures.CreateExtrudeDefinition(prof_u, K_CUT_OPERATION)
    ext_u.SetDistanceExtent(_db_len(18.0), 20994)  # Pháp tuyến XZ là +Y -> Negative hướng vào -Y cắt vách trước
    cd.Features.ExtrudeFeatures.Add(ext_u)

    # Lỗ M4 đáy thùng khớp lưới 40x40 của Base_Deck_Bin_1_3
    bin_holes = []
    for gx in (-80.0, 0.0, +80.0):
        for gy in (-210.0, -130.0):
            bin_holes.append((gx, gy, M4_CLEAR_D))
    cut_cyl_holes_at_z(inv, cd, 25.0, bin_holes, depth_mm=30.0, inward_negative_z=True)

    apply_petg_appearance(inv, doc, "orange")
    return verify_and_export_part(
        inv, doc, "Storage_Bin_3Lane", (300.0, Y_DECK_SPLIT - Y_REAR, bin_h), tol_mm=1.0
    )


def main() -> int:
    ensure_cad_dirs()
    print("=== DỰNG 5 CHI TIẾT CỤM BASE 500x300 MM (1/3 THÙNG + 2/3 CÁNH TAY) ===")
    inv = connect_inventor(visible=True, launch_if_closed=True)
    builders = [
        build_base_chassis_front,
        build_base_chassis_rear,
        build_base_deck_arm_2_3,
        build_base_deck_bin_1_3,
        build_storage_bin_3lane,
    ]
    results = [fn(inv) for fn in builders]
    print(f"\nHoàn tất cụm Base: {len(results)}/{len(builders)} chi tiết đạt chuẩn Inventor 2027.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
