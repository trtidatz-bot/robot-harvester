"""
Lắp ráp tổng thể Robot Harvester phiên bản layout mới trên Autodesk Inventor 2027 (100% đơn vị mm):
- Base: 500 x 300 mm, Z_belly = 64 mm (+4 mm trên đỉnh ray Z=60), Z_deck = 150 mm,
  chia 1/3 Thùng chứa 3 làn dốc 14° + 2/3 Trụ & Cánh tay + Khoang điện tử kín (Z = 71..145 mm).
- Trụ nâng 470 mm (235 + 235 mm) tại (X=0, Y=+125) -> Z_sh = 675 mm.
- Cánh tay EEZYbotARM MK2: L1 = 310 mm, L2 = 345 mm, L_grip = 105 mm + ngàm chữ C cong Ø80 mm.
- Đầy đủ linh kiện BOM có sẵn trong `Inventor/` (4 bánh xe Ø100 F_out=186, L_wb=180, 8x O-ring,
  2x BG37-520 + Mount, trục Ø8 + 2x 608ZZ + 4x long đền M8 + 2x vòng khóa trục 8mm,
  Pin 4S, RPi4B, 2x IBT-2, 3x DRV8825, 3x NEMA 17, 51106, GT2, Cam, Start LA16-11, E-Stop).

Xuất file:
- Nháp: `cad/drafts/iam/Robot_Harvester_Base_Arm_vN.iam`
- Chính: `Inventor/Robot_Harvester_Base_Arm.iam`
- 8 ảnh kiểm tra 1600x900 trong `cad/media/`:
  1. `Robot_Base_Arm_Iso.png`
  2. `Robot_Base_Arm_Side_YZ.png`
  3. `Robot_Base_Arm_Front_XZ.png`
  4. `Base_Internal_Layout.png` (ẩn 2 tấm sàn trên & thùng để soi khoang điện tử kín)
  5–7. `Arm_Turntable_GT2_Closeup.png`, `Arm_Shoulder_Elbow_Closeup.png`, `Arm_Wrist_Gripper_Closeup.png`
  8. `Front_Wheel_Retention_Closeup.png` (cận cảnh cụm cố định bánh trước: Base + 2 long đền M8 + 608ZZ + vòng khóa trục 8mm)
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Any

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from inventor_bridge import (  # noqa: E402
    INVENTOR_FINAL_DIR,
    MEDIA_DIR,
    _db_len,
    connect_inventor,
    ensure_cad_dirs,
    get_bounding_box_mm,
    new_assembly_mm,
    next_draft_path,
    save_final,
    step_refresh,
)

# ==============================================================================
# THÔNG SỐ TỌA ĐỘ LẮP RÁP (100% MM, HỆ TỌA ĐỘ THẾ GIỚI: +X CÂY, +Y TIẾN, +Z LÊN)
# ==============================================================================

Z_BELLY = 64.0
Z_FLOOR = 71.0
Z_AXLE = 91.0
Z_DECK = 150.0
Y_FRONT_AXLE = +90.0
Y_REAR_AXLE = -90.0
Y_SH = +125.0
Z_SH = 675.0
L1 = 310.0
L2 = 345.0

THETA1_DEG = 55.0
THETA2_DEG = 15.0
JAW_OPEN_DEG = 18.0

K_ISO_VIEW = 10759
K_FRONT_VIEW = 10764   # nhìn XZ
K_RIGHT_VIEW = 10765   # nhìn YZ


def _make_matrix(
    inv: Any,
    tx_mm: float,
    ty_mm: float,
    tz_mm: float,
    ex: tuple[float, float, float] = (1.0, 0.0, 0.0),
    ey: tuple[float, float, float] = (0.0, 1.0, 0.0),
    ez: tuple[float, float, float] = (0.0, 0.0, 1.0),
) -> Any:
    """Tạo ma trận đồng nhất 4x4 của Inventor COM (cột 0..2 là vector trục ex, ey, ez; cột 3 là tịnh tiến mm->cm)."""
    m = inv.TransientGeometry.CreateMatrix()
    data = [
        ex[0], ey[0], ez[0], _db_len(tx_mm),
        ex[1], ey[1], ez[1], _db_len(ty_mm),
        ex[2], ey[2], ez[2], _db_len(tz_mm),
        0.0,   0.0,   0.0,   1.0,
    ]
    m.PutMatrixData(data)
    return m


def _place(
    inv: Any,
    occs: Any,
    ipt_name: str,
    tx: float,
    ty: float,
    tz: float,
    ex: tuple[float, float, float] = (1.0, 0.0, 0.0),
    ey: tuple[float, float, float] = (0.0, 1.0, 0.0),
    ez: tuple[float, float, float] = (0.0, 0.0, 1.0),
) -> Any:
    path = INVENTOR_FINAL_DIR / ipt_name
    if not path.exists():
        raise FileNotFoundError(f"Thiếu file linh kiện để lắp ráp: {path}")
    mat = _make_matrix(inv, tx, ty, tz, ex, ey, ez)
    return occs.Add(str(path), mat)


def _set_camera(
    inv: Any,
    eye_mm: tuple[float, float, float],
    target_mm: tuple[float, float, float],
    up: tuple[float, float, float] = (0.0, 0.0, 1.0),
    fit: bool = True,
    extent_mm: float = 0.0,
) -> None:
    view = inv.ActiveView
    if view is None:
        return
    cam = view.Camera
    tg = inv.TransientGeometry
    cam.Eye = tg.CreatePoint(_db_len(eye_mm[0]), _db_len(eye_mm[1]), _db_len(eye_mm[2]))
    cam.Target = tg.CreatePoint(_db_len(target_mm[0]), _db_len(target_mm[1]), _db_len(target_mm[2]))
    cam.UpVector = tg.CreateUnitVector(*up)
    cam.Perspective = False
    if not fit and extent_mm > 0.0:
        cam.SetExtents(_db_len(extent_mm * (16.0 / 9.0)), _db_len(extent_mm))
    cam.Apply()
    if fit:
        view.Fit(True)
    view.Update()


def main() -> int:
    ensure_cad_dirs()
    print("=== LẮP RÁP TỔNG THỂ ROBOT HARVESTER BASE + CÁNH TAY MK2 TRÊN INVENTOR 2027 ===")
    inv = connect_inventor(visible=True, launch_if_closed=True)
    doc = new_assembly_mm(inv)
    cd = doc.ComponentDefinition
    occs = cd.Occurrences

    # 1) CỤM BASE 500 x 300 MM (Z_belly = 64, Z_deck = 150)
    _place(inv, occs, "Base_Chassis_Front.ipt", 0.0, 0.0, Z_BELLY)
    _place(inv, occs, "Base_Chassis_Rear.ipt", 0.0, 0.0, Z_BELLY)
    occ_deck_arm = _place(inv, occs, "Base_Deck_Arm_2_3.ipt", 0.0, 0.0, 145.0)
    occ_deck_bin = _place(inv, occs, "Base_Deck_Bin_1_3.ipt", 0.0, 0.0, 145.0)
    occ_bin = _place(inv, occs, "Storage_Bin_3Lane.ipt", 0.0, 0.0, Z_DECK)

    # 2) HỆ BÁNH XE Ø100 (F_out = 186, L_wb = 180) + 8x O-RING + TRỤC TRƯỚC + 2x BG37-520
    ex_r, ey_r, ez_r = (0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0)   # R_y(+90): +Z -> +X
    ex_l, ey_l, ez_l = (0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0)  # R_y(-90): +Z -> -X

    for y_ax, w_name in ((Y_FRONT_AXLE, "FrontWheel.ipt"), (Y_REAR_AXLE, "BackWheel.ipt")):
        _place(inv, occs, w_name, +160.0, y_ax, Z_AXLE, ex_r, ey_r, ez_r)
        _place(inv, occs, w_name, -160.0, y_ax, Z_AXLE, ex_l, ey_l, ez_l)
        for x_or in (-150.0, -110.0, +110.0, +150.0):
            _place(inv, occs, "O_Ring_NBR_55x3.5.ipt", x_or, y_ax, Z_AXLE, ex_r, ey_r, ez_r)

    _place(inv, occs, "Front_Axle_Shaft_8mm.ipt", 0.0, Y_FRONT_AXLE, Z_AXLE, ex_r, ey_r, ez_r)
    for side in (-1.0, +1.0):
        _place(inv, occs, "Bearing_608ZZ.ipt", side * 89.5, Y_FRONT_AXLE, Z_AXLE, ex_r, ey_r, ez_r)
        _place(inv, occs, "Washer_M8_14x1.5.ipt", side * 83.75, Y_FRONT_AXLE, Z_AXLE, ex_r, ey_r, ez_r)
        _place(inv, occs, "Washer_M8_14x1.5.ipt", side * 85.25, Y_FRONT_AXLE, Z_AXLE, ex_r, ey_r, ez_r)
        _place(inv, occs, "Shaft_Collar_8mm.ipt", side * 163.7, Y_FRONT_AXLE, Z_AXLE, ex_r, ey_r, ez_r)

    # 2x JGB37_520_Mount + 2x BG37-520 (trục lệch tâm xuống dưới Z=91, thân ở Z=98, đế nằm thẳng trên Z_floor=71)
    _place(inv, occs, "JGB37_520_Mount.ipt", +75.0, Y_REAR_AXLE, Z_FLOOR, (0, -1, 0), (0, 0, 1), (-1, 0, 0))
    _place(inv, occs, "JGB37_520_Mount.ipt", -75.0, Y_REAR_AXLE, Z_FLOOR, (0, 1, 0), (0, 0, 1), (1, 0, 0))
    _place(inv, occs, "BG37-520.ipt", +13.0, Y_REAR_AXLE, Z_AXLE + 7.0, (1, 0, 0), (0, 0, -1), (0, 1, 0))
    _place(inv, occs, "BG37-520.ipt", -13.0, Y_REAR_AXLE, Z_AXLE + 7.0, (-1, 0, 0), (0, 0, -1), (0, -1, 0))

    # 3) ĐIỆN TỬ, NGUỒN & GIAO DIỆN TRONG KHOANG KÍN (Z = 71..145) & MŨI TRƯỚC (Z = 150)
    _place(inv, occs, "Battery_4S_21700.ipt", 0.0, -195.0, Z_FLOOR)
    _place(inv, occs, "RPi4B_Aluminum_DualFan.ipt", -38.0, +130.0, Z_FLOOR + 5.0)
    _place(inv, occs, "Driver_IBT2_BTS7960.ipt", -105.0, -195.0, Z_FLOOR)
    _place(inv, occs, "Driver_IBT2_BTS7960.ipt", +105.0, -195.0, Z_FLOOR)
    for x_drv in (-48.0, 0.0, +48.0):
        _place(inv, occs, "Driver_DRV8825_With_Shield.ipt", x_drv, -52.0, Z_FLOOR)
    _place(inv, occs, "Cam_RPi_OV5647.ipt", 0.0, +172.0, Z_FLOOR + 2.0, (1, 0, 0), (0, -1, 0), (0, 0, -1))

    _place(inv, occs, "Button_EStop_22mm.ipt", -105.0, +222.0, Z_DECK)
    _place(inv, occs, "Button_Start_LA16_11.ipt", -45.0, +222.0, Z_DECK)
    # Đã bỏ Display_LCD1602_I2C.ipt & Switch_MTS102.ipt khỏi BOM (hiển thị qua Web Dashboard)

    # Cam Logitech C930e xoay dọc Portrait (90°) hướng sang cây +X tại (-115, +155, 620)
    _place(
        inv, occs, "Cam_Logitech_C930e.ipt",
        -115.0, +155.0, 620.0,
        (0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0),
    )

    # 4) TRỤ NÂNG 470 MM (235 + 235 MM) & BỘ ĐAI GT2 ĐẾ XOAY (homing KW12-3 #0 Base)
    _place(inv, occs, "Tower_Lower_235.ipt", 0.0, Y_SH, Z_DECK)
    _place(inv, occs, "Tower_Upper_235.ipt", 0.0, Y_SH, Z_DECK + 235.0)
    _place(inv, occs, "NEMA17_17HS4401.ipt", 0.0, Y_SH - 99.2, 576.0)
    _place(inv, occs, "GT2_Pulley_20T.ipt", 0.0, Y_SH - 99.2, 584.0)
    _place(inv, occs, "GT2_Pulley_60T.ipt", 0.0, Y_SH, 582.5)
    _place(
        inv, occs, "GT2_Belt_280.ipt",
        0.0, Y_SH - 99.2, 592.75,
        (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0),
    )
    _place(inv, occs, "Thrust_Bearing_51106.ipt", 0.0, Y_SH, 614.0)
    _place(inv, occs, "Arm_Turntable_Shoulder_Hub.ipt", 0.0, Y_SH, 625.0)

    # 2x NEMA17_Planetary_1_14 gắn 2 má trước/sau (Y = +125 +- 42, Z_SH = 675)
    _place(inv, occs, "NEMA17_Planetary_1_14.ipt", 0.0, Y_SH + 42.0, Z_SH, (1, 0, 0), (0, 0, 1), (0, -1, 0))
    _place(inv, occs, "NEMA17_Planetary_1_14.ipt", 0.0, Y_SH - 42.0, Z_SH, (1, 0, 0), (0, 0, -1), (0, 1, 0))

    # 5) CÁNH TAY MK2 ĐẦY ĐỦ TRUYỀN ĐỘNG (L1=310 @ 55°, L2=345 @ 15°, L_grip=105 @ 0°)
    t1 = math.radians(THETA1_DEG)
    t2 = math.radians(THETA2_DEG)
    t2_crank = math.radians(THETA2_DEG - 15.0)
    ex1 = (math.cos(t1), 0.0, math.sin(t1))
    ey1 = (-math.sin(t1), 0.0, math.cos(t1))
    ez1 = (0.0, -1.0, 0.0)

    ex2 = (math.cos(t2), 0.0, math.sin(t2))
    ey2 = (-math.sin(t2), 0.0, math.cos(t2))
    ez2 = (0.0, -1.0, 0.0)

    ex_c = (math.cos(t2_crank), 0.0, math.sin(t2_crank))
    ey_c = (-math.sin(t2_crank), 0.0, math.cos(t2_crank))

    x_el = L1 * math.cos(t1)
    z_el = Z_SH + L1 * math.sin(t1)
    x_wr = x_el + L2 * math.cos(t2)
    z_wr = z_el + L2 * math.sin(t2)

    # Khớp nối trục Vai + Chốt vai
    _place(inv, occs, "Arm_Shoulder_Drive_Coupler.ipt", 0.0, Y_SH + 5.0, Z_SH, (1, 0, 0), (0, 0, -1), (0, 1, 0))
    _place(inv, occs, "Arm_Pin_8mm_30.ipt", 0.0, Y_SH - 7.5, Z_SH, (1, 0, 0), (0, 0, -1), (0, 1, 0))

    # Tay đòn chủ động khuỷu 75 mm + Thanh truyền đẩy khuỷu 310 mm + Bạc đạn 624ZZ & Chốt Ø4
    _place(inv, occs, "Arm_Elbow_Drive_Crank_75.ipt", 0.0, Y_SH - 31.0, Z_SH, ex_c, (-ey_c[0], -ey_c[1], -ey_c[2]), (0, 1, 0))
    x_cr_tip = -75.0 * math.cos(t2_crank)
    z_cr_tip = Z_SH - 75.0 * math.sin(t2_crank)
    _place(inv, occs, "Arm_Elbow_Pushrod_310.ipt", x_cr_tip, Y_SH - 17.0, z_cr_tip, ex1, ey1, ez1)
    _place(inv, occs, "Bearing_624ZZ.ipt", x_cr_tip, Y_SH - 26.0, z_cr_tip, (1, 0, 0), (0, 0, 1), (0, -1, 0))
    _place(inv, occs, "Bearing_624ZZ.ipt", x_cr_tip, Y_SH - 21.0, z_cr_tip, (1, 0, 0), (0, 0, 1), (0, -1, 0))
    _place(inv, occs, "Arm_Pin_4mm_18.ipt", x_cr_tip, Y_SH - 31.0, z_cr_tip, (1, 0, 0), (0, 0, -1), (0, 1, 0))

    x_cr_el = x_el + x_cr_tip
    z_cr_el = z_el - 75.0 * math.sin(t2_crank)
    _place(inv, occs, "Bearing_624ZZ.ipt", x_cr_el, Y_SH - 21.0, z_cr_el, (1, 0, 0), (0, 0, 1), (0, -1, 0))
    _place(inv, occs, "Bearing_624ZZ.ipt", x_cr_el, Y_SH - 13.5, z_cr_el, (1, 0, 0), (0, 0, 1), (0, -1, 0))
    _place(inv, occs, "Arm_Pin_4mm_18.ipt", x_cr_el, Y_SH - 24.0, z_cr_el, (1, 0, 0), (0, 0, -1), (0, 1, 0))

    # Link1 (giữa dy=-5..+5) + Link2 (dy=-16..-6) + Thanh bình hành 310 (dy=+6..+12) & 345 (dy=+20.6..+26.6)
    _place(inv, occs, "Arm_Link1_Upper_310.ipt", 0.0, Y_SH + 5.0, Z_SH, ex1, ey1, ez1)
    _place(inv, occs, "Arm_Link2_Forearm_345.ipt", x_el, Y_SH - 6.0, z_el, ex2, ey2, ez2)
    _place(
        inv, occs, "Arm_Parallelogram_Rod_310.ipt",
        0.0, Y_SH + 12.0, Z_SH + 35.0, ex1, ey1, ez1,
    )
    _place(
        inv, occs, "Arm_Parallelogram_Rod_345.ipt",
        x_el, Y_SH + 26.6, z_el + 35.0, ex2, ey2, ez2,
    )

    # Bạc đạn 624ZZ & Chốt bình hành tại đỉnh Hub (0, Z_SH+35)
    _place(inv, occs, "Bearing_624ZZ.ipt", 0.0, Y_SH + 15.6, Z_SH + 35.0, (1, 0, 0), (0, 0, 1), (0, -1, 0))
    _place(inv, occs, "Bearing_624ZZ.ipt", 0.0, Y_SH + 8.0, Z_SH + 35.0, (1, 0, 0), (0, 0, 1), (0, -1, 0))
    _place(inv, occs, "Arm_Pin_4mm_18.ipt", 0.0, Y_SH + 5.0, Z_SH + 35.0, (1, 0, 0), (0, 0, -1), (0, 1, 0))

    # Khớp bẩy khuỷu Elbow_Rocker_35 (dy=+12.8..+19.8) + Chốt khuỷu Ø8x40 + Bạc đạn 608ZZ/624ZZ
    _place(inv, occs, "Arm_Elbow_Rocker_35.ipt", x_el, Y_SH + 19.8, z_el, (1, 0, 0), (0, 0, 1), (0, -1, 0))
    _place(inv, occs, "Bearing_608ZZ.ipt", x_el, Y_SH - 1.4, z_el, (1, 0, 0), (0, 0, 1), (0, -1, 0))
    _place(inv, occs, "Bearing_608ZZ.ipt", x_el, Y_SH - 12.4, z_el, (1, 0, 0), (0, 0, 1), (0, -1, 0))
    _place(inv, occs, "Bearing_608ZZ.ipt", x_el, Y_SH + 16.3, z_el, (1, 0, 0), (0, 0, 1), (0, -1, 0))
    _place(inv, occs, "Arm_Pin_8mm_40.ipt", x_el, Y_SH - 17.0, z_el, (1, 0, 0), (0, 0, -1), (0, 1, 0))

    _place(inv, occs, "Bearing_624ZZ.ipt", x_el, Y_SH + 8.0, z_el + 35.0, (1, 0, 0), (0, 0, 1), (0, -1, 0))
    _place(inv, occs, "Bearing_624ZZ.ipt", x_el, Y_SH + 15.4, z_el + 35.0, (1, 0, 0), (0, 0, 1), (0, -1, 0))
    _place(inv, occs, "Bearing_624ZZ.ipt", x_el, Y_SH + 22.6, z_el + 35.0, (1, 0, 0), (0, 0, 1), (0, -1, 0))
    _place(inv, occs, "Arm_Pin_4mm_18.ipt", x_el, Y_SH + 6.0, z_el + 35.0, (1, 0, 0), (0, 0, -1), (0, 1, 0))

    # Cổ tay giữ ngang (dày 24 mm: dy=-5..+19) + Bạc đạn + Chốt Ø8x32 + Servo MG996R (+Y) + Scotch Yoke + Ngàm chữ C
    ex_w, ey_w, ez_w = (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0)
    _place(inv, occs, "Arm_Wrist_Gripper_105.ipt", x_wr, Y_SH + 19.0, z_wr, ex_w, ey_w, ez_w)
    _place(inv, occs, "Bearing_608ZZ.ipt", x_wr, Y_SH - 12.4, z_wr, (1, 0, 0), (0, 0, 1), (0, -1, 0))
    _place(inv, occs, "Bearing_608ZZ.ipt", x_wr, Y_SH - 1.4, z_wr, (1, 0, 0), (0, 0, 1), (0, -1, 0))
    _place(inv, occs, "Arm_Pin_8mm_32.ipt", x_wr, Y_SH - 16.0, z_wr, (1, 0, 0), (0, 0, -1), (0, 1, 0))

    _place(inv, occs, "Bearing_624ZZ.ipt", x_wr, Y_SH + 22.6, z_wr + 35.0, (1, 0, 0), (0, 0, 1), (0, -1, 0))
    _place(inv, occs, "Bearing_624ZZ.ipt", x_wr, Y_SH + 16.4, z_wr + 35.0, (1, 0, 0), (0, 0, 1), (0, -1, 0))
    _place(inv, occs, "Arm_Pin_4mm_18.ipt", x_wr, Y_SH + 10.0, z_wr + 35.0, (1, 0, 0), (0, 0, -1), (0, 1, 0))

    # Servo MG996R áp sát mặt +Y cổ tay (dy = +19), thân hướng ra +Y, trục vào hốc chữ U (dy = +1..+6)
    _place(
        inv, occs, "Servo_MG996R.ipt",
        x_wr + 30.25, Y_SH + 49.0, z_wr,
        (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0),
    )

    # Cặp ngàm chữ C đối xứng (jaw_open_deg = 18°, dày 3 mm ở dy = +0.1..+3.1) + chốt Ø3
    ja = math.radians(JAW_OPEN_DEG)
    cja, sja = math.cos(ja), math.sin(ja)
    _place(
        inv, occs, "Gripper_Jaw_C_Curved.ipt",
        x_wr + 58.0, Y_SH + 3.1, z_wr - 19.0,
        (cja, 0.0, -sja), (sja, 0.0, cja), (0.0, -1.0, 0.0),
    )
    _place(
        inv, occs, "Gripper_Jaw_C_Curved.ipt",
        x_wr + 58.0, Y_SH + 0.1, z_wr + 19.0,
        (cja, 0.0, +sja), (sja, 0.0, -cja), (0.0, 1.0, 0.0),
    )
    _place(inv, occs, "Arm_Pin_3mm_16.ipt", x_wr + 58.0, Y_SH - 5.0, z_wr - 19.0, (1, 0, 0), (0, 0, -1), (0, 1, 0))
    _place(inv, occs, "Arm_Pin_3mm_16.ipt", x_wr + 58.0, Y_SH - 5.0, z_wr + 19.0, (1, 0, 0), (0, 0, -1), (0, 1, 0))

    # Cơ cấu dẫn động ngàm tách lớp (Horn dy=+3.3..+5.8, Yoke dy=+0.3..+3.1, PushLink dy=-2.6..-0.1)
    x_jaw_pin = x_wr + 58.0 - 22.0 * cja
    dz_jaw_pin = 19.0 - 22.0 * sja
    dz_link = dz_jaw_pin - 5.0
    dx_link = math.sqrt(max(1.0, 18.0 * 18.0 - dz_link * dz_link))
    x_yoke = x_jaw_pin - dx_link
    ang_lo = math.atan2(-dz_link, dx_link)
    ang_hi = math.atan2(+dz_link, dx_link)

    _place(
        inv, occs, "Gripper_Servo_Horn_1Arm.ipt",
        x_wr + 40.25, Y_SH + 5.8, z_wr,
        (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0),
    )
    _place(
        inv, occs, "Gripper_Drive_Yoke.ipt",
        x_yoke, Y_SH + 3.1, z_wr,
        (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0),
    )
    _place(
        inv, occs, "Gripper_Push_Link.ipt",
        x_yoke, Y_SH - 0.1, z_wr - 5.0,
        (math.cos(ang_lo), 0.0, math.sin(ang_lo)),
        (-math.sin(ang_lo), 0.0, math.cos(ang_lo)),
        (0.0, -1.0, 0.0),
    )
    _place(
        inv, occs, "Gripper_Push_Link.ipt",
        x_yoke, Y_SH - 0.1, z_wr + 5.0,
        (math.cos(ang_hi), 0.0, math.sin(ang_hi)),
        (-math.sin(ang_hi), 0.0, math.cos(ang_hi)),
        (0.0, -1.0, 0.0),
    )

    step_refresh(inv, doc, fit=True, pause_sec=0.5)
    bbox = get_bounding_box_mm(cd)
    print(f"  [Assembly] BoundingBox tổng thể (vươn tay +X): {bbox[0]} x {bbox[1]} x {bbox[2]} mm")

    # Kiểm tra va chạm (Analyze Interference) cho cụm cánh tay & truyền động
    try:
        arm_set = inv.TransientObjects.CreateObjectCollection()
        for occ in occs:
            if any(k in occ.Name for k in ("Tower_Upper", "NEMA17", "GT2_", "51106", "Arm_", "Gripper_", "Servo_MG996R", "Bearing_")):
                arm_set.Add(occ)
        res = cd.AnalyzeInterference(arm_set)
        print(f"  [Interference] Tổng số cặp giao cắt (cụm cánh tay): {res.Count}")
        for idx in range(1, min(res.Count + 1, 60)):
            inter = res.Item(idx)
            vol_mm3 = float(inter.Volume) * 1000.0
            print(f"    - #{idx}: {inter.OccurrenceOne.Name} <-> {inter.OccurrenceTwo.Name} | V={vol_mm3:.2f} mm^3")

        # Kiểm tra va chạm riêng cụm trục bánh trước (Base + FrontWheel + Trục Ø8 + 608ZZ + Long đền M8 + Vòng khóa trục 8mm)
        front_axle_set = inv.TransientObjects.CreateObjectCollection()
        for occ in occs:
            name = occ.Name
            if any(k in name for k in ("Base_Chassis_Front", "FrontWheel", "Front_Axle_Shaft_8mm", "Washer_M8_14x1.5", "Shaft_Collar_8mm")):
                front_axle_set.Add(occ)
            elif "Bearing_608ZZ" in name:
                z_pos_mm = float(occ.Transformation.Cell(3, 4)) * 10.0
                if z_pos_mm < 200.0:
                    front_axle_set.Add(occ)
        res_front = cd.AnalyzeInterference(front_axle_set)
        print(f"  [Interference] Tổng số cặp giao cắt (cụm trục bánh trước): {res_front.Count}")
        for idx in range(1, min(res_front.Count + 1, 60)):
            inter = res_front.Item(idx)
            vol_mm3 = float(inter.Volume) * 1000.0
            print(f"    - #{idx}: {inter.OccurrenceOne.Name} <-> {inter.OccurrenceTwo.Name} | V={vol_mm3:.2f} mm^3")
    except Exception as exc:
        print(f"  [Interference] Bỏ qua kiểm tra COM ({exc})")

    # Lưu bản nháp và chốt bản chính vào Inventor/
    prev_silent = getattr(inv, "SilentOperation", False)
    try:
        inv.SilentOperation = True
        draft_path = next_draft_path("Robot_Harvester_Base_Arm", ext=".iam", versioned=True)
        doc.SaveAs(str(draft_path), True)
        final_path = save_final(doc, "Robot_Harvester_Base_Arm.iam", save_copy_only=False)
    finally:
        try:
            inv.SilentOperation = prev_silent
        except Exception:
            pass

    # Chụp 4 góc ảnh 1600x900
    _set_camera(inv, (1400.0, 1300.0, 1250.0), (150.0, 30.0, 480.0))
    p_iso = MEDIA_DIR / "Robot_Base_Arm_Iso.png"
    inv.ActiveView.SaveAsBitmap(str(p_iso), 1600, 900)

    _set_camera(inv, (1800.0, 50.0, 500.0), (120.0, 50.0, 500.0))
    p_side = MEDIA_DIR / "Robot_Base_Arm_Side_YZ.png"
    inv.ActiveView.SaveAsBitmap(str(p_side), 1600, 900)

    _set_camera(inv, (180.0, 1800.0, 500.0), (180.0, 0.0, 500.0))
    p_front = MEDIA_DIR / "Robot_Base_Arm_Front_XZ.png"
    inv.ActiveView.SaveAsBitmap(str(p_front), 1600, 900)

    # Ẩn 2 tấm sàn & thùng để chụp khoang điện tử kín bên trong Base
    for occ in (occ_deck_arm, occ_deck_bin, occ_bin):
        occ.Visible = False
    _set_camera(inv, (-450.0, 500.0, 580.0), (0.0, 0.0, 110.0))
    p_int = MEDIA_DIR / "Base_Internal_Layout.png"
    inv.ActiveView.SaveAsBitmap(str(p_int), 1600, 900)
    for occ in (occ_deck_arm, occ_deck_bin, occ_bin):
        occ.Visible = True

    # Chụp thêm 3 góc cận cảnh cụm cánh tay (Đế xoay GT2, Vai/Khuỷu, Cổ tay/Ngàm)
    _set_camera(inv, (-320.0, -240.0, 740.0), (0.0, Y_SH - 35.0, 625.0), fit=False, extent_mm=260.0)
    p_gt2 = MEDIA_DIR / "Arm_Turntable_GT2_Closeup.png"
    inv.ActiveView.SaveAsBitmap(str(p_gt2), 1600, 900)

    _set_camera(inv, (x_el * 0.5 - 320.0, Y_SH - 520.0, Z_SH + 260.0), (x_el * 0.5, Y_SH, Z_SH + 135.0), fit=False, extent_mm=440.0)
    p_arm = MEDIA_DIR / "Arm_Shoulder_Elbow_Closeup.png"
    inv.ActiveView.SaveAsBitmap(str(p_arm), 1600, 900)

    _set_camera(inv, (x_wr - 120.0, Y_SH - 280.0, z_wr + 110.0), (x_wr + 45.0, Y_SH, z_wr), fit=False, extent_mm=200.0)
    p_wrist = MEDIA_DIR / "Arm_Wrist_Gripper_Closeup.png"
    inv.ActiveView.SaveAsBitmap(str(p_wrist), 1600, 900)

    # Cận cảnh cụm cố định bánh trước phải (+X): thấy đồng thời vách Base, 2 long đền M8, 608ZZ, FrontWheel và vòng khóa trục 8mm
    _set_camera(inv, (150.0, 360.0, 200.0), (124.0, Y_FRONT_AXLE, Z_AXLE), fit=False, extent_mm=180.0)
    p_front_wheel = MEDIA_DIR / "Front_Wheel_Retention_Closeup.png"
    inv.ActiveView.SaveAsBitmap(str(p_front_wheel), 1600, 900)

    doc.Close(True)

    for p in (draft_path, final_path, p_iso, p_side, p_front, p_int, p_gt2, p_arm, p_wrist, p_front_wheel):
        if not p.exists() or p.stat().st_size <= 0:
            raise RuntimeError(f"File đầu ra rỗng hoặc không tồn tại: {p}")

    print(f"  [Output] Draft IAM : {draft_path} ({draft_path.stat().st_size // 1024} KB)")
    print(f"  [Output] Final IAM : {final_path} ({final_path.stat().st_size // 1024} KB)")
    print("  [Output] 8 PNG     : Iso, Side_YZ, Front_XZ, Base_Internal, GT2_Closeup, Arm_Closeup, Wrist_Closeup, Front_Wheel_Retention_Closeup (1600x900)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
