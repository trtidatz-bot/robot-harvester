"""
Mô phỏng 3D cánh tay EEZYbotARM MK2 & Base mới (H_tower=470 mm, Z_sh=675 mm, L1=310 mm,
L2=345 mm, L_grip=105 mm, Base 500x300 mm chia 1/3 Thùng 3 làn + 2/3 Cánh tay) hoạt động
trực tiếp trên sa bàn `Inventor/Sa_Ban_Sample.ipt` bằng Autodesk Inventor 2027 COM + PIL
+ Windows Media Foundation H.264 (`win_mf_mp4.py`).

Đầu ra:
- `cad/drafts/ipt/Sim_Fruit_80mm.ipt`
- `cad/drafts/iam/Robot_Arena_Sim_v2.iam`
- `cad/demo/arm_reach_demo_v2.mp4` (1280x720 @ 24fps, 25.0s = 600 frames, 5 cảnh)
- `cad/demo/v2_scene{1..5}_*.png`
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from PIL import Image, ImageDraw, ImageFont

SCRIPTS_DIR = Path(__file__).resolve().parent
ROOT_DIR = SCRIPTS_DIR.parents[1]
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from inv_common import apply_appearance, set_iso_view  # noqa: E402
from inventor_bridge import (  # noqa: E402
    DRAFTS_IAM_DIR,
    DRAFTS_IPT_DIR,
    INVENTOR_FINAL_DIR,
    K_JOIN_OPERATION,
    _db_len,
    add_user_param,
    connect_inventor,
    ensure_cad_dirs,
    new_assembly_mm,
    new_part_mm,
    pt2d,
    step_refresh,
)
from win_mf_mp4 import MFVideoWriter  # noqa: E402

# ==============================================================================
# 1. THÔNG SỐ HÌNH HỌC & ĐỘNG HỌC ĐỒNG BỘ VỚI CAD MỚI (100% MM, ĐỘ)
# ==============================================================================

L1 = 310.0
L2 = 345.0
L_GRIP = 105.0
Z_BELLY = 64.0
Z_FLOOR = 71.0
Z_AXLE = 91.0
Z_DECK = 150.0
H_TOWER = 470.0
Z_TURNTABLE = 625.0
Z_SHOULDER = 675.0  # 150 + 470 + 5 (51106) + 50 (Hub)

# Đặt robot trên đoạn ray thẳng phải (+X = +630 mm), quay 180° để trục Vai tại (+630, 0, 675)
X_ROBOT = +630.0
Y_ROBOT = +125.0
X_BASE = +630.0
Y_BASE = 0.0

# Soft Limits (nhánh khuỷu trên + gập sâu θ2_min = -112° lấy đáy thùng 1/3)
THETA_BASE_LIM = (-185.0, +185.0)
THETA_SH_LIM = (-36.0, +140.0)
THETA_FA_LIM = (-115.0, +70.0)
ELBOW_INTERIOR_LIM = (28.0, 155.0)
LIFT_Z_MM = 25.0

FRUIT_D = 80.0
WIDTH = 1280
HEIGHT = 720
FPS = 24
TOTAL_FRAMES = 600  # 25.0s @ 24fps

DEMO_DIR = ROOT_DIR / "cad" / "demo"
TEMP_DIR = ROOT_DIR / "cad" / "temp"
VIDEO_PATH = DEMO_DIR / "arm_reach_demo_v2.mp4"

FONT_BOLD = r"C:\Windows\Fonts\segoeuib.ttf"
FONT_REG = r"C:\Windows\Fonts\segoeui.ttf"


# ==============================================================================
# 2. ĐỘNG HỌC THUẬN / NGƯỢC (100% PYTHON MATH THUẦN)
# ==============================================================================

@dataclass
class IKResult:
    label: str
    xyz: tuple[float, float, float]
    tb: float
    ts: float
    tf: float
    el_rel: float
    el_inter: float
    r_tip: float
    d_wrist: float
    reach_pct: float
    reachable: bool
    status: str
    note: str


def solve_ik(
    label: str,
    xyz: tuple[float, float, float],
    tb_hint: float | None = None,
) -> IKResult:
    tx, ty, tz = xyz
    dx = tx - X_BASE
    dy = ty - Y_BASE
    tb = math.degrees(math.atan2(-dy, -dx))
    if tb_hint is not None:
        # Giữ liên tục nhánh xoay -180° khi hướng về phía ống BTC (+X_world)
        while tb - tb_hint > 180.0:
            tb -= 360.0
        while tb - tb_hint < -180.0:
            tb += 360.0

    r_tip = math.hypot(dx, dy)
    r_w = r_tip - L_GRIP
    z_w = tz - Z_SHOULDER
    d_w = math.hypot(r_w, z_w)
    d_max = L1 + L2
    d_min = abs(L1 - L2)
    pct = 100.0 * d_w / d_max

    if d_w > d_max or d_w < d_min + 1e-6:
        phi = math.degrees(math.atan2(z_w, r_w))
        return IKResult(
            label, xyz, tb, phi, phi, 0.0, 180.0, r_tip, d_w, pct,
            False, "VƯỢT TẦM", f"d_w={d_w:.1f} ngoài [{d_min:.0f}, {d_max:.0f}]",
        )

    phi = math.atan2(z_w, r_w)
    cos_psi = max(-1.0, min(1.0, (L1 * L1 + d_w * d_w - L2 * L2) / (2.0 * L1 * d_w)))
    # Thử nhánh khuỷu trên (+acos); nếu quá giới hạn khuỷu (vd gắp đáy thùng gần) thử nhánh khuỷu dưới (-acos)
    candidates = []
    for sign in (+1.0, -1.0):
        ts = math.degrees(phi + sign * math.acos(cos_psi))
        re = L1 * math.cos(math.radians(ts))
        ze = L1 * math.sin(math.radians(ts))
        tf = math.degrees(math.atan2(z_w - ze, r_w - re))
        el_rel = tf - ts
        el_inter = 180.0 + el_rel
        # Đưa el_inter về [0, 360)
        if el_inter > 180.0:
            el_inter = 360.0 - el_inter
        ok_lim = (
            THETA_BASE_LIM[0] <= tb <= THETA_BASE_LIM[1]
            and THETA_SH_LIM[0] <= ts <= THETA_SH_LIM[1]
            and THETA_FA_LIM[0] <= tf <= THETA_FA_LIM[1]
            and ELBOW_INTERIOR_LIM[0] <= el_inter <= ELBOW_INTERIOR_LIM[1]
        )
        candidates.append((ok_lim, sign, ts, tf, el_rel, el_inter))

    # Ưu tiên nhánh khuỷu trên hợp lệ, nếu không có mới lấy nhánh hợp lệ còn lại
    chosen = next((c for c in candidates if c[0]), candidates[0])
    ok_lim, _, ts, tf, el_rel, el_inter = chosen
    sing_warn = pct > 97.0
    ok = ok_lim and not sing_warn
    status = "ĐẠT" if ok else "CẢNH BÁO"
    note = f"R={pct:.1f}%" if ok else f"Gần biên R={pct:.1f}% / SoftLimit"
    return IKResult(label, xyz, tb, ts, tf, el_rel, el_inter, r_tip, d_w, pct, ok, status, note)


def forward_kinematics(tb_deg: float, ts_deg: float, tf_deg: float) -> dict[str, tuple[float, float, float]]:
    yaw = math.radians(180.0 + tb_deg)
    ux, uy = math.cos(yaw), math.sin(yaw)
    t1 = math.radians(ts_deg)
    t2 = math.radians(tf_deg)

    r_el = L1 * math.cos(t1)
    z_el = Z_SHOULDER + L1 * math.sin(t1)
    r_wr = r_el + L2 * math.cos(t2)
    z_wr = z_el + L2 * math.sin(t2)
    r_tip = r_wr + L_GRIP

    return {
        "shoulder": (X_BASE, Y_BASE, Z_SHOULDER),
        "elbow": (X_BASE + r_el * ux, Y_BASE + r_el * uy, z_el),
        "wrist": (X_BASE + r_wr * ux, Y_BASE + r_wr * uy, z_wr),
        "tip": (X_BASE + r_tip * ux, Y_BASE + r_tip * uy, z_wr),
        "u_rad": (ux, uy, 0.0),
        "u_lat": (-uy, ux, 0.0),
    }


# ==============================================================================
# 3. TẠO TRÁI MẪU Ø80 MM & HELPER MA TRẬN INVENTOR
# ==============================================================================

def ensure_fruit_part(inv: Any) -> Path:
    fruit_path = DRAFTS_IPT_DIR / "Sim_Fruit_80mm.ipt"
    if fruit_path.exists() and fruit_path.stat().st_size > 1024:
        return fruit_path

    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    add_user_param(cd, "Fruit_Diameter", FRUIT_D, "Đường kính trái cây mẫu (mm)")
    xz_plane = cd.WorkPlanes.Item("XZ Plane")
    sk = cd.Sketches.Add(xz_plane)
    r = FRUIT_D * 0.5
    p_bot = pt2d(inv, 0.0, -r)
    p_mid = pt2d(inv, r, 0.0)
    p_top = pt2d(inv, 0.0, +r)
    arc = sk.SketchArcs.AddByThreePoints(p_bot, p_mid, p_top)
    axis_ln = sk.SketchLines.AddByTwoPoints(arc.EndSketchPoint, arc.StartSketchPoint)
    axis_ln.Centerline = True
    prof = sk.Profiles.AddForSolid()
    cd.Features.RevolveFeatures.AddFull(prof, axis_ln, K_JOIN_OPERATION)
    apply_appearance(inv, doc, ["Smooth - Red", "Red", "Orange", "Smooth - Orange"])
    set_iso_view(inv)
    step_refresh(inv, doc, fit=True, pause_sec=0.2)

    prev_silent = getattr(inv, "SilentOperation", False)
    try:
        inv.SilentOperation = True
        doc.SaveAs(str(fruit_path), False)
    finally:
        inv.SilentOperation = prev_silent
        doc.Close(True)
    return fruit_path


def _make_matrix(
    inv: Any,
    tx_mm: float,
    ty_mm: float,
    tz_mm: float,
    ex: tuple[float, float, float] = (1.0, 0.0, 0.0),
    ey: tuple[float, float, float] = (0.0, 1.0, 0.0),
    ez: tuple[float, float, float] = (0.0, 0.0, 1.0),
) -> Any:
    m = inv.TransientGeometry.CreateMatrix()
    data = [
        ex[0], ey[0], ez[0], _db_len(tx_mm),
        ex[1], ey[1], ez[1], _db_len(ty_mm),
        ex[2], ey[2], ez[2], _db_len(tz_mm),
        0.0,   0.0,   0.0,   1.0,
    ]
    m.PutMatrixData(data)
    return m


def _place_robot_part(
    inv: Any,
    occs: Any,
    path: Path,
    tx_r: float,
    ty_r: float,
    tz_r: float,
    ex_r: tuple[float, float, float] = (1.0, 0.0, 0.0),
    ey_r: tuple[float, float, float] = (0.0, 1.0, 0.0),
    ez_r: tuple[float, float, float] = (0.0, 0.0, 1.0),
) -> Any:
    """Chuyển tọa độ cục bộ Robot (xoay 180° quanh Z tại X_ROBOT=+630, Y_ROBOT=+125) sang Thế giới."""
    tx_w = X_ROBOT - tx_r
    ty_w = Y_ROBOT - ty_r
    tz_w = tz_r
    ex_w = (-ex_r[0], -ex_r[1], ex_r[2])
    ey_w = (-ey_r[0], -ey_r[1], ey_r[2])
    ez_w = (-ez_r[0], -ez_r[1], ez_r[2])
    return occs.Add(str(path), _make_matrix(inv, tx_w, ty_w, tz_w, ex_w, ey_w, ez_w))


# ==============================================================================
# 4. DỰNG SCENE MÔ PHỎNG & CẬP NHẬT CHUYỂN ĐỘNG
# ==============================================================================

class InventorSimScene:
    def __init__(self, inv: Any, fruit_path: Path) -> None:
        self.inv = inv
        self.doc = new_assembly_mm(inv)
        cd = self.doc.ComponentDefinition
        occs = cd.Occurrences

        # 1) Nạp Sa_Ban_Sample.ipt xoay Y_inv -> +Z_world (sàn Z=0, cây H=1200 tại (0,0), ống Ø250 tại (+1290,0))
        sa_ban_path = INVENTOR_FINAL_DIR / "Sa_Ban_Sample.ipt"
        occs.Add(
            str(sa_ban_path),
            _make_matrix(inv, 0.0, 0.0, 0.0, (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0)),
        )

        # 2) Nạp khung Base + 4 bánh Ø100 + Trụ 470 mm + giao diện ngoài cố định trên ray phải
        static_parts = [
            ("Base_Chassis_Front.ipt", 0.0, 0.0, Z_BELLY),
            ("Base_Chassis_Rear.ipt", 0.0, 0.0, Z_BELLY),
            ("Base_Deck_Arm_2_3.ipt", 0.0, 0.0, 145.0),
            ("Base_Deck_Bin_1_3.ipt", 0.0, 0.0, 145.0),
            ("Storage_Bin_3Lane.ipt", 0.0, 0.0, Z_DECK),
            ("Tower_Lower_235.ipt", 0.0, Y_ROBOT, Z_DECK),
            ("Tower_Upper_235.ipt", 0.0, Y_ROBOT, Z_DECK + 235.0),
            ("NEMA17_17HS4401.ipt", 0.0, Y_ROBOT - 99.2, 576.0),
            ("GT2_Pulley_20T.ipt", 0.0, Y_ROBOT - 99.2, 584.0),
            ("GT2_Pulley_60T.ipt", 0.0, Y_ROBOT, 582.5),
            ("Thrust_Bearing_51106.ipt", 0.0, Y_ROBOT, 614.0),
            ("Button_EStop_22mm.ipt", -105.0, +222.0, Z_DECK),
            # Đã bỏ Display_LCD1602_I2C.ipt khỏi BOM
        ]
        for fname, px, py, pz in static_parts:
            _place_robot_part(inv, occs, INVENTOR_FINAL_DIR / fname, px, py, pz)
        _place_robot_part(
            inv, occs, INVENTOR_FINAL_DIR / "GT2_Belt_280.ipt",
            0.0, Y_ROBOT - 99.2, 592.75, (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0),
        )

        # Cam C930e Portrait
        _place_robot_part(
            inv, occs, INVENTOR_FINAL_DIR / "Cam_Logitech_C930e.ipt",
            -115.0, +155.0, 620.0, (0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0),
        )

        # 4 bánh xe Ø100 (F_out=186, L_wb=180) + 8x O-ring
        ex_r, ey_r, ez_r = (0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0)
        ex_l, ey_l, ez_l = (0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0)
        for y_ax, w_name in ((+90.0, "FrontWheel.ipt"), (-90.0, "BackWheel.ipt")):
            _place_robot_part(inv, occs, INVENTOR_FINAL_DIR / w_name, +160.0, y_ax, Z_AXLE, ex_r, ey_r, ez_r)
            _place_robot_part(inv, occs, INVENTOR_FINAL_DIR / w_name, -160.0, y_ax, Z_AXLE, ex_l, ey_l, ez_l)
            for x_or in (-150.0, -110.0, +110.0, +150.0):
                _place_robot_part(inv, occs, INVENTOR_FINAL_DIR / "O_Ring_NBR_55x3.5.ipt", x_or, y_ax, Z_AXLE, ex_r, ey_r, ez_r)

        # 3) Các cụm chuyển động cánh tay MK2
        ident = _make_matrix(inv, X_BASE, Y_BASE, Z_SHOULDER)
        self.occ_hub = occs.Add(str(INVENTOR_FINAL_DIR / "Arm_Turntable_Shoulder_Hub.ipt"), ident)
        self.occ_nema1 = occs.Add(str(INVENTOR_FINAL_DIR / "NEMA17_Planetary_1_14.ipt"), ident)
        self.occ_nema2 = occs.Add(str(INVENTOR_FINAL_DIR / "NEMA17_Planetary_1_14.ipt"), ident)
        self.occ_l1 = occs.Add(str(INVENTOR_FINAL_DIR / "Arm_Link1_Upper_310.ipt"), ident)
        self.occ_rod1 = occs.Add(str(INVENTOR_FINAL_DIR / "Arm_Parallelogram_Rod_310.ipt"), ident)
        self.occ_l2 = occs.Add(str(INVENTOR_FINAL_DIR / "Arm_Link2_Forearm_345.ipt"), ident)
        self.occ_rod2 = occs.Add(str(INVENTOR_FINAL_DIR / "Arm_Parallelogram_Rod_345.ipt"), ident)
        self.occ_wrist = occs.Add(str(INVENTOR_FINAL_DIR / "Arm_Wrist_Gripper_105.ipt"), ident)
        self.occ_srv = occs.Add(str(INVENTOR_FINAL_DIR / "Servo_MG996R.ipt"), ident)
        self.occ_jaw_lo = occs.Add(str(INVENTOR_FINAL_DIR / "Gripper_Jaw_C_Curved.ipt"), ident)
        self.occ_jaw_hi = occs.Add(str(INVENTOR_FINAL_DIR / "Gripper_Jaw_C_Curved.ipt"), ident)

        # 4) 4 trái mục tiêu trên cây + 1 trái di động (Carried_Fruit)
        self.fruit_occs: dict[str, Any] = {}
        self.carried_fruit = occs.Add(str(fruit_path), _make_matrix(inv, 0.0, 0.0, -500.0))
        self.carried_fruit.Visible = False
        self._fruit_path = fruit_path

    def place_tree_fruits(self, targets: dict[str, IKResult]) -> None:
        occs = self.doc.ComponentDefinition.Occurrences
        for fid in ("F1", "F2", "F3", "F4"):
            fx, fy, fz = targets[fid].xyz
            self.fruit_occs[fid] = occs.Add(str(self._fruit_path), _make_matrix(self.inv, fx, fy, fz))

    def update_arm(self, tb_deg: float, ts_deg: float, tf_deg: float, jaw_open_deg: float = 18.0) -> dict[str, tuple[float, float, float]]:
        fk = forward_kinematics(tb_deg, ts_deg, tf_deg)
        ux, uy, _ = fk["u_rad"]
        lx, ly, _ = fk["u_lat"]

        # Hub xoay quanh Z tại (X_BASE, Y_BASE, 620)
        self.occ_hub.Transformation = _make_matrix(
            self.inv, X_BASE, Y_BASE, Z_TURNTABLE, (ux, uy, 0.0), (lx, ly, 0.0), (0.0, 0.0, 1.0)
        )
        # 2x NEMA 17 1:14 trên 2 má Hub
        self.occ_nema1.Transformation = _make_matrix(
            self.inv, X_BASE + 42.0 * lx, Y_BASE + 42.0 * ly, Z_SHOULDER,
            (ux, uy, 0.0), (0.0, 0.0, 1.0), (-lx, -ly, 0.0),
        )
        self.occ_nema2.Transformation = _make_matrix(
            self.inv, X_BASE - 42.0 * lx, Y_BASE - 42.0 * ly, Z_SHOULDER,
            (ux, uy, 0.0), (0.0, 0.0, -1.0), (lx, ly, 0.0),
        )

        def link_mat(px: float, py: float, pz: float, pitch_deg: float, lat_off: float, z_off: float = 0.0) -> Any:
            a = math.radians(pitch_deg)
            ca, sa = math.cos(a), math.sin(a)
            ex = (ux * ca, uy * ca, sa)
            ey = (-ux * sa, -uy * sa, ca)
            ez = (-lx, -ly, 0.0)
            return _make_matrix(
                self.inv,
                px + lat_off * lx + z_off * (-ux * sa),
                py + lat_off * ly + z_off * (-uy * sa),
                pz + z_off * ca,
                ex, ey, ez,
            )

        p_sh = fk["shoulder"]
        p_el = fk["elbow"]
        p_wr = fk["wrist"]

        self.occ_l1.Transformation = link_mat(*p_sh, ts_deg, +5.0)
        self.occ_rod1.Transformation = link_mat(*p_sh, ts_deg, -16.0, z_off=35.0)
        self.occ_l2.Transformation = link_mat(*p_el, tf_deg, +16.0)
        self.occ_rod2.Transformation = link_mat(*p_el, tf_deg, -16.0, z_off=35.0)

        # Cổ tay giữ ngang (0°)
        ex_w = (ux, uy, 0.0)
        ey_w = (0.0, 0.0, 1.0)
        ez_w = (-lx, -ly, 0.0)
        self.occ_wrist.Transformation = _make_matrix(
            self.inv, p_wr[0] + 11.0 * lx, p_wr[1] + 11.0 * ly, p_wr[2], ex_w, ey_w, ez_w
        )
        self.occ_srv.Transformation = _make_matrix(
            self.inv, p_wr[0] + 30.0 * ux, p_wr[1] + 30.0 * uy, p_wr[2] - 15.0,
            ex_w, (lx, ly, 0.0), (0.0, 0.0, 1.0),
        )

        # Cặp ngàm chữ C đóng/mở quanh khớp (p_wr + 58*u_r, z +- 19)
        ja = math.radians(jaw_open_deg)
        cja, sja = math.cos(ja), math.sin(ja)
        # Ngàm dưới: mở xuống (-ja)
        self.occ_jaw_lo.Transformation = _make_matrix(
            self.inv,
            p_wr[0] + 58.0 * ux + 5.0 * lx, p_wr[1] + 58.0 * uy + 5.0 * ly, p_wr[2] - 19.0,
            (ux * cja, uy * cja, -sja), (ux * sja, uy * sja, cja), (-lx, -ly, 0.0),
        )
        # Ngàm trên: lật đối xứng & mở lên (+ja)
        self.occ_jaw_hi.Transformation = _make_matrix(
            self.inv,
            p_wr[0] + 58.0 * ux - 5.0 * lx, p_wr[1] + 58.0 * uy - 5.0 * ly, p_wr[2] + 19.0,
            (ux * cja, uy * cja, +sja), (ux * sja, uy * sja, -cja), (lx, ly, 0.0),
        )
        return fk

    def set_camera(
        self,
        focal: tuple[float, float, float],
        dist: float,
        azim_deg: float,
        elev_deg: float,
        parallel: bool = False,
        scale_mm: float = 980.0,
    ) -> None:
        view = self.inv.ActiveView
        cam = view.Camera
        tg = self.inv.TransientGeometry
        az = math.radians(azim_deg)
        el = math.radians(elev_deg)
        ex = focal[0] + dist * math.cos(el) * math.cos(az)
        ey = focal[1] + dist * math.cos(el) * math.sin(az)
        ez = focal[2] + dist * math.sin(el)

        cam.Target = tg.CreatePoint(_db_len(focal[0]), _db_len(focal[1]), _db_len(focal[2]))
        cam.Eye = tg.CreatePoint(_db_len(ex), _db_len(ey), _db_len(ez))
        cam.UpVector = tg.CreateUnitVector(0.0, 0.0, 1.0)
        if parallel:
            cam.Perspective = False
            cam.ApplyWithoutTransition()
            # Đặt độ rộng/cao khung nhìn trực giao
            cam.SetExtents(_db_len(scale_mm * WIDTH / HEIGHT), _db_len(scale_mm))
        else:
            cam.Perspective = True
            cam.PerspectiveAngle = math.radians(34.0)
            cam.ApplyWithoutTransition()
        view.Update()


# ==============================================================================
# 5. CHƯƠNG TRÌNH TỔNG HỢP & XUẤT VIDEO
# ==============================================================================

def _ease(t: float) -> float:
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


def _lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def _draw_hud(
    img: Image.Image,
    f_idx: int,
    title: str,
    sub: str,
    telem: str,
    badge: tuple[str, tuple[int, int, int]],
    fonts: tuple[ImageFont.FreeTypeFont, ImageFont.FreeTypeFont, ImageFont.FreeTypeFont],
) -> Image.Image:
    f_title, f_sub, f_sm = fonts
    base = img.convert("RGBA")
    ov = Image.new("RGBA", (WIDTH, HEIGHT), (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)

    d.rectangle([0, 0, WIDTH, 78], fill=(10, 16, 28, 215))
    d.rectangle([0, 76, WIDTH, 78], fill=(56, 189, 248, 230))
    d.text((24, 9), "MÔ PHỎNG 3D ROBOT HARVESTER V2  (BASE 500×300 • TRỤ 470 • L1=310, L2=345, Lg=105)", font=f_title, fill=(241, 245, 249, 255))
    d.text((24, 44), f"{title}  •  {sub}", font=f_sub, fill=(125, 211, 252, 255))

    b_txt, b_col = badge
    d.rounded_rectangle([WIDTH - 310, 10, WIDTH - 20, 40], radius=6, fill=(20, 30, 48, 235), outline=(*b_col, 235), width=2)
    d.text((WIDTH - 296, 15), b_txt, font=f_sm, fill=(*b_col, 255))

    d.rectangle([0, HEIGHT - 54, WIDTH, HEIGHT], fill=(10, 16, 28, 215))
    d.text((24, HEIGHT - 42), telem, font=f_sm, fill=(226, 232, 240, 255))
    prog = (f_idx + 1) / TOTAL_FRAMES
    d.rectangle([24, HEIGHT - 12, WIDTH - 24, HEIGHT - 7], fill=(51, 65, 85, 220))
    d.rectangle([24, HEIGHT - 12, 24 + int((WIDTH - 48) * prog), HEIGHT - 7], fill=(56, 189, 248, 255))
    d.text((WIDTH - 128, HEIGHT - 42), f"{f_idx / FPS:04.1f}s / {TOTAL_FRAMES / FPS:04.1f}s", font=f_sm, fill=(148, 163, 184, 255))

    return Image.alpha_composite(base, ov).convert("RGB")


def build_and_print_targets() -> dict[str, IKResult]:
    specs = [
        ("F1", "F1: Tầng thấp tán ngoài (H900/1200)", (250.0, +60.0, 340.0), 0.0),
        ("F2", "F2: Tầng giữa lệch bên", (180.0, -90.0, 680.0), 0.0),
        ("F3", "F3: Tầng cao tán nón", (120.0, +40.0, 930.0), 0.0),
        ("F4", "F4: Sát chóp nón H=1200 (X_xe=+580)", (50.0, 0.0, 1030.0), 0.0),
        ("BIN_DROP", "Thả vào miệng thùng 3 làn (1/3 Base)", (630.0, +260.0, 460.0), -90.0),
        ("BIN_PICK", "Gập sâu gắp lại ở cửa chữ U thùng", (630.0, +260.0, 195.0), -90.0),
        ("PIPE_DROP", "Vươn ngoài thả tâm ống Ø250 BTC", (1290.0, 0.0, 500.0), -180.0),
    ]
    ik_map: dict[str, IKResult] = {}
    print("\n" + "=" * 114)
    print("BẢNG BÁO CÁO ĐỘNG HỌC NGƯỢC ROBOT HARVESTER V2 (H_tower=470, Z_sh=675, L1=310, L2=345, L_grip=105 mm)")
    print("=" * 114)
    print(f"{'Mục tiêu':<38} | {'(X, Y, Z) thế giới':<20} | {'θ_base':>7} {'θ_vai':>7} {'θ_cẳng':>8} | {'%R':>5} | {'TT':<8} | {'Ghi chú'}")
    print("-" * 114)

    for key, lbl, xyz, hint in specs:
        ik = solve_ik(lbl, xyz, tb_hint=hint)
        ik_map[key] = ik
        xyz_s = f"({xyz[0]:4.0f},{xyz[1]:+4.0f},{xyz[2]:4.0f})"
        print(f"{lbl:<38} | {xyz_s:<20} | {ik.tb:+6.1f}° {ik.ts:+6.1f}° {ik.tf:+7.1f}° | {ik.reach_pct:4.1f}% | {ik.status:<8} | {ik.note}")
        if key.startswith("F"):
            ik_l = solve_ik(f"  ↳ {key} nhấc Z +25 mm tháo móc", (xyz[0], xyz[1], xyz[2] + LIFT_Z_MM), tb_hint=hint)
            ik_map[key + "_LIFT"] = ik_l
            xyz_ls = f"({xyz[0]:4.0f},{xyz[1]:+4.0f},{xyz[2] + LIFT_Z_MM:4.0f})"
            print(f"{ik_l.label:<38} | {xyz_ls:<20} | {ik_l.tb:+6.1f}° {ik_l.ts:+6.1f}° {ik_l.tf:+7.1f}° | {ik_l.reach_pct:4.1f}% | {ik_l.status:<8} | {ik_l.note}")
    print("=" * 114 + "\n")
    return ik_map


def main() -> int:
    ensure_cad_dirs()
    DEMO_DIR.mkdir(parents=True, exist_ok=True)
    TEMP_DIR.mkdir(parents=True, exist_ok=True)

    ik_map = build_and_print_targets()
    inv = connect_inventor(visible=True, launch_if_closed=True)
    fruit_path = ensure_fruit_part(inv)

    scene = InventorSimScene(inv, fruit_path)
    scene.place_tree_fruits(ik_map)

    prev_silent = getattr(inv, "SilentOperation", False)
    try:
        inv.SilentOperation = True
        sim_iam = DRAFTS_IAM_DIR / "Robot_Arena_Sim_v2.iam"
        scene.doc.SaveAs(str(sim_iam), True)
    finally:
        inv.SilentOperation = prev_silent

    fonts = (
        ImageFont.truetype(FONT_BOLD, 20),
        ImageFont.truetype(FONT_REG, 15),
        ImageFont.truetype(FONT_REG, 14),
    )

    HOME = (0.0, 118.0, -35.0)
    SAFE_FOLD = (0.0, 128.0, -15.0)
    def pose(k: str) -> tuple[float, float, float]:
        r = ik_map[k]
        return (r.tb, r.ts, r.tf)

    # Lịch chuyển động Cảnh 2 (frames 96..287, 192 frames): hái 4 trái F1..F4
    pick_segs = []
    cf = 96
    prev_p = HOME
    for idx_k, k in enumerate(("F1", "F2", "F3", "F4")):
        p_pick = pose(k)
        p_lift = pose(k + "_LIFT")
        pick_segs.append((cf, cf + 20, prev_p, p_pick, 22.0, f"Vươn tới trái {k}...", False))
        pick_segs.append((cf + 20, cf + 30, p_pick, p_pick, 2.0, f"Đóng ngàm chữ C kẹp {k}", k == "F4"))
        pick_segs.append((cf + 30, cf + 48, p_pick, p_lift, 2.0, f"Nhấc thẳng Z +25 mm tháo móc {k}", k == "F4"))
        prev_p = p_lift
        cf += 48

    preview_map = {
        48: DEMO_DIR / "v2_scene1_overview.png",
        280: DEMO_DIR / "v2_scene2_pick_top.png",
        355: DEMO_DIR / "v2_scene3_bin_pick.png",
        470: DEMO_DIR / "v2_scene4_pipe_drop.png",
        555: DEMO_DIR / "v2_scene5_ortho_xz.png",
    }
    tmp_bmp = TEMP_DIR / "_sim_frame.png"

    print(f"Đang render {TOTAL_FRAMES} frames ({WIDTH}x{HEIGHT} @ {FPS}fps) trực tiếp từ Inventor 2027...")
    with MFVideoWriter(VIDEO_PATH, width=WIDTH, height=HEIGHT, fps=FPS, bitrate=6_000_000) as vw:
        for f in range(TOTAL_FRAMES):
            jaw_deg = 20.0
            carry_mode = "none"
            drop_t = -1.0
            parallel = False
            scale_mm = 1050.0

            if f < 96:
                # CẢNH 1: Toàn cảnh 3/4 quanh robot mới trên sa bàn
                u = f / 96.0
                tb, ts, tf = HOME
                focal = (480.0, 20.0, 480.0)
                dist = _lerp(2450.0, 2050.0, _ease(u))
                azim = _lerp(-130.0, -55.0, _ease(u))
                elev = _lerp(24.0, 18.0, _ease(u))
                title = "CẢNH 1/5: TOÀN CẢNH SA BÀN & LAYOUT MỚI"
                sub = "Base 500×300 (Z_bụng=64mm), Trụ 470mm, chia 1/3 Thùng 3 làn + 2/3 Cánh tay"
                badge = ("BASE + CẢNH TAY MK2 V2", (56, 189, 248))

            elif f < 288:
                # CẢNH 2: Hái 4 trái F1 -> F4 (cả đỉnh H=1200)
                tb, ts, tf = prev_p
                sub = "Hoàn tất hái F4"
                for s0, s1, p0, p1, jg, desc, cflag in pick_segs:
                    if s0 <= f < s1:
                        u = _ease((f - s0) / max(1, s1 - s0))
                        tb, ts, tf = _lerp(p0[0], p1[0], u), _lerp(p0[1], p1[1], u), _lerp(p0[2], p1[2], u)
                        jaw_deg = jg
                        sub = desc
                        if cflag:
                            carry_mode = "grip"
                        break
                if f >= 260:
                    scene.fruit_occs["F4"].Visible = False
                    carry_mode = "grip"
                else:
                    scene.fruit_occs["F4"].Visible = True
                focal = (320.0, 0.0, 620.0)
                dist = 1850.0
                azim = _lerp(-65.0, -95.0, _ease((f - 96) / 192.0))
                elev = 16.0
                title = "CẢNH 2/5: HÁI 4 TRÁI ĐẠI DIỆN TỪ THẤP LÊN ĐỈNH 1200 MM"
                badge = ("ĐẠT TẦM VỚI +25MM THÁO MÓC", (74, 222, 128))

            elif f < 396:
                # CẢNH 3: Xoay -90° thả vào thùng 3 làn -> gập sâu θ2=-108° gắp lại ở cửa chữ U
                scene.fruit_occs["F4"].Visible = False
                p_bin_drop = pose("BIN_DROP")
                p_bin_pick = pose("BIN_PICK")
                if f < 322:
                    u = _ease((f - 288) / 34.0)
                    p0 = pose("F4_LIFT")
                    tb = _lerp(p0[0], p_bin_drop[0], u)
                    ts = _lerp(p0[1], p_bin_drop[1], u)
                    tf = _lerp(p0[2], p_bin_drop[2], u)
                    jaw_deg = 2.0
                    carry_mode = "grip"
                    sub = "Xoay đế -90° đưa trái vào miệng làn giữa thùng chứa 1/3"
                elif f < 342:
                    tb, ts, tf = p_bin_drop
                    u = _ease((f - 322) / 20.0)
                    jaw_deg = _lerp(2.0, 22.0, min(1.0, u * 2.0))
                    carry_mode = "drop_bin"
                    drop_t = u
                    sub = "Mở ngàm thả trái rơi xuống đáy dốc 14° tự dồn ra cửa chữ U"
                elif f < 372:
                    u = _ease((f - 342) / 30.0)
                    tb = _lerp(p_bin_drop[0], p_bin_pick[0], u)
                    ts = _lerp(p_bin_drop[1], p_bin_pick[1], u)
                    tf = _lerp(p_bin_drop[2], p_bin_pick[2], u)
                    jaw_deg = _lerp(22.0, 2.0, max(0.0, (u - 0.7) / 0.3))
                    carry_mode = "rest_bin"
                    sub = "Hạ gập sâu θ2≈-108° luồn qua vòm chữ U R43 gắp lại trái (Z=195 mm)"
                else:
                    u = _ease((f - 372) / 24.0)
                    tb = _lerp(p_bin_pick[0], p_bin_drop[0], u)
                    ts = _lerp(p_bin_pick[1], p_bin_drop[1], u)
                    tf = _lerp(p_bin_pick[2], p_bin_drop[2], u)
                    jaw_deg = 2.0
                    carry_mode = "grip"
                    sub = "Nhấc trái rời thùng chuẩn bị xoay giao sang ống Ø250 mm BTC"
                focal = (630.0, 140.0, 420.0)
                dist = 1380.0
                azim = _lerp(35.0, 125.0, _ease((f - 288) / 108.0))
                elev = 22.0
                title = "CẢNH 3/5: THẢ VÀO THÙNG 3 LÀN & GẬP SÂU GẮP LẠI TỪ CỬA CHỮ U"
                badge = ("THÙNG 1/3 BASE • GẬP -108°", (251, 191, 36))

            elif f < 504:
                # CẢNH 4: Xoay -180° ra ngoài (+X_w) thả thẳng tâm ống Ø250 BTC (X=1290, Z=500)
                p_bin_drop = pose("BIN_DROP")
                p_pipe = pose("PIPE_DROP")
                if f < 448:
                    u = _ease((f - 396) / 52.0)
                    tb = _lerp(p_bin_drop[0], p_pipe[0], u)
                    ts = _lerp(p_bin_drop[1], p_pipe[1], u)
                    tf = _lerp(p_bin_drop[2], p_pipe[2], u)
                    jaw_deg = 2.0
                    carry_mode = "grip"
                    sub = "Xoay đế -180° vươn ngang qua khoảng trống 300 mm tới tâm ống Ø250 BTC"
                elif f < 484:
                    tb, ts, tf = p_pipe
                    u = _ease((f - 448) / 36.0)
                    jaw_deg = _lerp(2.0, 22.0, min(1.0, u * 2.0))
                    carry_mode = "drop_pipe"
                    drop_t = u
                    sub = "Mở ngàm thả trái rơi thẳng tâm ống Ø250 mm (X=1290, Z=400 mm)"
                else:
                    u = _ease((f - 484) / 20.0)
                    tb = _lerp(p_pipe[0], -180.0, u)
                    ts = _lerp(p_pipe[1], 115.0, u)
                    tf = _lerp(p_pipe[2], -25.0, u)
                    jaw_deg = 20.0
                    carry_mode = "done_pipe"
                    sub = "Thu tay sau khi giao trái thành công vào giỏ BTC"
                focal = (960.0, 0.0, 440.0)
                dist = 1550.0
                azim = _lerp(-120.0, -55.0, _ease((f - 396) / 108.0))
                elev = 20.0
                title = "CẢNH 4/5: GẮP GIAO TRÁI THẲNG VÀO TÂM ỐNG Ø250 MM CỦA BTC"
                badge = ("GIAO TRÁI TRỰC TIẾP (0 PHÓNG)", (74, 222, 128))

            else:
                # CẢNH 5: Góc nhìn Mặt đứng trực giao X-Z toàn chiều ngang Cây (0) -> Xe (630) -> Ống (1290)
                parallel = True
                scale_mm = 1120.0
                u = _ease((f - 504) / 96.0)
                p_f4 = pose("F4_LIFT")
                p_pipe = pose("PIPE_DROP")
                # Quét từ đỉnh F4 (0°) sang ống Ø250 (-180°) đi qua SAFE_FOLD
                if u < 0.5:
                    uu = _ease(u / 0.5)
                    tb = _lerp(p_f4[0], -90.0, uu)
                    ts = _lerp(p_f4[1], 115.0, uu)
                    tf = _lerp(p_f4[2], -20.0, uu)
                else:
                    uu = _ease((u - 0.5) / 0.5)
                    tb = _lerp(-90.0, p_pipe[0], uu)
                    ts = _lerp(115.0, p_pipe[1], uu)
                    tf = _lerp(-20.0, p_pipe[2], uu)
                focal = (620.0, 0.0, 560.0)
                dist = 3200.0
                azim = -90.0
                elev = 0.0
                title = "CẢNH 5/5: MẶT ĐỨNG TRỰC GIAO X–Z (CÂY 1200 MM ↔ XE ↔ ỐNG Ø250 BTC)"
                sub = "Tâm cây X=0 • Tâm xe X=630 • Tâm ống X=1290 | Z_bụng=64, Z_sàn=150, Z_vai=675 mm"
                badge = ("ORTHOGRAPHIC X–Z VIEW", (56, 189, 248))

            fk = scene.update_arm(tb, ts, tf, jaw_deg)
            tip = fk["tip"]

            # Cập nhật vị trí trái di động theo từng trạng thái
            if carry_mode == "grip":
                scene.carried_fruit.Visible = True
                scene.carried_fruit.Transformation = _make_matrix(inv, *tip)
            elif carry_mode == "drop_bin":
                scene.carried_fruit.Visible = True
                p0 = ik_map["BIN_DROP"].xyz
                p1 = ik_map["BIN_PICK"].xyz
                pz = p0[2] + (p1[2] - p0[2]) * (drop_t ** 2)
                scene.carried_fruit.Transformation = _make_matrix(inv, p0[0], p0[1], pz)
            elif carry_mode == "rest_bin":
                scene.carried_fruit.Visible = True
                scene.carried_fruit.Transformation = _make_matrix(inv, *ik_map["BIN_PICK"].xyz)
            elif carry_mode == "drop_pipe":
                scene.carried_fruit.Visible = True
                p0 = ik_map["PIPE_DROP"].xyz
                pz = p0[2] - 260.0 * (drop_t ** 2)
                scene.carried_fruit.Transformation = _make_matrix(inv, p0[0], p0[1], pz)
            elif carry_mode == "done_pipe":
                scene.carried_fruit.Visible = False
            else:
                scene.carried_fruit.Visible = False

            scene.set_camera(focal, dist, azim, elev, parallel=parallel, scale_mm=scale_mm)
            inv.ActiveView.SaveAsBitmap(str(tmp_bmp), WIDTH, HEIGHT)

            with Image.open(tmp_bmp) as im:
                rgb = im.convert("RGB")
            telem = (
                f"Đầu kẹp thế giới (X,Y,Z): ({tip[0]:+5.0f}, {tip[1]:+5.0f}, {tip[2]:4.0f}) mm   |   "
                f"Khớp: θ_đế={tb:+6.1f}°  θ_vai={ts:+5.1f}°  θ_cẳng={tf:+6.1f}°"
            )
            framed = _draw_hud(rgb, f, title, sub, telem, badge, fonts)
            vw.write_pil_image(framed)

            if f in preview_map:
                framed.save(preview_map[f])
            if f % 60 == 0 or f == TOTAL_FRAMES - 1:
                print(f"  Render frame {f + 1}/{TOTAL_FRAMES} ({100.0 * (f + 1) / TOTAL_FRAMES:.0f}%)")

    tmp_bmp.unlink(missing_ok=True)
    scene.doc.Close(True)

    size_mb = VIDEO_PATH.stat().st_size / (1024.0 * 1024.0)
    print(f"\nHOÀN TẤT VIDEO: {VIDEO_PATH} ({size_mb:.2f} MB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
