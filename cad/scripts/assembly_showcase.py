"""
Complete 3D Assembly (.step) & HD Showcase Video (.mp4) for Robot Harvester Chassis.

Builds all hardware components matching cad/scripts/chassis.py coordinates:
- 3D-printed chassis (chassis_front, chassis_rear, chassis_elec_bridge)
- 4x PETG wheels (BackWheel & FrontWheel specs, D=60 mm, flange 6 mm, F_out=188 mm, L_wb=180 mm)
- 4x NBR O-rings, 2x 608ZZ bearings, 2x 8 mm front axles, 2x 12x18 mm brass hex couplings
- 2x JGB37-520 eccentric gearmotors + encoders, 2x IBT-2, Pack 4S 21700, XL4016E1, WH-468
- RPi 4B dual-fan aluminum case, ESP32-S3-DevKitC, MPU6050, OV5647 + 20-LED 5V
- E-Stop 22mm, Start LA16-11, [Legacy v1 toggle - đã bỏ ở bản v2], 2x steel counterweights
- Arena steel rail section (60x60 mm rails, 200 mm gap, 30 mm cross-brace)
- Translucent Tower Base & Rear Discharge Bin Dummy Box

Outputs:
- cad/step/robot_chassis_assembly.step
- cad/media/chassis_assembly_showcase.mp4 (1280x720 @ 30fps, 24.5s)
- cad/media/preview_step1_exploded.png, preview_step4_rail.png, preview_step6_hero.png
"""

from __future__ import annotations

import math
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

import cadquery as cq
import numpy as np
import vtk
from PIL import Image, ImageDraw, ImageFont
from vtkmodules.util import numpy_support

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))
import chassis as ch  # noqa: E402

ROOT_DIR = SCRIPT_DIR.parents[1]
ASM_STL_DIR = ROOT_DIR / "cad" / "stl" / "asm_parts"
MEDIA_DIR = ROOT_DIR / "cad" / "media"
ASM_STEP_PATH = ROOT_DIR / "cad" / "step" / "robot_chassis_assembly.step"
VIDEO_PATH = MEDIA_DIR / "chassis_assembly_showcase.mp4"

WIDTH = 1280
HEIGHT = 720
FPS = 30
TOTAL_FRAMES = 735  # 24.5 seconds

FONT_BOLD = r"C:\Windows\Fonts\segoeuib.ttf"
FONT_REG = r"C:\Windows\Fonts\segoeui.ttf"


# ==============================================================================
# 1. PARAMETRIC HARDWARE & ARENA PART BUILDERS
# ==============================================================================

def _build_wheel_solid(is_back: bool) -> cq.Workplane:
    """Build wheel in local frame: axle along +X, inner flange at X=0..4, tread X=4..24."""
    r_tread = ch.WHEEL_D / 2.0                 # 30.0
    r_flange = r_tread + ch.WHEEL_FLANGE_H     # 36.0
    w_total = ch.WHEEL_W                       # 24.0
    t_flange = ch.WHEEL_FLANGE_T               # 4.0

    # Revolve in XZ plane around Z axis, then rotate +90 deg around Y -> +Z becomes +X
    profile_pts = [
        (0.0, 0.0),
        (r_flange, 0.0),
        (r_flange, t_flange * 0.6),
        (r_tread, t_flange),
        (r_tread, 12.2),
        (r_tread - 2.5, 12.2),
        (r_tread - 2.5, 15.8),
        (r_tread, 15.8),
        (r_tread, w_total),
        (0.0, w_total),
    ]
    wheel = (
        cq.Workplane("XZ")
        .polyline(profile_pts)
        .close()
        .revolve(360.0, (0.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        .rotate((0.0, 0.0, 0.0), (0.0, 1.0, 0.0), 90.0)
    )

    if is_back:
        # 12.2 mm flat-to-flat hex pocket, 10 mm deep from X=0
        hex_circum_d = 12.2 / math.cos(math.radians(30.0))
        hex_cut = (
            cq.Workplane("YZ")
            .workplane(offset=-0.5)
            .polygon(6, hex_circum_d)
            .extrude(ch.HEX_POCKET_DEPTH + 0.5)
        )
        wheel = wheel.cut(hex_cut)
        # 4.2 mm through bore
        bore = cq.Workplane("YZ").workplane(offset=-0.5).circle(2.1).extrude(w_total + 1.0)
        wheel = wheel.cut(bore)
        # Outer M4 counterbore (D=8 mm, 3 mm deep)
        cbore = cq.Workplane("YZ").workplane(offset=w_total - 3.0).circle(4.0).extrude(3.5)
        wheel = wheel.cut(cbore)
    else:
        # FrontWheel: 608ZZ pocket D=22.2 mm, 7.2 mm deep + 8.5 mm through bore
        pocket = cq.Workplane("YZ").workplane(offset=-0.5).circle(11.1).extrude(7.7)
        wheel = wheel.cut(pocket)
        bore = cq.Workplane("YZ").workplane(offset=-0.5).circle(4.25).extrude(w_total + 1.0)
        wheel = wheel.cut(bore)
        # Lightweight decorative spokes recess on outer face
        recess = cq.Workplane("YZ").workplane(offset=w_total - 4.0).circle(21.0).extrude(4.5)
        hub = cq.Workplane("YZ").workplane(offset=w_total - 4.5).circle(10.0).extrude(5.0)
        wheel = wheel.cut(recess).union(hub)
        wheel = wheel.cut(cq.Workplane("YZ").workplane(offset=-0.5).circle(4.25).extrude(w_total + 1.0))

    return wheel


def _build_oring_solid() -> cq.Workplane:
    """Build NBR O-ring seated at local X=14.0 mm in wheel groove."""
    torus = cq.Solid.makeTorus(28.7, 1.9)
    return (
        cq.Workplane(obj=torus)
        .rotate((0.0, 0.0, 0.0), (0.0, 1.0, 0.0), 90.0)
        .translate((14.0, 0.0, 0.0))
    )


def _build_brass_coupling() -> cq.Workplane:
    """Build 12x18 mm hex brass coupling in local frame (X=0..18 mm, shaft axis at Y=0, Z=0)."""
    hex_d = 12.0 / math.cos(math.radians(30.0))
    return cq.Workplane("YZ").workplane(offset=0.0).polygon(6, hex_d).extrude(ch.HEX_COUPLING_LEN)


def _build_608zz() -> cq.Workplane:
    """Build 608ZZ bearing (OD 22, ID 8, W 7 mm) in local frame X=0..7 mm."""
    outer = cq.Workplane("YZ").workplane(offset=0.0).circle(11.0).extrude(7.0)
    inner = cq.Workplane("YZ").workplane(offset=-0.5).circle(4.0).extrude(8.0)
    return outer.cut(inner)


def _build_front_axle_pin() -> cq.Workplane:
    """Build M8 / 8 mm steel axle shaft spanning X=0..44 mm (from inner block to wheel outer)."""
    shaft = cq.Workplane("YZ").workplane(offset=0.0).circle(4.0).extrude(44.0)
    head = cq.Workplane("YZ").workplane(offset=-4.0).polygon(6, 13.0 / math.cos(math.radians(30.0))).extrude(4.0)
    return shaft.union(head)


def _build_jgb37_520() -> cq.Workplane:
    """Build JGB37-520 motor centered at shaft axis (Y=0, Z=0), extending inward along -X from X=0."""
    # Gearbox center is at Z = -JGB_SHAFT_OFFSET (-7.0 mm relative to shaft)
    zc = -ch.JGB_SHAFT_OFFSET
    gearbox = cq.Workplane("YZ").workplane(offset=-24.0).center(0.0, zc).circle(18.5).extrude(24.0)
    motor = cq.Workplane("YZ").workplane(offset=-46.5).center(0.0, zc).circle(16.5).extrude(22.5)
    encoder = cq.Workplane("YZ").workplane(offset=-57.5).center(0.0, zc).circle(15.0).extrude(11.0)
    boss = cq.Workplane("YZ").workplane(offset=0.0).center(0.0, 0.0).circle(6.0).extrude(4.5)
    shaft = cq.Workplane("YZ").workplane(offset=0.0).center(0.0, 0.0).circle(3.0).extrude(15.5)
    return gearbox.union(motor).union(encoder).union(boss).union(shaft)


def _build_ibt2() -> cq.Workplane:
    """Build IBT-2 BTS7960 driver (50x50x43 mm) sitting at local Z=0."""
    pcb = cq.Workplane("XY").box(50.0, 50.0, 2.0, centered=(True, True, False))
    hs_base = cq.Workplane("XY").workplane(offset=2.0).box(44.0, 40.0, 14.0, centered=(True, True, False))
    res = pcb.union(hs_base)
    for fx in (-18.0, -9.0, 0.0, 9.0, 18.0):
        fin = cq.Workplane("XY").workplane(offset=16.0).center(fx, 0.0).box(3.0, 40.0, 26.0, centered=(True, True, False))
        res = res.union(fin)
    return res


def _build_battery_4s() -> cq.Workplane:
    """Build 4S 21700 battery pack (84x72x24 mm) centered in XY, bottom at Z=0."""
    return cq.Workplane("XY").box(84.0, 72.0, 24.0, centered=(True, True, False)).edges("|Z").fillet(4.0)


def _build_xl4016() -> cq.Workplane:
    """Build XL4016E1 8A buck converter (41x61x27 mm)."""
    pcb = cq.Workplane("XY").box(41.0, 61.0, 2.0, centered=(True, True, False))
    hs1 = cq.Workplane("XY").workplane(offset=2.0).center(-10.0, 0.0).box(12.0, 36.0, 24.0, centered=(True, True, False))
    hs2 = cq.Workplane("XY").workplane(offset=2.0).center(+10.0, 0.0).box(12.0, 36.0, 24.0, centered=(True, True, False))
    coil = cq.Workplane("XY").workplane(offset=2.0).center(0.0, +18.0).circle(9.0).extrude(14.0)
    return pcb.union(hs1).union(hs2).union(coil)


def _build_wh468() -> cq.Workplane:
    """Build WH-468 5V 5A regulator (31x45x16 mm)."""
    body = cq.Workplane("XY").box(31.0, 45.0, 15.0, centered=(True, True, False)).edges("|Z").fillet(2.0)
    return body


def _build_rpi4_case() -> cq.Workplane:
    """Build Raspberry Pi 4B + aluminum dual-fan case (88x60x28 mm)."""
    case = cq.Workplane("XY").box(88.0, 60.0, 27.0, centered=(True, True, False)).edges("|Z").fillet(3.0)
    f1 = cq.Workplane("XY").workplane(offset=24.0).center(-15.0, 0.0).circle(13.0).extrude(4.0)
    f2 = cq.Workplane("XY").workplane(offset=24.0).center(+15.0, 0.0).circle(13.0).extrude(4.0)
    return case.cut(f1).cut(f2)


def _build_esp32_s3() -> cq.Workplane:
    """Build ESP32-S3-DevKitC N8R2 (26x63x10 mm)."""
    pcb = cq.Workplane("XY").box(25.4, 62.7, 2.0, centered=(True, True, False))
    shield = cq.Workplane("XY").workplane(offset=2.0).center(0.0, +12.0).box(18.0, 20.0, 3.5, centered=(True, True, False))
    return pcb.union(shield)


def _build_mpu6050() -> cq.Workplane:
    """Build MPU6050 GY-521 (16x21x4 mm)."""
    return cq.Workplane("XY").box(16.0, 21.0, 4.0, centered=(True, True, False))


def _build_ov5647() -> cq.Workplane:
    """Build OV5647 camera module facing -Z from mounting plane Z=0."""
    pcb = cq.Workplane("XY").workplane(offset=-2.0).box(25.0, 24.0, 2.0, centered=(True, True, False))
    lens = cq.Workplane("XY").workplane(offset=-11.0).circle(7.0).extrude(9.0)
    return pcb.union(lens)


def _build_led20() -> cq.Workplane:
    """Build 20-LED 5V board tilted 25 deg."""
    board = cq.Workplane("XY").box(38.0, 41.0, 3.5, centered=(True, True, False))
    return board.rotate((0.0, 0.0, 0.0), (0.0, 1.0, 0.0), -ch.LED20_TILT_DEG)


def _build_estop() -> cq.Workplane:
    """Build 22 mm mushroom E-Stop switch (sitting at Z=0 mounting surface)."""
    bezel = cq.Workplane("XY").circle(14.5).extrude(4.0)
    stem = cq.Workplane("XY").workplane(offset=4.0).circle(9.0).extrude(10.0)
    cap = cq.Workplane("XY").workplane(offset=14.0).circle(20.0).extrude(12.0).edges(">Z").fillet(4.0)
    body_under = cq.Workplane("XY").workplane(offset=-22.0).box(28.0, 26.0, 22.0, centered=(True, True, False))
    return bezel.union(stem).union(cap).union(body_under)


def _build_start_btn() -> cq.Workplane:
    """Build LA16-11 16 mm Start button."""
    ring = cq.Workplane("XY").circle(9.5).extrude(4.0)
    btn = cq.Workplane("XY").workplane(offset=4.0).circle(7.0).extrude(4.0)
    tail = cq.Workplane("XY").workplane(offset=-18.0).box(15.0, 15.0, 18.0, centered=(True, True, False))
    return ring.union(btn).union(tail)


def _build_toggle() -> cq.Workplane:
    """Build legacy v1 toggle switch placeholder (đã bỏ công tắc gạt ở bản v2)."""
    nut = cq.Workplane("XY").polygon(6, 10.0).extrude(3.0)
    bat = cq.Workplane("XY").workplane(offset=3.0).circle(1.8).extrude(12.0)
    body = cq.Workplane("XY").workplane(offset=-13.0).box(13.0, 8.0, 13.0, centered=(True, True, False))
    return nut.union(bat).union(body)


def _build_counterweight(w: float, l: float, h: float) -> cq.Workplane:
    """Build steel counterweight bar."""
    return cq.Workplane("XY").box(w, l, h, centered=(True, True, False)).edges("|Z").fillet(2.0)


def _build_rail_track() -> cq.Workplane:
    """Build arena O-rail straight test section (60x60 mm rails, 200 mm gap, 30 mm cross-braces)."""
    y0, y1 = -250.0, +310.0
    z_top = ch.Z_RAIL_TOP              # +10.0 mm
    z_rail_bot = z_top - ch.RAIL_WIDTH # -50.0 mm

    # Upper 60x60 mm steel box rails (X = -160..-100 and +100..+160)
    r_left = ch._box_bounds(-160.0, -100.0, y0, y1, z_rail_bot, z_top)
    r_right = ch._box_bounds(+100.0, +160.0, y0, y1, z_rail_bot, z_top)

    # Lower 30x30 mm support frame (inset 15 mm/side -> gap 230 mm)
    l_left = ch._box_bounds(-145.0, -115.0, y0, y1, z_rail_bot - 30.0, z_rail_bot)
    l_right = ch._box_bounds(+115.0, +145.0, y0, y1, z_rail_bot - 30.0, z_rail_bot)

    # 2x Horizontal 30x30 mm cross-braces with top face at Z_RAIL_TOP - 30 = -20.0 mm (leaving 20 mm under chassis)
    track = r_left.union(r_right).union(l_left).union(l_right)
    for yb in (-110.0, +110.0):
        brace = ch._box_bounds(-115.0, +115.0, yb - 15.0, yb + 15.0, z_top - 60.0, z_top - 30.0)
        track = track.union(brace)
    return track


def _build_ghost_tower() -> cq.Workplane:
    """Build translucent 40 cm tower base stub sitting on tower flange."""
    base = cq.Workplane("XY").box(70.0, 66.0, 8.0, centered=(True, True, False)).edges("|Z").fillet(4.0)
    col = cq.Workplane("XY").workplane(offset=8.0).box(42.0, 42.0, 125.0, centered=(True, True, False)).edges("|Z").fillet(4.0)
    top_ring = cq.Workplane("XY").workplane(offset=133.0).circle(28.0).extrude(10.0)
    return base.union(col).union(top_ring)


def _build_ghost_bin() -> cq.Workplane:
    """Build translucent Rear Discharge Bin Dummy Box sitting cleanly on Z=64 keep-out deck."""
    outer = cq.Workplane("XY").box(160.0, 134.0, 105.0, centered=(True, True, False)).edges("|Z").fillet(4.0)
    hollow = cq.Workplane("XY").workplane(offset=6.0).box(150.0, 124.0, 102.0, centered=(True, True, False))
    # Chute lip protruding outward toward -X (basket side)
    chute = cq.Workplane("XY").workplane(offset=18.0).center(-95.0, 0.0).box(34.0, 96.0, 6.0, centered=(True, True, False))
    return outer.cut(hollow).union(chute)


# ==============================================================================
# 2. SCENE MANIFEST & EXPORT STEP ASSEMBLY + STLs
# ==============================================================================

@dataclass
class PartSpec:
    name: str
    solid: cq.Workplane
    pos: tuple[float, float, float]
    color: tuple[float, float, float]
    opacity: float = 1.0
    specular: float = 0.35
    shininess: float = 35.0
    group: str = "misc"
    explode_dir: tuple[float, float, float] = (0.0, 0.0, 0.0)
    is_wheel: bool = False


def build_all_parts() -> list[PartSpec]:
    """Build all CAD solids, return their assembled placement and rendering properties."""
    c_front = ch.build_chassis_front()
    c_rear = ch.build_chassis_rear()
    c_bridge = ch.build_chassis_elec_bridge()

    bw_r = _build_wheel_solid(is_back=True)
    bw_l = bw_r.mirror("YZ")
    fw_r = _build_wheel_solid(is_back=False)
    fw_l = fw_r.mirror("YZ")

    oring_r = _build_oring_solid()
    oring_l = oring_r.mirror("YZ")

    coup_r = _build_brass_coupling()
    coup_l = coup_r.mirror("YZ")

    brg_r = _build_608zz()
    brg_l = brg_r.mirror("YZ")

    axle_r = _build_front_axle_pin()
    axle_l = axle_r.mirror("YZ")

    jgb_r = _build_jgb37_520()
    jgb_l = jgb_r.mirror("YZ")

    ibt2_solid = _build_ibt2()
    bat_solid = _build_battery_4s()
    xl_solid = _build_xl4016()
    wh_solid = _build_wh468()
    rpi_solid = _build_rpi4_case()
    esp_solid = _build_esp32_s3()
    mpu_solid = _build_mpu6050()
    ov_solid = _build_ov5647()
    led_solid = _build_led20()
    estop_solid = _build_estop()
    start_solid = _build_start_btn()
    tog_solid = _build_toggle()
    cw_front = _build_counterweight(38.0, 56.0, 14.0)
    cw_rear = _build_counterweight(48.0, 20.0, 12.0)

    rail_solid = _build_rail_track()
    tower_solid = _build_ghost_tower()
    bin_solid = _build_ghost_bin()

    # Colors (RGB 0..1)
    PETG_NAVY = (0.18, 0.42, 0.68)
    PETG_TEAL = (0.16, 0.56, 0.54)
    PETG_AMBER = (0.86, 0.54, 0.16)
    WHEEL_BLUE = (0.24, 0.58, 0.85)
    RUBBER_BLK = (0.10, 0.11, 0.12)
    BRASS_GLD = (0.85, 0.68, 0.22)
    STEEL_SLV = (0.72, 0.75, 0.78)
    MOTOR_GRAY = (0.48, 0.52, 0.58)
    PCB_BLUE = (0.10, 0.34, 0.72)
    PCB_GREEN = (0.12, 0.52, 0.24)
    BAT_BLUE = (0.16, 0.48, 0.88)
    ALU_DARK = (0.20, 0.22, 0.26)
    ESTOP_RED = (0.88, 0.14, 0.14)
    START_GRN = (0.15, 0.76, 0.32)
    CW_STEEL = (0.30, 0.33, 0.38)
    RAIL_GRAY = (0.44, 0.48, 0.54)
    GHOST_CYAN = (0.22, 0.82, 0.96)
    GHOST_GOLD = (0.96, 0.68, 0.22)

    specs: list[PartSpec] = [
        # Step 1: Split Chassis Halves
        PartSpec("chassis_front", c_front, (0.0, 0.0, 0.0), PETG_NAVY, 1.0, 0.30, 30.0, "chassis", (0.0, +65.0, 0.0)),
        PartSpec("chassis_rear", c_rear, (0.0, 0.0, 0.0), PETG_TEAL, 1.0, 0.30, 30.0, "chassis", (0.0, -65.0, 0.0)),

        # Step 2: Drive Motors, Couplings, Axles, Bearings, Wheels & O-Rings
        PartSpec("jgb37_left", jgb_l, (-ch.X_MOTOR_WALL_INNER, ch.Y_REAR_AXLE, ch.Z_AXLE), MOTOR_GRAY, 1.0, 0.65, 60.0, "drive", (+55.0, 0.0, 0.0)),
        PartSpec("jgb37_right", jgb_r, (+ch.X_MOTOR_WALL_INNER, ch.Y_REAR_AXLE, ch.Z_AXLE), MOTOR_GRAY, 1.0, 0.65, 60.0, "drive", (-55.0, 0.0, 0.0)),
        PartSpec("coupling_left", coup_l, (-ch.X_WHEEL_INNER + ch.HEX_POCKET_DEPTH, ch.Y_REAR_AXLE, ch.Z_AXLE), BRASS_GLD, 1.0, 0.85, 80.0, "drive", (-45.0, 0.0, 0.0)),
        PartSpec("coupling_right", coup_r, (+ch.X_WHEEL_INNER - ch.HEX_POCKET_DEPTH, ch.Y_REAR_AXLE, ch.Z_AXLE), BRASS_GLD, 1.0, 0.85, 80.0, "drive", (+45.0, 0.0, 0.0)),

        PartSpec("bearing_fl", brg_l, (-ch.X_WHEEL_INNER, ch.Y_FRONT_AXLE, ch.Z_AXLE), STEEL_SLV, 1.0, 0.85, 80.0, "drive", (-50.0, 0.0, 0.0)),
        PartSpec("bearing_fr", brg_r, (+ch.X_WHEEL_INNER, ch.Y_FRONT_AXLE, ch.Z_AXLE), STEEL_SLV, 1.0, 0.85, 80.0, "drive", (+50.0, 0.0, 0.0)),
        PartSpec("axle_fl", axle_l, (-ch.FRONT_BLOCK_INNER_X, ch.Y_FRONT_AXLE, ch.Z_AXLE), STEEL_SLV, 1.0, 0.80, 75.0, "drive", (-75.0, 0.0, 0.0)),
        PartSpec("axle_fr", axle_r, (+ch.FRONT_BLOCK_INNER_X, ch.Y_FRONT_AXLE, ch.Z_AXLE), STEEL_SLV, 1.0, 0.80, 75.0, "drive", (+75.0, 0.0, 0.0)),

        PartSpec("wheel_fl", fw_l, (-ch.X_WHEEL_INNER, ch.Y_FRONT_AXLE, ch.Z_AXLE), WHEEL_BLUE, 1.0, 0.35, 35.0, "wheels", (-95.0, 0.0, 0.0), is_wheel=True),
        PartSpec("wheel_fr", fw_r, (+ch.X_WHEEL_INNER, ch.Y_FRONT_AXLE, ch.Z_AXLE), WHEEL_BLUE, 1.0, 0.35, 35.0, "wheels", (+95.0, 0.0, 0.0), is_wheel=True),
        PartSpec("wheel_rl", bw_l, (-ch.X_WHEEL_INNER, ch.Y_REAR_AXLE, ch.Z_AXLE), WHEEL_BLUE, 1.0, 0.35, 35.0, "wheels", (-95.0, 0.0, 0.0), is_wheel=True),
        PartSpec("wheel_rr", bw_r, (+ch.X_WHEEL_INNER, ch.Y_REAR_AXLE, ch.Z_AXLE), WHEEL_BLUE, 1.0, 0.35, 35.0, "wheels", (+95.0, 0.0, 0.0), is_wheel=True),

        PartSpec("oring_fl", oring_l, (-ch.X_WHEEL_INNER, ch.Y_FRONT_AXLE, ch.Z_AXLE), RUBBER_BLK, 1.0, 0.15, 10.0, "wheels", (-110.0, 0.0, 0.0), is_wheel=True),
        PartSpec("oring_fr", oring_r, (+ch.X_WHEEL_INNER, ch.Y_FRONT_AXLE, ch.Z_AXLE), RUBBER_BLK, 1.0, 0.15, 10.0, "wheels", (+110.0, 0.0, 0.0), is_wheel=True),
        PartSpec("oring_rl", oring_l, (-ch.X_WHEEL_INNER, ch.Y_REAR_AXLE, ch.Z_AXLE), RUBBER_BLK, 1.0, 0.15, 10.0, "wheels", (-110.0, 0.0, 0.0), is_wheel=True),
        PartSpec("oring_rr", oring_r, (+ch.X_WHEEL_INNER, ch.Y_REAR_AXLE, ch.Z_AXLE), RUBBER_BLK, 1.0, 0.15, 10.0, "wheels", (+110.0, 0.0, 0.0), is_wheel=True),

        # Step 3: Electronics, Power, Counterweights, Sensors & Controls
        PartSpec("cw_front", cw_front, (-51.0, 41.0, ch.FLOOR_T), CW_STEEL, 1.0, 0.70, 65.0, "elec_low", (0.0, 0.0, +90.0)),
        PartSpec("cw_rear", cw_rear, (-44.0, -125.0, ch.FLOOR_T), CW_STEEL, 1.0, 0.70, 65.0, "elec_low", (0.0, 0.0, +90.0)),
        PartSpec("ibt2_left", ibt2_solid, (-47.0, -44.0, 10.0), PCB_BLUE, 1.0, 0.50, 45.0, "elec_low", (0.0, 0.0, +95.0)),
        PartSpec("ibt2_right", ibt2_solid, (+47.0, -44.0, 10.0), PCB_BLUE, 1.0, 0.50, 45.0, "elec_low", (0.0, 0.0, +95.0)),
        PartSpec("battery_4s", bat_solid, (-19.0, 116.0, ch.FLOOR_T), BAT_BLUE, 1.0, 0.40, 30.0, "elec_low", (0.0, 0.0, +105.0)),
        PartSpec("xl4016", xl_solid, (ch.XL4016_CENTER[0], ch.XL4016_CENTER[1], 9.0), PCB_BLUE, 1.0, 0.50, 45.0, "elec_low", (0.0, 0.0, +105.0)),
        PartSpec("wh468", wh_solid, (ch.WH468_CENTER[0], ch.WH468_CENTER[1], ch.RIGHT_WING_TOP_Z), (0.15, 0.18, 0.22), 1.0, 0.35, 30.0, "elec_low", (0.0, 0.0, +90.0)),
        PartSpec("mpu6050", mpu_solid, (ch.MPU_POS[0], ch.MPU_POS[1], ch.MPU_PAD_H), PCB_BLUE, 1.0, 0.45, 40.0, "elec_low", (0.0, 0.0, +90.0)),
        PartSpec("ov5647", ov_solid, (ch.OV5647_CENTER[0], ch.OV5647_CENTER[1], ch.OV5647_BOSS_Z), PCB_GREEN, 1.0, 0.40, 35.0, "elec_low", (0.0, 0.0, +95.0)),
        PartSpec("led20", led_solid, (ch.LED20_CENTER[0], ch.LED20_CENTER[1] - 1.5, 17.5), (0.94, 0.94, 0.86), 1.0, 0.40, 40.0, "elec_low", (0.0, 0.0, +95.0)),
        PartSpec("estop", estop_solid, (ch.ESTOP_POS[0], ch.ESTOP_POS[1], ch.LEFT_WING_TOP_Z), ESTOP_RED, 1.0, 0.45, 45.0, "elec_low", (0.0, 0.0, +85.0)),
        PartSpec("start_btn", start_solid, (ch.START_BTN_POS[0], ch.START_BTN_POS[1], ch.LEFT_WING_TOP_Z), START_GRN, 1.0, 0.45, 45.0, "elec_low", (0.0, 0.0, +85.0)),
        PartSpec("toggle_sw", tog_solid, (ch.TOGGLE_POS[0], ch.TOGGLE_POS[1], ch.LEFT_WING_TOP_Z), STEEL_SLV, 1.0, 0.80, 75.0, "elec_low", (0.0, 0.0, +85.0)),  # Legacy v1 (đã bỏ ở bản v2)

        # Upper Electronics Deck + Boards
        PartSpec("chassis_elec_bridge", c_bridge, (0.0, 0.0, 0.0), PETG_AMBER, 1.0, 0.30, 30.0, "elec_high", (0.0, 0.0, +135.0)),
        PartSpec("rpi4b", rpi_solid, (-22.0, 114.0, ch.BRIDGE_Z_BOTTOM + ch.BRIDGE_THICK), ALU_DARK, 1.0, 0.65, 65.0, "elec_high", (0.0, 0.0, +160.0)),
        PartSpec("esp32_s3", esp_solid, (+43.0, 126.0, ch.BRIDGE_Z_BOTTOM + ch.BRIDGE_THICK), (0.14, 0.16, 0.20), 1.0, 0.45, 40.0, "elec_high", (0.0, 0.0, +165.0)),

        # Step 4: Arena Rail Track (Sa_Ban_Sample.ipt Spec)
        PartSpec("arena_rail", rail_solid, (0.0, 0.0, 0.0), RAIL_GRAY, 1.0, 0.40, 35.0, "rail", (0.0, 0.0, -140.0)),

        # Step 5: Translucent Future Modules (Tower Stub & Rear Discharge Bin Dummy Box)
        PartSpec("ghost_tower", tower_solid, (ch.TOWER_PAD_X, ch.TOWER_PAD_Y, ch.TOWER_PAD_H), GHOST_CYAN, 0.32, 0.50, 50.0, "ghost", (0.0, 0.0, +160.0)),
        PartSpec("ghost_bin", bin_solid, (0.0, -77.5, ch.CHASSIS_H), GHOST_GOLD, 0.32, 0.50, 50.0, "ghost", (0.0, 0.0, +160.0)),
    ]
    return specs


def export_assembly_step_and_stls(specs: list[PartSpec]) -> dict[str, Path]:
    """Export full robot_chassis_assembly.step and per-part STLs for VTK rendering."""
    ASM_STL_DIR.mkdir(parents=True, exist_ok=True)
    ASM_STEP_PATH.parent.mkdir(parents=True, exist_ok=True)

    assy = cq.Assembly(name="RobotHarvester_FullChassisAssembly")
    stl_paths: dict[str, Path] = {}

    for sp in specs:
        stl_path = ASM_STL_DIR / f"{sp.name}.stl"
        cq.exporters.export(
            sp.solid,
            str(stl_path),
            tolerance=0.08,
            angularTolerance=0.15,
        )
        stl_paths[sp.name] = stl_path

        # Exclude arena rail and ghost placeholders from the deliverable robot STEP
        if sp.group not in ("rail", "ghost"):
            loc = cq.Location(cq.Vector(*sp.pos))
            assy.add(
                sp.solid,
                name=sp.name,
                loc=loc,
                color=cq.Color(sp.color[0], sp.color[1], sp.color[2], sp.opacity),
            )

    assy.save(str(ASM_STEP_PATH))
    return stl_paths


# ==============================================================================
# 3. VTK STUDIO RENDERER + PILLOW HUD + FFMPEG PIPE
# ==============================================================================

def _ease(t: float) -> float:
    """Smooth cubic ease-in-out clamped to [0, 1]."""
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


def _lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def _lerp_vec(a: tuple[float, float, float], b: tuple[float, float, float], t: float) -> tuple[float, float, float]:
    return (_lerp(a[0], b[0], t), _lerp(a[1], b[1], t), _lerp(a[2], b[2], t))


def _set_camera_orbit(
    cam: vtk.vtkCamera,
    focal: tuple[float, float, float],
    dist: float,
    azim_deg: float,
    elev_deg: float,
) -> None:
    az = math.radians(azim_deg)
    el = math.radians(elev_deg)
    x = focal[0] + dist * math.cos(el) * math.cos(az)
    y = focal[1] + dist * math.cos(el) * math.sin(az)
    z = focal[2] + dist * math.sin(el)
    cam.SetFocalPoint(*focal)
    cam.SetPosition(x, y, z)
    cam.SetViewUp(0.0, 0.0, 1.0)


def _draw_hud(
    img_rgb: np.ndarray,
    frame_idx: int,
    step_title: str,
    step_sub: str,
    spec_line: str,
    font_title: ImageFont.FreeTypeFont,
    font_sub: ImageFont.FreeTypeFont,
    font_small: ImageFont.FreeTypeFont,
) -> bytes:
    """Overlay crisp Vietnamese engineering HUD onto RGB frame."""
    base = Image.fromarray(img_rgb, mode="RGB").convert("RGBA")
    overlay = Image.new("RGBA", (WIDTH, HEIGHT), (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay)

    # Top sleek banner
    draw.rectangle([0, 0, WIDTH, 78], fill=(10, 16, 28, 210))
    draw.rectangle([0, 76, WIDTH, 78], fill=(56, 189, 248, 220))
    draw.text((28, 10), "ROBOT HARVESTER  —  LẮP GHÉP KHUNG GẦM 3D PETG", font=font_title, fill=(241, 245, 249, 255))
    draw.text((28, 45), f"{step_title}   •   {step_sub}", font=font_sub, fill=(125, 211, 252, 255))

    # Right badge placed cleanly on row 1 (no overlap with subtitle on row 2)
    badge_txt = "CADQUERY + VTK  |  TỈ LỆ 1:1 (mm)"
    draw.rounded_rectangle([WIDTH - 310, 8, WIDTH - 24, 38], radius=6, fill=(30, 41, 59, 230), outline=(56, 189, 248, 190), width=1)
    draw.text((WIDTH - 296, 13), badge_txt, font=font_small, fill=(226, 232, 240, 255))

    # Bottom spec strip + progress bar
    draw.rectangle([0, HEIGHT - 54, WIDTH, HEIGHT], fill=(10, 16, 28, 210))
    draw.text((28, HEIGHT - 42), spec_line, font=font_small, fill=(226, 232, 240, 255))

    prog = (frame_idx + 1) / TOTAL_FRAMES
    draw.rectangle([28, HEIGHT - 12, WIDTH - 28, HEIGHT - 7], fill=(51, 65, 85, 220))
    draw.rectangle([28, HEIGHT - 12, 28 + int((WIDTH - 56) * prog), HEIGHT - 7], fill=(56, 189, 248, 255))

    time_sec = frame_idx / FPS
    total_sec = TOTAL_FRAMES / FPS
    t_label = f"{time_sec:04.1f}s / {total_sec:04.1f}s"
    draw.text((WIDTH - 135, HEIGHT - 42), t_label, font=font_small, fill=(148, 163, 184, 255))

    composed = Image.alpha_composite(base, overlay).convert("RGB")
    return composed.tobytes()


def render_video(specs: list[PartSpec], stl_paths: dict[str, Path]) -> None:
    """Render 735-frame 1280x720@30fps studio showcase video directly via FFmpeg pipe."""
    MEDIA_DIR.mkdir(parents=True, exist_ok=True)

    ren = vtk.vtkRenderer()
    ren.GradientBackgroundOn()
    ren.SetBackground(0.08, 0.11, 0.17)      # Bottom dark slate
    ren.SetBackground2(0.15, 0.21, 0.30)     # Top studio slate
    ren.SetUseDepthPeeling(1)
    ren.SetMaximumNumberOfPeels(6)
    ren.SetOcclusionRatio(0.1)

    ren_win = vtk.vtkRenderWindow()
    ren_win.SetOffScreenRendering(1)
    ren_win.SetSize(WIDTH, HEIGHT)
    ren_win.SetAlphaBitPlanes(1)
    ren_win.SetMultiSamples(0)
    ren_win.AddRenderer(ren)

    # 3-Point Studio Lighting
    ren.RemoveAllLights()
    key_light = vtk.vtkLight()
    key_light.SetPosition(450, 500, 650)
    key_light.SetFocalPoint(0, 20, 30)
    key_light.SetColor(1.0, 0.98, 0.95)
    key_light.SetIntensity(0.95)
    ren.AddLight(key_light)

    fill_light = vtk.vtkLight()
    fill_light.SetPosition(-500, -300, 400)
    fill_light.SetFocalPoint(0, 20, 30)
    fill_light.SetColor(0.75, 0.85, 1.0)
    fill_light.SetIntensity(0.55)
    ren.AddLight(fill_light)

    rim_light = vtk.vtkLight()
    rim_light.SetPosition(0, -550, 200)
    rim_light.SetFocalPoint(0, 20, 30)
    rim_light.SetColor(0.85, 0.92, 1.0)
    rim_light.SetIntensity(0.40)
    ren.AddLight(rim_light)

    actors: dict[str, vtk.vtkActor] = {}
    spec_map: dict[str, PartSpec] = {sp.name: sp for sp in specs}

    for sp in specs:
        reader = vtk.vtkSTLReader()
        reader.SetFileName(str(stl_paths[sp.name]))
        normals = vtk.vtkPolyDataNormals()
        normals.SetInputConnection(reader.GetOutputPort())
        normals.SetFeatureAngle(45.0)
        normals.SplittingOn()

        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputConnection(normals.GetOutputPort())

        actor = vtk.vtkActor()
        actor.SetMapper(mapper)
        prop = actor.GetProperty()
        prop.SetColor(*sp.color)
        prop.SetOpacity(sp.opacity)
        prop.SetAmbient(0.18)
        prop.SetDiffuse(0.78)
        prop.SetSpecular(sp.specular)
        prop.SetSpecularPower(sp.shininess)
        actor.SetPosition(*sp.pos)
        actor.SetVisibility(0)
        ren.AddActor(actor)
        actors[sp.name] = actor

    cam = ren.GetActiveCamera()
    cam.SetViewAngle(34.0)
    cam.SetClippingRange(20.0, 3000.0)

    w2i = vtk.vtkWindowToImageFilter()
    w2i.SetInput(ren_win)
    w2i.SetInputBufferTypeToRGB()
    w2i.ReadFrontBufferOff()

    font_title = ImageFont.truetype(FONT_BOLD, 22)
    font_sub = ImageFont.truetype(FONT_REG, 17)
    font_small = ImageFont.truetype(FONT_REG, 15)

    ffmpeg_cmd = [
        "ffmpeg", "-y",
        "-f", "rawvideo",
        "-pix_fmt", "rgb24",
        "-s", f"{WIDTH}x{HEIGHT}",
        "-r", str(FPS),
        "-i", "-",
        "-c:v", "libx264",
        "-pix_fmt", "yuv420p",
        "-crf", "19",
        "-preset", "medium",
        "-movflags", "+faststart",
        str(VIDEO_PATH),
    ]
    proc = subprocess.Popen(ffmpeg_cmd, stdin=subprocess.PIPE, stderr=subprocess.PIPE)

    preview_targets = {
        35: MEDIA_DIR / "preview_step1_exploded.png",
        485: MEDIA_DIR / "preview_step4_rail.png",
        655: MEDIA_DIR / "preview_step6_hero.png",
    }

    try:
        for f in range(TOTAL_FRAMES):
            # Determine scene & animation parameters
            wheel_spin_deg = 0.0

            if f < 105:
                # Scene 1: Split Chassis Assembly
                u = _ease((f - 15) / 75.0)
                title = "BƯỚC 1/5: GHÉP KHUNG GẦM 2 NỬA PETG"
                sub = "Khớp mộng chữ nhật + 6× ốc cấy nhiệt M4 vừa bàn in 220×220 mm"
                spec = "Khung trước: 213 × 214 × 64 mm  |  Khung sau: 160 × 147 × 64 mm  |  Thành chịu lực >= 5 mm (PETG vòi 0.6)"
                focal = (0.0, 25.0, 32.0)
                dist = _lerp(560.0, 500.0, u)
                azim = _lerp(35.0, 48.0, f / 105.0)
                elev = _lerp(34.0, 26.0, u)
                active_groups = {"chassis": 1.0 - u}

            elif f < 240:
                # Scene 2: Motors, Bearings, Axles, Couplings, Wheels + O-Rings
                u_drv = _ease((f - 115) / 55.0)
                u_whl = _ease((f - 155) / 65.0)
                title = "BƯỚC 2/5: LẮP 2× JGB37-520, BẠC ĐẠN 608ZZ & 4 BÁNH XE D60"
                sub = "Trục lệch tâm Z=40 mm, khớp nối lục giác đồng 12×18 mm, O-ring NBR"
                spec = "L_wb = 180.0 mm  |  F_out = 188.0 mm (khe ray 200 mm, rơ 12 mm)  |  Bánh D60×24 mm, gờ 6 mm"
                focal = (0.0, 10.0, 38.0)
                dist = _lerp(500.0, 535.0, (f - 105) / 135.0)
                azim = _lerp(48.0, 130.0, (f - 105) / 135.0)
                elev = _lerp(26.0, 22.0, (f - 105) / 135.0)
                active_groups = {
                    "chassis": 0.0,
                    "drive": 1.0 - u_drv,
                    "wheels": 1.0 - u_whl,
                }

            elif f < 375:
                # Scene 3: Electronics, Power 4S, Counterweights, OV5647 + LED, Bridge
                u_low = _ease((f - 250) / 55.0)
                u_hi = _ease((f - 295) / 60.0)
                title = "BƯỚC 3/5: LẮP ĐIỆN TỬ, PIN 4S 21700, ĐỐI TRỌNG & CAM QR"
                sub = "2× IBT-2, XL4016E1 (6.0V), WH-468 (5.0V), E-Stop, OV5647 CSI & Sàn RPi4 + ESP32-S3"
                spec = "Đối trọng thép mép -X  |  Cáp CSI <= 10 cm từ RPi 4B xuống OV5647  |  Khoang sau giữ phẳng < 52 mm"
                focal = (0.0, 35.0, 42.0)
                dist = _lerp(535.0, 515.0, (f - 240) / 135.0)
                azim = _lerp(130.0, 220.0, (f - 240) / 135.0)
                elev = _lerp(22.0, 36.0, (f - 240) / 135.0)
                active_groups = {
                    "chassis": 0.0,
                    "drive": 0.0,
                    "wheels": 0.0,
                    "elec_low": 1.0 - u_low,
                    "elec_high": 1.0 - u_hi,
                }

            elif f < 495:
                # Scene 4: Rail Engagement & Underbody Clearance Proof
                u_rail = _ease((f - 385) / 45.0)
                u_cam = _ease((f - 415) / 65.0)
                title = "BƯỚC 4/5: KIỂM TRA BÁM RAY 60×60 MM & KHE THOÁNG GIẰNG 30 MM"
                sub = "Thoáng gầm +20 mm trên thanh giằng & khe rơ gờ bánh 188 / 200 mm"
                spec = "Đáy xe Z=0.0 mm  |  Mặt đỉnh ray Z=+10.0 mm (thòng 10 mm < 15 mm)  |  Mặt trên giằng Z=-20.0 mm"
                focal = _lerp_vec((0.0, 25.0, 30.0), (0.0, 0.0, 4.0), u_cam)
                dist = _lerp(515.0, 505.0, u_cam)
                azim = _lerp(220.0, 270.0, u_cam)   # Swings to pure tunnel view showing 20 mm brace clearance
                elev = _lerp(36.0, 3.5, u_cam)
                active_groups = {
                    "chassis": 0.0,
                    "drive": 0.0,
                    "wheels": 0.0,
                    "elec_low": 0.0,
                    "elec_high": 0.0,
                    "rail": 1.0 - u_rail,
                }

            elif f < 615:
                # Scene 5: Translucent Tower Stub & Discharge Bin Dummy Box
                u_ghost = _ease((f - 510) / 60.0)
                u_cam = _ease((f - 495) / 60.0)
                title = "BƯỚC 5/5: KIỂM TRA GIAO DIỆN CHỜ TRỤ NÂNG & THÙNG XẢ (DUMMY BOX)"
                sub = "Lưới lỗ cấy nhiệt M4 cho Trụ nâng 40 cm (trước) & Vùng trống Thùng xả Z=64 mm (sau)"
                spec = "Trụ nâng 8× M4 (56×56 mm)  |  Thùng xả chờ 11× M4 trên sườn sau + 4× M4 hông -X  |  Không va chạm"
                focal = _lerp_vec((0.0, 0.0, 4.0), (0.0, 15.0, 62.0), u_cam)
                dist = _lerp(505.0, 650.0, u_cam)
                azim = _lerp(270.0, 322.0, (f - 495) / 120.0)
                elev = _lerp(3.5, 25.0, u_cam)
                active_groups = {
                    "chassis": 0.0,
                    "drive": 0.0,
                    "wheels": 0.0,
                    "elec_low": 0.0,
                    "elec_high": 0.0,
                    "rail": 0.0,
                    "ghost": 1.0 - u_ghost,
                }

            else:
                # Scene 6: 360° Hero Showcase
                t6 = (f - 615) / (TOTAL_FRAMES - 615)
                title = "TỔNG THỂ ROBOT HARVESTER  —  CHUẨN BỊ LẮP .IAM & IN 3D PETG"
                sub = "Đủ hệ truyền động, nguồn 4S 3 nhánh, thị giác 2 camera & giao diện chờ module"
                spec = "Phủ bì khung: 213 × 349 × 64 mm  |  Vật liệu: PETG vòi 0.6 mm (4-5 wall, 50-60% infill)  |  Hạn ĐK < 10/12"
                focal = (0.0, 15.0, 52.0)
                dist = 640.0
                azim = 322.0 + 360.0 * _ease(t6)
                elev = 24.0 + 6.0 * math.sin(2.0 * math.pi * t6)
                wheel_spin_deg = -720.0 * t6
                active_groups = {g: 0.0 for g in ("chassis", "drive", "wheels", "elec_low", "elec_high", "rail", "ghost")}

            # Update actor visibility, positions, and wheel spin
            for sp in specs:
                act = actors[sp.name]
                if sp.group in active_groups:
                    act.SetVisibility(1)
                    factor = active_groups[sp.group]
                    px = sp.pos[0] + sp.explode_dir[0] * factor
                    py = sp.pos[1] + sp.explode_dir[1] * factor
                    pz = sp.pos[2] + sp.explode_dir[2] * factor
                    act.SetPosition(px, py, pz)
                    if sp.is_wheel:
                        act.SetOrientation(wheel_spin_deg, 0.0, 0.0)
                    else:
                        act.SetOrientation(0.0, 0.0, 0.0)
                else:
                    act.SetVisibility(0)

            _set_camera_orbit(cam, focal, dist, azim, elev)
            ren.ResetCameraClippingRange()
            ren_win.Render()

            w2i.Modified()
            w2i.Update()
            vtk_img = w2i.GetOutput()
            arr = numpy_support.vtk_to_numpy(vtk_img.GetPointData().GetScalars())
            arr = arr.reshape((HEIGHT, WIDTH, 3))[::-1, :, :]

            frame_bytes = _draw_hud(arr, f, title, sub, spec, font_title, font_sub, font_small)
            proc.stdin.write(frame_bytes)

            if f in preview_targets:
                Image.frombytes("RGB", (WIDTH, HEIGHT), frame_bytes).save(preview_targets[f])

    finally:
        if proc.stdin:
            proc.stdin.close()
        stderr_out = proc.stderr.read().decode("utf-8", errors="replace") if proc.stderr else ""
        ret = proc.wait()
        if ret != 0:
            raise RuntimeError(f"FFmpeg exited with code {ret}:\n{stderr_out}")


def main() -> None:
    print("1. Building all CAD assembly parts...")
    specs = build_all_parts()
    print(f"   Built {len(specs)} components.")

    print("2. Exporting full STEP assembly & VTK STLs...")
    stl_paths = export_assembly_step_and_stls(specs)
    step_kb = ASM_STEP_PATH.stat().st_size / 1024.0
    print(f"   {ASM_STEP_PATH.relative_to(ROOT_DIR).as_posix()} : {step_kb:.1f} KB")

    print(f"3. Rendering {TOTAL_FRAMES} frames ({WIDTH}x{HEIGHT} @ {FPS}fps) via VTK -> FFmpeg...")
    render_video(specs, stl_paths)

    vid_kb = VIDEO_PATH.stat().st_size / 1024.0
    print(f"   {VIDEO_PATH.relative_to(ROOT_DIR).as_posix()} : {vid_kb:.1f} KB")
    print("DONE.")


if __name__ == "__main__":
    main()
