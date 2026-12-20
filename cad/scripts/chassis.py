"""
Parametric CadQuery 2.8.0 model for the Robot Harvester Chassis.

Design conventions (Robot Harvester / Creative Robot Contest 2026):
- Coordinate system (assembled chassis):
    +Y : Forward (clockwise direction on the O-rail)
    -Y : Rear (Discharge Bin keep-out zone)
    +X : Right (inner rail / tree side)
    -X : Left (outer rail / basket & counterweight side)
    +Z : Up, with Z = 0.0 at the flat bottom face of the chassis (on the 3D print bed)
- Split into 3 printable PETG parts (each fits <= 220 x 220 mm print bed, Z=0 flat bottom):
    1. chassis_front       : Front & mid-section chassis (front axle, tower flange, battery,
                             controls, power wings, OV5647 QR camera + 20-LED bay, counterweight)
    2. chassis_rear        : Rear motor bay (2x JGB37-520 eccentric mount, 2x IBT-2, rear
                             counterweight, uncluttered rear discharge-bin keep-out zone + M4 grid)
    3. chassis_elec_bridge : Bolt-on upper deck for RPi 4B (aluminum dual-fan case) + ESP32-S3 N8R2
"""

from __future__ import annotations

import math
from pathlib import Path
import cadquery as cq

# ==============================================================================
# 1. PARAMETRIC CONSTANTS (ALL DIMENSIONS IN MM)
# ==============================================================================

# --- Arena Rail & Wheel Geometry (Matches BackWheel.ipt & FrontWheel.ipt) ---
RAIL_WIDTH = 60.0
RAIL_GAP = 200.0
RAIL_PITCH = 260.0            # Center-to-center distance between rails
BRACE_CLEARANCE = 30.0        # Space above horizontal cross-braces below rail top

WHEEL_D = 60.0                # Rolling diameter
WHEEL_W = 24.0                # Tread width
WHEEL_FLANGE_H = 6.0          # Inner flange height -> outer flange D = 72 mm
WHEEL_FLANGE_T = 4.0          # Axial thickness of inner flange
F_OUT = 188.0                 # Outer-to-outer distance across left/right inner flanges
L_WB = 180.0                  # Wheelbase (front axle to rear axle)

# --- Ground / Rail Clearance ---
BELLY_DROP_BELOW_RAIL = 10.0  # Max drop below rail top (< 15 mm limit; leaves 20 mm above 30 mm brace)
Z_RAIL_TOP = BELLY_DROP_BELOW_RAIL
Z_AXLE = Z_RAIL_TOP + WHEEL_D / 2.0  # 40.0 mm above Z = 0
Y_FRONT_AXLE = +L_WB / 2.0           # +90.0 mm
Y_REAR_AXLE = -L_WB / 2.0            # -90.0 mm

# --- Rear Motor Stack-Up (JGB37-520 + 12x18 mm Brass Hex Coupling + BackWheel.ipt) ---
HEX_COUPLING_LEN = 18.0
HEX_POCKET_DEPTH = 10.0
COUPLING_RUN_GAP = 2.0
MOTOR_WALL_T = 5.0

X_FLANGE_OUTER = F_OUT / 2.0                        # 94.0 mm
X_WHEEL_INNER = X_FLANGE_OUTER - WHEEL_FLANGE_T     # 90.0 mm
X_COUPLING_INNER = X_WHEEL_INNER - (HEX_COUPLING_LEN - HEX_POCKET_DEPTH)  # 82.0 mm
X_MOTOR_WALL_OUTER = X_COUPLING_INNER - COUPLING_RUN_GAP                  # 80.0 mm
X_MOTOR_WALL_INNER = X_MOTOR_WALL_OUTER - MOTOR_WALL_T                    # 75.0 mm

JGB_BODY_D = 37.0
JGB_SHAFT_OFFSET = 7.0        # Eccentric offset from gearbox center to D-shaft
Z_JGB_CENTER = Z_AXLE - JGB_SHAFT_OFFSET            # 33.0 mm (shaft eccentric UP)
JGB_BOSS_HOLE_D = 13.0        # Pilot boss bore at shaft axis (Z = 40.0)
JGB_PCD_D = 31.0              # 6x M3 mounting circle around gearbox center (Z = 33.0)
JGB_M3_COUNT = 6

# --- Front Axle Stack-Up (FrontWheel.ipt + 608ZZ + 8 mm Steel Shaft) ---
FRONT_SPACER_T = 2.0
FRONT_SPACER_D = 11.5         # Contacts only 608ZZ inner race
FRONT_BLOCK_OUTER_X = X_WHEEL_INNER - FRONT_SPACER_T  # 88.0 mm
FRONT_BLOCK_INNER_X = 74.0                            # 14.0 mm rigid bearing bore length
FRONT_AXLE_HOLE_D = 8.2                               # 8 mm shaft + 0.2 mm PETG tolerance
FRONT_BLOCK_LEN_Y = 28.0
FRONT_BLOCK_TOP_Z = 52.0

# --- Structural Wall & PETG Tolerances (0.6 mm Nozzle, 4-5 Walls) ---
FLOOR_T = 5.0
WALL_T = 5.0
RIB_T = 4.0
CHASSIS_H = 64.0              # Rear keep-out deck & side rail height
FRONT_NOSE_WALL_H = 42.0
SPLIT_BULKHEAD_T = 8.0
FILLET_OUTER_R = 4.0

M4_INSERT_D = 5.3             # Heat-set insert M4 bore (BOM 1.24)
M4_INSERT_DEPTH = 9.0
M4_CLEAR_D = 4.4              # M4 through-hole in thick PETG
M3_INSERT_D = 4.1             # Heat-set insert M3 bore (BOM 1.24)
M3_INSERT_DEPTH = 7.0
M3_CLEAR_D = 3.4              # M3 through-hole
M3_RPI_D = 3.2                # Tighter M3 hole for RPi 4 case
M2_PILOT_D = 2.2              # Self-tapping M2 pilot for OV5647

ESTOP_HOLE_D = 22.2           # 22 mm E-Stop 20A DC (BOM 1.16)
START_BTN_HOLE_D = 16.2       # 16 mm LA16-11 Start button (BOM 1.15)
TOGGLE_HOLE_D = 6.2           # [Legacy v1] Lỗ công tắc gạt Ø6.2 (đã bỏ ở bản v2)

# --- Overall Longitudinal Envelope (Both Halves <= 220 x 220 mm Print Bed) ---
Y_REAR_END = -145.0
Y_SPLIT = -10.0
Y_FRONT_END = +204.0          # Total front length = 214 mm <= 220 mm

# --- Split Bulkhead Interlocking Tenon / Mortise & Bolting ---
TENON_X_OFFSETS = (-48.0, +48.0)
TENON_W = 24.0
TENON_LEN = 12.0              # Protrudes Y = -10.0 to +2.0
TENON_Z0 = 14.0
TENON_H = 26.0                # Z = 14.0 to 40.0
MORTISE_CLEAR = 0.3           # +0.3 mm per side clearance for PETG fit

SPLIT_BOLT_COORDS = [
    (-66.0, 15.0),
    (-66.0, 50.0),
    (-26.0, 15.0),
    (+26.0, 15.0),
    (+66.0, 15.0),
    (+66.0, 50.0),
]

# Center & Rear-Bin Cable Slots through Split Bulkhead
CENTER_CABLE_W = 32.0
CENTER_CABLE_Z0 = 24.0
CENTER_CABLE_H = 22.0

# --- Rear Keep-Out Zone & Discharge Bin Mounting Grid ---
REAR_TOP_FLANGE_SIDE_W = 14.0 # X = +-80 to +-66
REAR_TOP_FLANGE_BACK_W = 16.0 # Y = -145 to -129
REAR_SIDE_M4_Y = (-135.0, -105.0, -75.0, -45.0)  # 30 mm pitch
REAR_BACK_M4_X = (-40.0, 0.0, +40.0)             # 40 mm pitch
REAR_OUTER_WALL_M4 = [(-130.0, 25.0), (-130.0, 55.0), (-45.0, 25.0), (-45.0, 55.0)]

# --- Mid Sponsons / Wings (Clear of Front Wheel Flange at Y >= +54 mm) ---
WING_Y0 = -6.0
WING_Y1 = +48.0
LEFT_WING_X_MIN = -108.0      # E-Stop & Start outside X = -80 wall; total X <= 213 mm
LEFT_WING_X_MAX = -55.0
LEFT_WING_TOP_Z = CHASSIS_H   # 64.0 mm
LEFT_WING_THICK = 5.0
ESTOP_POS = (-93.0, +28.0)
START_BTN_POS = (-93.0, +5.0)
TOGGLE_POS = (-65.0, +5.0)    # [Legacy v1] Vị trí lỗ công tắc gạt cũ (đã bỏ ở bản v2)

RIGHT_WING_X_MIN = +66.0
RIGHT_WING_X_MAX = +105.0
RIGHT_WING_TOP_Z = 52.0
RIGHT_WING_THICK = 5.0
WH468_CENTER = (+86.0, +21.0)
WH468_MOUNT_DX = 24.0
WH468_MOUNT_DY = 38.0

# --- Tower Flange (40 cm Tower Base, Centered +10 mm Toward Tree Side) ---
TOWER_PAD_X = +10.0
TOWER_PAD_Y = +42.0
TOWER_PAD_W = 72.0            # X = -26 to +46
TOWER_PAD_L = 68.0            # Y = +8 to +76
TOWER_PAD_H = 10.0
TOWER_M4_OFFSETS = (-28.0, 0.0, +28.0)  # 56 x 56 mm perimeter grid (8 holes)
TOWER_WIRE_BORE_D = 26.0

# --- MPU6050 Flat Pad (Near Chassis Center) ---
MPU_POS = (+60.0, +18.0)
MPU_PAD_W = 24.0
MPU_PAD_L = 24.0
MPU_PAD_H = 8.0
MPU_HOLE_PITCH_Y = 15.5

# --- Battery 4S 21700, XL4016E1 & Upper Electronics Bridge ---
BATTERY_BAY_X0 = -62.0
BATTERY_BAY_X1 = +24.0        # 86 mm wide (fits 4x 21700 side-by-side)
BATTERY_BAY_Y0 = +78.0
BATTERY_BAY_Y1 = +154.0       # 76 mm long

XL4016_CENTER = (+48.5, +113.5)
XL4016_MOUNT_DX = 34.0
XL4016_MOUNT_DY = 54.0

PILLAR_COORDS = [
    (-69.0, +76.0),
    (+69.0, +76.0),
    (-69.0, +151.0),
    (+69.0, +151.0),
]
PILLAR_SIZE = 10.0
BRIDGE_Z_BOTTOM = 42.0
BRIDGE_THICK = 4.0

# --- Front Nose: OV5647 QR Camera + 20-LED 5V Bay ---
OV5647_CENTER = (0.0, +178.0)
OV5647_APERTURE_D = 18.0
OV5647_PITCH_X = 21.0
OV5647_PITCH_Y = 12.5
OV5647_BOSS_Z = 14.0

LED20_CENTER = (-47.0, +178.0)
LED20_CUT_W = 36.0
LED20_CUT_L = 42.0
LED20_TILT_DEG = 25.0         # Tilts light inward (+X) onto QR card at X = 0

# --- Output Paths ---
ROOT_DIR = Path(__file__).resolve().parents[2]
STEP_DIR = ROOT_DIR / "cad" / "step"
STL_DIR = ROOT_DIR / "cad" / "stl"
STL_TOLERANCE = 0.05
STL_ANGULAR_TOLERANCE = 0.1


# ==============================================================================
# 2. GEOMETRY HELPERS
# ==============================================================================

def _box_bounds(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> cq.Workplane:
    """Create an axis-aligned box specified by exact min/max bounds."""
    cx = 0.5 * (x0 + x1)
    cy = 0.5 * (y0 + y1)
    cz = 0.5 * (z0 + z1)
    return (
        cq.Workplane("XY")
        .workplane(offset=cz)
        .center(cx, cy)
        .box(x1 - x0, y1 - y0, z1 - z0, centered=(True, True, True))
    )


def _extrude_yz_profile(
    pts: list[tuple[float, float]],
    x0: float,
    x1: float,
) -> cq.Workplane:
    """Extrude a closed 2D (Y, Z) polygon along +X from x0 to x1."""
    # CadQuery YZ plane local axes: local_x = +Y, local_y = +Z, normal = +X
    return (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .polyline(pts)
        .close()
        .extrude(x1 - x0)
    )


def _extrude_xz_profile(
    pts: list[tuple[float, float]],
    y0: float,
    y1: float,
) -> cq.Workplane:
    """Extrude a closed 2D (X, Z) polygon along +Y from y0 to y1."""
    # Note: CadQuery XZ plane normal is -Y; extruding negative goes +Y
    return (
        cq.Workplane("XZ")
        .workplane(offset=-y0)
        .polyline(pts)
        .close()
        .extrude(-(y1 - y0))
    )


def _drill_z_holes(
    solid: cq.Workplane,
    points: list[tuple[float, float]],
    diameter: float,
    z_top: float,
    depth: float,
) -> cq.Workplane:
    """Cut cylindrical vertical holes downward from z_top by depth."""
    if not points:
        return solid
    r = diameter / 2.0
    for px, py in points:
        cutter = (
            cq.Workplane("XY")
            .workplane(offset=z_top - depth)
            .center(px, py)
            .circle(r)
            .extrude(depth + 0.5)
        )
        solid = solid.cut(cutter)
    return solid


def _drill_x_hole(
    solid: cq.Workplane,
    y: float,
    z: float,
    diameter: float,
    x0: float,
    x1: float,
) -> cq.Workplane:
    """Cut a cylindrical horizontal hole along X from x0 to x1."""
    cutter = (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(y, z)
        .circle(diameter / 2.0)
        .extrude(x1 - x0)
    )
    return solid.cut(cutter)


def _drill_y_hole(
    solid: cq.Workplane,
    x: float,
    z: float,
    diameter: float,
    y0: float,
    y1: float,
) -> cq.Workplane:
    """Cut a cylindrical horizontal hole along Y from y0 to y1."""
    cutter = (
        cq.Workplane("XZ")
        .workplane(offset=-y0)
        .center(x, z)
        .circle(diameter / 2.0)
        .extrude(-(y1 - y0))
    )
    return solid.cut(cutter)


def _fillet_vertical_corners(
    solid: cq.Workplane,
    corners: list[tuple[float, float]],
    radius: float,
    z_min: float = -0.5,
    z_max: float = CHASSIS_H + 1.0,
) -> cq.Workplane:
    """Fillet vertical outer edges located at specific (x, y) corner coordinates."""
    for cx, cy in corners:
        sel = cq.selectors.BoxSelector(
            (cx - 0.6, cy - 0.6, z_min),
            (cx + 0.6, cy + 0.6, z_max),
        )
        edges = solid.edges("|Z").edges(sel)
        if edges.vals():
            solid = edges.fillet(radius)
    return solid


# ==============================================================================
# 3. PART BUILDERS
# ==============================================================================

def build_chassis_rear() -> cq.Workplane:
    """Build the rear chassis half (JGB37-520 mounts, 2x IBT-2, counterweight, bin keep-out)."""
    x_outer = X_MOTOR_WALL_OUTER      # 80.0
    x_inner = X_MOTOR_WALL_INNER      # 75.0
    y0 = Y_REAR_END                   # -145.0
    y1 = Y_SPLIT                      # -10.0

    # 1. Base plate with rounded rear outer corners
    rear = (
        cq.Workplane("XY")
        .center(0.0, 0.5 * (y0 + y1))
        .rect(2.0 * x_outer, y1 - y0)
        .extrude(FLOOR_T)
    )

    # 2. Left & Right Motor Walls (X = +-80 .. +-75, Z = 0 .. 64)
    for sign in (-1.0, +1.0):
        wx0, wx1 = (sign * x_outer, sign * x_inner) if sign < 0 else (sign * x_inner, sign * x_outer)
        rear = rear.union(_box_bounds(wx0, wx1, y0, y1, FLOOR_T, CHASSIS_H))

        # Flanking vertical ribs on inner wall around motor bay
        rx0, rx1 = (wx1, wx1 + RIB_T) if sign < 0 else (wx0 - RIB_T, wx0)
        for ry in (-112.0, -68.0):
            rear = rear.union(_box_bounds(rx0, rx1, ry - RIB_T / 2.0, ry + RIB_T / 2.0, FLOOR_T, 54.0))

    # 3. Rear Transom Wall (Y = -145 .. -140, Z = 5 .. 64)
    rear = rear.union(_box_bounds(-x_inner, +x_inner, y0, y0 + WALL_T, FLOOR_T, CHASSIS_H))

    # 4. Split Bulkhead Wall (Y = -18 .. -10, Z = 5 .. 64)
    rear = rear.union(_box_bounds(-x_inner, +x_inner, y1 - SPLIT_BULKHEAD_T, y1, FLOOR_T, CHASSIS_H))

    # 5. Self-Supporting 45-deg Perimeter Top Mounting Flange (Z = 55 .. 64) for Discharge Bin
    # Left & Right longitudinal flanges (X = +-75 inward to +-66 -> 9 mm overhang, 9 mm vertical drop)
    flange_side_inner = x_outer - REAR_TOP_FLANGE_SIDE_W  # 66.0
    left_flange_pts = [
        (-x_inner, 55.0),
        (-flange_side_inner, CHASSIS_H),
        (-x_inner, CHASSIS_H),
    ]
    rear = rear.union(_extrude_xz_profile(left_flange_pts, y0, y1))
    # Rectangular upper rim inside flange to give full 9 mm depth for M4 inserts
    rear = rear.union(_box_bounds(-x_inner, -flange_side_inner, y0, y1, 59.0, CHASSIS_H))

    right_flange_pts = [
        (+x_inner, 55.0),
        (+flange_side_inner, CHASSIS_H),
        (+x_inner, CHASSIS_H),
    ]
    rear = rear.union(_extrude_xz_profile(right_flange_pts, y0, y1))
    rear = rear.union(_box_bounds(+flange_side_inner, +x_inner, y0, y1, 59.0, CHASSIS_H))

    # Rear transom flange (Y = -140 inward to -129 -> 11 mm overhang, 11 mm drop: Z = 53 .. 64)
    y_back_flange_in = y0 + REAR_TOP_FLANGE_BACK_W  # -129.0
    back_flange_pts = [
        (y0 + WALL_T, 53.0),
        (y_back_flange_in, CHASSIS_H),
        (y0 + WALL_T, CHASSIS_H),
    ]
    rear = rear.union(_extrude_yz_profile(back_flange_pts, -flange_side_inner, +flange_side_inner))
    rear = rear.union(_box_bounds(-flange_side_inner, +flange_side_inner, y0 + WALL_T, y_back_flange_in, 59.0, CHASSIS_H))

    # Local internal bosses for side-wall M4 heat-set inserts at Z = 25 mm (9 mm solid thickness)
    for sy, sz in REAR_OUTER_WALL_M4:
        if sz < 40.0:
            rear = rear.union(_box_bounds(-x_inner, -x_inner + 4.5, sy - 8.0, sy + 8.0, sz - 8.0, sz + 8.0))

    # 6. Floor Stiffening Ribs (staying below Z = 14.5 mm JGB37-520 gearbox bottom)
    rear = rear.union(_box_bounds(-2.0, +2.0, y0 + WALL_T, y1 - SPLIT_BULKHEAD_T, FLOOR_T, 11.5))
    rear = rear.union(_box_bounds(-x_inner, +x_inner, -72.0, -68.0, FLOOR_T, 11.5))
    rear = rear.union(_box_bounds(-x_inner, +x_inner, -112.0, -108.0, FLOOR_T, 11.5))

    # 7. 2x IBT-2 Mounting Bosses (Y = -68 .. -20, Left & Right)
    ibt_centers = [(-47.0, -44.0), (+47.0, -44.0)]
    ibt_holes: list[tuple[float, float]] = []
    for cx, cy in ibt_centers:
        for dx in (-21.5, +21.5):
            for dy in (-21.5, +21.5):
                hx, hy = cx + dx, cy + dy
                rear = rear.union(_box_bounds(hx - 4.5, hx + 4.5, hy - 4.5, hy + 4.5, FLOOR_T, 10.0))
                ibt_holes.append((hx, hy))
    rear = _drill_z_holes(rear, ibt_holes, M3_INSERT_D, 10.0, M3_INSERT_DEPTH)

    # 8. Rear-Left Counterweight Sub-Pocket (X = -73 .. -15, Y = -138 .. -113)
    rear = rear.union(_box_bounds(-17.0, -13.0, -138.0, -112.0, FLOOR_T, 15.0))
    rear = rear.union(_box_bounds(-73.0, -13.0, -115.0, -111.0, FLOOR_T, 15.0))
    for bx in (-60.0, -28.0):
        rear = rear.union(_box_bounds(bx - 5.0, bx + 5.0, -130.0, -120.0, FLOOR_T, 10.0))
    rear = _drill_z_holes(rear, [(-60.0, -125.0), (-28.0, -125.0)], M4_INSERT_D, 10.0, M4_INSERT_DEPTH)

    # 9. Male Shear Tenons Protruding from Split Bulkhead (Y = -10.0 .. +2.0)
    for tx in TENON_X_OFFSETS:
        tenon = _box_bounds(
            tx - TENON_W / 2.0,
            tx + TENON_W / 2.0,
            y1,
            y1 + TENON_LEN,
            TENON_Z0,
            TENON_Z0 + TENON_H,
        )
        # Chamfer front edges of tenon for easy assembly
        tenon = tenon.edges(">Y").chamfer(1.0)
        rear = rear.union(tenon)

    # 10. Outer Corner Fillets on Rear Transom Vertical Edges (before drilling side holes)
    rear = _fillet_vertical_corners(
        rear,
        [(-x_outer, y0), (+x_outer, y0)],
        FILLET_OUTER_R,
    )

    # 11. Cut JGB37-520 Eccentric Mounting Patterns (Both Left & Right Walls)
    for sign in (-1.0, +1.0):
        hx0 = -x_outer - 1.0 if sign < 0 else x_inner - 1.0
        hx1 = -x_inner + 1.0 if sign < 0 else x_outer + 1.0
        # Eccentric shaft pilot boss hole at (Y = -90.0, Z = 40.0)
        rear = _drill_x_hole(rear, Y_REAR_AXLE, Z_AXLE, JGB_BOSS_HOLE_D, hx0, hx1)
        # 6x M3 holes on 31 mm PCD around gearbox center (Y = -90.0, Z = 33.0)
        for k in range(JGB_M3_COUNT):
            ang = math.radians(60.0 * k)
            my = Y_REAR_AXLE + (JGB_PCD_D / 2.0) * math.cos(ang)
            mz = Z_JGB_CENTER + (JGB_PCD_D / 2.0) * math.sin(ang)
            rear = _drill_x_hole(rear, my, mz, M3_CLEAR_D, hx0, hx1)

    # 12. Cut Split Bulkhead Bolts (6x M4 clearance) & Cable Slots
    for bx, bz in SPLIT_BOLT_COORDS:
        rear = _drill_y_hole(rear, bx, bz, M4_CLEAR_D, y1 - SPLIT_BULKHEAD_T - 1.0, y1 + 1.0)

    # Center cable pass-through
    rear = rear.cut(
        _box_bounds(
            -CENTER_CABLE_W / 2.0,
            +CENTER_CABLE_W / 2.0,
            y1 - SPLIT_BULKHEAD_T - 1.0,
            y1 + 1.0,
            CENTER_CABLE_Z0,
            CENTER_CABLE_Z0 + CENTER_CABLE_H,
        )
    )

    # 13. Cut Rear Keep-Out Top Flange M4 Heat-Set Insert Grid
    top_m4_pts: list[tuple[float, float]] = []
    for ry in REAR_SIDE_M4_Y:
        top_m4_pts.append((-73.0, ry))
        top_m4_pts.append((+73.0, ry))
    for rx in REAR_BACK_M4_X:
        top_m4_pts.append((rx, -137.0))
    rear = _drill_z_holes(rear, top_m4_pts, M4_INSERT_D, CHASSIS_H, M4_INSERT_DEPTH)

    # Outer -X wall M4 heat-set insert holes for side discharge chute brackets
    for sy, sz in REAR_OUTER_WALL_M4:
        rear = _drill_x_hole(rear, sy, sz, M4_INSERT_D, -x_outer - 0.5, -x_outer + 8.0)

    return rear


def build_chassis_front() -> cq.Workplane:
    """Build the front/mid chassis half (front axle, tower flange, battery, wings, QR cam)."""
    x_outer = X_MOTOR_WALL_OUTER      # 80.0
    x_inner = X_MOTOR_WALL_INNER      # 75.0
    y0 = Y_SPLIT                      # -10.0
    y1 = Y_FRONT_END                  # +204.0

    # 1. Main Bottom Plate (Z = 0 .. 5)
    front = _box_bounds(-x_outer, +x_outer, y0, y1, 0.0, FLOOR_T)

    # 2. Longitudinal Side Walls
    # Left (-X) wall: full height Z = 5 .. 64 (cut low locally under control wing if needed)
    front = front.union(_box_bounds(-x_outer, -x_inner, y0, y1 - WALL_T, FLOOR_T, CHASSIS_H))
    # Right (+X) wall: step down to Z = 52 in WH-468 wing zone (Y = -6 .. +48)
    front = front.union(_box_bounds(+x_inner, +x_outer, y0, WING_Y0, FLOOR_T, CHASSIS_H))
    front = front.union(_box_bounds(+x_inner, +x_outer, WING_Y0, WING_Y1, FLOOR_T, RIGHT_WING_TOP_Z))
    front = front.union(_box_bounds(+x_inner, +x_outer, WING_Y1, y1 - WALL_T, FLOOR_T, CHASSIS_H))

    # Front Nose Wall (Y = +199 .. +204, Z = 5 .. 42)
    front = front.union(_box_bounds(-x_outer, +x_outer, y1 - WALL_T, y1, FLOOR_T, FRONT_NOSE_WALL_H))

    # 3. Split Bulkhead (Y = -10 .. -2) + Local Mortise Blocks & Bolt Bosses
    front = front.union(_box_bounds(-x_inner, +x_inner, y0, y0 + SPLIT_BULKHEAD_T, FLOOR_T, CHASSIS_H))
    for tx in TENON_X_OFFSETS:
        front = front.union(
            _box_bounds(
                tx - (TENON_W / 2.0 + 4.5),
                tx + (TENON_W / 2.0 + 4.5),
                y0,
                y0 + TENON_LEN + 4.0,
                TENON_Z0 - 4.0,
                TENON_Z0 + TENON_H + 4.0,
            )
        )
    # 12 mm thick local backing bosses for all 6 split bulkhead M4 inserts
    for bx, bz in SPLIT_BOLT_COORDS:
        boss = (
            cq.Workplane("XZ")
            .workplane(offset=-y0)
            .center(bx, bz)
            .circle(6.0)
            .extrude(-12.0)
        )
        front = front.union(boss)

    # 4. Front Axle Pillow Blocks (Y = +90.0, Z = 40.0, X = +-74 .. +-88) + 45-deg Support Gussets
    by0 = Y_FRONT_AXLE - FRONT_BLOCK_LEN_Y / 2.0   # +76.0
    by1 = Y_FRONT_AXLE + FRONT_BLOCK_LEN_Y / 2.0   # +104.0
    for sign in (-1.0, +1.0):
        # Main pillow block (X = +-74 .. +-88, Z = 19 .. 52)
        bx0, bx1 = (
            (sign * FRONT_BLOCK_OUTER_X, sign * FRONT_BLOCK_INNER_X)
            if sign < 0
            else (sign * FRONT_BLOCK_INNER_X, sign * FRONT_BLOCK_OUTER_X)
        )
        front = front.union(_box_bounds(bx0, bx1, by0, by1, 19.0, FRONT_BLOCK_TOP_Z))

        # 45-deg triangular under-support gusset from (X=+-74, Z=5) to (X=+-88, Z=19)
        gusset_pts = [
            (sign * FRONT_BLOCK_INNER_X, FLOOR_T),
            (sign * FRONT_BLOCK_OUTER_X, 19.0),
            (sign * FRONT_BLOCK_INNER_X, 19.0),
        ]
        front = front.union(_extrude_xz_profile(gusset_pts, by0, by1))

        # Coaxial 2 mm spacer boss (X = +-88 .. +-90, OD = 11.5 mm) touching 608ZZ inner race
        sp_start = sign * FRONT_BLOCK_OUTER_X
        sp_ext = sign * FRONT_SPACER_T
        spacer = (
            cq.Workplane("YZ")
            .workplane(offset=sp_start)
            .center(Y_FRONT_AXLE, Z_AXLE)
            .circle(FRONT_SPACER_D / 2.0)
            .extrude(sp_ext)
        )
        front = front.union(spacer)

    # 5. Mid-Section Left Control Wing (-X, E-Stop + Start + [Legacy v1 Toggle], Open Underside via 45-deg Gussets)
    # Top control plate (Z = 59 .. 64, X = -108 .. -55, Y = -6 .. +48)
    front = front.union(
        _box_bounds(
            LEFT_WING_X_MIN,
            LEFT_WING_X_MAX,
            WING_Y0,
            WING_Y1,
            LEFT_WING_TOP_Z - LEFT_WING_THICK,
            LEFT_WING_TOP_Z,
        )
    )
    # 3x 45-deg triangular gussets under outer overhang (Z = 31 .. 59) leaving nuts accessible
    left_gusset_pts = [
        (-x_outer, LEFT_WING_TOP_Z - LEFT_WING_THICK - (x_outer + abs(LEFT_WING_X_MIN) - 2.0 * x_outer)),
        (-x_outer, LEFT_WING_TOP_Z - LEFT_WING_THICK),
        (LEFT_WING_X_MIN, LEFT_WING_TOP_Z - LEFT_WING_THICK),
    ]
    # Exact 45-deg slope: horizontal overhang = 28 mm (-80 to -108) -> Z_base = 59 - 28 = 31 mm
    left_gusset_pts = [
        (-x_outer, 31.0),
        (-x_outer, LEFT_WING_TOP_Z - LEFT_WING_THICK),
        (LEFT_WING_X_MIN, LEFT_WING_TOP_Z - LEFT_WING_THICK),
    ]
    for gy0, gy1 in ((WING_Y0, WING_Y0 + 5.0), (14.0, 18.0), (WING_Y1 - 5.0, WING_Y1)):
        front = front.union(_extrude_xz_profile(left_gusset_pts, gy0, gy1))
    # Clear side wall locally under wing top (Z = 42 .. 59, Y = 0 .. 44) so switch wiring/nuts fit cleanly
    front = front.cut(_box_bounds(-x_outer - 0.5, -x_inner + 0.5, 0.0, 44.0, 42.0, LEFT_WING_TOP_Z - LEFT_WING_THICK))

    # 6. Mid-Section Right Power Wing (+X, WH-468 5V 5A, 45-deg Self-Supporting Ramp)
    # Horizontal overhang = 25 mm (+80 to +105) -> 45-deg ramp from Z = 27 to Z = 52
    right_ramp_pts = [
        (+x_inner, RIGHT_WING_TOP_Z - RIGHT_WING_THICK),
        (+x_outer, 27.0),
        (+RIGHT_WING_X_MAX, RIGHT_WING_TOP_Z),
        (+RIGHT_WING_X_MIN, RIGHT_WING_TOP_Z),
        (+RIGHT_WING_X_MIN, RIGHT_WING_TOP_Z - RIGHT_WING_THICK),
    ]
    front = front.union(_extrude_xz_profile(right_ramp_pts, WING_Y0, WING_Y1))

    # 7. Tower Mounting Flange (Reinforced 10 mm Pad + 8x M4 Grid + Center Wire Bore)
    tx0 = TOWER_PAD_X - TOWER_PAD_W / 2.0
    tx1 = TOWER_PAD_X + TOWER_PAD_W / 2.0
    ty0 = TOWER_PAD_Y - TOWER_PAD_L / 2.0
    ty1 = TOWER_PAD_Y + TOWER_PAD_L / 2.0
    front = front.union(_box_bounds(tx0, tx1, ty0, ty1, FLOOR_T, TOWER_PAD_H))

    # 8. Primary Steel Counterweight Bay (Outer -X Side: X = -73 .. -28, Y = +8 .. +72)
    front = front.union(_box_bounds(-30.0, -26.0, 8.0, 74.0, FLOOR_T, 16.0))
    front = front.union(_box_bounds(-74.0, -26.0, 8.0, 12.0, FLOOR_T, 16.0))
    front = front.union(_box_bounds(-74.0, -26.0, 70.0, 74.0, FLOOR_T, 16.0))
    cw_clamp_pts = [(-51.0, 24.0), (-51.0, 58.0)]
    for cx, cy in cw_clamp_pts:
        front = front.union(_box_bounds(cx - 5.0, cx + 5.0, cy - 5.0, cy + 5.0, FLOOR_T, 10.0))
    front = _drill_z_holes(front, cw_clamp_pts, M4_INSERT_D, 10.0, M4_INSERT_DEPTH)

    # 9. MPU6050 GY-521 Dedicated Flat Pad (Near Center, +X Side)
    mx, my = MPU_POS
    front = front.union(
        _box_bounds(
            mx - MPU_PAD_W / 2.0,
            mx + MPU_PAD_W / 2.0,
            my - MPU_PAD_L / 2.0,
            my + MPU_PAD_L / 2.0,
            FLOOR_T,
            MPU_PAD_H,
        )
    )
    front = _drill_z_holes(
        front,
        [(mx, my - MPU_HOLE_PITCH_Y / 2.0), (mx, my + MPU_HOLE_PITCH_Y / 2.0)],
        M3_INSERT_D,
        MPU_PAD_H,
        M3_INSERT_DEPTH,
    )

    # 10. Pack Pin 4S 21700 Bay (Low Retaining Walls + Floor Strap Slots)
    front = front.union(_box_bounds(BATTERY_BAY_X0 - 3.0, BATTERY_BAY_X1 + 3.0, BATTERY_BAY_Y0 - 3.0, BATTERY_BAY_Y0, FLOOR_T, 16.0))
    front = front.union(_box_bounds(BATTERY_BAY_X0 - 3.0, BATTERY_BAY_X1 + 3.0, BATTERY_BAY_Y1, BATTERY_BAY_Y1 + 3.0, FLOOR_T, 16.0))
    front = front.union(_box_bounds(BATTERY_BAY_X0 - 3.0, BATTERY_BAY_X0, BATTERY_BAY_Y0, BATTERY_BAY_Y1, FLOOR_T, 16.0))
    front = front.union(_box_bounds(BATTERY_BAY_X1, BATTERY_BAY_X1 + 3.0, BATTERY_BAY_Y0, BATTERY_BAY_Y1, FLOOR_T, 16.0))

    # 11. XL4016E1 8A Standoffs (4x M3 heat-set)
    xl_cx, xl_cy = XL4016_CENTER
    xl_pts: list[tuple[float, float]] = []
    for dx in (-XL4016_MOUNT_DX / 2.0, +XL4016_MOUNT_DX / 2.0):
        for dy in (-XL4016_MOUNT_DY / 2.0, +XL4016_MOUNT_DY / 2.0):
            hx, hy = xl_cx + dx, xl_cy + dy
            front = front.union(_box_bounds(hx - 4.5, hx + 4.5, hy - 4.5, hy + 4.5, FLOOR_T, 9.0))
            xl_pts.append((hx, hy))
    front = _drill_z_holes(front, xl_pts, M3_INSERT_D, 9.0, M3_INSERT_DEPTH)

    # 12. 4x Upper Electronics Bridge Support Pillars (Z = 5 .. 42 mm)
    for px, py in PILLAR_COORDS:
        front = front.union(
            _box_bounds(
                px - PILLAR_SIZE / 2.0,
                px + PILLAR_SIZE / 2.0,
                py - PILLAR_SIZE / 2.0,
                py + PILLAR_SIZE / 2.0,
                FLOOR_T,
                BRIDGE_Z_BOTTOM,
            )
        )
    front = _drill_z_holes(front, PILLAR_COORDS, M3_INSERT_D, BRIDGE_Z_BOTTOM, M3_INSERT_DEPTH)

    # 13. Front Nose: OV5647 QR Camera Bosses + 20-LED 5V 25-deg Cradle
    ov_x, ov_y = OV5647_CENTER
    ov_holes: list[tuple[float, float]] = []
    for dx in (-OV5647_PITCH_X / 2.0, +OV5647_PITCH_X / 2.0):
        for dy in (-OV5647_PITCH_Y / 2.0, +OV5647_PITCH_Y / 2.0):
            bx, by = ov_x + dx, ov_y + dy
            boss = (
                cq.Workplane("XY")
                .workplane(offset=FLOOR_T)
                .center(bx, by)
                .circle(2.8)
                .extrude(OV5647_BOSS_Z - FLOOR_T)
            )
            front = front.union(boss)
            ov_holes.append((bx, by))
    front = _drill_z_holes(front, ov_holes, M2_PILOT_D, OV5647_BOSS_Z, 8.0)

    # 20-LED 5V tilted cradle rails (Y = +158 .. +196, X = -68 .. -26, sloping up toward -X)
    rad = math.radians(LED20_TILT_DEG)
    rail_span_x = 38.0
    dz = rail_span_x * math.tan(rad)
    led_rail_pts = [
        (-28.0, FLOOR_T),
        (-28.0 - rail_span_x, FLOOR_T + dz),
        (-28.0 - rail_span_x, FLOOR_T + dz + 4.0),
        (-28.0, FLOOR_T + 4.0),
    ]
    for ry0, ry1 in ((156.0, 161.0), (192.0, 197.0)):
        front = front.union(_extrude_xz_profile(led_rail_pts, ry0, ry1))

    # 14. Outer Corner Fillets on Main Front Nose & Wings
    front = _fillet_vertical_corners(
        front,
        [(-x_outer, y1), (+x_outer, y1)],
        FILLET_OUTER_R,
    )
    front = _fillet_vertical_corners(
        front,
        [
            (LEFT_WING_X_MIN, WING_Y0),
            (LEFT_WING_X_MIN, WING_Y1),
            (RIGHT_WING_X_MAX, WING_Y0),
            (RIGHT_WING_X_MAX, WING_Y1),
        ],
        FILLET_OUTER_R,
        z_min=20.0,
        z_max=CHASSIS_H + 1.0,
    )

    # 15. Cut All Holes, Pockets, Windows, and Tunnels
    # Female Mortise Pockets (2x) in Split Bulkhead
    for tx in TENON_X_OFFSETS:
        front = front.cut(
            _box_bounds(
                tx - (TENON_W / 2.0 + MORTISE_CLEAR),
                tx + (TENON_W / 2.0 + MORTISE_CLEAR),
                y0 - 0.5,
                y0 + TENON_LEN + 0.5,
                TENON_Z0 - MORTISE_CLEAR,
                TENON_Z0 + TENON_H + MORTISE_CLEAR,
            )
        )
    # 6x Split Bulkhead M4 Heat-Set Insert Holes
    for bx, bz in SPLIT_BOLT_COORDS:
        front = _drill_y_hole(front, bx, bz, M4_INSERT_D, y0 - 0.5, y0 + M4_INSERT_DEPTH)

    # Matching Center Cable Tunnel & Left Bin Cable Chase
    front = front.cut(
        _box_bounds(
            -CENTER_CABLE_W / 2.0,
            +CENTER_CABLE_W / 2.0,
            y0 - 0.5,
            y0 + SPLIT_BULKHEAD_T + 1.0,
            CENTER_CABLE_Z0,
            CENTER_CABLE_Z0 + CENTER_CABLE_H,
        )
    )

    # Front Axle Through-Bores (8.2 mm coaxial)
    for sign in (-1.0, +1.0):
        ax0 = sign * (FRONT_BLOCK_OUTER_X + FRONT_SPACER_T) - 0.5 if sign < 0 else sign * FRONT_BLOCK_INNER_X - 0.5
        ax1 = sign * FRONT_BLOCK_INNER_X + 0.5 if sign < 0 else sign * (FRONT_BLOCK_OUTER_X + FRONT_SPACER_T) + 0.5
        front = _drill_x_hole(front, Y_FRONT_AXLE, Z_AXLE, FRONT_AXLE_HOLE_D, ax0, ax1)

    # Left Control Wing Switch Cutouts (E-Stop 22.2 mm, Start 16.2 mm, Legacy v1 Toggle 6.2 mm - đã bỏ ở bản v2)
    front = _drill_z_holes(front, [ESTOP_POS], ESTOP_HOLE_D, LEFT_WING_TOP_Z, LEFT_WING_THICK + 1.0)
    front = _drill_z_holes(front, [START_BTN_POS], START_BTN_HOLE_D, LEFT_WING_TOP_Z, LEFT_WING_THICK + 1.0)
    front = _drill_z_holes(front, [TOGGLE_POS], TOGGLE_HOLE_D, LEFT_WING_TOP_Z, LEFT_WING_THICK + 1.0)

    # Right Power Wing WH-468 4x M3 Heat-Set Inserts
    wh_cx, wh_cy = WH468_CENTER
    wh_pts = [
        (wh_cx + dx, wh_cy + dy)
        for dx in (-WH468_MOUNT_DX / 2.0, +WH468_MOUNT_DX / 2.0)
        for dy in (-WH468_MOUNT_DY / 2.0, +WH468_MOUNT_DY / 2.0)
    ]
    front = _drill_z_holes(front, wh_pts, M3_INSERT_D, RIGHT_WING_TOP_Z, M3_INSERT_DEPTH)

    # Tower Mounting Flange 8x M4 Heat-Set Inserts + Center 26 mm Wire Bore
    tower_m4_pts = [
        (TOWER_PAD_X + dx, TOWER_PAD_Y + dy)
        for dx in TOWER_M4_OFFSETS
        for dy in TOWER_M4_OFFSETS
        if not (dx == 0.0 and dy == 0.0)
    ]
    front = _drill_z_holes(front, tower_m4_pts, M4_INSERT_D, TOWER_PAD_H, M4_INSERT_DEPTH)
    front = _drill_z_holes(front, [(TOWER_PAD_X, TOWER_PAD_Y)], TOWER_WIRE_BORE_D, TOWER_PAD_H, TOWER_PAD_H + 1.0)

    # Battery Velcro Strap Slots in Floor
    for sy in (96.0, 136.0):
        front = front.cut(_box_bounds(-58.0, -54.0, sy - 11.0, sy + 11.0, -0.5, FLOOR_T + 0.5))
        front = front.cut(_box_bounds(+18.0, +22.0, sy - 11.0, sy + 11.0, -0.5, FLOOR_T + 0.5))

    # Front Nose Optical Cutouts (OV5647 Lens Aperture + 20-LED Light Window)
    front = _drill_z_holes(front, [OV5647_CENTER], OV5647_APERTURE_D, FLOOR_T, FLOOR_T + 1.0)
    lx, ly = LED20_CENTER
    front = front.cut(
        _box_bounds(
            lx - LED20_CUT_W / 2.0,
            lx + LED20_CUT_W / 2.0,
            ly - LED20_CUT_L / 2.0,
            ly + LED20_CUT_L / 2.0,
            -0.5,
            FLOOR_T + 0.5,
        )
    )

    return front


def build_chassis_elec_bridge() -> cq.Workplane:
    """Build the upper electronics deck (RPi 4B + ESP32-S3 N8R2) at assembled Z."""
    # Narrowed to +-73.7 mm to clear +-74.0 mm front pillow blocks & +-75.0 mm side walls
    x0, x1 = -73.7, +73.7
    y0, y1 = +69.0, +160.0
    z0, z1 = BRIDGE_Z_BOTTOM, BRIDGE_Z_BOTTOM + BRIDGE_THICK

    bridge = _box_bounds(x0, x1, y0, y1, z0, z1).edges("|Z").fillet(3.0)

    # 4x M3 Clearance Holes Matching Front Pillars
    bridge = _drill_z_holes(bridge, PILLAR_COORDS, M3_CLEAR_D, z1, BRIDGE_THICK + 1.0)

    # RPi 4B Aluminum Dual-Fan Case (Left-Center: 58 x 49 mm Pattern)
    rpi_cx, rpi_cy = -22.0, 114.0
    rpi_holes = [
        (rpi_cx + dx, rpi_cy + dy)
        for dx in (-29.0, +29.0)
        for dy in (-24.5, +24.5)
    ]
    bridge = _drill_z_holes(bridge, rpi_holes, M3_RPI_D, z1, BRIDGE_THICK + 1.0)

    # Cooling ventilation slots under RPi 4B
    for vx in (-38.0, -22.0, -6.0):
        bridge = bridge.cut(_box_bounds(vx - 3.5, vx + 3.5, 96.0, 132.0, z0 - 0.5, z1 + 0.5))

    # Front CSI Ribbon Pass-Through Slot (22 x 5 mm directly above OV5647)
    bridge = bridge.cut(_box_bounds(-11.0, +11.0, 148.5, 153.5, z0 - 0.5, z1 + 0.5))

    # ESP32-S3-DevKitC Zip-Tie Slots (Right Side, X = +28 .. +58, Y = +94 .. +158)
    for zy in (106.0, 146.0):
        bridge = bridge.cut(_box_bounds(+27.0, +30.0, zy - 6.0, zy + 6.0, z0 - 0.5, z1 + 0.5))
        bridge = bridge.cut(_box_bounds(+56.0, +59.0, zy - 6.0, zy + 6.0, z0 - 0.5, z1 + 0.5))

    return bridge


# ==============================================================================
# 4. VALIDATION, EXPORT & REPORTING
# ==============================================================================

def _bbox_summary(shape: cq.Workplane) -> tuple[float, float, float, float, float, float]:
    bb = shape.val().BoundingBox()
    return (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax)


def main() -> None:
    STEP_DIR.mkdir(parents=True, exist_ok=True)
    STL_DIR.mkdir(parents=True, exist_ok=True)

    chassis_front = build_chassis_front()
    chassis_rear = build_chassis_rear()
    chassis_elec_bridge_asm = build_chassis_elec_bridge()
    chassis_elec_bridge_print = chassis_elec_bridge_asm.translate((0.0, 0.0, -BRIDGE_Z_BOTTOM))

    parts = {
        "chassis_front": chassis_front,
        "chassis_rear": chassis_rear,
        "chassis_elec_bridge": chassis_elec_bridge_print,
    }

    for name, wp in parts.items():
        solid = wp.val()
        if not solid.isValid():
            raise RuntimeError(f"Invalid geometry detected in {name}")
        step_path = STEP_DIR / f"{name}.step"
        stl_path = STL_DIR / f"{name}.stl"
        cq.exporters.export(wp, str(step_path))
        cq.exporters.export(
            wp,
            str(stl_path),
            tolerance=STL_TOLERANCE,
            angularTolerance=STL_ANGULAR_TOLERANCE,
        )

    # Full Assembled STEP (Assembly with named sub-parts) + Assembled STL
    assy = cq.Assembly(name="RobotHarvester_Chassis")
    assy.add(chassis_front, name="chassis_front", color=cq.Color(0.20, 0.45, 0.75, 1.0))
    assy.add(chassis_rear, name="chassis_rear", color=cq.Color(0.25, 0.55, 0.45, 1.0))
    assy.add(chassis_elec_bridge_asm, name="chassis_elec_bridge", color=cq.Color(0.85, 0.55, 0.20, 1.0))
    assy_step_path = STEP_DIR / "chassis.step"
    assy.save(str(assy_step_path))

    full_compound = chassis_front.union(chassis_rear).union(chassis_elec_bridge_asm)
    assy_stl_path = STL_DIR / "chassis.stl"
    cq.exporters.export(
        full_compound,
        str(assy_stl_path),
        tolerance=STL_TOLERANCE,
        angularTolerance=STL_ANGULAR_TOLERANCE,
    )

    print("=== EXPORTED FILES & SIZE CHECK (> 0 KB) ===")
    all_names = ["chassis", "chassis_front", "chassis_rear", "chassis_elec_bridge"]
    for name in all_names:
        for ext, folder in (("step", STEP_DIR), ("stl", STL_DIR)):
            p = folder / f"{name}.{ext}"
            if not p.exists():
                raise FileNotFoundError(f"Missing exported file: {p}")
            size_kb = p.stat().st_size / 1024.0
            if size_kb <= 0.0:
                raise RuntimeError(f"Empty exported file: {p}")
            print(f"  {p.relative_to(ROOT_DIR).as_posix():<38} : {size_kb:8.1f} KB")

    print("\n=== BOUNDING BOXES (MM) ===")
    report_shapes = {
        "chassis (assembled)": full_compound,
        "chassis_front (print Z=0)": chassis_front,
        "chassis_rear (print Z=0)": chassis_rear,
        "chassis_elec_bridge (print Z=0)": chassis_elec_bridge_print,
    }
    for label, shp in report_shapes.items():
        xmin, xmax, ymin, ymax, zmin, zmax = _bbox_summary(shp)
        dx, dy, dz = xmax - xmin, ymax - ymin, zmax - zmin
        print(
            f"  {label:<32} -> BoundingBox: {dx:6.2f} x {dy:6.2f} x {dz:6.2f} mm "
            f"(X:[{xmin:.2f},{xmax:.2f}], Y:[{ymin:.2f},{ymax:.2f}], Z:[{zmin:.2f},{zmax:.2f}])"
        )

    print("\n=== INVENTOR .IAM WHEEL & RAIL REFERENCE COORDINATES (MM) ===")
    print(f"  Z_RAIL_TOP (plane of rail upper surface) = {Z_RAIL_TOP:.2f} mm (Belly drop = {BELLY_DROP_BELOW_RAIL:.2f} mm)")
    print(f"  F_OUT (flange outer-to-outer)            = {F_OUT:.2f} mm (Left -94.00 / Right +94.00)")
    print(f"  L_WB  (wheelbase)                        = {L_WB:.2f} mm")
    print(f"  Front-Left  Wheel (FrontWheel.ipt) : X_inner = -{X_WHEEL_INNER:.2f}, X_flange_out = -{X_FLANGE_OUTER:.2f}, Y = {Y_FRONT_AXLE:+.2f}, Z = {Z_AXLE:.2f}")
    print(f"  Front-Right Wheel (FrontWheel.ipt) : X_inner = +{X_WHEEL_INNER:.2f}, X_flange_out = +{X_FLANGE_OUTER:.2f}, Y = {Y_FRONT_AXLE:+.2f}, Z = {Z_AXLE:.2f}")
    print(f"  Rear-Left   Wheel (BackWheel.ipt)  : X_inner = -{X_WHEEL_INNER:.2f}, X_flange_out = -{X_FLANGE_OUTER:.2f}, Y = {Y_REAR_AXLE:+.2f}, Z = {Z_AXLE:.2f}")
    print(f"  Rear-Right  Wheel (BackWheel.ipt)  : X_inner = +{X_WHEEL_INNER:.2f}, X_flange_out = +{X_FLANGE_OUTER:.2f}, Y = {Y_REAR_AXLE:+.2f}, Z = {Z_AXLE:.2f}")
    print(f"  JGB37-520 Gearbox Center (L / R)   : X_wall_in = +-{X_MOTOR_WALL_INNER:.2f}, Y = {Y_REAR_AXLE:+.2f}, Z_center = {Z_JGB_CENTER:.2f} (Shaft offset +{JGB_SHAFT_OFFSET:.2f} -> Z={Z_AXLE:.2f})")


if __name__ == "__main__":
    main()
