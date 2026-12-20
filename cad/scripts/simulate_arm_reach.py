"""
3D Inverse Kinematics & Reach Simulation Demo Video for Robot Harvester Arm.

Arm configuration (user-locked):
- L1 = 250.0 mm (Shoulder -> Elbow)
- L2 = 280.0 mm (Elbow -> Wrist)
- L_GRIP = 90.0 mm (Wrist -> Center of Ø80 mm fruit in C-gripper)
- H_TOWER = 400.0 mm (Exposed tower above chassis Z=64 deck -> Z_shoulder = 570.0 mm)

Outputs:
- cad/temp/Sa_Ban_Sample.stl (exported from Sa_Ban_Sample.ipt via Inventor COM)
- cad/demo/arm_reach_demo.mp4 (1280x720 @ 30fps, 30.0s, 4 scenes)
- cad/demo/preview_scene{1..4}_*.png
- Detailed terminal reachability report table
"""

from __future__ import annotations

import math
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import trimesh
import vtk
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial import ConvexHull
from vtkmodules.util import numpy_support

SCRIPT_DIR = Path(__file__).resolve().parent
ROOT_DIR = SCRIPT_DIR.parents[1]
sys.path.insert(0, str(SCRIPT_DIR))

import chassis as ch  # noqa: E402
import assembly_showcase as ash  # noqa: E402

# ==============================================================================
# 1. PARAMETRIC CONFIGURATION (ALL DIMENSIONS IN MM, ANGLES IN DEGREES)
# ==============================================================================

# --- Arm & Tower Kinematics ---
L1 = 250.0                      # Shoulder -> Elbow (mm)
L2 = 280.0                      # Elbow -> Wrist (mm)
L_GRIP = 90.0                   # Wrist -> Fruit center inside C-gripper (mm)
H_TOWER_ABOVE_DECK = 400.0      # Tower column exposed above chassis Z=64 deck
H_TURNTABLE_TO_SHOULDER = 56.0  # 51106 bearing + 60T pulley + NEMA17 shoulder clevis

# --- Mechanical Soft Limits (EEZYbotARM MK2 Double Parallelogram) ---
THETA_BASE_LIM = (-120.0, +120.0)       # 0° toward tree (-X_world); -94° toward rear Dummy Box
THETA_SHOULDER_LIM = (10.0, 148.0)      # Upward from horizontal radial axis +r
THETA_FOREARM_ABS_LIM = (-75.0, +60.0)  # Absolute forearm angle from horizontal +r
ELBOW_INTERIOR_LIM = (35.0, 165.0)      # Interior angle between L1 & L2
SINGULARITY_RATIO_WARN = 0.95           # Warn if d_wrist > 0.95 * (L1 + L2)

# --- Arena & Robot Placement (Aligned World: +Z Up, Y along straight rails) ---
# Robot sits on right straight track (X=+630), facing -Y (clockwise -> rotated 180° around Z)
X_ROBOT = +630.0
Y_ROBOT = +42.0                 # Tower pad (Y_local=+42 rotated 180°) aligns at Y_world = 0.0
ROBOT_YAW_DEG = 180.0           # +X_local points -X_world (inward to tree at X=0)

# --- Target Tree & Fruits (Ø600 mm cone, H = 900 mm / 1200 mm, Ø80 mm fruits) ---
TREE_CENTER_XY = (0.0, 0.0)
TREE_BASE_R = 300.0
TREE_H_LOW = 900.0
TREE_H_HIGH = 1200.0
FRUIT_D = 80.0
LIFT_Z_MM = 25.0                # Mandatory +2.5 cm vertical lift to unhook fruit

# --- Video Output Settings ---
TEMP_DIR = ROOT_DIR / "cad" / "temp"
DEMO_DIR = ROOT_DIR / "cad" / "demo"
ASM_STL_DIR = ROOT_DIR / "cad" / "stl" / "asm_parts"
VIDEO_PATH = DEMO_DIR / "arm_reach_demo.mp4"

WIDTH = 1280
HEIGHT = 720
FPS = 30
TOTAL_FRAMES = 900              # 30.0 seconds @ 30fps

FONT_BOLD = r"C:\Windows\Fonts\segoeuib.ttf"
FONT_REG = r"C:\Windows\Fonts\segoeui.ttf"


# ==============================================================================
# 2. SA_BAN_SAMPLE EXPORT & COMPONENT ALIGNMENT
# ==============================================================================

def export_sa_ban_from_ipt(ipt_path: Path, stl_path: Path) -> bool:
    """Export Sa_Ban_Sample.ipt to STL via Autodesk Inventor COM API."""
    try:
        import win32com.client
    except ImportError:
        print("[WARN] Thư viện pywin32 chưa được cài đặt.")
        return False

    started_new = False
    app = None
    try:
        try:
            app = win32com.client.GetActiveObject("Inventor.Application")
            print("[COM] Đã kết nối tới Autodesk Inventor đang mở.")
        except Exception:
            print("[COM] Đang khởi chạy Autodesk Inventor (ẩn) để xuất STL...")
            app = win32com.client.Dispatch("Inventor.Application")
            app.Visible = False
            app.SilentOperation = True
            started_new = True

        doc = app.Documents.Open(str(ipt_path), False)
        try:
            stl_addin = app.ApplicationAddIns.ItemById("{533E9A98-FC3B-11D4-8E7E-0010B541CD80}")
            if not stl_addin.Activated:
                stl_addin.Activate()
            ctx = app.TransientObjects.CreateTranslationContext()
            ctx.Type = 13059  # kFileBrowseIOMechanism
            opts = app.TransientObjects.CreateNameValueMap()
            if stl_addin.HasSaveCopyAsOptions(doc, ctx, opts):
                for key, val in (("ExportUnits", 5), ("Resolution", 1)):
                    try:
                        opts.SetValue(key, val)
                    except Exception:
                        try:
                            opts.Add(key, val)
                        except Exception:
                            pass
            data_med = app.TransientObjects.CreateDataMedium()
            data_med.FileName = str(stl_path)
            stl_addin.SaveCopyAs(doc, ctx, opts, data_med)
            return stl_path.exists() and stl_path.stat().st_size > 1024
        finally:
            doc.Close(True)
    except Exception as exc:
        print(f"[WARN] Xuất Inventor COM thất bại: {exc}")
        print(
            "-> Hướng dẫn xuất 1 lần trên Inventor: File -> Export -> CAD Format -> .stl "
            f"(Options: Millimeter, High) -> lưu tại: {stl_path}"
        )
        return False
    finally:
        if started_new and app is not None:
            try:
                app.Quit()
            except Exception:
                pass


def _build_fallback_sa_ban() -> dict[str, trimesh.Trimesh]:
    """Programmatic O-rail + trees + basket fallback if Inventor STL is absent."""
    # Simple O-rail fallback matching 3980 x 1580 x 60 mm
    pts_outer = trimesh.creation.box((1580.0, 2400.0, 60.0))
    pts_outer.apply_translation((0.0, 0.0, 30.0))
    tree_c = trimesh.creation.cone(radius=300.0, height=1200.0, sections=36)
    tree_a = trimesh.creation.cone(radius=300.0, height=900.0, sections=28)
    tree_a.apply_translation((0.0, -735.0, 0.0))
    tree_b = trimesh.creation.cone(radius=300.0, height=900.0, sections=28)
    tree_b.apply_translation((0.0, +735.0, 0.0))
    basket = trimesh.creation.box((400.0, 600.0, 400.0))
    basket.apply_translation((1290.0, 0.0, 200.0))
    return {
        "rail": pts_outer,
        "tree_center": tree_c,
        "tree_side_a": tree_a,
        "tree_side_b": tree_b,
        "basket": basket,
    }


def load_and_align_sa_ban() -> tuple[dict[str, trimesh.Trimesh], float]:
    """Locate Sa_Ban_Sample (.stl/.ipt), export if needed, align to +Z up & Y along rails."""
    TEMP_DIR.mkdir(parents=True, exist_ok=True)
    stl_path = TEMP_DIR / "Sa_Ban_Sample.stl"
    inventor_ipt_path = ROOT_DIR / "Inventor" / "Sa_Ban_Sample.ipt"
    ipt_path = inventor_ipt_path if inventor_ipt_path.exists() else (ROOT_DIR / "Sa_Ban_Sample.ipt")
    root_stl = ROOT_DIR / "Sa_Ban_Sample.stl"

    if root_stl.exists():
        stl_path = root_stl
    elif not (stl_path.exists() and stl_path.stat().st_size > 1024):
        if ipt_path.exists():
            ok = export_sa_ban_from_ipt(ipt_path, stl_path)
            if not ok:
                print("[INFO] Dùng mô hình sa bàn dự phòng chuẩn kích thước 3980×1580 mm.")
                return _build_fallback_sa_ban(), 60.0
        else:
            print("[WARN] Không tìm thấy Sa_Ban_Sample.ipt/.stl, dùng mô hình dự phòng.")
            return _build_fallback_sa_ban(), 60.0

    mesh = trimesh.load(str(stl_path), force="mesh")
    max_ext = float(np.max(mesh.extents))
    if 200.0 <= max_ext <= 500.0:
        mesh.apply_scale(10.0)
    elif 2.0 <= max_ext <= 5.0:
        mesh.apply_scale(1000.0)
    elif 120.0 <= max_ext <= 180.0:
        mesh.apply_scale(25.4)

    # Inventor Sa_Ban_Sample.ipt has Y_inv = Vertical UP (0..1200), Z_inv = along rails (-1990..+1990)
    # Check if Y_inv is vertical (tree height ~1200 mm and X/Z span 1580/3980 mm)
    ext = mesh.extents
    if ext[2] > 3000.0 and ext[1] < 1600.0:
        # Rotate +90° around X: (x, y, z) -> (x, -z, y) so Y_inv becomes +Z_world
        rot_x = trimesh.transformations.rotation_matrix(math.radians(90.0), [1.0, 0.0, 0.0])
        mesh.apply_transform(rot_x)

    # Shift floor (z_min) to Z = 0.0
    z_min = float(mesh.bounds[0][2])
    mesh.apply_translation((0.0, 0.0, -z_min))

    # Split into components (rail, 3 trees, outer basket)
    comps = mesh.split(only_watertight=False)
    parts: dict[str, trimesh.Trimesh] = {}
    side_trees: list[trimesh.Trimesh] = []
    z_rail_top = 60.0

    for comp in comps:
        cext = comp.extents
        ccen = comp.centroid
        if cext[1] > 3000.0:  # O-rail loop (~1580 x 3980 x 60 mm)
            parts["rail"] = comp
            z_rail_top = float(comp.bounds[1][2])
        elif abs(ccen[0]) > 900.0:  # Receiving basket outside outer rail
            parts["basket"] = comp
        elif abs(ccen[1]) < 150.0 and cext[2] > 1000.0:  # Center H=1200 tree
            parts["tree_center"] = comp
        else:
            side_trees.append(comp)

    for idx, st in enumerate(side_trees):
        parts[f"tree_side_{idx}"] = st

    # Save aligned rail STL for reference
    aligned_path = TEMP_DIR / "Sa_Ban_Sample_aligned.stl"
    mesh.export(str(aligned_path))
    print(
        f"[SA BAN] Loaded {stl_path.name} -> {len(comps)} cụm | "
        f"BoundingBox: {mesh.extents[0]:.1f} × {mesh.extents[1]:.1f} × {mesh.extents[2]:.1f} mm | "
        f"Z_rail_top = {z_rail_top:.1f} mm"
    )
    return parts, z_rail_top


# ==============================================================================
# 3. INVERSE & FORWARD KINEMATICS + SOFT LIMIT VERIFICATION
# ==============================================================================

@dataclass
class IKResult:
    target_xyz: tuple[float, float, float]
    theta_base: float
    theta_shoulder: float
    theta_forearm_abs: float
    theta_elbow_rel: float
    elbow_interior: float
    r_tip: float
    r_wrist: float
    z_wrist: float
    d_wrist: float
    reach_pct: float
    status: str
    note: str
    reachable: bool


def solve_ik(
    target_xyz: tuple[float, float, float],
    z_shoulder: float,
    x_base: float,
    y_base: float,
) -> IKResult:
    """Analytical elbow-up IK for 3-DoF + parallel horizontal C-gripper."""
    tx, ty, tz = target_xyz
    dx = tx - x_base
    dy = ty - y_base
    # theta_base = 0° points toward -X_world (inward to tree); -90° points toward +Y_world (rear bin)
    theta_base = math.degrees(math.atan2(-dy, -dx))

    r_tip = math.hypot(dx, dy)
    r_wrist = r_tip - L_GRIP
    z_wrist = tz - z_shoulder
    d_wrist = math.hypot(r_wrist, z_wrist)
    d_max = L1 + L2
    d_min = abs(L1 - L2)
    reach_pct = 100.0 * d_wrist / d_max

    if d_wrist > d_max:
        shortfall = d_wrist - d_max
        # Clamp angles along target ray for visual demonstration of max reach attempt
        phi = math.atan2(z_wrist, r_wrist)
        th_sh = math.degrees(phi)
        th_fa = th_sh
        return IKResult(
            target_xyz=target_xyz,
            theta_base=theta_base,
            theta_shoulder=th_sh,
            theta_forearm_abs=th_fa,
            theta_elbow_rel=0.0,
            elbow_interior=180.0,
            r_tip=r_tip,
            r_wrist=r_wrist,
            z_wrist=z_wrist,
            d_wrist=d_wrist,
            reach_pct=reach_pct,
            status="HỤT TẦM VỚI",
            note=f"Thiếu {shortfall:.1f} mm (d_w={d_wrist:.1f} > {d_max:.0f})",
            reachable=False,
        )

    if d_wrist < d_min + 1e-6:
        return IKResult(
            target_xyz=target_xyz,
            theta_base=theta_base,
            theta_shoulder=140.0,
            theta_forearm_abs=0.0,
            theta_elbow_rel=-140.0,
            elbow_interior=40.0,
            r_tip=r_tip,
            r_wrist=r_wrist,
            z_wrist=z_wrist,
            d_wrist=d_wrist,
            reach_pct=reach_pct,
            status="HỤT TẦM VỚI",
            note=f"Quá gần tâm vai (d_w={d_wrist:.1f} < {d_min:.0f})",
            reachable=False,
        )

    phi = math.atan2(z_wrist, r_wrist)
    cos_psi = max(-1.0, min(1.0, (L1 * L1 + d_wrist * d_wrist - L2 * L2) / (2.0 * L1 * d_wrist)))
    th_sh = math.degrees(phi + math.acos(cos_psi))

    r_e = L1 * math.cos(math.radians(th_sh))
    z_e = L1 * math.sin(math.radians(th_sh))
    th_fa = math.degrees(math.atan2(z_wrist - z_e, r_wrist - r_e))
    th_el_rel = th_fa - th_sh
    el_inter = 180.0 + th_el_rel

    violations: list[str] = []
    if not (THETA_BASE_LIM[0] <= theta_base <= THETA_BASE_LIM[1]):
        violations.append(f"Base={theta_base:.1f}°")
    if not (THETA_SHOULDER_LIM[0] <= th_sh <= THETA_SHOULDER_LIM[1]):
        violations.append(f"Vai={th_sh:.1f}°")
    if not (THETA_FOREARM_ABS_LIM[0] <= th_fa <= THETA_FOREARM_ABS_LIM[1]):
        violations.append(f"Cẳng={th_fa:.1f}°")
    if not (ELBOW_INTERIOR_LIM[0] <= el_inter <= ELBOW_INTERIOR_LIM[1]):
        violations.append(f"Góc trong={el_inter:.1f}°")

    if violations:
        return IKResult(
            target_xyz=target_xyz,
            theta_base=theta_base,
            theta_shoulder=th_sh,
            theta_forearm_abs=th_fa,
            theta_elbow_rel=th_el_rel,
            elbow_interior=el_inter,
            r_tip=r_tip,
            r_wrist=r_wrist,
            z_wrist=z_wrist,
            d_wrist=d_wrist,
            reach_pct=reach_pct,
            status="VƯỢT GIỚI HẠN KHỚP",
            note="Soft Limit: " + ", ".join(violations),
            reachable=False,
        )

    if d_wrist > SINGULARITY_RATIO_WARN * d_max:
        status = "ĐẠT (SÁT BIÊN)"
        note = f"Gần duỗi thẳng ({reach_pct:.1f}% R_max)"
    else:
        status = "ĐẠT TẦM VỚI"
        note = f"An toàn ({reach_pct:.1f}% R_max)"

    return IKResult(
        target_xyz=target_xyz,
        theta_base=theta_base,
        theta_shoulder=th_sh,
        theta_forearm_abs=th_fa,
        theta_elbow_rel=th_el_rel,
        elbow_interior=el_inter,
        r_tip=r_tip,
        r_wrist=r_wrist,
        z_wrist=z_wrist,
        d_wrist=d_wrist,
        reach_pct=reach_pct,
        status=status,
        note=note,
        reachable=True,
    )


def forward_kinematics(
    theta_base_deg: float,
    theta_shoulder_deg: float,
    theta_forearm_abs_deg: float,
    x_base: float,
    y_base: float,
    z_shoulder: float,
) -> dict[str, np.ndarray]:
    """Compute world coordinates of shoulder, elbow, wrist, and fruit-tip."""
    tb = math.radians(theta_base_deg)
    ts = math.radians(theta_shoulder_deg)
    tf = math.radians(theta_forearm_abs_deg)

    u_rad = np.array([-math.cos(tb), -math.sin(tb), 0.0], dtype=float)
    u_z = np.array([0.0, 0.0, 1.0], dtype=float)

    p_sh = np.array([x_base, y_base, z_shoulder], dtype=float)
    p_el = p_sh + L1 * math.cos(ts) * u_rad + L1 * math.sin(ts) * u_z
    p_wr = p_el + L2 * math.cos(tf) * u_rad + L2 * math.sin(tf) * u_z
    p_tip = p_wr + L_GRIP * u_rad
    return {
        "shoulder": p_sh,
        "elbow": p_el,
        "wrist": p_wr,
        "tip": p_tip,
        "u_rad": u_rad,
    }


# ==============================================================================
# 4. WORKSPACE ENVELOPE GENERATOR
# ==============================================================================

def compute_workspace_boundary_rz(z_shoulder: float) -> np.ndarray:
    """Compute 2D outer boundary polygon (r_tip, z_tip) respecting all mechanical limits."""
    sh_vals = np.linspace(THETA_SHOULDER_LIM[0], THETA_SHOULDER_LIM[1], 65)
    fa_vals = np.linspace(THETA_FOREARM_ABS_LIM[0], THETA_FOREARM_ABS_LIM[1], 65)

    pts: list[tuple[float, float]] = []
    for sh in sh_vals:
        for fa in fa_vals:
            inter = 180.0 + (fa - sh)
            if not (ELBOW_INTERIOR_LIM[0] <= inter <= ELBOW_INTERIOR_LIM[1]):
                continue
            r_w = L1 * math.cos(math.radians(sh)) + L2 * math.cos(math.radians(fa))
            z_w = L1 * math.sin(math.radians(sh)) + L2 * math.sin(math.radians(fa))
            if r_w < 20.0:
                continue
            pts.append((r_w + L_GRIP, z_shoulder + z_w))

    arr = np.array(pts, dtype=float)
    # Trace radial envelope around centroid of valid points (exact star-shaped boundary)
    c_r = float(np.mean(arr[:, 0]))
    c_z = float(np.mean(arr[:, 1]))
    ang = np.arctan2(arr[:, 1] - c_z, arr[:, 0] - c_r)
    rad = np.hypot(arr[:, 0] - c_r, arr[:, 1] - c_z)

    n_bins = 90
    edges = np.linspace(-math.pi, math.pi, n_bins + 1)
    boundary: list[tuple[float, float]] = []
    for i in range(n_bins):
        mask = (ang >= edges[i]) & (ang < edges[i + 1])
        if np.any(mask):
            idx = int(np.argmax(rad[mask]))
            sub = arr[mask]
            boundary.append((float(sub[idx, 0]), float(sub[idx, 1])))
    return np.array(boundary, dtype=float)


def build_workspace_vtk_actors(
    boundary_rz: np.ndarray,
    x_base: float,
    y_base: float,
) -> tuple[vtk.vtkActor, vtk.vtkActor]:
    """Build 3D swept translucent shell (Scene 1) and 2D Side-View outline (Scene 4)."""
    n_u = len(boundary_rz)
    thetas = np.linspace(-62.0, +62.0, 28)
    n_v = len(thetas)

    points = vtk.vtkPoints()
    for tb_deg in thetas:
        tb = math.radians(tb_deg)
        ux, uy = -math.cos(tb), -math.sin(tb)
        for r_val, z_val in boundary_rz:
            points.InsertNextPoint(x_base + r_val * ux, y_base + r_val * uy, z_val)

    polys = vtk.vtkCellArray()
    for iv in range(n_v - 1):
        for iu in range(n_u):
            iu_next = (iu + 1) % n_u
            p0 = iv * n_u + iu
            p1 = iv * n_u + iu_next
            p2 = (iv + 1) * n_u + iu_next
            p3 = (iv + 1) * n_u + iu
            quad = vtk.vtkQuad()
            quad.GetPointIds().SetId(0, p0)
            quad.GetPointIds().SetId(1, p1)
            quad.GetPointIds().SetId(2, p2)
            quad.GetPointIds().SetId(3, p3)
            polys.InsertNextCell(quad)

    poly = vtk.vtkPolyData()
    poly.SetPoints(points)
    poly.SetPolys(polys)

    normals = vtk.vtkPolyDataNormals()
    normals.SetInputData(poly)
    normals.ComputePointNormalsOn()

    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(normals.GetOutputPort())
    shell_actor = vtk.vtkActor()
    shell_actor.SetMapper(mapper)
    shell_actor.GetProperty().SetColor(0.18, 0.85, 0.96)
    shell_actor.GetProperty().SetOpacity(0.17)
    shell_actor.GetProperty().SetAmbient(0.35)
    shell_actor.GetProperty().SetDiffuse(0.65)
    shell_actor.GetProperty().BackfaceCullingOff()

    # 2D cross-section loop at theta_base = 0° (Y = y_base)
    line_pts = vtk.vtkPoints()
    lines = vtk.vtkCellArray()
    for i, (r_val, z_val) in enumerate(boundary_rz):
        line_pts.InsertNextPoint(x_base - r_val, y_base, z_val)
        nxt = (i + 1) % n_u
        seg = vtk.vtkLine()
        seg.GetPointIds().SetId(0, i)
        seg.GetPointIds().SetId(1, nxt)
        lines.InsertNextCell(seg)

    line_poly = vtk.vtkPolyData()
    line_poly.SetPoints(line_pts)
    line_poly.SetLines(lines)
    tube = vtk.vtkTubeFilter()
    tube.SetInputData(line_poly)
    tube.SetRadius(3.5)
    tube.SetNumberOfSides(12)

    line_mapper = vtk.vtkPolyDataMapper()
    line_mapper.SetInputConnection(tube.GetOutputPort())
    outline_actor = vtk.vtkActor()
    outline_actor.SetMapper(line_mapper)
    outline_actor.GetProperty().SetColor(0.22, 0.92, 1.0)
    outline_actor.GetProperty().SetAmbient(0.60)
    outline_actor.SetVisibility(0)
    return shell_actor, outline_actor


# ==============================================================================
# 5. VTK MESH HELPERS
# ==============================================================================

def _trimesh_to_actor(
    mesh: trimesh.Trimesh,
    color: tuple[float, float, float],
    opacity: float = 1.0,
    specular: float = 0.35,
    shininess: float = 35.0,
) -> vtk.vtkActor:
    pts = vtk.vtkPoints()
    pts.SetData(numpy_support.numpy_to_vtk(np.asarray(mesh.vertices, dtype=np.float64), deep=True))

    faces = np.asarray(mesh.faces, dtype=np.int64)
    cells_arr = np.column_stack([np.full(len(faces), 3, dtype=np.int64), faces]).ravel()
    cells = vtk.vtkCellArray()
    cells.SetCells(len(faces), numpy_support.numpy_to_vtkIdTypeArray(cells_arr, deep=True))

    poly = vtk.vtkPolyData()
    poly.SetPoints(pts)
    poly.SetPolys(cells)

    normals = vtk.vtkPolyDataNormals()
    normals.SetInputData(poly)
    normals.SetFeatureAngle(45.0)
    normals.SplittingOn()

    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(normals.GetOutputPort())
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    prop = actor.GetProperty()
    prop.SetColor(*color)
    prop.SetOpacity(opacity)
    prop.SetAmbient(0.20)
    prop.SetDiffuse(0.75)
    prop.SetSpecular(specular)
    prop.SetSpecularPower(shininess)
    return actor


def _stl_to_actor(
    stl_path: Path,
    color: tuple[float, float, float],
    opacity: float = 1.0,
    specular: float = 0.35,
    shininess: float = 35.0,
) -> vtk.vtkActor:
    reader = vtk.vtkSTLReader()
    reader.SetFileName(str(stl_path))
    normals = vtk.vtkPolyDataNormals()
    normals.SetInputConnection(reader.GetOutputPort())
    normals.SetFeatureAngle(45.0)
    normals.SplittingOn()
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(normals.GetOutputPort())
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    prop = actor.GetProperty()
    prop.SetColor(*color)
    prop.SetOpacity(opacity)
    prop.SetAmbient(0.20)
    prop.SetDiffuse(0.75)
    prop.SetSpecular(specular)
    prop.SetSpecularPower(shininess)
    return actor


def _box_actor(
    dims: tuple[float, float, float],
    color: tuple[float, float, float],
    opacity: float = 1.0,
    center: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> vtk.vtkActor:
    src = vtk.vtkCubeSource()
    src.SetXLength(dims[0])
    src.SetYLength(dims[1])
    src.SetZLength(dims[2])
    src.SetCenter(*center)
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(src.GetOutputPort())
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    actor.GetProperty().SetColor(*color)
    actor.GetProperty().SetOpacity(opacity)
    actor.GetProperty().SetAmbient(0.20)
    actor.GetProperty().SetDiffuse(0.75)
    return actor


def _cyl_z_actor(
    radius: float,
    height: float,
    color: tuple[float, float, float],
    z_bottom: float = 0.0,
    opacity: float = 1.0,
) -> vtk.vtkActor:
    src = vtk.vtkCylinderSource()
    src.SetRadius(radius)
    src.SetHeight(height)
    src.SetResolution(32)
    tf = vtk.vtkTransform()
    tf.Translate(0.0, 0.0, z_bottom + 0.5 * height)
    tf.RotateX(90.0)
    tfilt = vtk.vtkTransformPolyDataFilter()
    tfilt.SetInputConnection(src.GetOutputPort())
    tfilt.SetTransform(tf)
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(tfilt.GetOutputPort())
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    actor.GetProperty().SetColor(*color)
    actor.GetProperty().SetOpacity(opacity)
    actor.GetProperty().SetAmbient(0.20)
    actor.GetProperty().SetDiffuse(0.75)
    return actor


def _sphere_actor(radius: float, color: tuple[float, float, float], opacity: float = 1.0) -> vtk.vtkActor:
    src = vtk.vtkSphereSource()
    src.SetRadius(radius)
    src.SetThetaResolution(28)
    src.SetPhiResolution(20)
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(src.GetOutputPort())
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    actor.GetProperty().SetColor(*color)
    actor.GetProperty().SetOpacity(opacity)
    actor.GetProperty().SetSpecular(0.35)
    actor.GetProperty().SetSpecularPower(30.0)
    return actor


def _cone_z_actor(
    radius: float,
    height: float,
    color: tuple[float, float, float],
    opacity: float = 1.0,
) -> vtk.vtkActor:
    src = vtk.vtkConeSource()
    src.SetRadius(radius)
    src.SetHeight(height)
    src.SetResolution(40)
    tf = vtk.vtkTransform()
    tf.Translate(0.0, 0.0, 0.5 * height)
    tf.RotateY(-90.0)
    tfilt = vtk.vtkTransformPolyDataFilter()
    tfilt.SetInputConnection(src.GetOutputPort())
    tfilt.SetTransform(tf)
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(tfilt.GetOutputPort())
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    actor.GetProperty().SetColor(*color)
    actor.GetProperty().SetOpacity(opacity)
    return actor


def _make_link_actor(
    length: float,
    width_y: float,
    thick_z: float,
    color: tuple[float, float, float],
) -> vtk.vtkActor:
    """Create a rounded-end link bar along local +X from 0 to length."""
    bar = _box_actor((length, width_y, thick_z), color, center=(0.5 * length, 0.0, 0.0))
    # Combine box + end caps into single polydata for crisp single-actor transform
    cube = vtk.vtkCubeSource()
    cube.SetXLength(length)
    cube.SetYLength(width_y)
    cube.SetZLength(thick_z)
    cube.SetCenter(0.5 * length, 0.0, 0.0)

    c0 = vtk.vtkCylinderSource()
    c0.SetRadius(0.5 * thick_z)
    c0.SetHeight(width_y)
    c0.SetResolution(24)

    c1 = vtk.vtkCylinderSource()
    c1.SetRadius(0.5 * thick_z)
    c1.SetHeight(width_y)
    c1.SetResolution(24)
    tf1 = vtk.vtkTransform()
    tf1.Translate(length, 0.0, 0.0)
    t1 = vtk.vtkTransformPolyDataFilter()
    t1.SetInputConnection(c1.GetOutputPort())
    t1.SetTransform(tf1)

    append = vtk.vtkAppendPolyData()
    append.AddInputConnection(cube.GetOutputPort())
    append.AddInputConnection(c0.GetOutputPort())
    append.AddInputConnection(t1.GetOutputPort())

    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(append.GetOutputPort())
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    actor.GetProperty().SetColor(*color)
    actor.GetProperty().SetAmbient(0.20)
    actor.GetProperty().SetDiffuse(0.78)
    actor.GetProperty().SetSpecular(0.35)
    actor.GetProperty().SetSpecularPower(35.0)
    del bar
    return actor


# ==============================================================================
# 6. ROBOT + ARM + DUMMY BOX + TREE SCENE BUILDER
# ==============================================================================

class ArmSimulationScene:
    """Manages VTK renderer, static arena/chassis actors, and dynamic arm transforms."""

    def __init__(
        self,
        sa_ban_parts: dict[str, trimesh.Trimesh],
        z_rail_top: float,
    ) -> None:
        self.z_rail_top = z_rail_top
        self.z_chassis_offset = z_rail_top - ch.Z_RAIL_TOP  # 50.0 mm when Z_rail_top = 60.0
        self.z_deck_world = self.z_chassis_offset + ch.CHASSIS_H  # 114.0 mm
        self.z_turntable = self.z_deck_world + H_TOWER_ABOVE_DECK  # 514.0 mm
        self.z_shoulder = self.z_turntable + H_TURNTABLE_TO_SHOULDER  # 570.0 mm

        # World shoulder pivot (TOWER_PAD_X=+10 rotated 180° -> -10 from X_ROBOT)
        rad_yaw = math.radians(ROBOT_YAW_DEG)
        dx_pad = ch.TOWER_PAD_X * math.cos(rad_yaw) - ch.TOWER_PAD_Y * math.sin(rad_yaw)
        dy_pad = ch.TOWER_PAD_X * math.sin(rad_yaw) + ch.TOWER_PAD_Y * math.cos(rad_yaw)
        self.x_base = X_ROBOT + dx_pad   # +620.0 mm
        self.y_base = Y_ROBOT + dy_pad   # 0.0 mm

        self.ren = vtk.vtkRenderer()
        self.ren.GradientBackgroundOn()
        self.ren.SetBackground(0.07, 0.10, 0.16)
        self.ren.SetBackground2(0.15, 0.21, 0.30)
        self.ren.SetUseDepthPeeling(1)
        self.ren.SetMaximumNumberOfPeels(6)
        self.ren.SetOcclusionRatio(0.1)

        self.ren_win = vtk.vtkRenderWindow()
        self.ren_win.SetOffScreenRendering(1)
        self.ren_win.SetSize(WIDTH, HEIGHT)
        self.ren_win.SetAlphaBitPlanes(1)
        self.ren_win.SetMultiSamples(0)
        self.ren_win.AddRenderer(self.ren)

        self._setup_lights()
        self._build_sa_ban(sa_ban_parts)
        self._build_chassis_and_tower()
        self._build_arm_actors()

        boundary_rz = compute_workspace_boundary_rz(self.z_shoulder)
        self.ws_shell, self.ws_outline = build_workspace_vtk_actors(
            boundary_rz, self.x_base, self.y_base
        )
        self.ren.AddActor(self.ws_shell)
        self.ren.AddActor(self.ws_outline)

        self._build_elevation_markers()

    def _setup_lights(self) -> None:
        self.ren.RemoveAllLights()
        lights = [
            ((900, -1100, 1600), (250, 0, 480), (1.0, 0.98, 0.95), 0.95),
            ((-1000, 900, 1200), (250, 0, 480), (0.76, 0.86, 1.0), 0.55),
            ((400, 1200, 500), (250, 0, 480), (0.85, 0.92, 1.0), 0.40),
        ]
        for pos, foc, col, inten in lights:
            lt = vtk.vtkLight()
            lt.SetPosition(*pos)
            lt.SetFocalPoint(*foc)
            lt.SetColor(*col)
            lt.SetIntensity(inten)
            self.ren.AddLight(lt)

    def _build_sa_ban(self, sa_ban_parts: dict[str, trimesh.Trimesh]) -> None:
        if "rail" in sa_ban_parts:
            self.ren.AddActor(_trimesh_to_actor(sa_ban_parts["rail"], (0.44, 0.48, 0.54), 1.0, 0.45, 40.0))
        if "basket" in sa_ban_parts:
            self.ren.AddActor(_trimesh_to_actor(sa_ban_parts["basket"], (0.20, 0.46, 0.80), 0.45))
            # Ø250 mm receiving cylinder visual marker on top of basket
            cyl = _cyl_z_actor(125.0, 160.0, (0.95, 0.55, 0.15), z_bottom=400.0, opacity=0.45)
            cyl.SetPosition(1290.0, 0.0, 0.0)
            self.ren.AddActor(cyl)
        if "tree_center" in sa_ban_parts:
            self.ren.AddActor(_trimesh_to_actor(sa_ban_parts["tree_center"], (0.14, 0.62, 0.30), 0.22))
        for k, m in sa_ban_parts.items():
            if k.startswith("tree_side"):
                self.ren.AddActor(_trimesh_to_actor(m, (0.13, 0.42, 0.22), 0.72))

        # Inner H=900 mm reference cone + trunk at (0, 0)
        trunk = _cyl_z_actor(30.0, 200.0, (0.42, 0.26, 0.14), z_bottom=0.0, opacity=0.95)
        self.ren.AddActor(trunk)
        cone900 = _cone_z_actor(TREE_BASE_R, TREE_H_LOW, (0.12, 0.48, 0.22), opacity=0.28)
        self.ren.AddActor(cone900)

    def _build_chassis_and_tower(self) -> None:
        # Ensure asm_parts STLs exist
        specs = ash.build_all_parts()
        if not (ASM_STL_DIR / "chassis_front.stl").exists():
            ash.export_assembly_step_and_stls(specs)

        # Parent transform for entire chassis on right rail (X=+630, Y=+42, Z=+50, rotZ=180°)
        for sp in specs:
            if sp.group in ("rail", "ghost"):
                continue
            stl_p = ASM_STL_DIR / f"{sp.name}.stl"
            act = _stl_to_actor(stl_p, sp.color, sp.opacity, sp.specular, sp.shininess)
            tf = vtk.vtkTransform()
            tf.Translate(X_ROBOT, Y_ROBOT, self.z_chassis_offset)
            tf.RotateZ(ROBOT_YAW_DEG)
            tf.Translate(*sp.pos)
            act.SetUserTransform(tf)
            self.ren.AddActor(act)

        # Tower base flange (sits at Z_chassis=10 -> Z_world = z_rail_top = 60 mm)
        z_flange_bot = self.z_chassis_offset + ch.TOWER_PAD_H  # 60.0 mm
        tower_h = self.z_turntable - z_flange_bot              # 454.0 mm
        col = _box_actor((44.0, 44.0, tower_h), (0.18, 0.52, 0.76), 1.0, center=(0.0, 0.0, z_flange_bot + 0.5 * tower_h))
        col.SetPosition(self.x_base, self.y_base, 0.0)
        self.ren.AddActor(col)

        flange = _box_actor((72.0, 68.0, 10.0), (0.18, 0.52, 0.76), 1.0, center=(0.0, 0.0, z_flange_bot + 5.0))
        flange.SetPosition(self.x_base, self.y_base, 0.0)
        self.ren.AddActor(flange)

        # Triangular gusset ribs strengthening tower base
        for sx in (-1.0, 1.0):
            rib = _box_actor((8.0, 32.0, 95.0), (0.15, 0.44, 0.68), 1.0, center=(sx * 24.0, 0.0, self.z_deck_world + 42.0))
            rib.SetPosition(self.x_base, self.y_base, 0.0)
            self.ren.AddActor(rib)

        # Rear Discharge Bin Dummy Box (keep-out deck Z_world = 114.0 mm, X = +630, Y = +119.5)
        bin_h = 150.0
        bin_w = 160.0
        bin_l = 134.0
        wall_t = 5.0
        bin_y_world = Y_ROBOT + 77.5  # -77.5 rotated 180° = +77.5 -> 119.5 mm
        bin_color = (0.96, 0.68, 0.22)
        walls = [
            ((bin_w, bin_l, wall_t), (0.0, 0.0, 0.5 * wall_t)),
            ((bin_w, wall_t, bin_h), (0.0, -0.5 * bin_l + 0.5 * wall_t, 0.5 * bin_h)),
            ((bin_w, wall_t, bin_h), (0.0, +0.5 * bin_l - 0.5 * wall_t, 0.5 * bin_h)),
            ((wall_t, bin_l, bin_h), (-0.5 * bin_w + 0.5 * wall_t, 0.0, 0.5 * bin_h)),
            ((wall_t, bin_l, bin_h), (+0.5 * bin_w - 0.5 * wall_t, 0.0, 0.5 * bin_h)),
        ]
        for dims, offset in walls:
            w_act = _box_actor(dims, bin_color, opacity=0.38)
            w_act.SetPosition(X_ROBOT + offset[0], bin_y_world + offset[1], self.z_deck_world + offset[2])
            self.ren.AddActor(w_act)

        # Dummy Box floor coordinates stored for dropped fruit resting point
        self.bin_center_xyz = (X_ROBOT, bin_y_world, self.z_deck_world + wall_t + FRUIT_D * 0.5)

    def _build_arm_actors(self) -> None:
        # Turntable + rotary bracket (rotates with theta_base)
        self.turntable = _cyl_z_actor(34.0, 20.0, (0.25, 0.30, 0.36), z_bottom=self.z_turntable - 10.0)
        self.turntable.SetPosition(self.x_base, self.y_base, 0.0)
        self.ren.AddActor(self.turntable)

        self.shoulder_bracket = _box_actor((48.0, 52.0, H_TURNTABLE_TO_SHOULDER), (0.22, 0.58, 0.85))
        self.ren.AddActor(self.shoulder_bracket)

        # NEMA 17 + 1:14 planetary gearboxes on left/right of shoulder bracket
        self.nema_shoulder = _box_actor((42.0, 92.0, 42.0), (0.16, 0.18, 0.22))
        self.ren.AddActor(self.nema_shoulder)

        # Main L1 & L2 links + MK2 parallel linkage rods
        self.link_l1 = _make_link_actor(L1, 18.0, 20.0, (0.94, 0.54, 0.14))
        self.link_l1_par = _make_link_actor(L1, 8.0, 10.0, (0.72, 0.76, 0.82))
        self.link_l2 = _make_link_actor(L2, 14.0, 16.0, (0.16, 0.72, 0.78))
        self.link_l2_par = _make_link_actor(L2, 7.0, 9.0, (0.72, 0.76, 0.82))
        self.crank_rear = _make_link_actor(80.0, 10.0, 12.0, (0.58, 0.62, 0.68))

        # Horizontal wrist clevis + C-gripper palm & 2 opening/closing jaws
        self.wrist_clevis = _box_actor((34.0, 34.0, 26.0), (0.24, 0.30, 0.38))
        self.gripper_palm = _box_actor((28.0, 58.0, 18.0), (0.22, 0.58, 0.85))
        self.jaw_left = _box_actor((62.0, 10.0, 24.0), (0.95, 0.76, 0.18))
        self.jaw_right = _box_actor((62.0, 10.0, 24.0), (0.95, 0.76, 0.18))

        # Joint pin caps
        self.pin_shoulder = _make_link_actor(0.1, 44.0, 16.0, (0.85, 0.68, 0.22))
        self.pin_elbow = _make_link_actor(0.1, 42.0, 16.0, (0.85, 0.68, 0.22))
        self.pin_wrist = _make_link_actor(0.1, 38.0, 14.0, (0.85, 0.68, 0.22))

        for act in (
            self.link_l1,
            self.link_l1_par,
            self.link_l2,
            self.link_l2_par,
            self.crank_rear,
            self.wrist_clevis,
            self.gripper_palm,
            self.jaw_left,
            self.jaw_right,
            self.pin_shoulder,
            self.pin_elbow,
            self.pin_wrist,
        ):
            self.ren.AddActor(act)

    def _build_elevation_markers(self) -> None:
        """Build Z=900 mm, Z=1200 mm horizontal reference bars & X=630 mm floor indicator for Side View."""
        self.side_markers: list[vtk.vtkActor] = []
        for z_h, col in ((TREE_H_LOW, (0.98, 0.80, 0.22)), (TREE_H_HIGH, (0.96, 0.36, 0.36))):
            bar = _box_actor((1020.0, 6.0, 6.0), col, opacity=0.90, center=(260.0, 0.0, z_h))
            bar.SetVisibility(0)
            self.ren.AddActor(bar)
            self.side_markers.append(bar)

        # Horizontal distance gauge from X=0 (tree center) to X=+630 (robot center) at Z=15
        dist_bar = _box_actor((630.0, 8.0, 8.0), (0.35, 0.90, 1.0), opacity=0.90, center=(315.0, 0.0, 10.0))
        dist_bar.SetVisibility(0)
        self.ren.AddActor(dist_bar)
        self.side_markers.append(dist_bar)

    def add_fruits(self, targets: list[dict]) -> dict[str, vtk.vtkActor]:
        """Add Ø80 mm fruits + 35x35 mm AprilTag tiles onto the main pine tree."""
        fruit_actors: dict[str, vtk.vtkActor] = {}
        for t in targets:
            col = (0.92, 0.18, 0.18) if not t["reachable"] else (0.96, 0.56, 0.10)
            sph = _sphere_actor(FRUIT_D * 0.5, col, opacity=1.0)
            sph.SetPosition(*t["xyz"])
            self.ren.AddActor(sph)
            fruit_actors[t["id"]] = sph

            # 35x35 mm AprilTag square hung right beside fruit facing robot (+X)
            tag = _box_actor((2.0, 35.0, 35.0), (0.95, 0.95, 0.95))
            tag.SetPosition(t["xyz"][0] + 42.0, t["xyz"][1], t["xyz"][2])
            self.ren.AddActor(tag)
            tag_inner = _box_actor((2.5, 22.0, 22.0), (0.10, 0.12, 0.15))
            tag_inner.SetPosition(t["xyz"][0] + 42.2, t["xyz"][1], t["xyz"][2])
            self.ren.AddActor(tag_inner)

        # Extra carried fruit actor used when F4 is gripped and carried to Dummy Box
        self.carried_fruit = _sphere_actor(FRUIT_D * 0.5, (0.98, 0.72, 0.12), opacity=1.0)
        self.carried_fruit.SetVisibility(0)
        self.ren.AddActor(self.carried_fruit)
        return fruit_actors

    def update_arm(
        self,
        theta_base: float,
        theta_shoulder: float,
        theta_forearm_abs: float,
        jaw_half_gap: float = 55.0,
    ) -> dict[str, np.ndarray]:
        """Apply exact FK poses to every link, parallel rod, clevis, and gripper jaw."""
        fk = forward_kinematics(
            theta_base, theta_shoulder, theta_forearm_abs,
            self.x_base, self.y_base, self.z_shoulder,
        )
        # Base orientation: local +X = u_rad = (-cos(tb), -sin(tb), 0) -> rotZ = 180 + tb
        base_yaw = 180.0 + theta_base

        # Turntable bracket & shoulder NEMA17
        tf_br = vtk.vtkTransform()
        tf_br.Translate(self.x_base, self.y_base, self.z_turntable + 0.5 * H_TURNTABLE_TO_SHOULDER)
        tf_br.RotateZ(base_yaw)
        self.shoulder_bracket.SetUserTransform(tf_br)

        tf_nm = vtk.vtkTransform()
        tf_nm.Translate(self.x_base, self.y_base, self.z_shoulder)
        tf_nm.RotateZ(base_yaw)
        self.nema_shoulder.SetUserTransform(tf_nm)

        # Helper to orient a link lying along local +X at origin p0 with pitch angle deg in (u_rad, +Z)
        def set_link_tf(act: vtk.vtkActor, p0: np.ndarray, pitch_deg: float, y_lat: float = 0.0, z_off: float = 0.0) -> None:
            tf = vtk.vtkTransform()
            tf.Translate(float(p0[0]), float(p0[1]), float(p0[2]))
            tf.RotateZ(base_yaw)
            tf.Translate(0.0, y_lat, z_off)
            tf.RotateY(-pitch_deg)  # RotateY(-alpha) lifts +X toward +Z
            act.SetUserTransform(tf)

        p_sh = fk["shoulder"]
        p_el = fk["elbow"]
        p_wr = fk["wrist"]

        set_link_tf(self.link_l1, p_sh, theta_shoulder)
        set_link_tf(self.link_l1_par, p_sh, theta_shoulder, y_lat=+18.0, z_off=+24.0)
        set_link_tf(self.link_l2, p_el, theta_forearm_abs)
        set_link_tf(self.link_l2_par, p_el, theta_forearm_abs, y_lat=-18.0, z_off=+22.0)
        set_link_tf(self.crank_rear, p_sh, theta_forearm_abs + 180.0, y_lat=-16.0)

        set_link_tf(self.pin_shoulder, p_sh, 0.0)
        set_link_tf(self.pin_elbow, p_el, 0.0)
        set_link_tf(self.pin_wrist, p_wr, 0.0)

        # Wrist clevis & C-gripper always remain horizontal (parallel mechanism!)
        tf_wr = vtk.vtkTransform()
        tf_wr.Translate(float(p_wr[0]), float(p_wr[1]), float(p_wr[2]))
        tf_wr.RotateZ(base_yaw)
        self.wrist_clevis.SetUserTransform(tf_wr)

        tf_palm = vtk.vtkTransform()
        tf_palm.Translate(float(p_wr[0]), float(p_wr[1]), float(p_wr[2]))
        tf_palm.RotateZ(base_yaw)
        tf_palm.Translate(28.0, 0.0, 0.0)
        self.gripper_palm.SetUserTransform(tf_palm)

        for jaw, sign in ((self.jaw_left, +1.0), (self.jaw_right, -1.0)):
            tf_j = vtk.vtkTransform()
            tf_j.Translate(float(p_wr[0]), float(p_wr[1]), float(p_wr[2]))
            tf_j.RotateZ(base_yaw)
            tf_j.Translate(64.0, sign * jaw_half_gap, 0.0)
            jaw.SetUserTransform(tf_j)

        return fk


# ==============================================================================
# 7. ANIMATION TIMELINE & HUD RENDERING
# ==============================================================================

def _ease(t: float) -> float:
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
    parallel: bool = False,
    parallel_scale: float = 780.0,
) -> None:
    az = math.radians(azim_deg)
    el = math.radians(elev_deg)
    x = focal[0] + dist * math.cos(el) * math.cos(az)
    y = focal[1] + dist * math.cos(el) * math.sin(az)
    z = focal[2] + dist * math.sin(el)
    cam.SetFocalPoint(*focal)
    cam.SetPosition(x, y, z)
    cam.SetViewUp(0.0, 0.0, 1.0)
    if parallel:
        cam.ParallelProjectionOn()
        cam.SetParallelScale(parallel_scale)
    else:
        cam.ParallelProjectionOff()
        cam.SetViewAngle(34.0)


def _draw_hud(
    img_rgb: np.ndarray,
    frame_idx: int,
    scene_title: str,
    scene_sub: str,
    telemetry_line: str,
    status_badge: tuple[str, tuple[int, int, int]],
    font_title: ImageFont.FreeTypeFont,
    font_sub: ImageFont.FreeTypeFont,
    font_small: ImageFont.FreeTypeFont,
) -> bytes:
    base = Image.fromarray(img_rgb, mode="RGB").convert("RGBA")
    overlay = Image.new("RGBA", (WIDTH, HEIGHT), (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay)

    # Top banner
    draw.rectangle([0, 0, WIDTH, 78], fill=(10, 16, 28, 215))
    draw.rectangle([0, 76, WIDTH, 78], fill=(56, 189, 248, 225))
    draw.text((26, 9), "MÔ PHỎNG TẦM VỚI CÁNH TAY ROBOT HARVESTER  (L1 = 250 mm, L2 = 280 mm)", font=font_title, fill=(241, 245, 249, 255))
    draw.text((26, 44), f"{scene_title}  •  {scene_sub}", font=font_sub, fill=(125, 211, 252, 255))

    # Top-right status badge
    b_txt, b_col = status_badge
    draw.rounded_rectangle([WIDTH - 295, 10, WIDTH - 22, 40], radius=6, fill=(20, 30, 48, 235), outline=(*b_col, 230), width=2)
    draw.text((WIDTH - 280, 15), b_txt, font=font_small, fill=(*b_col, 255))

    # Bottom telemetry bar + progress bar
    draw.rectangle([0, HEIGHT - 54, WIDTH, HEIGHT], fill=(10, 16, 28, 215))
    draw.text((26, HEIGHT - 42), telemetry_line, font=font_small, fill=(226, 232, 240, 255))

    prog = (frame_idx + 1) / TOTAL_FRAMES
    draw.rectangle([26, HEIGHT - 12, WIDTH - 26, HEIGHT - 7], fill=(51, 65, 85, 220))
    draw.rectangle([26, HEIGHT - 12, 26 + int((WIDTH - 52) * prog), HEIGHT - 7], fill=(56, 189, 248, 255))

    t_label = f"{frame_idx / FPS:04.1f}s / {TOTAL_FRAMES / FPS:04.1f}s"
    draw.text((WIDTH - 130, HEIGHT - 42), t_label, font=font_small, fill=(148, 163, 184, 255))

    return Image.alpha_composite(base, overlay).convert("RGB").tobytes()


def build_targets_and_report(
    z_shoulder: float,
    x_base: float,
    y_base: float,
    bin_center_xyz: tuple[float, float, float],
) -> tuple[list[dict], dict[str, IKResult]]:
    """Define representative targets on H=900 / H=1200 pine tree and solve IK."""
    raw_targets = [
        {
            "id": "F1",
            "label": "F1: Tầng thấp gần ray (H900/1200)",
            "xyz": (220.0, +95.0, 365.0),
            "animate": True,
        },
        {
            "id": "F2",
            "label": "F2: Tầng giữa lệch bên (H900/1200)",
            "xyz": (195.0, -125.0, 580.0),
            "animate": True,
        },
        {
            "id": "F3",
            "label": "F3: Tầng cao cây H=900 mm",
            "xyz": (110.0, +50.0, 740.0),
            "animate": True,
        },
        {
            "id": "F4",
            "label": "F4: Tầng cao H=1200 mm (sát biên)",
            "xyz": (135.0, 0.0, 840.0),
            "animate": True,
        },
        {
            "id": "F5",
            "label": "F5: Ngọn trên tán H=1200 (kiểm biên)",
            "xyz": (110.0, 0.0, 920.0),
            "animate": False,
        },
        {
            "id": "F6",
            "label": "F6: Đỉnh cây H=1200 (vượt tầm)",
            "xyz": (78.0, -40.0, 1050.0),
            "animate": False,
        },
    ]

    ik_map: dict[str, IKResult] = {}
    for t in raw_targets:
        ik_pick = solve_ik(t["xyz"], z_shoulder, x_base, y_base)
        lift_xyz = (t["xyz"][0], t["xyz"][1], t["xyz"][2] + LIFT_Z_MM)
        ik_lift = solve_ik(lift_xyz, z_shoulder, x_base, y_base)
        t["reachable"] = ik_pick.reachable
        t["ik_pick"] = ik_pick
        t["ik_lift"] = ik_lift
        ik_map[t["id"]] = ik_pick
        ik_map[t["id"] + "_LIFT"] = ik_lift

    # Drop pose directly above Rear Dummy Box
    drop_xyz = (bin_center_xyz[0] - 10.0, bin_center_xyz[1] + 20.0, 805.0)
    ik_map["DROP"] = solve_ik(drop_xyz, z_shoulder, x_base, y_base)
    return raw_targets, ik_map


def print_reach_report(
    targets: list[dict],
    ik_map: dict[str, IKResult],
    z_rail_top: float,
    z_shoulder: float,
    x_base: float,
) -> None:
    """Print full Vietnamese reachability & joint-angle report to terminal."""
    print("\n" + "=" * 116)
    print("BẢNG BÁO CÁO TẦM VỚI CÁNH TAY ROBOT HARVESTER (L1 = 250 mm, L2 = 280 mm, L_grip = 90 mm)")
    print("=" * 116)
    print(
        f"Thông số chuẩn: Z_mặt_ray = {z_rail_top:.1f} mm | Z_đáy_khung = {z_rail_top - 10.0:.1f} mm | "
        f"Z_sàn_xe = {z_rail_top + 54.0:.1f} mm | H_trụ = {H_TOWER_ABOVE_DECK:.1f} mm | Z_khớp_vai = {z_shoulder:.1f} mm"
    )
    print(
        f"Tâm đế xoay: X_base = {x_base:+.1f} mm, Y_base = 0.0 mm | "
        f"Soft Limit: Base {THETA_BASE_LIM}°, Vai {THETA_SHOULDER_LIM}°, Cẳng {THETA_FOREARM_ABS_LIM}°, Góc trong {ELBOW_INTERIOR_LIM}°"
    )
    print("-" * 116)
    hdr = (
        f"{'Mục tiêu':<35} | {'Tọa độ (X, Y, Z) mm':<21} | "
        f"{'θ_base':>7} {'θ_vai':>7} {'θ_khuỷu':>8} | {'%R':>5} | {'Trạng thái':<19} | {'Ghi chú'}"
    )
    print(hdr)
    print("-" * 116)

    def _row(label: str, ik: IKResult) -> None:
        xyz_str = f"({ik.target_xyz[0]:5.0f},{ik.target_xyz[1]:5.0f},{ik.target_xyz[2]:5.0f})"
        print(
            f"{label:<35} | {xyz_str:<21} | "
            f"{ik.theta_base:+6.1f}° {ik.theta_shoulder:+6.1f}° {ik.theta_elbow_rel:+7.1f}° | "
            f"{ik.reach_pct:4.1f}% | {ik.status:<19} | {ik.note}"
        )

    for t in targets:
        _row(t["label"], t["ik_pick"])
        if t["animate"]:
            _row(f"  ↳ {t['id']} nhấc Z +25 mm tháo móc", t["ik_lift"])
    _row("Thả trái vào Dummy Box (phía sau)", ik_map["DROP"])
    print("=" * 116 + "\n")


def render_demo_video(
    scene: ArmSimulationScene,
    targets: list[dict],
    ik_map: dict[str, IKResult],
    fruit_actors: dict[str, vtk.vtkActor],
) -> None:
    """Render 4-scene 1280x720@30fps MP4 via VTK -> FFmpeg pipe."""
    DEMO_DIR.mkdir(parents=True, exist_ok=True)
    cam = scene.ren.GetActiveCamera()

    w2i = vtk.vtkWindowToImageFilter()
    w2i.SetInput(scene.ren_win)
    w2i.SetInputBufferTypeToRGB()
    w2i.ReadFrontBufferOff()

    font_title = ImageFont.truetype(FONT_BOLD, 21)
    font_sub = ImageFont.truetype(FONT_REG, 16)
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

    # Home pose & Safe fold pose
    HOME_POSE = (0.0, 128.0, -32.0)       # Compact resting pose over robot
    SAFE_FOLD = (0.0, 140.0, +10.0)       # Retracted high above tower for safe rotation
    DROP_IK = ik_map["DROP"]
    DROP_POSE = (DROP_IK.theta_base, DROP_IK.theta_shoulder, DROP_IK.theta_forearm_abs)

    def _pose_of(key: str) -> tuple[float, float, float]:
        ik = ik_map[key]
        return (ik.theta_base, ik.theta_shoulder, ik.theta_forearm_abs)

    # Build Scene 2 pick keyframe schedule (frames 180..569, 390 frames)
    anim_keys = ["F1", "F2", "F3", "F4"]
    pick_segments: list[tuple[int, int, tuple[float, float, float], tuple[float, float, float], float, str, bool]] = []
    # Each fruit takes ~95 frames: move(35) -> hold 0.5s=15 -> lift+25mm(25) -> hold/next(20)
    cur_f = 180
    prev_pose = HOME_POSE
    for idx_k, k in enumerate(anim_keys):
        p_pick = _pose_of(k)
        p_lift = _pose_of(k + "_LIFT")
        pick_segments.append((cur_f, cur_f + 35, prev_pose, p_pick, 58.0, f"Vươn tới {k}...", False))
        pick_segments.append((cur_f + 35, cur_f + 50, p_pick, p_pick, 40.0, f"Dừng 0.5s & đóng kẹp {k}", k == "F4"))
        pick_segments.append((cur_f + 50, cur_f + 75, p_pick, p_lift, 40.0, f"Nhấc trục Z +25 mm tháo móc {k}", k == "F4"))
        prev_pose = p_lift
        cur_f += 95 if idx_k < 3 else 105

    preview_frames = {
        110: DEMO_DIR / "preview_scene1_workspace.png",
        525: DEMO_DIR / "preview_scene2_pick.png",
        655: DEMO_DIR / "preview_scene3_drop.png",
        865: DEMO_DIR / "preview_scene4_sideview.png",
    }

    try:
        for f in range(TOTAL_FRAMES):
            jaw_gap = 58.0
            carry_f4 = False
            drop_t = -1.0
            show_ws_shell = False
            show_ws_outline = False
            show_side_markers = False
            parallel_proj = False

            if f < 180:
                # SCENE 1: 3/4 Overview + Workspace Envelope
                u = f / 180.0
                show_ws_shell = True
                scene.ws_shell.GetProperty().SetOpacity(0.20 * _ease(min(1.0, f / 45.0)))
                tb, ts, tf = HOME_POSE
                focal = (290.0, 0.0, 470.0)
                dist = _lerp(2450.0, 2150.0, _ease(u))
                azim = _lerp(-132.0, -52.0, _ease(u))
                elev = _lerp(24.0, 20.0, _ease(u))
                title = "CẢNH 1/4: TOÀN CẢNH SA BÀN & KHÔNG GIAN LÀM VIỆC (WORKSPACE)"
                sub = "Robot trên ray 60×60 mm Sa_Ban_Sample cạnh cây thông Ø600 mm (H = 900 / 1200 mm)"
                badge = ("WORKSPACE: L1=250, L2=280", (56, 189, 248))

            elif f < 570:
                # SCENE 2: Reach 4 hardest fruits + 0.5s pause + +25mm Z lift
                tb, ts, tf = prev_pose
                action_desc = "Hoàn tất hái F4"
                for s0, s1, p0, p1, jg, desc, c_flag in pick_segments:
                    if s0 <= f < s1:
                        u = _ease((f - s0) / max(1, s1 - s0))
                        tb = _lerp(p0[0], p1[0], u)
                        ts = _lerp(p0[1], p1[1], u)
                        tf = _lerp(p0[2], p1[2], u)
                        jaw_gap = jg
                        action_desc = desc
                        carry_f4 = c_flag
                        break
                if f >= 515:
                    carry_f4 = True
                    fruit_actors["F4"].SetVisibility(0)
                else:
                    fruit_actors["F4"].SetVisibility(1)

                u2 = (f - 180) / 390.0
                focal = (260.0, 0.0, 540.0)
                dist = _lerp(1980.0, 1900.0, _ease(u2))
                azim = _lerp(-65.0, -95.0, _ease(u2))
                elev = 16.0
                title = "CẢNH 2/4: MÔ PHỎNG VƯƠN HÁI 4 TRÁI ĐẠI DIỆN (TẦM THẤP → GIỮA → CAO)"
                sub = f"{action_desc}  |  Quy trình Look-then-Move (dừng 0.5s + nhấc Z +25 mm)"
                badge = ("ĐẠT TẦM VỚI (LOOK-THEN-MOVE)", (74, 222, 128))

            elif f < 735:
                # SCENE 3: Rotate base rearward over Dummy Box & drop fruit
                fruit_actors["F4"].SetVisibility(0)
                if f < 605:
                    u = _ease((f - 570) / 35.0)
                    p0 = _pose_of("F4_LIFT")
                    tb = _lerp(p0[0], SAFE_FOLD[0], u)
                    ts = _lerp(p0[1], SAFE_FOLD[1], u)
                    tf = _lerp(p0[2], SAFE_FOLD[2], u)
                    jaw_gap = 40.0
                    carry_f4 = True
                    sub_act = "Thu gọn tay về tư thế an toàn (SAFE_FOLD)"
                elif f < 650:
                    u = _ease((f - 605) / 45.0)
                    tb = _lerp(SAFE_FOLD[0], DROP_POSE[0], u)
                    ts = _lerp(SAFE_FOLD[1], DROP_POSE[1], u)
                    tf = _lerp(SAFE_FOLD[2], DROP_POSE[2], u)
                    jaw_gap = 40.0
                    carry_f4 = True
                    sub_act = "Xoay đế -94.3° đưa trái ra phía sau vào vùng Dummy Box"
                elif f < 690:
                    tb, ts, tf = DROP_POSE
                    jaw_gap = _lerp(40.0, 62.0, _ease((f - 650) / 12.0))
                    drop_t = _ease((f - 654) / 32.0)
                    sub_act = "Mở ngàm kẹp xả trái rơi tự do vào Dummy Box (không va trụ/khung)"
                else:
                    u = _ease((f - 690) / 45.0)
                    tb = _lerp(DROP_POSE[0], HOME_POSE[0], u)
                    ts = _lerp(DROP_POSE[1], HOME_POSE[1], u)
                    tf = _lerp(DROP_POSE[2], HOME_POSE[2], u)
                    jaw_gap = 58.0
                    drop_t = 1.0
                    sub_act = "Thu tay trở lại tư thế chuẩn bị (Home)"

                u3 = (f - 570) / 165.0
                focal = (625.0, 65.0, 480.0)
                dist = 1580.0
                azim = _lerp(+55.0, +115.0, _ease(u3))
                elev = _lerp(24.0, 22.0, _ease(u3))
                title = "CẢNH 3/4: XOAY ĐẾ THẢ TRÁI VÀO THÙNG XẢ (DUMMY BOX)"
                sub = sub_act
                badge = ("KHÔNG VA CHẠM TRỤ / KHUNG", (251, 191, 36))

            else:
                # SCENE 4: Pure Side View (Orthographic perpendicular to rail, looking along +Y)
                show_ws_outline = True
                show_side_markers = True
                parallel_proj = True
                fruit_actors["F4"].SetVisibility(1)
                scene.carried_fruit.SetVisibility(0)

                u4 = (f - 735) / (TOTAL_FRAMES - 735)
                # Sweep cleanly through F1 -> F2 -> F3 -> F4_LIFT in Side View
                if u4 < 0.25:
                    u = _ease(u4 / 0.25)
                    p0, p1 = HOME_POSE, _pose_of("F1")
                elif u4 < 0.50:
                    u = _ease((u4 - 0.25) / 0.25)
                    p0, p1 = _pose_of("F1"), _pose_of("F2")
                elif u4 < 0.75:
                    u = _ease((u4 - 0.50) / 0.25)
                    p0, p1 = _pose_of("F2"), _pose_of("F3")
                else:
                    u = _ease((u4 - 0.75) / 0.25)
                    p0, p1 = _pose_of("F3"), _pose_of("F4_LIFT")

                tb = _lerp(p0[0], p1[0], u)
                ts = _lerp(p0[1], p1[1], u)
                tf = _lerp(p0[2], p1[2], u)
                jaw_gap = 55.0

                focal = (330.0, 0.0, 575.0)
                dist = 2800.0
                azim = -90.0  # Pure Side View perpendicular to rail (+Y)
                elev = 0.0
                title = "CẢNH 4/4: GÓC NHÌN MẶT BÊN (SIDE VIEW) ĐỐI CHIẾU MỐC H = 900 / 1200 mm"
                sub = "Khoảng cách tâm xe → tâm cây = 630 mm  |  Đường xanh: biên vùng với L1=250, L2=280 mm"
                badge = ("SIDE VIEW (ORTHOGRAPHIC)", (56, 189, 248))

            # Update visibility toggles
            scene.ws_shell.SetVisibility(1 if show_ws_shell else 0)
            scene.ws_outline.SetVisibility(1 if show_ws_outline else 0)
            for mk in scene.side_markers:
                mk.SetVisibility(1 if show_side_markers else 0)

            fk = scene.update_arm(tb, ts, tf, jaw_gap)
            tip = fk["tip"]

            # Update carried / falling F4 fruit in Scene 2-3
            if carry_f4:
                scene.carried_fruit.SetVisibility(1)
                scene.carried_fruit.SetPosition(float(tip[0]), float(tip[1]), float(tip[2]))
            elif drop_t >= 0.0:
                scene.carried_fruit.SetVisibility(1)
                p_start = forward_kinematics(*DROP_POSE, scene.x_base, scene.y_base, scene.z_shoulder)["tip"]
                p_end = np.array(scene.bin_center_xyz)
                # Parabolic gravity drop along Z
                px = _lerp(float(p_start[0]), float(p_end[0]), drop_t)
                py = _lerp(float(p_start[1]), float(p_end[1]), drop_t)
                pz = float(p_start[2]) + (float(p_end[2]) - float(p_start[2])) * (drop_t ** 2)
                scene.carried_fruit.SetPosition(px, py, pz)
            else:
                scene.carried_fruit.SetVisibility(0)

            _set_camera_orbit(cam, focal, dist, azim, elev, parallel=parallel_proj, parallel_scale=830.0)
            scene.ren.ResetCameraClippingRange()
            scene.ren_win.Render()

            w2i.Modified()
            w2i.Update()
            vtk_img = w2i.GetOutput()
            arr = numpy_support.vtk_to_numpy(vtk_img.GetPointData().GetScalars())
            arr = arr.reshape((HEIGHT, WIDTH, 3))[::-1, :, :]

            el_rel = tf - ts
            telem = (
                f"Đầu kẹp (X, Y, Z): ({tip[0]:+5.0f}, {tip[1]:+5.0f}, {tip[2]:4.0f}) mm   |   "
                f"Khớp: θ_base={tb:+5.1f}°  θ_vai={ts:+5.1f}°  θ_khuỷu={el_rel:+6.1f}°  (cẳng={tf:+5.1f}°)"
            )
            frame_bytes = _draw_hud(arr, f, title, sub, telem, badge, font_title, font_sub, font_small)
            if show_side_markers:
                # Overlay crisp orthographic elevation & distance callouts in Side View
                img_sv = Image.frombytes("RGB", (WIDTH, HEIGHT), frame_bytes)
                d_sv = ImageDraw.Draw(img_sv)
                px_scale = HEIGHT / (2.0 * 830.0)
                def _to_px(xw: float, zw: float) -> tuple[int, int]:
                    return (
                        int(round(WIDTH * 0.5 + (xw - focal[0]) * px_scale)),
                        int(round(HEIGHT * 0.5 - (zw - focal[2]) * px_scale)),
                    )
                x900, y900 = _to_px(-240.0, 900.0)
                x1200, y1200 = _to_px(-240.0, 1200.0)
                x630, y630 = _to_px(315.0, 20.0)
                xsh, ysh = _to_px(scene.x_base + 55.0, scene.z_shoulder)
                d_sv.text((x900, y900 - 20), "Mốc H = 900 mm", font=font_small, fill=(250, 204, 21))
                d_sv.text((x1200, y1200 - 20), "Mốc H = 1200 mm", font=font_small, fill=(248, 113, 113))
                d_sv.text((x630 - 95, y630 - 22), "630 mm (tâm cây ↔ tâm xe)", font=font_small, fill=(103, 232, 249))
                d_sv.text((xsh, ysh - 10), f"Vai Z={scene.z_shoulder:.0f} mm", font=font_small, fill=(226, 232, 240))
                frame_bytes = img_sv.tobytes()
            proc.stdin.write(frame_bytes)

            if f in preview_frames:
                Image.frombytes("RGB", (WIDTH, HEIGHT), frame_bytes).save(preview_frames[f])

    finally:
        if proc.stdin:
            proc.stdin.close()
        stderr_out = proc.stderr.read().decode("utf-8", errors="replace") if proc.stderr else ""
        ret = proc.wait()
        if ret != 0:
            raise RuntimeError(f"FFmpeg exited with code {ret}:\n{stderr_out}")


# ==============================================================================
# 8. MAIN ENTRYPOINT
# ==============================================================================

def main() -> None:
    print("1. Nạp & căn chỉnh sa bàn Sa_Ban_Sample...")
    sa_ban_parts, z_rail_top = load_and_align_sa_ban()

    print("2. Khởi tạo mô hình 3D Robot, Trụ nâng 400 mm, Dummy Box & Cánh tay (L1=250, L2=280)...")
    scene = ArmSimulationScene(sa_ban_parts, z_rail_top)
    targets, ik_map = build_targets_and_report(
        scene.z_shoulder, scene.x_base, scene.y_base, scene.bin_center_xyz
    )
    fruit_actors = scene.add_fruits(targets)

    print_reach_report(targets, ik_map, z_rail_top, scene.z_shoulder, scene.x_base)

    print(f"3. Render video demo 3D ({WIDTH}x{HEIGHT} @ {FPS}fps, {TOTAL_FRAMES/FPS:.1f}s)...")
    render_demo_video(scene, targets, ik_map, fruit_actors)

    vid_mb = VIDEO_PATH.stat().st_size / (1024.0 * 1024.0)
    print(f"   Đã xuất thành công: {VIDEO_PATH.relative_to(ROOT_DIR).as_posix()} ({vid_mb:.2f} MB)")
    print("DONE.")


if __name__ == "__main__":
    main()
