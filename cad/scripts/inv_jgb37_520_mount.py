"""
Tự động vẽ trực quan Gá bắt kim loại cho động cơ đường kính 37mm (mẫu HShop.vn)
trên Autodesk Inventor 2027.

Tham chiếu: https://hshop.vn/ga-bat-kim-loai-cho-dong-co-duong-kinh-37mm
Thông số thực tế (100% đơn vị mm):
- Thép tấm dày 3.0 mm uốn góc L 90°, sơn tĩnh điện đen.
- Kích thước phủ bì: Rộng 40.0 mm (X) x Cao 47.0 mm (Y) x Dài đế 42.5 mm (Z).
- Mặt gá đứng động cơ (Z = 0..3.0 mm):
  - Khe oval trung tâm rộng 13.0 mm, kéo dài từ tâm Y = 20.0 mm đến Y = 34.0 mm
    (khớp cổ trục lệch tâm +-7 mm của JGB37-520 ở cả 2 chiều lắp úp/ngửa).
  - 6x lỗ M3 (Ø3.5 mm) trên vòng tròn PCD = Ø31.0 mm quanh tâm (X = 0, Y = 27.0 mm).
- Mặt đế bắt khung (Y = 0..3.0 mm):
  - 4x lỗ Ø3.5 mm bố trí 30.0 mm (ngang X) x 24.0 mm (dọc Z).
- Lưu bản nháp tại `cad/drafts/ipt/JGB37_520_Mount_vN.ipt`, ảnh preview tại
  `cad/media/JGB37_520_Mount_preview.png`, và cập nhật bản chính `Inventor/JGB37_520_Mount.ipt`.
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
    _db_len,
    _from_db_len,
    add_user_param,
    capture_viewport,
    connect_inventor,
    ensure_cad_dirs,
    extrude_cut,
    extrude_join,
    get_bounding_box_mm,
    new_part_mm,
    pt3d,
    save_draft,
    save_final,
    step_refresh,
)

# ==============================================================================
# THÔNG SỐ CHUẨN GÁ KIM LOẠI ĐỘNG CƠ 37MM HSHOP.VN (100% ĐƠN VỊ MM)
# ==============================================================================

WIDTH_MM = 40.0
HEIGHT_MM = 47.0
BASE_LEN_MM = 42.5
THICKNESS_MM = 3.0

BEND_R_IN_MM = 3.0
BEND_R_OUT_MM = 6.0
CORNER_R_MM = 2.0

# Mặt gá đứng động cơ (Z = 0..3.0 mm)
GEARBOX_Y_MM = 27.0          # Tâm hộp số Ø37 mm (giữa 20 mm và 34 mm)
OVAL_W_MM = 13.0             # Bề rộng khe oval trung tâm
OVAL_Y_LO_MM = 20.0          # Tâm cung dưới khe oval
OVAL_Y_HI_MM = 34.0          # Tâm cung trên khe oval
PCD_D_MM = 31.0              # Vòng tròn 6x lỗ M3
FACE_HOLE_D_MM = 3.5

# Mặt đế bắt khung (Y = 0..3.0 mm)
BASE_HOLE_D_MM = 3.5
BASE_PITCH_X_MM = 30.0       # X = +-15.0 mm
BASE_PITCH_Z_MM = 24.0
BASE_Z_MID_MM = (THICKNESS_MM + BASE_LEN_MM) / 2.0  # 22.75 mm -> Z = 10.75 & 34.75 mm

K_ISO_TOP_RIGHT_VIEW = 10759


def _set_iso_view(inv: Any) -> None:
    try:
        view = inv.ActiveView
        if view is not None:
            cam = view.Camera
            cam.ViewOrientationType = K_ISO_TOP_RIGHT_VIEW
            cam.Apply()
            view.Fit(True)
    except Exception:
        pass


def _apply_black_metal_appearance(inv: Any, doc: Any) -> str | None:
    """Gán ngoại quan thép sơn tĩnh điện đen giống mẫu HShop.vn."""
    candidates = [
        "Smooth - Black",
        "Anodized - Black",
        "Steel - Black Oxide",
        "Plastic - Matte (Black)",
        "Black",
        "Dark Gray",
    ]
    for name in candidates:
        try:
            asset = doc.AppearanceAssets.Item(name)
            doc.ActiveAppearance = asset
            return name
        except Exception:
            pass
    try:
        lib = inv.ActiveAppearanceLibrary
        for name in candidates:
            try:
                lib_asset = lib.AppearanceAssets.Item(name)
                copied = lib_asset.CopyTo(doc)
                doc.ActiveAppearance = copied
                return name
            except Exception:
                pass
    except Exception:
        pass
    return None


def _add_circle_3d(
    inv: Any, sketch: Any, x_mm: float, y_mm: float, z_mm: float, d_mm: float
) -> None:
    c2d = sketch.ModelToSketchSpace(pt3d(inv, x_mm, y_mm, z_mm))
    sketch.SketchCircles.AddByCenterRadius(c2d, _db_len(d_mm / 2.0))


def _edge_endpoints_mm(edge: Any) -> tuple[tuple[float, float, float], tuple[float, float, float]] | None:
    try:
        p1 = edge.StartVertex.Point
        p2 = edge.StopVertex.Point
    except Exception:
        return None
    return (
        (_from_db_len(p1.X), _from_db_len(p1.Y), _from_db_len(p1.Z)),
        (_from_db_len(p2.X), _from_db_len(p2.Y), _from_db_len(p2.Z)),
    )


def _fillet_x_edge_at(inv: Any, comp_def: Any, target_y: float, target_z: float, r_mm: float) -> bool:
    """Bo cạnh chạy dọc theo trục X (X = -20..+20 mm) tại (target_y, target_z)."""
    body = comp_def.SurfaceBodies.Item(1)
    edge_col = inv.TransientObjects.CreateEdgeCollection()
    tol = 0.05
    for edge in body.Edges:
        pts = _edge_endpoints_mm(edge)
        if pts is None:
            continue
        (x1, y1, z1), (x2, y2, z2) = pts
        is_x_edge = (
            abs(x2 - x1) > 10.0
            and math.isclose(y1, y2, abs_tol=tol)
            and math.isclose(z1, z2, abs_tol=tol)
        )
        if is_x_edge and math.isclose(y1, target_y, abs_tol=tol) and math.isclose(z1, target_z, abs_tol=tol):
            edge_col.Add(edge)
            break

    if edge_col.Count == 0:
        return False

    comp_def.Features.FilletFeatures.AddSimple(edge_col, _db_len(r_mm))
    return True


def _fillet_outer_corners(inv: Any, comp_def: Any, r_mm: float) -> int:
    """Bo nhẹ 4 góc ngoài (2 góc đỉnh mặt đứng & 2 góc đuôi mặt đế)."""
    body = comp_def.SurfaceBodies.Item(1)
    edge_col = inv.TransientObjects.CreateEdgeCollection()
    tol = 0.05
    for edge in body.Edges:
        pts = _edge_endpoints_mm(edge)
        if pts is None:
            continue
        (x1, y1, z1), (x2, y2, z2) = pts
        # 2 cạnh ngắn theo Z ở đỉnh mặt đứng (|X|=20, Y=47, Z=0..3)
        is_top_z = (
            math.isclose(x1, x2, abs_tol=tol)
            and math.isclose(y1, y2, abs_tol=tol)
            and math.isclose(abs(x1), WIDTH_MM / 2.0, abs_tol=tol)
            and math.isclose(y1, HEIGHT_MM, abs_tol=tol)
            and math.isclose(abs(z2 - z1), THICKNESS_MM, abs_tol=tol)
        )
        # 2 cạnh ngắn theo Y ở đuôi mặt đế (|X|=20, Z=42.5, Y=0..3)
        is_tail_y = (
            math.isclose(x1, x2, abs_tol=tol)
            and math.isclose(z1, z2, abs_tol=tol)
            and math.isclose(abs(x1), WIDTH_MM / 2.0, abs_tol=tol)
            and math.isclose(z1, BASE_LEN_MM, abs_tol=tol)
            and math.isclose(abs(y2 - y1), THICKNESS_MM, abs_tol=tol)
        )
        if is_top_z or is_tail_y:
            edge_col.Add(edge)

    if edge_col.Count == 0:
        return 0

    comp_def.Features.FilletFeatures.AddSimple(edge_col, _db_len(r_mm))
    return edge_col.Count


def build_jgb37_520_mount() -> int:
    ensure_cad_dirs()
    print("=== VẼ GÁ KIM LOẠI ĐỘNG CƠ 37MM (HSHOP.VN) TRÊN INVENTOR 2027 (100% MM) ===")

    inv = connect_inventor(visible=True, launch_if_closed=True)
    doc = new_part_mm(inv)
    comp_def = doc.ComponentDefinition

    yz_plane = comp_def.WorkPlanes.Item("YZ Plane")
    xz_plane = comp_def.WorkPlanes.Item("XZ Plane")
    xy_plane = comp_def.WorkPlanes.Item("XY Plane")

    # Đẩy thông số chuẩn vào fx Parameters (mm)
    add_user_param(comp_def, "Mount_Width", WIDTH_MM, "Bề rộng gá (mm)")
    add_user_param(comp_def, "Mount_Height", HEIGHT_MM, "Chiều cao mặt gá đứng (mm)")
    add_user_param(comp_def, "Base_Length", BASE_LEN_MM, "Chiều dài mặt đế (mm)")
    add_user_param(comp_def, "Plate_Thickness", THICKNESS_MM, "Độ dày thép tấm (mm)")
    add_user_param(comp_def, "Oval_Width", OVAL_W_MM, "Bề rộng khe oval trung tâm (mm)")
    add_user_param(comp_def, "Gearbox_Center_Y", GEARBOX_Y_MM, "Tâm hộp số trên mặt đứng (mm)")
    add_user_param(comp_def, "Face_PCD_D", PCD_D_MM, "Đường kính vòng 6x lỗ M3 (mm)")
    add_user_param(comp_def, "Face_Hole_D", FACE_HOLE_D_MM, "Đường kính lỗ bắt motor (mm)")
    add_user_param(comp_def, "Base_Pitch_X", BASE_PITCH_X_MM, "Khoảng cách ngang lỗ đế (mm)")
    add_user_param(comp_def, "Base_Pitch_Z", BASE_PITCH_Z_MM, "Khoảng cách dọc lỗ đế (mm)")
    add_user_param(comp_def, "Base_Hole_D", BASE_HOLE_D_MM, "Đường kính lỗ bắt đế (mm)")

    _set_iso_view(inv)

    # Bước 1: Dựng biên dạng thép chữ L dày 3.0 mm trên YZ Plane, đùn đối xứng 40.0 mm
    print(f"[1/5] Dựng thân thép chữ L {WIDTH_MM} x {HEIGHT_MM} x {BASE_LEN_MM} mm (dày {THICKNESS_MM} mm)...")
    sk_l = comp_def.Sketches.Add(yz_plane)
    l_pts_yz = [
        (0.0, 0.0),
        (0.0, BASE_LEN_MM),
        (THICKNESS_MM, BASE_LEN_MM),
        (THICKNESS_MM, THICKNESS_MM),
        (HEIGHT_MM, THICKNESS_MM),
        (HEIGHT_MM, 0.0),
    ]
    pts_2d = [sk_l.ModelToSketchSpace(pt3d(inv, 0.0, y, z)) for y, z in l_pts_yz]
    first_line = sk_l.SketchLines.AddByTwoPoints(pts_2d[0], pts_2d[1])
    prev_line = first_line
    for idx in range(1, len(pts_2d) - 1):
        prev_line = sk_l.SketchLines.AddByTwoPoints(prev_line.EndSketchPoint, pts_2d[idx + 1])
    sk_l.SketchLines.AddByTwoPoints(prev_line.EndSketchPoint, first_line.StartSketchPoint)

    prof_l = sk_l.Profiles.AddForSolid()
    extrude_join(comp_def, prof_l, WIDTH_MM, symmetric=True)
    _set_iso_view(inv)
    step_refresh(inv, doc, fit=True, pause_sec=0.7)

    # Bước 2: Uốn góc L 90° (R trong 3 mm, R ngoài 6 mm) và bo 4 góc ngoài R=2 mm
    print(f"[2/5] Tạo bán kính uốn góc L (R_in={BEND_R_IN_MM}, R_out={BEND_R_OUT_MM}) & bo 4 góc ngoài...")
    try:
        in_ok = _fillet_x_edge_at(inv, comp_def, THICKNESS_MM, THICKNESS_MM, BEND_R_IN_MM)
        out_ok = _fillet_x_edge_at(inv, comp_def, 0.0, 0.0, BEND_R_OUT_MM)
        corners_cnt = _fillet_outer_corners(inv, comp_def, CORNER_R_MM)
        print(f"      Uốn trong={in_ok}, Uốn ngoài={out_ok}, Bo góc={corners_cnt}")
    except Exception as exc:
        print(f"WARNING: Lỗi Fillet ({exc}); vẫn tiếp tục cắt lỗ.")
    step_refresh(inv, doc, fit=True, pause_sec=0.7)

    # Bước 3: Cắt khe oval trung tâm (rộng 13 mm, Y = 20..34 mm) và 6x lỗ Ø3.5 mm trên mặt đứng
    print(f"[3/5] Cắt khe oval Ø{OVAL_W_MM} mm (Y={OVAL_Y_LO_MM}..{OVAL_Y_HI_MM}) & 6x lỗ M3 (PCD {PCD_D_MM} mm)...")
    # 3a: Phần thân chữ nhật của khe oval
    sk_slot_rect = comp_def.Sketches.Add(xy_plane)
    r_p1 = sk_slot_rect.ModelToSketchSpace(pt3d(inv, -OVAL_W_MM / 2.0, OVAL_Y_LO_MM, 0.0))
    r_p2 = sk_slot_rect.ModelToSketchSpace(pt3d(inv, +OVAL_W_MM / 2.0, OVAL_Y_HI_MM, 0.0))
    sk_slot_rect.SketchLines.AddAsTwoPointRectangle(r_p1, r_p2)
    extrude_cut(comp_def, sk_slot_rect.Profiles.AddForSolid(), depth_mm=None)

    # 3b: Hai đầu cung tròn Ø13.0 mm hoàn thiện khe oval
    sk_slot_ends = comp_def.Sketches.Add(xy_plane)
    _add_circle_3d(inv, sk_slot_ends, 0.0, OVAL_Y_LO_MM, 0.0, OVAL_W_MM)
    _add_circle_3d(inv, sk_slot_ends, 0.0, OVAL_Y_HI_MM, 0.0, OVAL_W_MM)
    extrude_cut(comp_def, sk_slot_ends.Profiles.AddForSolid(), depth_mm=None)

    # 3c: 6x lỗ Ø3.5 mm trên vòng tròn PCD = 31.0 mm quanh tâm Y = 27.0 mm
    sk_face_holes = comp_def.Sketches.Add(xy_plane)
    for k in range(6):
        ang = math.radians(60.0 * k)
        hx = (PCD_D_MM / 2.0) * math.cos(ang)
        hy = GEARBOX_Y_MM + (PCD_D_MM / 2.0) * math.sin(ang)
        _add_circle_3d(inv, sk_face_holes, hx, hy, 0.0, FACE_HOLE_D_MM)
    extrude_cut(comp_def, sk_face_holes.Profiles.AddForSolid(), depth_mm=None)
    step_refresh(inv, doc, fit=True, pause_sec=0.7)

    # Bước 4: Cắt 4x lỗ Ø3.5 mm trên mặt đế (30 x 24 mm)
    print(f"[4/5] Cắt 4x lỗ Ø{BASE_HOLE_D_MM} mm mặt đế ({BASE_PITCH_X_MM} x {BASE_PITCH_Z_MM} mm)...")
    sk_base_holes = comp_def.Sketches.Add(xz_plane)
    for sx in (-1.0, +1.0):
        for sz in (-1.0, +1.0):
            bx = sx * (BASE_PITCH_X_MM / 2.0)
            bz = BASE_Z_MID_MM + sz * (BASE_PITCH_Z_MM / 2.0)
            _add_circle_3d(inv, sk_base_holes, bx, 0.0, bz, BASE_HOLE_D_MM)
    extrude_cut(comp_def, sk_base_holes.Profiles.AddForSolid(), depth_mm=None)
    step_refresh(inv, doc, fit=True, pause_sec=0.7)

    # Bước 5: Gán ngoại quan kim loại sơn tĩnh điện đen & kiểm tra
    print("[5/5] Gán ngoại quan kim loại sơn đen & kiểm tra kích thước...")
    app_name = _apply_black_metal_appearance(inv, doc)
    print(f"      Ngoại quan áp dụng: {app_name or 'Mặc định Inventor'}")
    _set_iso_view(inv)
    step_refresh(inv, doc, fit=True, pause_sec=0.4)

    solid_count = comp_def.SurfaceBodies.Count
    bbox = get_bounding_box_mm(comp_def)
    print(f"Số khối Solid    : {solid_count}")
    print(f"BoundingBox (mm) : {bbox[0]} x {bbox[1]} x {bbox[2]} mm")

    if solid_count != 1:
        raise RuntimeError(f"Số khối solid không hợp lệ: {solid_count} != 1")

    if not (
        math.isclose(bbox[0], WIDTH_MM, abs_tol=0.05)
        and math.isclose(bbox[1], HEIGHT_MM, abs_tol=0.05)
        and math.isclose(bbox[2], BASE_LEN_MM, abs_tol=0.05)
    ):
        raise RuntimeError(
            f"BoundingBox sai lệch: {bbox} != ({WIDTH_MM}, {HEIGHT_MM}, {BASE_LEN_MM})"
        )

    draft_path = save_draft(doc, "JGB37_520_Mount", versioned=True)
    preview_path = capture_viewport(inv, "JGB37_520_Mount_preview.png", width=1280, height=720)
    final_path = save_final(doc, "JGB37_520_Mount.ipt", save_copy_only=False)

    print("=== KẾT QUẢ XUẤT FILE ===")
    print(f"Bản nháp (.ipt)  : {draft_path} ({draft_path.stat().st_size} bytes)")
    print(f"Ảnh preview      : {preview_path} ({preview_path.stat().st_size} bytes)")
    print(f"Bản chính (.ipt) : {final_path} ({final_path.stat().st_size} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(build_jgb37_520_mount())
