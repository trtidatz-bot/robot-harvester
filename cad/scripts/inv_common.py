"""
Tiện ích dùng chung (100% đơn vị mm) cho các lô vẽ tự động linh kiện COTS
trên Autodesk Inventor 2027.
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
    K_CUT_OPERATION,
    K_JOIN_OPERATION,
    K_NEGATIVE_EXTENT_DIRECTION,
    K_POSITIVE_EXTENT_DIRECTION,
    _db_len,
    add_circle,
    capture_viewport,
    ensure_cad_dirs,
    extrude_cut,
    get_bounding_box_mm,
    pt2d,
    pt3d,
    save_draft,
    save_final,
    step_refresh,
)

K_ISO_TOP_RIGHT_VIEW = 10759


def set_iso_view(inv: Any) -> None:
    """Đặt góc nhìn 3D Isometric và Fit toàn bộ chi tiết."""
    try:
        view = inv.ActiveView
        if view is not None:
            cam = view.Camera
            cam.ViewOrientationType = K_ISO_TOP_RIGHT_VIEW
            cam.Apply()
            view.Fit(True)
    except Exception:
        pass


def apply_appearance(inv: Any, doc: Any, candidates: list[str]) -> str | None:
    """Thử gán ngoại quan theo danh sách ưu tiên từ tài liệu hoặc thư viện Inventor."""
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


def get_xy_plane_at(comp_def: Any, z_mm: float) -> Any:
    """Lấy XY Plane tại Z = 0 hoặc tạo WorkPlane song song tại cao độ z_mm (ẩn khỏi viewport)."""
    xy_plane = comp_def.WorkPlanes.Item("XY Plane")
    if abs(z_mm) < 1e-6:
        return xy_plane
    wp = comp_def.WorkPlanes.AddByPlaneAndOffset(xy_plane, _db_len(z_mm))
    wp.Visible = False
    return wp


def draw_closed_polygon_2d(inv: Any, sketch: Any, pts_xy_mm: list[tuple[float, float]]) -> None:
    """Vẽ đa giác 2D khép kín tuyệt đối bằng StartSketchPoint/EndSketchPoint."""
    if len(pts_xy_mm) < 3:
        raise ValueError("Đa giác cần ít nhất 3 đỉnh.")
    pts = [pt2d(inv, x, y) for x, y in pts_xy_mm]
    first_line = sketch.SketchLines.AddByTwoPoints(pts[0], pts[1])
    prev_line = first_line
    for idx in range(1, len(pts) - 1):
        prev_line = sketch.SketchLines.AddByTwoPoints(prev_line.EndSketchPoint, pts[idx + 1])
    sketch.SketchLines.AddByTwoPoints(prev_line.EndSketchPoint, first_line.StartSketchPoint)


def extrude_box(
    inv: Any,
    comp_def: Any,
    x0_mm: float,
    x1_mm: float,
    y0_mm: float,
    y1_mm: float,
    z0_mm: float,
    z1_mm: float,
) -> Any:
    """Đùn khối hộp chữ nhật từ [z0_mm -> z1_mm] với biên dạng [x0..x1, y0..y1] (mm)."""
    dz = z1_mm - z0_mm
    if abs(dz) < 1e-6:
        raise ValueError("Chiều cao đùn hộp phải khác 0.")
    plane = get_xy_plane_at(comp_def, z0_mm)
    sk = comp_def.Sketches.Add(plane)
    sk.SketchLines.AddAsTwoPointRectangle(pt2d(inv, x0_mm, y0_mm), pt2d(inv, x1_mm, y1_mm))
    prof = sk.Profiles.AddForSolid()
    direction = K_POSITIVE_EXTENT_DIRECTION if dz > 0 else K_NEGATIVE_EXTENT_DIRECTION
    ext_def = comp_def.Features.ExtrudeFeatures.CreateExtrudeDefinition(prof, K_JOIN_OPERATION)
    ext_def.SetDistanceExtent(_db_len(abs(dz)), direction)
    return comp_def.Features.ExtrudeFeatures.Add(ext_def)


def extrude_cyl(
    inv: Any,
    comp_def: Any,
    cx_mm: float,
    cy_mm: float,
    d_mm: float,
    z0_mm: float,
    z1_mm: float,
) -> Any:
    """Đùn khối trụ tròn đường kính d_mm tại tâm (cx_mm, cy_mm) từ z0_mm -> z1_mm."""
    dz = z1_mm - z0_mm
    if abs(dz) < 1e-6:
        raise ValueError("Chiều cao đùn trụ phải khác 0.")
    plane = get_xy_plane_at(comp_def, z0_mm)
    sk = comp_def.Sketches.Add(plane)
    add_circle(sk, cx_mm, cy_mm, d_mm)
    prof = sk.Profiles.AddForSolid()
    direction = K_POSITIVE_EXTENT_DIRECTION if dz > 0 else K_NEGATIVE_EXTENT_DIRECTION
    ext_def = comp_def.Features.ExtrudeFeatures.CreateExtrudeDefinition(prof, K_JOIN_OPERATION)
    ext_def.SetDistanceExtent(_db_len(abs(dz)), direction)
    return comp_def.Features.ExtrudeFeatures.Add(ext_def)


def extrude_annulus(
    inv: Any,
    comp_def: Any,
    cx_mm: float,
    cy_mm: float,
    od_mm: float,
    id_mm: float,
    z0_mm: float,
    z1_mm: float,
) -> Any:
    """Đùn vành khuyên đồng tâm (od_mm, id_mm) từ z0_mm -> z1_mm."""
    dz = z1_mm - z0_mm
    if abs(dz) < 1e-6:
        raise ValueError("Chiều cao đùn vành phải khác 0.")
    plane = get_xy_plane_at(comp_def, z0_mm)
    sk = comp_def.Sketches.Add(plane)
    add_circle(sk, cx_mm, cy_mm, od_mm)
    add_circle(sk, cx_mm, cy_mm, id_mm)
    prof = sk.Profiles.AddForSolid()
    direction = K_POSITIVE_EXTENT_DIRECTION if dz > 0 else K_NEGATIVE_EXTENT_DIRECTION
    ext_def = comp_def.Features.ExtrudeFeatures.CreateExtrudeDefinition(prof, K_JOIN_OPERATION)
    ext_def.SetDistanceExtent(_db_len(abs(dz)), direction)
    return comp_def.Features.ExtrudeFeatures.Add(ext_def)


def cut_cyl_holes_xy(
    inv: Any,
    comp_def: Any,
    holes_xy_d_mm: list[tuple[float, float, float]],
) -> Any:
    """Cắt xuyên suốt (ThroughAll) danh sách lỗ tròn (cx, cy, d_mm) từ XY Plane."""
    if not holes_xy_d_mm:
        return None
    xy_plane = comp_def.WorkPlanes.Item("XY Plane")
    sk = comp_def.Sketches.Add(xy_plane)
    for cx, cy, d_mm in holes_xy_d_mm:
        add_circle(sk, cx, cy, d_mm)
    prof = sk.Profiles.AddForSolid()
    return extrude_cut(comp_def, prof, depth_mm=None)


def cut_cyl_holes_at_z(
    inv: Any,
    comp_def: Any,
    z_mm: float,
    holes_xy_d_mm: list[tuple[float, float, float]],
    depth_mm: float,
    inward_negative_z: bool = True,
) -> Any:
    """Cắt lỗ tròn (cx, cy, d_mm) từ mặt z_mm vào sâu depth_mm."""
    if not holes_xy_d_mm:
        return None
    plane = get_xy_plane_at(comp_def, z_mm)
    sk = comp_def.Sketches.Add(plane)
    for cx, cy, d_mm in holes_xy_d_mm:
        add_circle(sk, cx, cy, d_mm)
    prof = sk.Profiles.AddForSolid()
    direction = (
        K_NEGATIVE_EXTENT_DIRECTION if inward_negative_z else K_POSITIVE_EXTENT_DIRECTION
    )
    ext_def = comp_def.Features.ExtrudeFeatures.CreateExtrudeDefinition(prof, K_CUT_OPERATION)
    ext_def.SetDistanceExtent(_db_len(depth_mm), direction)
    return comp_def.Features.ExtrudeFeatures.Add(ext_def)


def cut_box(
    inv: Any,
    comp_def: Any,
    x0_mm: float,
    x1_mm: float,
    y0_mm: float,
    y1_mm: float,
    z0_mm: float,
    z1_mm: float,
) -> Any:
    """Cắt hốc hình chữ nhật từ z0_mm -> z1_mm."""
    dz = z1_mm - z0_mm
    plane = get_xy_plane_at(comp_def, z0_mm)
    sk = comp_def.Sketches.Add(plane)
    sk.SketchLines.AddAsTwoPointRectangle(pt2d(inv, x0_mm, y0_mm), pt2d(inv, x1_mm, y1_mm))
    prof = sk.Profiles.AddForSolid()
    direction = K_POSITIVE_EXTENT_DIRECTION if dz > 0 else K_NEGATIVE_EXTENT_DIRECTION
    ext_def = comp_def.Features.ExtrudeFeatures.CreateExtrudeDefinition(prof, K_CUT_OPERATION)
    ext_def.SetDistanceExtent(_db_len(abs(dz)), direction)
    return comp_def.Features.ExtrudeFeatures.Add(ext_def)


def finalize_part(
    inv: Any,
    doc: Any,
    stem: str,
    expected_bbox_mm: tuple[float, float, float],
    tol_mm: float = 0.25,
    close_after: bool = True,
) -> dict[str, Any]:
    """
    Kiểm tra Solid & BoundingBox (mm), lưu nháp `cad/drafts/ipt/`, chụp ảnh
    `cad/media/`, và lưu bản chính `Inventor/<stem>.ipt`.
    """
    ensure_cad_dirs()
    comp_def = doc.ComponentDefinition
    set_iso_view(inv)
    step_refresh(inv, doc, fit=True, pause_sec=0.25)

    solid_count = comp_def.SurfaceBodies.Count
    bbox = get_bounding_box_mm(comp_def)
    if solid_count != 1:
        raise RuntimeError(f"[{stem}] Số khối solid không hợp lệ: {solid_count} != 1")

    for actual, exp, axis in zip(bbox, expected_bbox_mm, ("X", "Y", "Z")):
        if not math.isclose(actual, exp, abs_tol=tol_mm):
            raise RuntimeError(
                f"[{stem}] BoundingBox trục {axis} sai lệch: {actual} != {exp} (bbox={bbox})"
            )

    draft_path = save_draft(doc, stem, versioned=True)
    preview_path = capture_viewport(inv, f"{stem}_preview.png", width=960, height=640)
    final_path = save_final(doc, f"{stem}.ipt", save_copy_only=False)

    print(
        f"  OK {stem:<28} | Solid=1 | BBox={bbox[0]}x{bbox[1]}x{bbox[2]} mm | "
        f"Final={final_path.stat().st_size} B"
    )
    if close_after:
        try:
            doc.Close(True)
        except Exception:
            pass

    return {
        "stem": stem,
        "bbox_mm": bbox,
        "draft": draft_path,
        "preview": preview_path,
        "final": final_path,
    }
