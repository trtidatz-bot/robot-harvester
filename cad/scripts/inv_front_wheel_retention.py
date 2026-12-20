"""
Tự động vẽ trực quan 2 chi tiết cố định bánh trước trục Ø8 mm trên Autodesk Inventor 2027 (100% mm):
1. Shaft_Collar_8mm.ipt  : Vòng khóa trục vít me 8mm (mã Thegioiic IC37256,
                           ID 8.0 x OD 14.0 x dày 7.0 mm, lỗ vít cấy M4 hướng kính + vít lục giác chìm âm).
2. Washer_M8_14x1.5.ipt  : Long đền phẳng nhỏ inox M8 đệm trong giữa Base và ca trong 608ZZ
                           (ID 8.4 x OD 14.0 x dày 1.5 mm, bắt buộc OD <= 16 mm để không cạ ca ngoài 608ZZ).

Đầu ra:
- Bản nháp : `cad/drafts/ipt/Shaft_Collar_8mm_vN.ipt`, `cad/drafts/ipt/Washer_M8_14x1.5_vN.ipt`
- Ảnh 3D   : `cad/media/Shaft_Collar_8mm_preview.png`, `cad/media/Washer_M8_14x1.5_preview.png` (1280x720)
- Bản chính: `Inventor/Shaft_Collar_8mm.ipt`, `Inventor/Washer_M8_14x1.5.ipt`
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Any

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from inv_common import apply_appearance, set_iso_view  # noqa: E402
from inv_curve_helpers import get_xz_plane_at  # noqa: E402
from inventor_bridge import (  # noqa: E402
    K_CUT_OPERATION,
    K_JOIN_OPERATION,
    K_SYMMETRIC_EXTENT_DIRECTION,
    _db_len,
    _from_db_len,
    add_circle,
    add_user_param,
    capture_viewport,
    connect_inventor,
    ensure_cad_dirs,
    extrude_join,
    get_bounding_box_mm,
    new_part_mm,
    pt3d,
    save_draft,
    save_final,
    step_refresh,
)

# ==============================================================================
# THÔNG SỐ HÌNH HỌC CHUẨN (100% ĐƠN VỊ MM)
# ==============================================================================

COLLAR_ID_MM = 8.0
COLLAR_OD_MM = 14.0
COLLAR_THICKNESS_MM = 7.0
COLLAR_CHAMFER_MM = 0.4
COLLAR_SETSCREW_HOLE_D_MM = 3.4
COLLAR_SETSCREW_BODY_D_MM = 3.6
COLLAR_HEX_SOCKET_AF_MM = 2.0

WASHER_ID_MM = 8.4
WASHER_OD_MM = 14.0
WASHER_THICKNESS_MM = 1.5
WASHER_CHAMFER_MM = 0.2

STEEL_APPEARANCES = [
    "Stainless Steel - Brushed",
    "Stainless Steel",
    "Steel - Polished",
    "Steel, Polished",
    "Steel",
]


def _chamfer_ring_faces(
    inv: Any,
    comp_def: Any,
    radii_mm: tuple[float, ...],
    half_len_mm: float,
    chamfer_mm: float,
) -> int:
    """Vát mép các cạnh tròn tại 2 mặt đầu đối xứng Z = ±half_len_mm."""
    body = comp_def.SurfaceBodies.Item(1)
    edge_col = inv.TransientObjects.CreateEdgeCollection()
    tol = 0.05

    for edge in body.Edges:
        try:
            geom = edge.Geometry
            r_mm = _from_db_len(geom.Radius)
            cz_mm = _from_db_len(geom.Center.Z)
        except Exception:
            continue
        if math.isclose(abs(cz_mm), half_len_mm, abs_tol=tol) and any(
            math.isclose(r_mm, target_r, abs_tol=tol) for target_r in radii_mm
        ):
            edge_col.Add(edge)

    if edge_col.Count == 0:
        return 0

    try:
        comp_def.Features.ChamferFeatures.AddUsingDistance(
            edge_col, f"{chamfer_mm} mm", False, False, False
        )
    except Exception:
        comp_def.Features.ChamferFeatures.AddUsingDistance(edge_col, f"{chamfer_mm} mm")
    return edge_col.Count


def build_shaft_collar_8mm(inv: Any) -> dict[str, Any]:
    """Dựng Shaft_Collar_8mm.ipt (Vòng khóa trục vít me 8mm IC37256)."""
    print("\n=== [1/2] VẼ VÒNG KHÓA TRỤC VÍT ME 8MM (IC37256) ===")
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    xy_plane = cd.WorkPlanes.Item("XY Plane")

    add_user_param(cd, "Collar_ID", COLLAR_ID_MM, "Đường kính lỗ trục (mm)")
    add_user_param(cd, "Collar_OD", COLLAR_OD_MM, "Đường kính ngoài vòng khóa (mm)")
    add_user_param(cd, "Collar_Thickness", COLLAR_THICKNESS_MM, "Bề dày vòng khóa (mm)")
    add_user_param(cd, "SetScrew_Hole_D", COLLAR_SETSCREW_HOLE_D_MM, "Lỗ ren vít cấy M4 (mm)")

    set_iso_view(inv)

    # 1) Thân trụ vòng khóa đối xứng quanh XY Plane (Z = -3.5 .. +3.5 mm)
    sk_body = cd.Sketches.Add(xy_plane)
    add_circle(sk_body, 0.0, 0.0, COLLAR_OD_MM)
    add_circle(sk_body, 0.0, 0.0, COLLAR_ID_MM)
    prof_body = sk_body.Profiles.AddForSolid()
    extrude_join(cd, prof_body, COLLAR_THICKNESS_MM, symmetric=True)
    set_iso_view(inv)
    step_refresh(inv, doc, fit=True, pause_sec=0.5)

    # 2) Vát mép 0.4 mm cạnh OD/ID ở 2 mặt đầu
    try:
        cnt = _chamfer_ring_faces(
            inv,
            cd,
            (COLLAR_OD_MM / 2.0, COLLAR_ID_MM / 2.0),
            COLLAR_THICKNESS_MM / 2.0,
            COLLAR_CHAMFER_MM,
        )
        print(f"  [Chamfer] Đã vát mép {cnt} cạnh tròn.")
    except Exception as exc:
        print(f"  [Chamfer] Bỏ qua ({exc}).")
    step_refresh(inv, doc, fit=True, pause_sec=0.4)

    # 3) Khoan lỗ vít cấy M4 xuyên thành +Y (từ Y=+3.8 mm tới Y=+7.5 mm)
    # Đặt mặt sketch tại Y=+5.65 mm rồi đùn cắt đối xứng 3.7 mm (cắt vùng Y=+3.8..+7.5 mm)
    pl_hole = get_xz_plane_at(cd, 5.65)
    sk_hole = cd.Sketches.Add(pl_hole)
    p_hole = sk_hole.ModelToSketchSpace(pt3d(inv, 0.0, 5.65, 0.0))
    add_circle(sk_hole, p_hole.X * 10.0, p_hole.Y * 10.0, COLLAR_SETSCREW_HOLE_D_MM)
    prof_hole = sk_hole.Profiles.AddForSolid()
    ext_cut = cd.Features.ExtrudeFeatures.CreateExtrudeDefinition(prof_hole, K_CUT_OPERATION)
    ext_cut.SetDistanceExtent(_db_len(3.7), K_SYMMETRIC_EXTENT_DIRECTION)
    cd.Features.ExtrudeFeatures.Add(ext_cut)

    # 4) Mô phỏng thân vít cấy M4 nằm âm trong thành (Y=+4.2..+6.5 mm, OD không vượt 14.0 mm)
    pl_screw = get_xz_plane_at(cd, 5.35)
    sk_screw = cd.Sketches.Add(pl_screw)
    p_scr = sk_screw.ModelToSketchSpace(pt3d(inv, 0.0, 5.35, 0.0))
    add_circle(sk_screw, p_scr.X * 10.0, p_scr.Y * 10.0, COLLAR_SETSCREW_BODY_D_MM)
    prof_screw = sk_screw.Profiles.AddForSolid()
    ext_scr = cd.Features.ExtrudeFeatures.CreateExtrudeDefinition(prof_screw, K_JOIN_OPERATION)
    ext_scr.SetDistanceExtent(_db_len(2.3), K_SYMMETRIC_EXTENT_DIRECTION)
    cd.Features.ExtrudeFeatures.Add(ext_scr)

    # Cắt hốc lục giác chìm 2.0 mm ở đầu ngoài vít (Y=+5.6..+6.8 mm)
    pl_hex = get_xz_plane_at(cd, 6.2)
    sk_hex = cd.Sketches.Add(pl_hex)
    p_hex = sk_hex.ModelToSketchSpace(pt3d(inv, 0.0, 6.2, 0.0))
    hex_r = (COLLAR_HEX_SOCKET_AF_MM / 2.0) / math.cos(math.radians(30.0))
    sk_hex.SketchLines.AddAsPolygon(
        6,
        inv.TransientGeometry.CreatePoint2d(p_hex.X, p_hex.Y),
        inv.TransientGeometry.CreatePoint2d(p_hex.X + _db_len(hex_r), p_hex.Y),
        True,
    )
    prof_hex = sk_hex.Profiles.AddForSolid()
    ext_hex = cd.Features.ExtrudeFeatures.CreateExtrudeDefinition(prof_hex, K_CUT_OPERATION)
    ext_hex.SetDistanceExtent(_db_len(1.4), K_SYMMETRIC_EXTENT_DIRECTION)
    cd.Features.ExtrudeFeatures.Add(ext_hex)

    applied = apply_appearance(inv, doc, STEEL_APPEARANCES)
    print(f"  [Appearance] {applied or 'Mặc định Inventor'}")
    set_iso_view(inv)
    step_refresh(inv, doc, fit=True, pause_sec=0.4)

    solid_count = cd.SurfaceBodies.Count
    bbox = get_bounding_box_mm(cd)
    print(f"  [Verify] Solids={solid_count} | BBox={bbox} mm")
    if solid_count != 1:
        raise RuntimeError(f"Shaft_Collar_8mm có {solid_count} khối solid != 1")
    expected = (COLLAR_OD_MM, COLLAR_OD_MM, COLLAR_THICKNESS_MM)
    if not all(math.isclose(a, b, abs_tol=0.05) for a, b in zip(bbox, expected)):
        raise RuntimeError(f"Shaft_Collar_8mm sai BoundingBox: {bbox} != {expected}")

    draft_path = save_draft(doc, "Shaft_Collar_8mm", versioned=True)
    preview_path = capture_viewport(inv, "Shaft_Collar_8mm_preview.png", width=1280, height=720)
    final_path = save_final(doc, "Shaft_Collar_8mm.ipt", save_copy_only=False)
    doc.Close(True)

    return {"draft": draft_path, "preview": preview_path, "final": final_path, "bbox": bbox}


def build_washer_m8(inv: Any) -> dict[str, Any]:
    """Dựng Washer_M8_14x1.5.ipt (Long đền phẳng nhỏ inox M8 ID 8.4 x OD 14.0 x 1.5 mm)."""
    print("\n=== [2/2] VẼ LONG ĐỀN PHẲNG NHỎ INOX M8 (ID 8.4 x OD 14.0 x 1.5 MM) ===")
    doc = new_part_mm(inv)
    cd = doc.ComponentDefinition
    xy_plane = cd.WorkPlanes.Item("XY Plane")

    add_user_param(cd, "Washer_ID", WASHER_ID_MM, "Đường kính lỗ trong M8 (mm)")
    add_user_param(cd, "Washer_OD", WASHER_OD_MM, "Đường kính ngoài (<= 16 mm tỳ ca trong 608ZZ)")
    add_user_param(cd, "Washer_Thickness", WASHER_THICKNESS_MM, "Bề dày mỗi long đền (mm)")

    set_iso_view(inv)

    sk = cd.Sketches.Add(xy_plane)
    add_circle(sk, 0.0, 0.0, WASHER_OD_MM)
    add_circle(sk, 0.0, 0.0, WASHER_ID_MM)
    prof = sk.Profiles.AddForSolid()
    extrude_join(cd, prof, WASHER_THICKNESS_MM, symmetric=True)
    set_iso_view(inv)
    step_refresh(inv, doc, fit=True, pause_sec=0.5)

    try:
        cnt = _chamfer_ring_faces(
            inv,
            cd,
            (WASHER_OD_MM / 2.0,),
            WASHER_THICKNESS_MM / 2.0,
            WASHER_CHAMFER_MM,
        )
        print(f"  [Chamfer] Đã vát mép {cnt} cạnh OD.")
    except Exception as exc:
        print(f"  [Chamfer] Bỏ qua ({exc}).")

    applied = apply_appearance(inv, doc, STEEL_APPEARANCES)
    print(f"  [Appearance] {applied or 'Mặc định Inventor'}")
    set_iso_view(inv)
    step_refresh(inv, doc, fit=True, pause_sec=0.4)

    solid_count = cd.SurfaceBodies.Count
    bbox = get_bounding_box_mm(cd)
    print(f"  [Verify] Solids={solid_count} | BBox={bbox} mm")
    if solid_count != 1:
        raise RuntimeError(f"Washer_M8_14x1.5 có {solid_count} khối solid != 1")
    expected = (WASHER_OD_MM, WASHER_OD_MM, WASHER_THICKNESS_MM)
    if not all(math.isclose(a, b, abs_tol=0.05) for a, b in zip(bbox, expected)):
        raise RuntimeError(f"Washer_M8_14x1.5 sai BoundingBox: {bbox} != {expected}")

    draft_path = save_draft(doc, "Washer_M8_14x1.5", versioned=True)
    preview_path = capture_viewport(inv, "Washer_M8_14x1.5_preview.png", width=1280, height=720)
    final_path = save_final(doc, "Washer_M8_14x1.5.ipt", save_copy_only=False)
    doc.Close(True)

    return {"draft": draft_path, "preview": preview_path, "final": final_path, "bbox": bbox}


def main() -> int:
    ensure_cad_dirs()
    inv = connect_inventor(visible=True, launch_if_closed=True)
    res_collar = build_shaft_collar_8mm(inv)
    res_washer = build_washer_m8(inv)

    print("\n=== KẾT QUẢ XUẤT FILE CỐ ĐỊNH BÁNH TRƯỚC ===")
    for name, res in (("Shaft_Collar_8mm.ipt", res_collar), ("Washer_M8_14x1.5.ipt", res_washer)):
        print(
            f"- {name}: BBox={res['bbox']} mm | "
            f"Final={res['final']} ({res['final'].stat().st_size} B) | "
            f"PNG={res['preview'].name}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
