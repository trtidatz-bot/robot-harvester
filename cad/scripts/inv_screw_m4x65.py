"""
Tự động vẽ trực quan Ốc lục giác chìm đầu trụ Inox 304 M4 x 65 mm (ISO 4762)
trên Autodesk Inventor 2027.

Quy trình thực hiện:
- Làm việc 100% bằng đơn vị mm qua `cad/scripts/inventor_bridge.py`.
- Khớp số đo thực tế từ `BackWheel.ipt` (dài 74 mm, bậc đầu 3 mm, hốc lục giác 10 mm
  -> thành nhựa 61 mm) và `MoiNoi.ipt` (lỗ ren M4 sâu 6 mm):
  - Thân ốc 65.0 mm xuyên hết 61 mm nhựa và ăn sâu 4.0 mm ren đồng (dư 2.0 mm an toàn).
  - Đầu trụ Ø7.0 x 4.0 mm đùn lên +Z, lọt gọn hốc giấu đầu Ø8.0 mm của `BackWheel.ipt`.
  - Lục giác chìm khóa s = 3.0 mm, sâu 2.3 mm tại đỉnh đầu ốc.
- Lưu bản nháp vào `cad/drafts/ipt/Screw_M4x65_vN.ipt`, ảnh preview vào
  `cad/media/Screw_M4x65_preview.png`, và bản chính vào `Inventor/Screw_M4x65.ipt`.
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
    K_JOIN_OPERATION,
    K_NEGATIVE_EXTENT_DIRECTION,
    _db_len,
    _from_db_len,
    add_circle,
    add_user_param,
    capture_viewport,
    connect_inventor,
    ensure_cad_dirs,
    extrude_cut,
    extrude_join,
    get_bounding_box_mm,
    new_part_mm,
    pt2d,
    save_draft,
    save_final,
    step_refresh,
)

# ==============================================================================
# THÔNG SỐ CHUẨN ISO 4762 M4 x 65 MM (100% ĐƠN VỊ MM)
# ==============================================================================

SHANK_D_MM = 4.0
SHANK_LEN_MM = 65.0
HEAD_D_MM = 7.0
HEAD_H_MM = 4.0
HEX_S_MM = 3.0            # Kích thước khóa lục giác 3 mm (flat-to-flat)
HEX_DEPTH_MM = 2.3
CHAMFER_TIP_MM = 0.4
CHAMFER_HEAD_MM = 0.3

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


def _apply_stainless_appearance(inv: Any, doc: Any) -> str | None:
    candidates = [
        "Stainless Steel - Brushed",
        "Stainless Steel",
        "Steel - Polished",
        "Steel, Polished",
        "Steel",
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


def _draw_regular_hex(inv: Any, sketch: Any, s_mm: float) -> None:
    """Vẽ lục giác đều tâm (0,0) khép kín tuyệt đối (chia sẻ SketchPoint tại đỉnh)."""
    circum_r = (s_mm / 2.0) / math.cos(math.radians(30.0))
    pts = [
        pt2d(
            inv,
            circum_r * math.cos(math.radians(60.0 * i)),
            circum_r * math.sin(math.radians(60.0 * i)),
        )
        for i in range(6)
    ]
    first_line = sketch.SketchLines.AddByTwoPoints(pts[0], pts[1])
    prev_line = first_line
    for i in range(1, 5):
        prev_line = sketch.SketchLines.AddByTwoPoints(prev_line.EndSketchPoint, pts[i + 1])
    sketch.SketchLines.AddByTwoPoints(prev_line.EndSketchPoint, first_line.StartSketchPoint)


def _chamfer_circle_edge(
    inv: Any, comp_def: Any, radius_mm: float, z_mm: float, chamfer_mm: float
) -> bool:
    body = comp_def.SurfaceBodies.Item(1)
    edge_col = inv.TransientObjects.CreateEdgeCollection()
    tol = 0.05
    for edge in body.Edges:
        try:
            geom = edge.Geometry
            r = _from_db_len(geom.Radius)
            cz = _from_db_len(geom.Center.Z)
        except Exception:
            continue
        if math.isclose(r, radius_mm, abs_tol=tol) and math.isclose(cz, z_mm, abs_tol=tol):
            edge_col.Add(edge)
            break

    if edge_col.Count == 0:
        return False

    try:
        comp_def.Features.ChamferFeatures.AddUsingDistance(
            edge_col, f"{chamfer_mm} mm", False, False, False
        )
    except Exception:
        comp_def.Features.ChamferFeatures.AddUsingDistance(edge_col, f"{chamfer_mm} mm")
    return True


def build_screw_m4x65() -> int:
    ensure_cad_dirs()
    print("=== VẼ TRỰC TIẾP ỐC LỤC GIÁC CHÌM M4 x 65 MM TRÊN INVENTOR 2027 (100% MM) ===")

    inv = connect_inventor(visible=True, launch_if_closed=True)
    doc = new_part_mm(inv)
    comp_def = doc.ComponentDefinition
    xy_plane = comp_def.WorkPlanes.Item("XY Plane")

    add_user_param(comp_def, "Screw_Shank_D", SHANK_D_MM, "Đường kính thân ren M4 (mm)")
    add_user_param(comp_def, "Screw_Length", SHANK_LEN_MM, "Chiều dài thân ốc (mm)")
    add_user_param(comp_def, "Head_D", HEAD_D_MM, "Đường kính đầu trụ (mm)")
    add_user_param(comp_def, "Head_H", HEAD_H_MM, "Chiều cao đầu trụ (mm)")
    add_user_param(comp_def, "Hex_Socket_S", HEX_S_MM, "Khóa lục giác chìm (mm)")
    add_user_param(comp_def, "Hex_Depth", HEX_DEPTH_MM, "Chiều sâu lỗ lục giác (mm)")

    _set_iso_view(inv)

    # Bước 1: Dựng đầu trụ Ø7.0 x 4.0 mm (+Z)
    print(f"[1/5] Dựng đầu trụ Ø{HEAD_D_MM} x {HEAD_H_MM} mm (+Z)...")
    sk_head = comp_def.Sketches.Add(xy_plane)
    add_circle(sk_head, 0.0, 0.0, HEAD_D_MM)
    prof_head = sk_head.Profiles.AddForSolid()
    extrude_join(comp_def, prof_head, HEAD_H_MM, symmetric=False)
    _set_iso_view(inv)
    step_refresh(inv, doc, fit=True, pause_sec=0.7)

    # Bước 2: Dựng thân ốc Ø4.0 x 65.0 mm (-Z)
    print(f"[2/5] Dựng thân ốc Ø{SHANK_D_MM} x {SHANK_LEN_MM} mm (-Z)...")
    sk_shank = comp_def.Sketches.Add(xy_plane)
    add_circle(sk_shank, 0.0, 0.0, SHANK_D_MM)
    prof_shank = sk_shank.Profiles.AddForSolid()
    ext_def = comp_def.Features.ExtrudeFeatures.CreateExtrudeDefinition(
        prof_shank, K_JOIN_OPERATION
    )
    ext_def.SetDistanceExtent(_db_len(SHANK_LEN_MM), K_NEGATIVE_EXTENT_DIRECTION)
    comp_def.Features.ExtrudeFeatures.Add(ext_def)
    step_refresh(inv, doc, fit=True, pause_sec=0.7)

    # Bước 3: Cắt hốc lục giác chìm 3.0 mm tại đỉnh đầu ốc (Z = +4.0 mm)
    print(f"[3/5] Cắt hốc lục giác chìm s={HEX_S_MM} mm, sâu {HEX_DEPTH_MM} mm...")
    head_top_plane = comp_def.WorkPlanes.AddByPlaneAndOffset(xy_plane, _db_len(HEAD_H_MM))
    head_top_plane.Visible = False
    sk_hex = comp_def.Sketches.Add(head_top_plane)
    _draw_regular_hex(inv, sk_hex, HEX_S_MM)
    prof_hex = sk_hex.Profiles.AddForSolid()
    extrude_cut(comp_def, prof_hex, depth_mm=HEX_DEPTH_MM)
    step_refresh(inv, doc, fit=True, pause_sec=0.7)

    # Bước 4: Vát mép mũi ốc và đỉnh đầu ốc
    print("[4/5] Vát mép mũi vít và đỉnh đầu ốc...")
    try:
        tip_ok = _chamfer_circle_edge(
            inv, comp_def, SHANK_D_MM / 2.0, -SHANK_LEN_MM, CHAMFER_TIP_MM
        )
        head_ok = _chamfer_circle_edge(
            inv, comp_def, HEAD_D_MM / 2.0, HEAD_H_MM, CHAMFER_HEAD_MM
        )
        print(f"      Chamfer mũi={tip_ok}, đỉnh đầu={head_ok}")
    except Exception as exc:
        print(f"WARNING: Không thể Chamfer tự động ({exc}); vẫn giữ mô hình.")
    step_refresh(inv, doc, fit=True, pause_sec=0.6)

    # Bước 5: Gán ngoại quan Inox 304
    print("[5/5] Gán ngoại quan thép Inox 304 & kiểm tra kích thước...")
    app_name = _apply_stainless_appearance(inv, doc)
    print(f"      Ngoại quan áp dụng: {app_name or 'Mặc định Inventor'}")
    _set_iso_view(inv)
    step_refresh(inv, doc, fit=True, pause_sec=0.4)

    solid_count = comp_def.SurfaceBodies.Count
    bbox = get_bounding_box_mm(comp_def)
    total_len = HEAD_H_MM + SHANK_LEN_MM
    print(f"Số khối Solid    : {solid_count}")
    print(f"BoundingBox (mm) : {bbox[0]} x {bbox[1]} x {bbox[2]} mm")

    if solid_count != 1:
        raise RuntimeError(f"Số khối solid không hợp lệ: {solid_count} != 1")

    if not (
        math.isclose(bbox[0], HEAD_D_MM, abs_tol=0.05)
        and math.isclose(bbox[1], HEAD_D_MM, abs_tol=0.05)
        and math.isclose(bbox[2], total_len, abs_tol=0.05)
    ):
        raise RuntimeError(
            f"BoundingBox sai lệch: {bbox} != ({HEAD_D_MM}, {HEAD_D_MM}, {total_len})"
        )

    draft_path = save_draft(doc, "Screw_M4x65", versioned=True)
    preview_path = capture_viewport(inv, "Screw_M4x65_preview.png", width=1280, height=720)
    final_path = save_final(doc, "Screw_M4x65.ipt", save_copy_only=False)

    print("=== KẾT QUẢ XUẤT FILE ===")
    print(f"Bản nháp (.ipt)  : {draft_path} ({draft_path.stat().st_size} bytes)")
    print(f"Ảnh preview      : {preview_path} ({preview_path.stat().st_size} bytes)")
    print(f"Bản chính (.ipt) : {final_path} ({final_path.stat().st_size} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(build_screw_m4x65())
