"""
Tự động vẽ trực quan Trục thép inox nối 2 bánh trước (Ø8.0 x 345.0 mm)
trên Autodesk Inventor 2027.

Quy trình thực hiện:
- Làm việc 100% bằng đơn vị mm qua `cad/scripts/inventor_bridge.py`.
- Chiều dài 345.0 mm (đối xứng Z = -172.5..+172.5 mm) khớp số đo thực tế trong
  `Robot_Harvester_Base_Arm.iam` (2 mặt ngoài FrontWheel phủ bì 320.0 mm, chừa
  12.5 mm/đầu gắn `Shaft_Collar_8mm.ipt` dày 7.0 mm, dư 5.3 mm/đầu ngậm vít M4;
  phía trong đệm `2× Washer_M8_14x1.5.ipt` = 3.0 mm/bên giữa Base và ca trong `608ZZ`).
- Có vát mép 0.8 mm ở 2 đầu trục chống xước bạc đạn `608ZZ`.
- Lưu bản nháp vào `cad/drafts/ipt/Front_Axle_Shaft_8mm_vN.ipt`, ảnh preview vào
  `cad/media/Front_Axle_Shaft_8mm_preview.png`, và bản chính vào
  `Inventor/Front_Axle_Shaft_8mm.ipt`.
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
    _from_db_len,
    add_circle,
    add_user_param,
    capture_viewport,
    connect_inventor,
    ensure_cad_dirs,
    extrude_join,
    get_bounding_box_mm,
    new_part_mm,
    save_draft,
    save_final,
    step_refresh,
)

# ==============================================================================
# THÔNG SỐ TRỤC THÉP BÁNH TRƯỚC Ø8 MM (100% ĐƠN VỊ MM)
# ==============================================================================

SHAFT_D_MM = 8.0
SHAFT_LEN_MM = 345.0
CHAMFER_END_MM = 0.8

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


def _chamfer_both_ends(inv: Any, comp_def: Any) -> int:
    body = comp_def.SurfaceBodies.Item(1)
    edge_col = inv.TransientObjects.CreateEdgeCollection()
    target_r = SHAFT_D_MM / 2.0
    target_z = SHAFT_LEN_MM / 2.0
    tol = 0.05

    for edge in body.Edges:
        try:
            geom = edge.Geometry
            r = _from_db_len(geom.Radius)
            cz = _from_db_len(geom.Center.Z)
        except Exception:
            continue
        if math.isclose(r, target_r, abs_tol=tol) and math.isclose(abs(cz), target_z, abs_tol=tol):
            edge_col.Add(edge)

    if edge_col.Count == 0:
        return 0

    try:
        comp_def.Features.ChamferFeatures.AddUsingDistance(
            edge_col, f"{CHAMFER_END_MM} mm", False, False, False
        )
    except Exception:
        comp_def.Features.ChamferFeatures.AddUsingDistance(edge_col, f"{CHAMFER_END_MM} mm")
    return edge_col.Count


def build_front_axle_shaft() -> int:
    ensure_cad_dirs()
    print("=== VẼ TRỰC TIẾP TRỤC THÉP NỐI 2 BÁNH TRƯỚC Ø8 MM TRÊN INVENTOR 2027 (100% MM) ===")

    inv = connect_inventor(visible=True, launch_if_closed=True)
    doc = new_part_mm(inv)
    comp_def = doc.ComponentDefinition
    xy_plane = comp_def.WorkPlanes.Item("XY Plane")

    add_user_param(comp_def, "Shaft_Diameter", SHAFT_D_MM, "Đường kính trục thép (mm)")
    add_user_param(comp_def, "Shaft_Length", SHAFT_LEN_MM, "Chiều dài tổng trục nối 2 bánh trước (mm)")
    add_user_param(comp_def, "End_Chamfer", CHAMFER_END_MM, "Vát mép 2 đầu trục (mm)")

    _set_iso_view(inv)

    # Bước 1: Đùn trục tròn Ø8.0 x 345.0 mm đối xứng quanh XY Plane
    print(f"[1/3] Dựng trục thép tròn Ø{SHAFT_D_MM} x {SHAFT_LEN_MM} mm (đối xứng)...")
    sk = comp_def.Sketches.Add(xy_plane)
    add_circle(sk, 0.0, 0.0, SHAFT_D_MM)
    prof = sk.Profiles.AddForSolid()
    extrude_join(comp_def, prof, SHAFT_LEN_MM, symmetric=True)
    _set_iso_view(inv)
    step_refresh(inv, doc, fit=True, pause_sec=0.8)

    # Bước 2: Vát mép 0.8 mm ở 2 đầu trục
    print(f"[2/3] Vát mép {CHAMFER_END_MM} mm tại 2 đầu trục...")
    try:
        cnt = _chamfer_both_ends(inv, comp_def)
        print(f"      Đã vát mép {cnt} đầu trục.")
    except Exception as exc:
        print(f"WARNING: Không thể Chamfer tự động ({exc}); vẫn giữ mô hình.")
    step_refresh(inv, doc, fit=True, pause_sec=0.6)

    # Bước 3: Gán ngoại quan thép Inox
    print("[3/3] Gán ngoại quan thép Inox & kiểm tra kích thước...")
    app_name = _apply_stainless_appearance(inv, doc)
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
        math.isclose(bbox[0], SHAFT_D_MM, abs_tol=0.05)
        and math.isclose(bbox[1], SHAFT_D_MM, abs_tol=0.05)
        and math.isclose(bbox[2], SHAFT_LEN_MM, abs_tol=0.05)
    ):
        raise RuntimeError(
            f"BoundingBox sai lệch: {bbox} != ({SHAFT_D_MM}, {SHAFT_D_MM}, {SHAFT_LEN_MM})"
        )

    draft_path = save_draft(doc, "Front_Axle_Shaft_8mm", versioned=True)
    preview_path = capture_viewport(inv, "Front_Axle_Shaft_8mm_preview.png", width=1280, height=720)
    final_path = save_final(doc, "Front_Axle_Shaft_8mm.ipt", save_copy_only=False)

    print("=== KẾT QUẢ XUẤT FILE ===")
    print(f"Bản nháp (.ipt)  : {draft_path} ({draft_path.stat().st_size} bytes)")
    print(f"Ảnh preview      : {preview_path} ({preview_path.stat().st_size} bytes)")
    print(f"Bản chính (.ipt) : {final_path} ({final_path.stat().st_size} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(build_front_axle_shaft())
