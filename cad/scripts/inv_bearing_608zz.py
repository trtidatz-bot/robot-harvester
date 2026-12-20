"""
Tự động vẽ trực quan Bạc đạn 608ZZ (ID 8 mm x OD 22 mm x B 7 mm) trên Autodesk Inventor 2027.

Quy trình thực hiện:
- Làm việc 100% bằng đơn vị mm thông qua `cad/scripts/inventor_bridge.py`.
- Hiển thị từng bước dựng hình trực tiếp trên cửa sổ Autodesk Inventor 2027:
  1. Vòng ngoài (Outer Ring)
  2. Vòng trong (Inner Ring)
  3. Hai nắp chắn bụi kim loại ZZ thụt mặt 0.45 mm (gắn liền 1 khối solid sạch)
  4. Vát mép Chamfer 0.3 mm trên 4 cạnh tròn OD/ID
  5. Gán ngoại quan kim loại thép (Steel)
- Lưu bản nháp tại `cad/drafts/ipt/Bearing_608ZZ_vN.ipt`, ảnh preview tại
  `cad/media/Bearing_608ZZ_preview.png`, kiểm tra BoundingBox (22 x 22 x 7 mm),
  và lưu bản chính hoàn chỉnh tại `Inventor/Bearing_608ZZ.ipt`.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Any

# Đảm bảo import được `inventor_bridge` khi chạy từ mọi working directory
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
# THÔNG SỐ CHUẨN ISO BẠC ĐẠN 608ZZ (100% ĐƠN VỊ MM)
# ==============================================================================

ID_MM = 8.0               # Đường kính lỗ trục
OD_MM = 22.0              # Đường kính ngoài (khớp hốc Ø22.2 mm của FrontWheel.ipt)
WIDTH_MM = 7.0            # Bề dày (khớp độ sâu 7.2 mm của FrontWheel.ipt)
INNER_RING_OD_MM = 12.1   # Đường kính ngoài vòng trong (khớp gờ đệm 11.5 mm)
OUTER_RING_ID_MM = 18.9   # Đường kính trong vòng ngoài
SHIELD_RECESS_MM = 0.45   # Độ thụt mặt nắp chắn bụi ZZ ở mỗi mặt
SHIELD_OVERLAP_MM = 0.15  # Phần lồng nhẹ giữ 1 khối solid thống nhất cho .iam
CHAMFER_MM = 0.3          # Vát mép chuẩn ISO (r = 0.3 mm) ở 4 cạnh tròn OD/ID

K_ISO_TOP_RIGHT_VIEW = 10759  # ViewOrientationTypeEnum.kIsoTopRightViewOrientation


def _set_iso_view(inv: Any) -> None:
    """Chuyển góc nhìn sang 3D Isometric để quan sát khối rõ ràng."""
    try:
        view = inv.ActiveView
        if view is not None:
            cam = view.Camera
            cam.ViewOrientationType = K_ISO_TOP_RIGHT_VIEW
            cam.Apply()
            view.Fit(True)
    except Exception:
        pass


def _apply_steel_appearance(inv: Any, doc: Any) -> str | None:
    """Thử gán ngoại quan thép sáng để phân biệt rõ với chi tiết nhựa PETG trong .iam."""
    candidates = [
        "Steel - Polished",
        "Steel, Polished",
        "Stainless Steel - Brushed",
        "Stainless Steel",
        "Steel",
        "Chrome - Polished",
    ]
    # Kiểm tra trực tiếp trong tài liệu trước
    for name in candidates:
        try:
            asset = doc.AppearanceAssets.Item(name)
            doc.ActiveAppearance = asset
            return name
        except Exception:
            pass

    # Nạp từ thư viện ngoại quan đang kích hoạt của Inventor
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


def _apply_iso_chamfers(inv: Any, comp_def: Any) -> int:
    """Vát mép Chamfer 0.3 mm cho 4 cạnh tròn ngoài (OD) và trong (ID) tại Z = +-3.5 mm."""
    body = comp_def.SurfaceBodies.Item(1)
    edge_col = inv.TransientObjects.CreateEdgeCollection()

    target_r_outer = OD_MM / 2.0
    target_r_inner = ID_MM / 2.0
    target_z = WIDTH_MM / 2.0
    tol = 0.05

    matched = 0
    for edge in body.Edges:
        try:
            geom = edge.Geometry
            radius_mm = _from_db_len(geom.Radius)
            center_z_mm = _from_db_len(geom.Center.Z)
        except Exception:
            continue

        is_target_r = (
            math.isclose(radius_mm, target_r_outer, abs_tol=tol)
            or math.isclose(radius_mm, target_r_inner, abs_tol=tol)
        )
        is_end_face = math.isclose(abs(center_z_mm), target_z, abs_tol=tol)
        if is_target_r and is_end_face:
            edge_col.Add(edge)
            matched += 1

    if matched == 0:
        print("WARNING: Không tìm thấy cạnh tròn OD/ID để Chamfer.")
        return 0

    try:
        comp_def.Features.ChamferFeatures.AddUsingDistance(
            edge_col, f"{CHAMFER_MM} mm", False, False, False
        )
    except Exception:
        comp_def.Features.ChamferFeatures.AddUsingDistance(edge_col, f"{CHAMFER_MM} mm")
    return matched


def build_bearing_608zz() -> int:
    ensure_cad_dirs()
    print("=== VẼ TRỰC TIẾP BẠC ĐẠN 608ZZ TRÊN AUTODESK INVENTOR 2027 (100% MM) ===")

    inv = connect_inventor(visible=True, launch_if_closed=True)
    doc = new_part_mm(inv)
    comp_def = doc.ComponentDefinition
    xy_plane = comp_def.WorkPlanes.Item(3)  # XY Plane

    # Đẩy thông số chuẩn vào fx Parameters (mm)
    add_user_param(comp_def, "Bearing_ID", ID_MM, "Đường kính lỗ trong (mm)")
    add_user_param(comp_def, "Bearing_OD", OD_MM, "Đường kính ngoài (mm)")
    add_user_param(comp_def, "Bearing_Width", WIDTH_MM, "Bề dày bạc đạn (mm)")
    add_user_param(comp_def, "Inner_Ring_OD", INNER_RING_OD_MM, "Đường kính ngoài vòng trong (mm)")
    add_user_param(comp_def, "Outer_Ring_ID", OUTER_RING_ID_MM, "Đường kính trong vòng ngoài (mm)")
    add_user_param(comp_def, "Shield_Recess", SHIELD_RECESS_MM, "Độ thụt nắp sắt ZZ mỗi mặt (mm)")
    add_user_param(comp_def, "Edge_Chamfer", CHAMFER_MM, "Vát mép chuẩn ISO (mm)")

    _set_iso_view(inv)

    # Bước 1: Vòng ngoài (Outer Ring)
    print("[1/5] Dựng Vòng ngoài (OD=22.0 mm, ID=18.9 mm, dày 7.0 mm)...")
    sk_outer = comp_def.Sketches.Add(xy_plane)
    add_circle(sk_outer, 0.0, 0.0, OD_MM)
    add_circle(sk_outer, 0.0, 0.0, OUTER_RING_ID_MM)
    prof_outer = sk_outer.Profiles.AddForSolid()
    extrude_join(comp_def, prof_outer, WIDTH_MM, symmetric=True)
    _set_iso_view(inv)
    step_refresh(inv, doc, fit=True, pause_sec=0.8)

    # Bước 2: Vòng trong (Inner Ring)
    print("[2/5] Dựng Vòng trong (OD=12.1 mm, ID=8.0 mm, dày 7.0 mm)...")
    sk_inner = comp_def.Sketches.Add(xy_plane)
    add_circle(sk_inner, 0.0, 0.0, INNER_RING_OD_MM)
    add_circle(sk_inner, 0.0, 0.0, ID_MM)
    prof_inner = sk_inner.Profiles.AddForSolid()
    extrude_join(comp_def, prof_inner, WIDTH_MM, symmetric=True)
    step_refresh(inv, doc, fit=True, pause_sec=0.8)

    # Bước 3: Hai nắp chắn bụi kim loại ZZ thụt mặt 0.45 mm
    shield_thickness = WIDTH_MM - 2.0 * SHIELD_RECESS_MM
    shield_od = OUTER_RING_ID_MM + 2.0 * SHIELD_OVERLAP_MM
    shield_id = INNER_RING_OD_MM - 2.0 * SHIELD_OVERLAP_MM
    print(
        f"[3/5] Dựng cụm nắp chắn bụi ZZ (Ø{shield_id:.2f}..Ø{shield_od:.2f} mm, "
        f"bề dày {shield_thickness:.2f} mm)..."
    )
    sk_shield = comp_def.Sketches.Add(xy_plane)
    add_circle(sk_shield, 0.0, 0.0, shield_od)
    add_circle(sk_shield, 0.0, 0.0, shield_id)
    prof_shield = sk_shield.Profiles.AddForSolid()
    extrude_join(comp_def, prof_shield, shield_thickness, symmetric=True)
    step_refresh(inv, doc, fit=True, pause_sec=0.8)

    # Bước 4: Vát mép Chamfer 0.3 mm chuẩn ISO
    print(f"[4/5] Vát mép Chamfer {CHAMFER_MM} mm tại 4 cạnh tròn OD/ID...")
    try:
        chamfer_count = _apply_iso_chamfers(inv, comp_def)
        print(f"      Đã vát mép {chamfer_count} cạnh tròn.")
    except Exception as exc:
        print(f"WARNING: Không thể Chamfer tự động ({exc}); vẫn tiếp tục lưu mô hình.")
    step_refresh(inv, doc, fit=True, pause_sec=0.6)

    # Bước 5: Gán ngoại quan thép & hoàn thiện góc nhìn
    print("[5/5] Gán ngoại quan kim loại thép & kiểm tra kích thước...")
    applied_appearance = _apply_steel_appearance(inv, doc)
    print(f"      Ngoại quan áp dụng: {applied_appearance or 'Mặc định Inventor'}")
    _set_iso_view(inv)
    step_refresh(inv, doc, fit=True, pause_sec=0.4)

    solid_count = comp_def.SurfaceBodies.Count
    bbox = get_bounding_box_mm(comp_def)
    print(f"Số khối Solid    : {solid_count}")
    print(f"BoundingBox (mm) : {bbox[0]} x {bbox[1]} x {bbox[2]} mm")

    if not (
        math.isclose(bbox[0], OD_MM, abs_tol=0.05)
        and math.isclose(bbox[1], OD_MM, abs_tol=0.05)
        and math.isclose(bbox[2], WIDTH_MM, abs_tol=0.05)
    ):
        raise RuntimeError(
            f"BoundingBox sai lệch ngoài dung sai cho phép: {bbox} != ({OD_MM}, {OD_MM}, {WIDTH_MM})"
        )

    # Lưu bản nháp vào `cad/drafts/ipt/` và chụp ảnh vào `cad/media/`
    draft_path = save_draft(doc, "Bearing_608ZZ", versioned=True)
    preview_path = capture_viewport(inv, "Bearing_608ZZ_preview.png", width=1280, height=720)

    # Chốt bản chính sang `Inventor/Bearing_608ZZ.ipt` (giữ cửa sổ Inventor mở trên bản chính)
    final_path = save_final(doc, "Bearing_608ZZ.ipt", save_copy_only=False)

    print("=== KẾT QUẢ XUẤT FILE ===")
    print(f"Bản nháp (.ipt)  : {draft_path} ({draft_path.stat().st_size} bytes)")
    print(f"Ảnh preview      : {preview_path} ({preview_path.stat().st_size} bytes)")
    print(f"Bản chính (.ipt) : {final_path} ({final_path.stat().st_size} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(build_bearing_608zz())
