"""
Tự động vẽ trực quan Vòng cao su O-ring NBR (ID 55.0 mm x CS 3.5 mm, OD 62.0 mm)
trên Autodesk Inventor 2027.

Quy trình thực hiện:
- Làm việc 100% bằng đơn vị mm thông qua `cad/scripts/inventor_bridge.py`.
- Khớp đúng rãnh O-ring (rộng 3.6 mm x sâu 2.5 mm) trên bánh xe D = 60.0 mm
  (`BackWheel.ipt` & `FrontWheel.ipt`): ôm sát đáy rãnh Ø55.0 mm, dư khe 0.05 mm/bên
  và nhô mặt lăn 1.0 mm/bên để bám ray thép sơn.
- Hiển thị từng bước dựng hình trực tiếp trên Autodesk Inventor 2027:
  1. Sketch tiết diện tròn Ø3.5 mm trên mặt XZ tại bán kính tâm 29.25 mm
  2. Revolve 360° quanh trục Z tạo khối vòng O-ring đồng nhất
  3. Gán ngoại quan cao su đen NBR (Rubber - Black)
- Lưu bản nháp tại `cad/drafts/ipt/O_Ring_NBR_55x3.5_vN.ipt`, ảnh preview tại
  `cad/media/O_Ring_NBR_55x3.5_preview.png`, kiểm tra BoundingBox (62 x 62 x 3.5 mm),
  và lưu bản chính hoàn chỉnh tại `Inventor/O_Ring_NBR_55x3.5.ipt`.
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
    _db_len,
    add_user_param,
    capture_viewport,
    connect_inventor,
    ensure_cad_dirs,
    get_bounding_box_mm,
    new_part_mm,
    pt3d,
    save_draft,
    save_final,
    step_refresh,
)

# ==============================================================================
# THÔNG SỐ VÒNG O-RING NBR BÁM RAY (100% ĐƠN VỊ MM)
# ==============================================================================

ORING_ID_MM = 55.0                                # Đường kính trong ôm sát đáy rãnh (60 - 2*2.5)
ORING_CS_MM = 3.5                                 # Đường kính tiết diện tròn (nằm gọn rãnh 3.6 mm)
ORING_MAJOR_R_MM = (ORING_ID_MM + ORING_CS_MM) / 2.0  # 29.25 mm
ORING_OD_MM = ORING_ID_MM + 2.0 * ORING_CS_MM     # 62.0 mm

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


def _apply_rubber_appearance(inv: Any, doc: Any) -> str | None:
    """Thử gán ngoại quan cao su đen NBR để phân biệt với bánh xe PETG trong .iam."""
    candidates = [
        "Rubber - Black",
        "Rubber, Black",
        "Rubber - Flat",
        "Smooth - Black",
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


def build_oring_nbr() -> int:
    ensure_cad_dirs()
    print("=== VẼ TRỰC TIẾP VÒNG O-RING NBR TRÊN AUTODESK INVENTOR 2027 (100% MM) ===")

    inv = connect_inventor(visible=True, launch_if_closed=True)
    doc = new_part_mm(inv)
    comp_def = doc.ComponentDefinition
    xz_plane = comp_def.WorkPlanes.Item(2)  # XZ Plane
    z_axis = comp_def.WorkAxes.Item(3)      # Z Axis

    # Đẩy thông số chuẩn vào fx Parameters (mm)
    add_user_param(comp_def, "ORing_ID", ORING_ID_MM, "Đường kính trong O-ring (mm)")
    add_user_param(comp_def, "ORing_CS", ORING_CS_MM, "Đường kính tiết diện O-ring (mm)")
    add_user_param(comp_def, "ORing_Major_R", ORING_MAJOR_R_MM, "Bán kính tâm vòng O-ring (mm)")
    add_user_param(comp_def, "ORing_OD", ORING_OD_MM, "Đường kính ngoài O-ring (mm)")

    _set_iso_view(inv)

    # Bước 1: Sketch tiết diện tròn trên mặt phẳng XZ tại R = 29.25 mm
    print(
        f"[1/3] Dựng Sketch tiết diện tròn Ø{ORING_CS_MM} mm tại bán kính tâm "
        f"{ORING_MAJOR_R_MM} mm trên mặt phẳng XZ..."
    )
    sk = comp_def.Sketches.Add(xz_plane)
    center_2d = sk.ModelToSketchSpace(pt3d(inv, ORING_MAJOR_R_MM, 0.0, 0.0))
    sk.SketchCircles.AddByCenterRadius(center_2d, _db_len(ORING_CS_MM / 2.0))
    _set_iso_view(inv)
    step_refresh(inv, doc, fit=True, pause_sec=0.8)

    # Bước 2: Revolve 360° quanh trục Z
    print("[2/3] Xoay Revolve 360 độ quanh trục Z tạo vòng O-ring...")
    profile = sk.Profiles.AddForSolid()
    try:
        comp_def.Features.RevolveFeatures.AddFull(profile, z_axis, K_JOIN_OPERATION)
    except Exception:
        p_a = sk.ModelToSketchSpace(pt3d(inv, 0.0, 0.0, -10.0))
        p_b = sk.ModelToSketchSpace(pt3d(inv, 0.0, 0.0, 10.0))
        axis_line = sk.SketchLines.AddByTwoPoints(p_a, p_b)
        axis_line.Centerline = True
        profile = sk.Profiles.AddForSolid()
        comp_def.Features.RevolveFeatures.AddFull(profile, axis_line, K_JOIN_OPERATION)

    _set_iso_view(inv)
    step_refresh(inv, doc, fit=True, pause_sec=0.8)

    # Bước 3: Gán ngoại quan cao su đen NBR
    print("[3/3] Gán ngoại quan cao su đen NBR & kiểm tra kích thước...")
    applied_appearance = _apply_rubber_appearance(inv, doc)
    print(f"      Ngoại quan áp dụng: {applied_appearance or 'Mặc định Inventor'}")
    _set_iso_view(inv)
    step_refresh(inv, doc, fit=True, pause_sec=0.4)

    solid_count = comp_def.SurfaceBodies.Count
    bbox = get_bounding_box_mm(comp_def)
    print(f"Số khối Solid    : {solid_count}")
    print(f"BoundingBox (mm) : {bbox[0]} x {bbox[1]} x {bbox[2]} mm")

    if solid_count != 1:
        raise RuntimeError(f"Số khối solid không hợp lệ: {solid_count} != 1")

    if not (
        math.isclose(bbox[0], ORING_OD_MM, abs_tol=0.05)
        and math.isclose(bbox[1], ORING_OD_MM, abs_tol=0.05)
        and math.isclose(bbox[2], ORING_CS_MM, abs_tol=0.05)
    ):
        raise RuntimeError(
            f"BoundingBox sai lệch ngoài dung sai cho phép: "
            f"{bbox} != ({ORING_OD_MM}, {ORING_OD_MM}, {ORING_CS_MM})"
        )

    # Lưu bản nháp vào `cad/drafts/ipt/` và chụp ảnh vào `cad/media/`
    draft_path = save_draft(doc, "O_Ring_NBR_55x3.5", versioned=True)
    preview_path = capture_viewport(inv, "O_Ring_NBR_55x3.5_preview.png", width=1280, height=720)

    # Chốt bản chính sang `Inventor/O_Ring_NBR_55x3.5.ipt`
    final_path = save_final(doc, "O_Ring_NBR_55x3.5.ipt", save_copy_only=False)

    print("=== KẾT QUẢ XUẤT FILE ===")
    print(f"Bản nháp (.ipt)  : {draft_path} ({draft_path.stat().st_size} bytes)")
    print(f"Ảnh preview      : {preview_path} ({preview_path.stat().st_size} bytes)")
    print(f"Bản chính (.ipt) : {final_path} ({final_path.stat().st_size} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(build_oring_nbr())
