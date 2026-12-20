"""
Cập nhật trực tiếp BackWheel.ipt và FrontWheel.ipt trên Autodesk Inventor 2027 (100% đơn vị mm):
- Mục tiêu: Thu khoảng cách phủ bì 2 mặt ngoài gờ trong từ F_out = 200.0 mm xuống F_out = 186.0 mm
  (tạo khe rơ 14.0 mm trong khe ray 200.0 mm để ôm cua R470 với L_wb = 180 mm không kẹt cua).
- Giữ nguyên tổng chiều dài bánh 74.0 mm (Z = 0..-74.0 mm), giữ nguyên mặt lăn D = 60.0 mm,
  vành gờ D_flange = 100.0 mm, và vị trí 2 rãnh O-ring để tương thích 100% với Preview.iam.
- Sao lưu bản gốc vào `cad/drafts/ipt/*_orig_F200.ipt`, lưu bản nháp vào `cad/drafts/ipt/`,
  chụp ảnh preview vào `cad/media/`, xuất STL vào `cad/stl/`, chốt bản chính vào `Inventor/`,
  và kiểm tra đọc trên `Inventor/Preview.iam` (không sửa `Preview.iam`).
"""

from __future__ import annotations

import argparse
import math
import shutil
import sys
from pathlib import Path
from typing import Any

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from inventor_bridge import (  # noqa: E402
    DRAFTS_IPT_DIR,
    INVENTOR_FINAL_DIR,
    add_user_param,
    capture_viewport,
    connect_inventor,
    ensure_cad_dirs,
    export_stl_high,
    get_bounding_box_mm,
    next_draft_path,
    save_final,
    step_refresh,
)

# ==============================================================================
# HẰNG SỐ THAM SỐ HÓA (100% ĐƠN VỊ MM)
# ==============================================================================

TARGET_F_OUT_MM = 186.0          # Phủ bì 2 mặt ngoài gờ trong (khe ray 200 mm -> khe rơ 14 mm)
FLANGE_THICKNESS_MM = 7.0        # Bề dày gờ trong (giảm từ 14 mm -> 7 mm)
FLANGE_OUTER_Z_OFFSET_MM = 67.0  # Vị trí mặt ngoài gờ tính từ mặt ngoài bánh (74 - 7 = 67 mm)
FLANGE_OD_MM = 100.0             # Đường kính ngoài vành gờ
TREAD_OD_MM = 60.0               # Đường kính mặt lăn
WHEEL_LEN_MM = 74.0              # Tổng bề rộng bánh giữ nguyên để khớp Screw_M4x65 & Preview.iam

K_UP_TO_DATE_HEALTH = 11778      # HealthStatusEnum.kUpToDateHealth (11777 = kOutOfDateHealth)
K_PLANE_SURFACE = 5890           # SurfaceTypeEnum.kPlaneSurface
K_CYLINDER_SURFACE = 5891        # SurfaceTypeEnum.kCylinderSurface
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


def _backup_original(filename: str, backup_name: str) -> Path:
    src = INVENTOR_FINAL_DIR / filename
    if not src.exists():
        raise FileNotFoundError(f"Không tìm thấy file gốc: {src}")
    dst = DRAFTS_IPT_DIR / backup_name
    if not dst.exists():
        shutil.copy2(src, dst)
        print(f"  [Backup] Đã sao lưu bản gốc -> {dst}")
    else:
        print(f"  [Backup] Đã có bản sao lưu -> {dst}")
    return dst


def _set_model_params(cd: Any, updates: dict[str, str]) -> None:
    params = cd.Parameters.ModelParameters
    for name, expr in updates.items():
        p = params.Item(name)
        p.Expression = expr


def _verify_feature_health(cd: Any, label: str) -> None:
    bad: list[tuple[str, int]] = []
    for feat in cd.Features:
        try:
            hs = int(feat.HealthStatus)
            if hs != K_UP_TO_DATE_HEALTH:
                bad.append((feat.Name, hs))
        except Exception as exc:
            bad.append((f"{feat.Name} (err: {exc})", -1))
    if bad:
        raise RuntimeError(f"[{label}] Có feature bị lỗi khi rebuild: {bad}")


def _measure_flange_z_band(cd: Any) -> tuple[float, float]:
    """Đo dải tọa độ Z của vành gờ Ø100 mm dựa trên mặt trụ (5891) và mặt phẳng (5890) đường kính >= 98 mm."""
    z_mins: list[float] = []
    z_maxs: list[float] = []
    for body in cd.SurfaceBodies:
        for face in body.Faces:
            try:
                if face.SurfaceType in (K_PLANE_SURFACE, K_CYLINDER_SURFACE):
                    rb = face.Evaluator.RangeBox
                    dx = (rb.MaxPoint.X - rb.MinPoint.X) * 10.0
                    dy = (rb.MaxPoint.Y - rb.MinPoint.Y) * 10.0
                    if dx >= 98.0 and dy >= 98.0:
                        z_mins.append(rb.MinPoint.Z * 10.0)
                        z_maxs.append(rb.MaxPoint.Z * 10.0)
            except Exception:
                pass
    if not z_mins:
        raise RuntimeError(f"Không tìm thấy mặt vành gờ Ø{FLANGE_OD_MM} mm.")
    return (round(min(z_mins), 3), round(max(z_maxs), 3))


def _verify_special_features(cd: Any, wheel_type: str) -> None:
    params = cd.Parameters.ModelParameters
    if wheel_type == "BackWheel":
        hex_depth = params.Item("d12").Value * 10.0
        if not math.isclose(hex_depth, 10.0, abs_tol=0.05):
            raise RuntimeError(f"[BackWheel] Sai chiều sâu hốc lục giác d12={hex_depth:.2f} mm")
    elif wheel_type == "FrontWheel":
        bore_d = params.Item("d21").Value * 10.0
        bore_depth = params.Item("d22").Value * 10.0
        if not (math.isclose(bore_d, 22.2, abs_tol=0.05) and math.isclose(bore_depth, 7.2, abs_tol=0.05)):
            raise RuntimeError(
                f"[FrontWheel] Sai hốc bạc đạn 608ZZ: D={bore_d:.2f}, depth={bore_depth:.2f}"
            )


def _add_wheel_user_params(cd: Any) -> None:
    add_user_param(cd, "Target_Track_F_Out", TARGET_F_OUT_MM, "Khoảng cách phủ bì 2 mặt ngoài gờ trong (mm)")
    add_user_param(cd, "Flange_Thickness", FLANGE_THICKNESS_MM, "Bề dày vành gờ trong (mm)")
    add_user_param(cd, "Flange_Outer_Z_Offset", FLANGE_OUTER_Z_OFFSET_MM, "Khoảng cách mặt ngoài gờ tới mặt ngoài bánh (mm)")
    add_user_param(cd, "Flange_OD", FLANGE_OD_MM, "Đường kính ngoài vành gờ (mm)")


def _close_existing_doc(inv: Any, target_name: str) -> None:
    for idx in range(inv.Documents.Count, 0, -1):
        try:
            d = inv.Documents.Item(idx)
            if Path(d.FullFileName).name.lower() == target_name.lower() or target_name.lower() in d.DisplayName.lower():
                d.Close(True)
        except Exception:
            pass


def _update_single_wheel(
    inv: Any,
    filename: str,
    backup_name: str,
    draft_stem: str,
    param_updates: dict[str, str],
) -> dict[str, Any]:
    print(f"\n=== CẬP NHẬT {filename} (F_out = {TARGET_F_OUT_MM:.1f} mm) ===")
    _backup_original(filename, backup_name)
    src_path = INVENTOR_FINAL_DIR / filename
    _close_existing_doc(inv, filename)

    doc = inv.Documents.Open(str(src_path), True)
    cd = doc.ComponentDefinition
    _set_iso_view(inv)
    step_refresh(inv, doc, fit=True, pause_sec=0.4)

    # Gán đồng thời toàn bộ ModelParameters trước khi rebuild
    _set_model_params(cd, param_updates)
    _add_wheel_user_params(cd)
    step_refresh(inv, doc, fit=True, pause_sec=0.7)

    # Kiểm tra chất lượng mô hình
    _verify_feature_health(cd, filename)
    solid_count = cd.SurfaceBodies.Count
    if solid_count != 1:
        raise RuntimeError(f"[{filename}] SurfaceBodies.Count = {solid_count} != 1")

    bbox = get_bounding_box_mm(cd)
    expected_bbox = (FLANGE_OD_MM, FLANGE_OD_MM, WHEEL_LEN_MM)
    if not all(math.isclose(a, b, abs_tol=0.05) for a, b in zip(bbox, expected_bbox)):
        raise RuntimeError(f"[{filename}] BoundingBox sai lệch: {bbox} != {expected_bbox}")

    z_band = _measure_flange_z_band(cd)
    if not (math.isclose(z_band[0], -74.0, abs_tol=0.05) and math.isclose(z_band[1], -67.0, abs_tol=0.05)):
        raise RuntimeError(f"[{filename}] Dải Z vành gờ Ø100 mm sai: {z_band} != (-74.0, -67.0)")

    wheel_type = Path(filename).stem
    _verify_special_features(cd, wheel_type)
    print(f"  [Verify] Feature health: ALL UpToDate | Solids={solid_count}")
    print(f"  [Verify] BoundingBox: {bbox[0]} x {bbox[1]} x {bbox[2]} mm")
    print(f"  [Verify] Vành gờ Ø{FLANGE_OD_MM:.0f} mm: Z = [{z_band[0]}, {z_band[1]}] mm (dày {z_band[1] - z_band[0]:.1f} mm)")

    # Lưu bản nháp (SaveCopyAs giữ nguyên document đang gắn bản chính hoặc copy ra cad/drafts/ipt)
    draft_path = next_draft_path(draft_stem, ext=".ipt", versioned=True)
    doc.SaveAs(str(draft_path), True)
    if not draft_path.exists() or draft_path.stat().st_size <= 0:
        raise RuntimeError(f"Lưu bản nháp thất bại: {draft_path}")

    # Chụp ảnh preview và xuất STL
    _set_iso_view(inv)
    step_refresh(inv, doc, fit=True, pause_sec=0.35)
    preview_path = capture_viewport(inv, f"{wheel_type}_preview.png", width=1280, height=720)
    stl_path = export_stl_high(inv, doc, wheel_type)

    # Chốt bản chính vào Inventor/ (Inventor COM cấm SaveAs trùng chính FullFileName đang mở -> dùng doc.Save())
    final_path = INVENTOR_FINAL_DIR / filename
    if Path(doc.FullFileName).resolve() == final_path.resolve():
        prev_silent = getattr(inv, "SilentOperation", False)
        try:
            inv.SilentOperation = True
            doc.Save()
        finally:
            inv.SilentOperation = prev_silent
    else:
        final_path = save_final(doc, filename, save_copy_only=False, allow_overwrite_protected=True)
    doc.Close(True)

    for p in (draft_path, preview_path, stl_path, final_path):
        if not p.exists() or p.stat().st_size <= 0:
            raise RuntimeError(f"File đầu ra không hợp lệ hoặc rỗng: {p}")

    print(f"  [Output] Draft : {draft_path} ({draft_path.stat().st_size} bytes)")
    print(f"  [Output] PNG   : {preview_path} ({preview_path.stat().st_size} bytes)")
    print(f"  [Output] STL   : {stl_path} ({stl_path.stat().st_size} bytes)")
    print(f"  [Output] Final : {final_path} ({final_path.stat().st_size} bytes)")
    return {
        "name": filename,
        "bbox": bbox,
        "z_band": z_band,
        "draft": draft_path,
        "png": preview_path,
        "stl": stl_path,
        "final": final_path,
    }


def _verify_preview_assembly(inv: Any) -> None:
    """Mở chỉ đọc Preview.iam để kiểm tra load 2 bánh mới và đo lại F_out thực tế."""
    asm_path = INVENTOR_FINAL_DIR / "Preview.iam"
    if not asm_path.exists():
        print("\n[Preview.iam] Không tìm thấy file để kiểm tra chéo.")
        return

    print("\n=== KIỂM TRA CHÉO CHỈ ĐỌC TRÊN Inventor/Preview.iam ===")
    _close_existing_doc(inv, "Preview.iam")
    prev_silent = getattr(inv, "SilentOperation", False)
    doc = None
    try:
        inv.SilentOperation = True
        doc = inv.Documents.Open(str(asm_path), False)
        try:
            doc.Update2(True)
        except Exception:
            try:
                doc.Update()
            except Exception:
                pass
        cd = doc.ComponentDefinition

        # Kiểm tra health constraints trong Preview.iam
        bad_constraints: list[str] = []
        for c in cd.Constraints:
            try:
                hs = int(c.HealthStatus)
                if hs != K_UP_TO_DATE_HEALTH:
                    bad_constraints.append(f"{c.Name} (status={hs})")
            except Exception:
                pass
        print(f"  [Preview.iam] Constraints check: {len(bad_constraints)} lỗi {bad_constraints if bad_constraints else ''}")

        # Đo khoảng cách giữa mặt ngoài gờ trong của 2 bánh trước và 2 bánh sau
        for pair in [("FrontWheel:1", "FrontWheel:2"), ("BackWheel:1", "BackWheel:2")]:
            occ1 = cd.Occurrences.ItemByName(pair[0])
            occ2 = cd.Occurrences.ItemByName(pair[1])
            rb1 = occ1.RangeBox
            rb2 = occ2.RangeBox
            outer_span = max(rb1.MaxPoint.X, rb2.MaxPoint.X) * 10.0 - min(rb1.MinPoint.X, rb2.MinPoint.X) * 10.0

            # Đo X của mặt phẳng/mặt trụ vành gờ Ø100 mm trên occ1 & occ2
            flange_x_ranges: list[tuple[float, float]] = []
            for occ in (occ1, occ2):
                xs: list[float] = []
                for body in occ.SurfaceBodies:
                    for face in body.Faces:
                        try:
                            if face.SurfaceType in (K_PLANE_SURFACE, K_CYLINDER_SURFACE):
                                frb = face.Evaluator.RangeBox
                                dy = (frb.MaxPoint.Y - frb.MinPoint.Y) * 10.0
                                dz = (frb.MaxPoint.Z - frb.MinPoint.Z) * 10.0
                                if dy >= 98.0 and dz >= 98.0:
                                    xs.extend([frb.MinPoint.X * 10.0, frb.MaxPoint.X * 10.0])
                        except Exception:
                            pass
                flange_x_ranges.append((min(xs), max(xs)))

            flange_x_ranges.sort(key=lambda t: t[0])
            inner_gap = flange_x_ranges[1][0] - flange_x_ranges[0][1]
            f_out_measured = flange_x_ranges[1][1] - flange_x_ranges[0][0]
            print(
                f"  [Preview.iam] {pair[0]} & {pair[1]}: "
                f"Phủ bì 2 bánh={outer_span:.1f} mm | "
                f"Lọt lòng 2 bánh={inner_gap:.2f} mm | "
                f"F_out (mép ngoài 2 gờ trong)={f_out_measured:.2f} mm "
                f"(khe rơ trong ray 200 mm = {200.0 - f_out_measured:.2f} mm)"
            )
    finally:
        if doc is not None:
            try:
                doc.Close(True)
            except Exception:
                pass
        try:
            inv.SilentOperation = prev_silent
        except Exception:
            pass


def _verify_saved_wheel_only(inv: Any, filename: str) -> None:
    src_path = INVENTOR_FINAL_DIR / filename
    _close_existing_doc(inv, filename)
    doc = inv.Documents.Open(str(src_path), False)
    try:
        cd = doc.ComponentDefinition
        _verify_feature_health(cd, filename)
        solid_count = cd.SurfaceBodies.Count
        bbox = get_bounding_box_mm(cd)
        z_band = _measure_flange_z_band(cd)
        _verify_special_features(cd, Path(filename).stem)
        print(f"=== VERIFY {filename} ===")
        print(f"  Feature health: ALL UpToDate | Solids={solid_count}")
        print(f"  BoundingBox   : {bbox[0]} x {bbox[1]} x {bbox[2]} mm")
        print(f"  Vành gờ Ø100  : Z = [{z_band[0]}, {z_band[1]}] mm (dày {z_band[1] - z_band[0]:.1f} mm)")
    finally:
        doc.Close(True)


def main() -> int:
    parser = argparse.ArgumentParser(description="Cập nhật hoặc kiểm chứng BackWheel.ipt & FrontWheel.ipt (F_out=186mm).")
    parser.add_argument("--verify-only", action="store_true", help="Chỉ mở đọc kiểm chứng 2 file bánh xe đã lưu và Preview.iam.")
    args = parser.parse_args()

    ensure_cad_dirs()
    if args.verify_only:
        import win32com.client  # type: ignore

        launched = False
        try:
            inv = win32com.client.GetActiveObject("Inventor.Application")
        except Exception:
            inv = win32com.client.Dispatch("Inventor.Application")
            inv.Visible = False
            launched = True
        inv.SilentOperation = True
        try:
            _verify_saved_wheel_only(inv, "BackWheel.ipt")
            _verify_saved_wheel_only(inv, "FrontWheel.ipt")
            _verify_preview_assembly(inv)
        finally:
            if launched:
                inv.Quit()
        return 0

    inv = connect_inventor(visible=True, launch_if_closed=True)

    res_back = _update_single_wheel(
        inv=inv,
        filename="BackWheel.ipt",
        backup_name="BackWheel_orig_F200.ipt",
        draft_stem="BackWheel_F186",
        param_updates={
            "d5": f"{FLANGE_THICKNESS_MM:.4f} mm",
            "d6": "17 mm - 1.8 mm",
        },
    )

    res_front = _update_single_wheel(
        inv=inv,
        filename="FrontWheel.ipt",
        backup_name="FrontWheel_orig_F200.ipt",
        draft_stem="FrontWheel_F186",
        param_updates={
            "d1": "71 mm",
            "d3": "71 mm",
            "d6": "17 mm - 1.8 mm",
            "d33": "3 mm",
        },
    )

    _verify_preview_assembly(inv)

    print("\n=== TỔNG KẾT CẬP NHẬT BÁNH XE (F_out = 186.0 mm) ===")
    for r in (res_back, res_front):
        print(
            f"- {r['name']}: BBox={r['bbox']} mm | "
            f"Gờ Ø100 Z={r['z_band']} mm | "
            f"STL={r['stl'].stat().st_size // 1024} KB"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
