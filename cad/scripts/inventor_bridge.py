"""
Cầu nối Python COM tới Autodesk Inventor 2027 cho dự án Robot Harvester.

Chức năng chính:
- Làm việc 100% bằng đơn vị milimét (mm) ở mọi tham số đầu vào/đầu ra.
- Kết nối tới Autodesk Inventor 2027 qua COM API (GetActiveObject hoặc Dispatch).
- Tự động phân loại bản nháp & file trung gian vào `cad/` (`cad/drafts/ipt`,
  `cad/drafts/iam`, `cad/drafts/ilogic`, `cad/step`, `cad/stl`, `cad/media`).
- Chốt và lưu bản chính thức cuối cùng sang `Inventor/` (chống ghi đè file gốc).
"""

from __future__ import annotations

import argparse
import re
import shutil
import sys
import time
from pathlib import Path
from typing import Any

# Đảm bảo xuất UTF-8 an toàn trên Windows PowerShell 5.1
if hasattr(sys.stdout, "reconfigure"):
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass
if hasattr(sys.stderr, "reconfigure"):
    try:
        sys.stderr.reconfigure(encoding="utf-8")
    except Exception:
        pass

try:
    import win32com.client  # type: ignore

    HAS_PYWIN32 = True
except ImportError:
    win32com = None
    HAS_PYWIN32 = False


# ==============================================================================
# HẰNG SỐ ĐƯỜNG DẪN & TEMPLATE INVENTOR 2027
# ==============================================================================

REPO_ROOT = Path(__file__).resolve().parents[2]
CAD_DIR = REPO_ROOT / "cad"
SCRIPTS_DIR = CAD_DIR / "scripts"
DRAFTS_IPT_DIR = CAD_DIR / "drafts" / "ipt"
DRAFTS_IAM_DIR = CAD_DIR / "drafts" / "iam"
DRAFTS_ILOGIC_DIR = CAD_DIR / "drafts" / "ilogic"
STEP_DIR = CAD_DIR / "step"
STL_DIR = CAD_DIR / "stl"
MEDIA_DIR = CAD_DIR / "media"
INVENTOR_FINAL_DIR = REPO_ROOT / "Inventor"

PROTECTED_FINAL_FILES = {
    "BackWheel.ipt",
    "FrontWheel.ipt",
    "Sa_Ban_Sample.ipt",
    "BG37-520.ipt",
    "MoiNoi.ipt",
}

TEMPLATE_PART_MM = (
    r"C:\Users\Public\Documents\Autodesk\Inventor 2027\Templates\en-US\Metric\Standard (mm).ipt"
)
TEMPLATE_ASM_MM = (
    r"C:\Users\Public\Documents\Autodesk\Inventor 2027\Templates\en-US\Metric\Standard (mm).iam"
)

# CLSID Translator Add-In xuất STL của Autodesk Inventor
STL_TRANSLATOR_CLSID = "{533E9A98-FC3B-11D4-8E7E-0010B541CD80}"

# Hằng số Inventor API enum (tránh phụ thuộc gencache makepy)
K_PART_DOCUMENT_OBJECT = 12290
K_ASSEMBLY_DOCUMENT_OBJECT = 12291
K_MILLIMETER_LENGTH_UNITS = 11269  # UnitsTypeEnum.kMillimeterLengthUnits
K_JOIN_OPERATION = 20481  # PartFeatureOperationEnum.kJoinOperation
K_CUT_OPERATION = 20482  # PartFeatureOperationEnum.kCutOperation
K_POSITIVE_EXTENT_DIRECTION = 20993  # PartFeatureExtentDirectionEnum.kPositiveExtentDirection
K_NEGATIVE_EXTENT_DIRECTION = 20994  # PartFeatureExtentDirectionEnum.kNegativeExtentDirection
K_SYMMETRIC_EXTENT_DIRECTION = 20995  # PartFeatureExtentDirectionEnum.kSymmetricExtentDirection
K_STL_HIGH_RESOLUTION = 1  # Resolution: High


# ==============================================================================
# XỬ LÝ NỘI BỘ HỆ ĐƠN VỊ (API NGOÀI LUÔN NHẬN/TRẢ MM 100%)
# ==============================================================================


def _db_len(val_mm: float) -> float:
    """Chuyển đổi nội bộ để tầng COM của Inventor khớp đúng 1:1 theo mm."""
    return float(val_mm) / 10.0


def _from_db_len(val_db: float) -> float:
    """Đọc ngược giá trị tầng COM về mm."""
    return float(val_db) * 10.0


# ==============================================================================
# QUẢN LÝ THƯ MỤC, PHÂN LOẠI BẢN NHÁP (`cad/`) VÀ BẢN CHÍNH (`Inventor/`)
# ==============================================================================


def ensure_cad_dirs() -> dict[str, Path]:
    """Tạo đầy đủ các thư mục phân loại bản nháp trong `cad/` và thư mục `Inventor/`."""
    dirs = {
        "scripts": SCRIPTS_DIR,
        "drafts_ipt": DRAFTS_IPT_DIR,
        "drafts_iam": DRAFTS_IAM_DIR,
        "drafts_ilogic": DRAFTS_ILOGIC_DIR,
        "step": STEP_DIR,
        "stl": STL_DIR,
        "media": MEDIA_DIR,
        "inventor_final": INVENTOR_FINAL_DIR,
    }
    for path in dirs.values():
        path.mkdir(parents=True, exist_ok=True)
    return dirs


def _draft_dir_for_ext(ext: str) -> Path:
    ext_norm = ext.lower()
    mapping = {
        ".ipt": DRAFTS_IPT_DIR,
        ".iam": DRAFTS_IAM_DIR,
        ".ilogicvb": DRAFTS_ILOGIC_DIR,
        ".step": STEP_DIR,
        ".stp": STEP_DIR,
        ".stl": STL_DIR,
        ".png": MEDIA_DIR,
        ".jpg": MEDIA_DIR,
        ".jpeg": MEDIA_DIR,
    }
    if ext_norm not in mapping:
        raise ValueError(f"Đuôi file không thuộc danh mục phân loại tự động: {ext}")
    return mapping[ext_norm]


def next_draft_path(stem: str, ext: str = ".ipt", versioned: bool = True) -> Path:
    """
    Tự động phân loại bản nháp vào thư mục tương ứng trong `cad/`.
    Với `.ipt` và `.iam`, nếu `versioned=True` sẽ tự tăng hậu tố `_v1`, `_v2`, `_v3`...
    """
    ensure_cad_dirs()
    ext_clean = ext if ext.startswith(".") else f".{ext}"
    target_dir = _draft_dir_for_ext(ext_clean)
    safe_stem = re.sub(r'[<>:"/\\|?*]+', "_", stem.strip())

    if not versioned or ext_clean.lower() not in {".ipt", ".iam"}:
        return target_dir / f"{safe_stem}{ext_clean}"

    version = 1
    while True:
        candidate = target_dir / f"{safe_stem}_v{version}{ext_clean}"
        if not candidate.exists():
            return candidate
        version += 1


def _strip_draft_suffix(stem: str) -> str:
    cleaned = re.sub(r"(_draft)?(_v\d+)?$", "", stem, flags=re.IGNORECASE)
    return cleaned or stem


def _validate_final_target(final_name: str, allow_overwrite_protected: bool) -> Path:
    ensure_cad_dirs()
    clean_name = Path(final_name).name
    if clean_name in PROTECTED_FINAL_FILES and not allow_overwrite_protected:
        raise PermissionError(
            f"Từ chối ghi đè file chuẩn được bảo vệ `{clean_name}` trong `Inventor/`. "
            "Hãy đổi tên file đích hoặc truyền `allow_overwrite_protected=True` khi người dùng xác nhận rõ."
        )
    return INVENTOR_FINAL_DIR / clean_name


def promote_to_final(
    draft_path: Path | str,
    final_name: str | None = None,
    allow_overwrite_protected: bool = False,
) -> Path:
    """
    Chuyển bản nháp đã hoàn tất kiểm tra sang thư mục bản chính `Inventor/`.
    Mặc định tự bỏ hậu tố `_draft` / `_vN` ở tên file đích.
    """
    src = Path(draft_path)
    if not src.exists():
        raise FileNotFoundError(f"Không tìm thấy file bản nháp để chốt bản chính: {src}")

    if final_name is None:
        final_name = f"{_strip_draft_suffix(src.stem)}{src.suffix}"

    dest = _validate_final_target(final_name, allow_overwrite_protected)
    shutil.copy2(src, dest)
    if not dest.exists() or dest.stat().st_size <= 0:
        raise RuntimeError(f"Chốt bản chính thất bại (file rỗng hoặc không tồn tại): {dest}")
    return dest


# ==============================================================================
# KẾT NỐI & DỰNG HÌNH TRỰC QUAN THUẦN MM TRÊN AUTODESK INVENTOR 2027 (COM API)
# ==============================================================================


def _require_pywin32() -> None:
    if not HAS_PYWIN32:
        raise RuntimeError(
            "Thiếu thư viện `pywin32`. Hãy chạy `python -m pip install pywin32` trước."
        )


def connect_inventor(visible: bool = True, launch_if_closed: bool = True) -> Any:
    """
    Kết nối tới Autodesk Inventor 2027 đang mở (ưu tiên) hoặc mở mới nếu `launch_if_closed=True`.
    """
    _require_pywin32()
    inv = None
    try:
        inv = win32com.client.GetActiveObject("Inventor.Application")
    except Exception as exc:
        hr = getattr(exc, "hresult", None)
        if hr in (-2147221021, None):
            if not launch_if_closed:
                raise RuntimeError(
                    "Autodesk Inventor 2027 hiện chưa mở (và `launch_if_closed=False`)."
                ) from exc
        elif hr == -2147467259:
            raise PermissionError(
                "Không thể bám vào cửa sổ Inventor 2027 đang mở (nghi lệch quyền Administrator vs User). "
                "Hãy mở Inventor 2027 và VS Code/Terminal ở cùng mức quyền User bình thường."
            ) from exc

    if inv is None:
        try:
            inv = win32com.client.Dispatch("Inventor.Application")
        except Exception as exc:
            raise RuntimeError(
                "Không khởi động được Autodesk Inventor 2027 qua COM (`Inventor.Application`). "
                "Kiểm tra quyền User hoặc trạng thái cài đặt Inventor 2027."
            ) from exc

    inv.Visible = bool(visible)
    try:
        inv.SilentOperation = False
    except Exception:
        pass
    try:
        inv.ScreenUpdating = True
    except Exception:
        pass
    return inv


def new_part_mm(inv: Any, template_path: str = TEMPLATE_PART_MM) -> Any:
    """Tạo Part mới hệ mm (`Standard (mm).ipt`), ép `LengthUnits = Millimeter` và hiển thị."""
    if not Path(template_path).exists():
        raise FileNotFoundError(f"Không tìm thấy template Part mm: {template_path}")
    inv.Visible = True
    doc = inv.Documents.Add(K_PART_DOCUMENT_OBJECT, template_path, True)
    try:
        doc.UnitsOfMeasure.LengthUnits = K_MILLIMETER_LENGTH_UNITS
    except Exception:
        pass
    try:
        inv.ScreenUpdating = True
    except Exception:
        pass
    return doc


def new_assembly_mm(inv: Any, template_path: str = TEMPLATE_ASM_MM) -> Any:
    """Tạo Assembly mới hệ mm (`Standard (mm).iam`), ép `LengthUnits = Millimeter` và hiển thị."""
    if not Path(template_path).exists():
        raise FileNotFoundError(f"Không tìm thấy template Assembly mm: {template_path}")
    inv.Visible = True
    doc = inv.Documents.Add(K_ASSEMBLY_DOCUMENT_OBJECT, template_path, True)
    try:
        doc.UnitsOfMeasure.LengthUnits = K_MILLIMETER_LENGTH_UNITS
    except Exception:
        pass
    try:
        inv.ScreenUpdating = True
    except Exception:
        pass
    return doc


def pt2d(inv: Any, x_mm: float, y_mm: float) -> Any:
    """Tạo Point2d từ tọa độ đo trực tiếp bằng mm."""
    return inv.TransientGeometry.CreatePoint2d(_db_len(x_mm), _db_len(y_mm))


def pt3d(inv: Any, x_mm: float, y_mm: float, z_mm: float) -> Any:
    """Tạo Point 3D từ tọa độ đo trực tiếp bằng mm."""
    return inv.TransientGeometry.CreatePoint(_db_len(x_mm), _db_len(y_mm), _db_len(z_mm))


def add_circle(sketch: Any, cx_mm: float, cy_mm: float, diameter_mm: float) -> Any:
    """Vẽ đường tròn trên `sketch` theo tâm (mm) và đường kính (mm)."""
    tg = sketch.Application.TransientGeometry
    center = tg.CreatePoint2d(_db_len(cx_mm), _db_len(cy_mm))
    return sketch.SketchCircles.AddByCenterRadius(center, _db_len(diameter_mm / 2.0))


def add_rect_centered(
    sketch: Any,
    cx_mm: float,
    cy_mm: float,
    width_mm: float,
    height_mm: float,
) -> Any:
    """Vẽ hình chữ nhật đối xứng quanh tâm `(cx_mm, cy_mm)` với kích thước (mm)."""
    tg = sketch.Application.TransientGeometry
    p1 = tg.CreatePoint2d(_db_len(cx_mm - width_mm / 2.0), _db_len(cy_mm - height_mm / 2.0))
    p2 = tg.CreatePoint2d(_db_len(cx_mm + width_mm / 2.0), _db_len(cy_mm + height_mm / 2.0))
    return sketch.SketchLines.AddAsTwoPointRectangle(p1, p2)


def extrude_join(
    comp_def: Any,
    profile: Any,
    height_mm: float,
    symmetric: bool = False,
) -> Any:
    """Đùn khối cộng (`Join`) theo chiều cao đo bằng mm."""
    direction = (
        K_SYMMETRIC_EXTENT_DIRECTION if symmetric else K_POSITIVE_EXTENT_DIRECTION
    )
    extrude_def = comp_def.Features.ExtrudeFeatures.CreateExtrudeDefinition(
        profile, K_JOIN_OPERATION
    )
    extrude_def.SetDistanceExtent(_db_len(height_mm), direction)
    return comp_def.Features.ExtrudeFeatures.Add(extrude_def)


def extrude_cut(
    comp_def: Any,
    profile: Any,
    depth_mm: float | None = None,
) -> Any:
    """
    Cắt khối (`Cut`) với chiều sâu đo bằng mm.
    Nếu `depth_mm is None`, thực hiện cắt xuyên suốt (`ThroughAll`).
    """
    extrude_def = comp_def.Features.ExtrudeFeatures.CreateExtrudeDefinition(
        profile, K_CUT_OPERATION
    )
    if depth_mm is None:
        extrude_def.SetThroughAllExtent(K_SYMMETRIC_EXTENT_DIRECTION)
    else:
        extrude_def.SetDistanceExtent(_db_len(depth_mm), K_NEGATIVE_EXTENT_DIRECTION)
    return comp_def.Features.ExtrudeFeatures.Add(extrude_def)


def add_user_param(comp_def: Any, name: str, value_mm: float, comment: str = "") -> Any:
    """Tạo hoặc cập nhật tham số UserParameters (mm) để chỉnh sửa trực tiếp trong `fx Parameters`."""
    user_params = comp_def.Parameters.UserParameters
    expr = f"{float(value_mm):.4f} mm"
    try:
        param = user_params.Item(name)
        param.Expression = expr
    except Exception:
        param = user_params.AddByExpression(name, expr, K_MILLIMETER_LENGTH_UNITS)
    if comment:
        try:
            param.Comment = comment
        except Exception:
            pass
    return param


def step_refresh(
    inv: Any,
    doc: Any = None,
    fit: bool = True,
    pause_sec: float = 0.35,
) -> None:
    """
    Cập nhật mô hình, căn lại khung nhìn (`Fit`) và tạm dừng ngắn để người dùng
    quan sát trực tiếp từng bước vẽ trên cửa sổ Autodesk Inventor 2027.
    """
    try:
        inv.ScreenUpdating = True
    except Exception:
        pass
    if doc is not None:
        try:
            doc.Update2(True)
        except Exception:
            try:
                doc.Update()
            except Exception:
                pass
    try:
        view = inv.ActiveView
        if view is not None:
            if fit:
                view.Fit(True)
            view.Update()
    except Exception:
        pass
    if pause_sec > 0:
        time.sleep(pause_sec)


def save_draft(doc: Any, stem: str, versioned: bool = True) -> Path:
    """Lưu tài liệu Inventor hiện hành (`.ipt` hoặc `.iam`) vào `cad/drafts/`."""
    ext = ".iam" if int(doc.DocumentType) == K_ASSEMBLY_DOCUMENT_OBJECT else ".ipt"
    draft_path = next_draft_path(stem, ext=ext, versioned=versioned)
    doc.SaveAs(str(draft_path), False)
    if not draft_path.exists() or draft_path.stat().st_size <= 0:
        raise RuntimeError(f"Lưu bản nháp thất bại: {draft_path}")
    return draft_path


def save_final(
    doc: Any,
    final_name: str,
    save_copy_only: bool = True,
    allow_overwrite_protected: bool = False,
) -> Path:
    """
    Lưu bản chính thức cuối cùng vào thư mục `Inventor/`.
    Mặc định `save_copy_only=True` để giữ tài liệu đang mở gắn với bản nháp (nếu cần sửa tiếp)
    hoặc `save_copy_only=False` để chuyển hẳn tài liệu đang mở sang bản chính.
    """
    dest = _validate_final_target(final_name, allow_overwrite_protected)
    doc.SaveAs(str(dest), bool(save_copy_only))
    if not dest.exists() or dest.stat().st_size <= 0:
        raise RuntimeError(f"Lưu bản chính thất bại: {dest}")
    return dest


def _set_nvm_value(nvm: Any, name: str, value: Any) -> None:
    """Đặt giá trị cho NameValueMap của Inventor COM an toàn trên cả early/late binding."""
    try:
        nvm.Value[name] = value
        return
    except Exception:
        pass
    try:
        nvm.Remove(name)
    except Exception:
        pass
    nvm.Add(name, value)


def export_stl_high(inv: Any, doc: Any, stem: str) -> Path:
    """Xuất file `.stl` chuẩn gửi in 3D (`Millimeter`, `High`) vào `cad/stl/`."""
    ensure_cad_dirs()
    safe_stem = re.sub(r'[<>:"/\\|?*]+', "_", stem.strip())
    stl_path = STL_DIR / f"{safe_stem}.stl"

    stl_addin = inv.ApplicationAddIns.ItemById(STL_TRANSLATOR_CLSID)
    context = inv.TransientObjects.CreateTranslationContext()
    context.Type = 13059  # kFileBrowseIOMechanism
    options = inv.TransientObjects.CreateNameValueMap()
    data_medium = inv.TransientObjects.CreateDataMedium()

    if stl_addin.HasSaveCopyAsOptions(doc, context, options):
        _set_nvm_value(options, "ExportUnits", 4)  # Millimeter
        _set_nvm_value(options, "Resolution", K_STL_HIGH_RESOLUTION)

    data_medium.FileName = str(stl_path)
    stl_addin.SaveCopyAs(doc, context, options, data_medium)
    if not stl_path.exists() or stl_path.stat().st_size <= 0:
        raise RuntimeError(f"Xuất STL thất bại: {stl_path}")
    return stl_path


def get_bounding_box_mm(comp_def: Any) -> tuple[float, float, float]:
    """Đọc kích thước phủ bì (dx, dy, dz) theo đơn vị mm từ RangeBox của ComponentDefinition."""
    box = comp_def.RangeBox
    dx = _from_db_len(box.MaxPoint.X - box.MinPoint.X)
    dy = _from_db_len(box.MaxPoint.Y - box.MinPoint.Y)
    dz = _from_db_len(box.MaxPoint.Z - box.MinPoint.Z)
    return (round(dx, 3), round(dy, 3), round(dz, 3))


def capture_viewport(inv: Any, filename: str, width: int = 1280, height: int = 720) -> Path:
    """Chụp ảnh viewport hiện tại của Inventor 2027 và lưu vào `cad/media/`."""
    ensure_cad_dirs()
    safe_name = Path(filename).name
    if not safe_name.lower().endswith((".png", ".jpg", ".jpeg")):
        safe_name = f"{safe_name}.png"
    out_path = MEDIA_DIR / safe_name
    view = inv.ActiveView
    if view is None:
        raise RuntimeError("Không có ActiveView trong Inventor để chụp ảnh.")
    view.SaveAsBitmap(str(out_path), int(width), int(height))
    return out_path


# ==============================================================================
# CLI KIỂM TRA CẦU NỐI
# ==============================================================================


def run_check(launch_test: bool = False) -> int:
    dirs = ensure_cad_dirs()
    print("=== KIỂM TRA CẦU NỐI AUTODESK INVENTOR 2027 (THUẦN MM) ===")
    print(f"Repo Root        : {REPO_ROOT}")
    print(f"Thư mục nháp CAD : {CAD_DIR}")
    print(f"Thư mục bản chính: {INVENTOR_FINAL_DIR}")
    for key, p in dirs.items():
        print(f"  - {key:<15}: {p} (exists={p.exists()})")

    if HAS_PYWIN32:
        print("pywin32 OK")
    else:
        print("ERROR: Chưa cài pywin32 (`python -m pip install pywin32`).")
        return 1

    part_tpl_ok = Path(TEMPLATE_PART_MM).exists()
    asm_tpl_ok = Path(TEMPLATE_ASM_MM).exists()
    print(f"Template Part mm : {TEMPLATE_PART_MM} (exists={part_tpl_ok})")
    print(f"Template Asm mm  : {TEMPLATE_ASM_MM} (exists={asm_tpl_ok})")
    if not (part_tpl_ok and asm_tpl_ok):
        print("WARNING: Thiếu file template mm của Inventor 2027.")
        return 2

    if launch_test:
        inv = connect_inventor(visible=True, launch_if_closed=True)
        print(f"Đã kết nối Inventor: {inv.SoftwareVersion.DisplayName} (Visible={inv.Visible})")
        print(f"Số tài liệu đang mở: {inv.Documents.Count}")
        return 0

    try:
        inv = connect_inventor(visible=True, launch_if_closed=False)
        print(f"Inventor đang mở : {inv.SoftwareVersion.DisplayName} (Visible={inv.Visible})")
        print(f"Số tài liệu đang mở: {inv.Documents.Count}")
        for idx in range(1, inv.Documents.Count + 1):
            doc = inv.Documents.Item(idx)
            print(f"  [{idx}] {doc.DisplayName} -> {doc.FullFileName or '(Unsaved)'}")
    except RuntimeError:
        print("Inventor hiện chưa mở (đã giữ nguyên không tự mở lúc --check).")
        print("COM sẵn sàng kết nối khi chạy lệnh vẽ hoặc `--launch-test`.")
    except PermissionError as exc:
        print(f"ERROR: {exc}")
        return 3
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Kiểm tra cầu nối Python COM tới Autodesk Inventor 2027."
    )
    parser.add_argument(
        "--check",
        action="store_true",
        help="Kiểm tra thư mục, pywin32, template Inventor 2027 và kết nối sẵn có.",
    )
    parser.add_argument(
        "--launch-test",
        action="store_true",
        help="Kết nối hoặc mở cửa sổ Autodesk Inventor 2027 để test trực tiếp.",
    )
    args = parser.parse_args()
    if not args.check and not args.launch_test:
        args.check = True
    return run_check(launch_test=args.launch_test)


if __name__ == "__main__":
    raise SystemExit(main())
