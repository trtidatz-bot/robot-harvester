"""Sinh file PDF khổ A4 (2 trang vector tỷ lệ 1:1) chuẩn ArUco `DICT_4X4_100`.

- Trang 1: 6 thẻ ArUco định danh cây `75 × 75 mm` (`ID 1–6`, `T1..T6`).
- Trang 2: 90 thẻ ArUco định danh trái cây `15 × 15 mm` (`ID 10–99`, lưới 9 hàng × 10 cột).

Chạy từ thư mục gốc repository:
  python vision_rpi/generate_dual_cam_test_pdf.py --out sheets/aruco_4x4_100_trees_and_fruits_A4.pdf
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Optional, Sequence

import cv2
import numpy as np
import pymupdf

from vision_config import (
    ARUCO_DICT_NAME,
    FRUIT_ARUCO_SIZE_MM,
    FRUIT_MARKER_IDS,
    TREE_ARUCO_SIZE_MM,
    TREE_MARKER_IDS,
)

MM_TO_PT: float = 72.0 / 25.4
A4_WIDTH_MM: float = 210.0
A4_HEIGHT_MM: float = 297.0

ROOT_DIR: Path = Path(__file__).resolve().parent.parent
DEFAULT_PDF_PATH: Path = ROOT_DIR / "sheets" / "aruco_4x4_100_trees_and_fruits_A4.pdf"

_BLACK = (0.0, 0.0, 0.0)
_DARK = (0.08, 0.11, 0.16)
_MUTED = (0.35, 0.40, 0.48)
_BORDER = (0.68, 0.72, 0.78)
_DIVIDER = (0.78, 0.82, 0.86)
_WHITE = (1.0, 1.0, 1.0)


def _mm(val_mm: float) -> float:
    return float(val_mm) * MM_TO_PT


def _rect_mm(x_mm: float, y_mm: float, w_mm: float, h_mm: float) -> pymupdf.Rect:
    return pymupdf.Rect(_mm(x_mm), _mm(y_mm), _mm(x_mm + w_mm), _mm(y_mm + h_mm))


def _resolve_vn_fonts() -> tuple[Optional[Path], Optional[Path]]:
    """Tìm cặp font TrueType hỗ trợ tiếng Việt có dấu trên Windows/Linux."""
    candidates = [
        (Path("C:/Windows/Fonts/arial.ttf"), Path("C:/Windows/Fonts/arialbd.ttf")),
        (Path("C:/Windows/Fonts/segoeui.ttf"), Path("C:/Windows/Fonts/segoeuib.ttf")),
        (
            Path("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"),
            Path("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"),
        ),
    ]
    for reg, bold in candidates:
        if reg.is_file() and bold.is_file():
            return reg, bold
        if reg.is_file():
            return reg, reg
    return None, None


def _register_page_fonts(page: pymupdf.Page) -> tuple[str, str]:
    reg_path, bold_path = _resolve_vn_fonts()
    if reg_path is not None and bold_path is not None:
        page.insert_font(fontname="vn_reg", fontfile=str(reg_path))
        page.insert_font(fontname="vn_bold", fontfile=str(bold_path))
        return "vn_reg", "vn_bold"
    return "helv", "hebo"


def make_aruco_matrix(dict_name: str, marker_id: int) -> np.ndarray:
    """Tạo ma trận bit nhị phân ArUco (0 = đen, 255 = trắng), kích thước N x N."""
    if not hasattr(cv2.aruco, dict_name):
        raise ValueError(f"Họ mã '{dict_name}' không được hỗ trợ trong cv2.aruco.")
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    grid_n = int(dictionary.markerSize) + 2
    marker = cv2.aruco.generateImageMarker(dictionary, int(marker_id), grid_n)
    return np.asarray(marker, dtype=np.uint8)


def draw_binary_matrix_vector(
    page: pymupdf.Page,
    matrix_u8: np.ndarray,
    x_mm: float,
    y_mm: float,
    size_mm: float,
) -> None:
    """Vẽ ma trận nhị phân (0/255) dạng vector sắc nét tuyệt đối, không khe anti-aliasing."""
    if matrix_u8.ndim != 2 or matrix_u8.shape[0] != matrix_u8.shape[1]:
        raise ValueError(f"Ma trận phải là vuông 2D, nhận được shape={matrix_u8.shape}")

    n = int(matrix_u8.shape[0])
    x0 = _mm(x_mm)
    y0 = _mm(y_mm)
    size_pt = _mm(size_mm)
    x1_lim = x0 + size_pt
    y1_lim = y0 + size_pt
    cell_pt = size_pt / float(n)
    bleed = 0.04  # Overlap nhẹ cạnh trong chống hairline gap, clamp chặt mép ngoài

    shape = page.new_shape()
    shape.draw_rect(pymupdf.Rect(x0, y0, x1_lim, y1_lim))
    shape.finish(fill=_WHITE, color=None, width=0)

    is_black = matrix_u8 < 128
    for r in range(n):
        row = is_black[r]
        ry0 = max(y0, y0 + r * cell_pt - (bleed if r > 0 else 0.0))
        ry1 = min(y1_lim, y0 + (r + 1) * cell_pt + (bleed if r < n - 1 else 0.0))

        c = 0
        while c < n:
            if not row[c]:
                c += 1
                continue
            c_start = c
            while c < n and row[c]:
                c += 1
            c_end = c

            rx0 = max(x0, x0 + c_start * cell_pt - (bleed if c_start > 0 else 0.0))
            rx1 = min(x1_lim, x0 + c_end * cell_pt + (bleed if c_end < n else 0.0))
            shape.draw_rect(pymupdf.Rect(rx0, ry0, rx1, ry1))

    shape.finish(fill=_BLACK, color=None, width=0)
    shape.commit()


def _draw_header(
    page: pymupdf.Page,
    font_reg: str,
    font_bold: str,
    title: str,
    subtitle: str,
) -> None:
    page.insert_textbox(
        _rect_mm(12.0, 9.5, 186.0, 8.0),
        title,
        fontname=font_bold,
        fontsize=12.5,
        color=_DARK,
        align=pymupdf.TEXT_ALIGN_LEFT,
    )
    page.insert_textbox(
        _rect_mm(12.0, 17.5, 186.0, 6.0),
        subtitle,
        fontname=font_reg,
        fontsize=8.2,
        color=_MUTED,
        align=pymupdf.TEXT_ALIGN_LEFT,
    )
    shape = page.new_shape()
    shape.draw_line(pymupdf.Point(_mm(12.0), _mm(24.0)), pymupdf.Point(_mm(198.0), _mm(24.0)))
    shape.finish(color=_DIVIDER, width=0.8)
    shape.commit()


def draw_scale_bar(
    page: pymupdf.Page,
    font_reg: str,
    font_bold: str,
    right_note: str,
    x_mm: float = 12.0,
    y_mm: float = 286.0,
    length_mm: float = 100.0,
) -> None:
    """Vẽ thước kiểm tra tỷ lệ in 100.0 mm ở cuối trang."""
    shape = page.new_shape()
    shape.draw_line(pymupdf.Point(_mm(12.0), _mm(278.0)), pymupdf.Point(_mm(198.0), _mm(278.0)))
    shape.finish(color=_DIVIDER, width=0.6)

    y_pt = _mm(y_mm)
    x0_pt = _mm(x_mm)
    x1_pt = _mm(x_mm + length_mm)
    x_mid_pt = _mm(x_mm + length_mm / 2.0)

    shape.draw_line(pymupdf.Point(x0_pt, y_pt), pymupdf.Point(x1_pt, y_pt))
    shape.draw_line(pymupdf.Point(x0_pt, y_pt - _mm(2.2)), pymupdf.Point(x0_pt, y_pt + _mm(2.2)))
    shape.draw_line(pymupdf.Point(x_mid_pt, y_pt - _mm(1.5)), pymupdf.Point(x_mid_pt, y_pt + _mm(1.5)))
    shape.draw_line(pymupdf.Point(x1_pt, y_pt - _mm(2.2)), pymupdf.Point(x1_pt, y_pt + _mm(2.2)))
    shape.finish(color=_BLACK, width=1.1)
    shape.commit()

    page.insert_textbox(
        _rect_mm(x_mm, y_mm - 6.2, length_mm, 4.5),
        "Thước kiểm tra tỷ lệ in: 100.0 mm (0 — 50 — 100 mm)",
        fontname=font_bold,
        fontsize=7.6,
        color=_DARK,
        align=pymupdf.TEXT_ALIGN_LEFT,
    )
    page.insert_textbox(
        _rect_mm(x_mm + length_mm + 4.0, y_mm - 4.0, 198.0 - (x_mm + length_mm + 4.0), 8.0),
        right_note,
        fontname=font_reg,
        fontsize=7.4,
        color=_MUTED,
        align=pymupdf.TEXT_ALIGN_RIGHT,
    )


def _draw_dashed_cell(page: pymupdf.Page, x_mm: float, y_mm: float, w_mm: float, h_mm: float) -> None:
    shape = page.new_shape()
    shape.draw_rect(_rect_mm(x_mm, y_mm, w_mm, h_mm))
    shape.finish(color=_BORDER, width=0.55, dashes="[3 3] 0")
    shape.commit()


def build_page_1_tree_aruco(
    doc: pymupdf.Document,
    dict_name: str = ARUCO_DICT_NAME,
    tree_size_mm: float = TREE_ARUCO_SIZE_MM,
    tree_ids: Sequence[int] = tuple(sorted(TREE_MARKER_IDS)),
) -> None:
    """Trang 1: 6 thẻ ArUco định danh cây `75 × 75 mm` (`ID 1–6`, `T1..T6`)."""
    page = doc.new_page(width=_mm(A4_WIDTH_MM), height=_mm(A4_HEIGHT_MM))
    font_reg, font_bold = _register_page_fonts(page)

    _draw_header(
        page,
        font_reg,
        font_bold,
        f"MÃ ARUCO ĐỊNH DANH CÂY — {tree_size_mm:.0f} × {tree_size_mm:.0f} mm ({dict_name})",
        "In khổ A4, tỷ lệ 100% (Actual Size). Nên chừa viền trắng (quiet zone) mảnh quanh mép đen | Trang 1/2",
    )

    cols = 2
    rows = 3
    cell_w = 88.0
    cell_h = 81.0
    gap_x = 10.0
    gap_y = 2.0
    margin_x = (A4_WIDTH_MM - (cols * cell_w + (cols - 1) * gap_x)) / 2.0
    start_y = 28.0
    offset_x = (cell_w - tree_size_mm) / 2.0

    for idx, tid in enumerate(tree_ids[: cols * rows]):
        r = idx // cols
        c = idx % cols
        cx = margin_x + c * (cell_w + gap_x)
        cy = start_y + r * (cell_h + gap_y)
        _draw_dashed_cell(page, cx, cy, cell_w, cell_h)

        matrix = make_aruco_matrix(dict_name, int(tid))
        draw_binary_matrix_vector(page, matrix, cx + offset_x, cy + 4.0, tree_size_mm)

        page.insert_textbox(
            _rect_mm(cx + 2.0, cy + 79.0 - 4.0, cell_w - 4.0, 5.5),
            f"T{int(tid)}  |  ID: {int(tid)}  |  {tree_size_mm:.0f}×{tree_size_mm:.0f} mm",
            fontname=font_bold,
            fontsize=8.2,
            color=_DARK,
            align=pymupdf.TEXT_ALIGN_CENTER,
        )

    draw_scale_bar(
        page,
        font_reg,
        font_bold,
        "Cam 2 OV5647 (/video_feed_tree) | Chừa viền trắng giúp tách biên tốt hơn",
    )


def build_page_2_fruit_aruco(
    doc: pymupdf.Document,
    dict_name: str = ARUCO_DICT_NAME,
    fruit_size_mm: float = FRUIT_ARUCO_SIZE_MM,
    fruit_ids: Sequence[int] = tuple(sorted(FRUIT_MARKER_IDS)),
) -> None:
    """Trang 2: 90 thẻ ArUco định danh trái cây `15 × 15 mm` (`ID 10–99`, 9 hàng × 10 cột)."""
    page = doc.new_page(width=_mm(A4_WIDTH_MM), height=_mm(A4_HEIGHT_MM))
    font_reg, font_bold = _register_page_fonts(page)

    _draw_header(
        page,
        font_reg,
        font_bold,
        f"MÃ ARUCO ĐỊNH DANH TRÁI CÂY — {fruit_size_mm:.0f} × {fruit_size_mm:.0f} mm ({dict_name})",
        "ID 10–99 | In khổ A4, tỷ lệ 100% (Actual Size). Nên chừa viền trắng mỏng (quiet zone) quanh mã | Trang 2/2",
    )

    cols = 10
    rows = 9
    cell_w = fruit_size_mm
    gap_x = 3.8
    gap_y = 9.0
    total_w = cols * cell_w + (cols - 1) * gap_x
    margin_x = (A4_WIDTH_MM - total_w) / 2.0
    start_y = 35.0

    for idx, mid in enumerate(fruit_ids[: cols * rows]):
        r = idx // cols
        c = idx % cols
        x_mm = margin_x + c * (cell_w + gap_x)
        y_mm = start_y + r * (fruit_size_mm + gap_y)

        page.insert_textbox(
            _rect_mm(x_mm, y_mm - 4.6, cell_w, 4.2),
            f"{int(mid)}",
            fontname=font_bold,
            fontsize=6.8,
            color=_DARK,
            align=pymupdf.TEXT_ALIGN_CENTER,
        )
        matrix = make_aruco_matrix(dict_name, int(mid))
        draw_binary_matrix_vector(page, matrix, x_mm, y_mm, fruit_size_mm)

    draw_scale_bar(
        page,
        font_reg,
        font_bold,
        f"Cam 1 C930e (chụp tĩnh 1920×1080) | Kiểm tra cạnh đen = {fruit_size_mm:.1f} mm",
    )


def generate_dual_cam_test_pdf(
    output_path: Path = DEFAULT_PDF_PATH,
    dict_name: str = ARUCO_DICT_NAME,
    tree_size_mm: float = TREE_ARUCO_SIZE_MM,
    fruit_size_mm: float = FRUIT_ARUCO_SIZE_MM,
) -> Path:
    """Tạo file PDF 2 trang A4 chuẩn ArUco `DICT_4X4_100` (cây 75mm & trái 15mm)."""
    doc = pymupdf.open()
    try:
        build_page_1_tree_aruco(doc, dict_name=dict_name, tree_size_mm=tree_size_mm)
        build_page_2_fruit_aruco(doc, dict_name=dict_name, fruit_size_mm=fruit_size_mm)

        out = Path(output_path)
        out.parent.mkdir(parents=True, exist_ok=True)
        doc.save(str(out), garbage=4, deflate=True)
        return out
    finally:
        doc.close()


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Sinh file PDF A4 (vector 1:1) chuẩn ArUco DICT_4X4_100 (cây 75mm ID 1-6 & trái 15mm ID 10-99)"
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=DEFAULT_PDF_PATH,
        help="Đường dẫn file PDF đầu ra",
    )
    parser.add_argument(
        "--dict",
        default=ARUCO_DICT_NAME,
        help=f"Họ mã ArUco (mặc định: {ARUCO_DICT_NAME})",
    )
    parser.add_argument(
        "--tree-size-mm",
        type=float,
        default=TREE_ARUCO_SIZE_MM,
        help=f"Kích thước cạnh ArUco cây mm (mặc định: {TREE_ARUCO_SIZE_MM})",
    )
    parser.add_argument(
        "--fruit-size-mm",
        type=float,
        default=FRUIT_ARUCO_SIZE_MM,
        help=f"Kích thước cạnh ArUco trái mm (mặc định: {FRUIT_ARUCO_SIZE_MM})",
    )
    args = parser.parse_args(argv)

    out = generate_dual_cam_test_pdf(
        output_path=args.out,
        dict_name=args.dict,
        tree_size_mm=args.tree_size_mm,
        fruit_size_mm=args.fruit_size_mm,
    )
    print(f"[OK] Đã tạo file PDF ArUco DICT_4X4_100 tại: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
