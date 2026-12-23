"""Sinh file PDF khổ A4 (3 trang vector tỷ lệ 1:1) chứa AprilTag 35x35 mm & QR test 2 camera.

- Trang 1: Tờ test nhanh song song 2 camera (6 thẻ AprilTag ID 0..5 + 4 thẻ QR TREE_1..3, ID:1).
- Trang 2: Bộ cắt dán đủ 15 thẻ AprilTag DICT_APRILTAG_36h11 kích thước chuẩn 35.0 x 35.0 mm (ID 0..14).
- Trang 3: Bộ cắt dán 6 thẻ QR lớn vừa khe ray 200 mm (TREE_1..3, ID:1..3).

Chạy từ thư mục gốc repository:
  python vision_rpi/generate_dual_cam_test_pdf.py --out sheets/dual_cam_test_apriltag_qr_A4.pdf
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Optional, Sequence

import cv2
import numpy as np
import pymupdf

from qr_camera import parse_qr_tree_id
from vision_config import APRILTAG_DICT_NAME, APRILTAG_SIZE_MM

MM_TO_PT: float = 72.0 / 25.4
A4_WIDTH_MM: float = 210.0
A4_HEIGHT_MM: float = 297.0

ROOT_DIR: Path = Path(__file__).resolve().parent.parent
DEFAULT_PDF_PATH: Path = ROOT_DIR / "sheets" / "dual_cam_test_apriltag_qr_A4.pdf"

_BLACK = (0.0, 0.0, 0.0)
_DARK = (0.08, 0.11, 0.16)
_MUTED = (0.35, 0.40, 0.48)
_BORDER = (0.68, 0.72, 0.78)
_DIVIDER = (0.78, 0.82, 0.86)
_ACCENT = (0.06, 0.35, 0.65)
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


def make_apriltag_matrix(dict_name: str, tag_id: int) -> np.ndarray:
    """Tạo ma trận bit nhị phân AprilTag (0 = đen, 255 = trắng), kích thước N x N."""
    if not hasattr(cv2.aruco, dict_name):
        raise ValueError(f"Họ mã '{dict_name}' không được hỗ trợ trong cv2.aruco.")
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    grid_n = int(dictionary.markerSize) + 2
    marker = cv2.aruco.generateImageMarker(dictionary, int(tag_id), grid_n)
    return np.asarray(marker, dtype=np.uint8)


def make_qr_matrix(payload: str) -> np.ndarray:
    """Tạo ma trận nhị phân QR (0 = đen, 255 = trắng) chuẩn OpenCV CORRECT_LEVEL_M."""
    if not hasattr(cv2, "QRCodeEncoder_create"):
        raise RuntimeError("OpenCV hiện tại không hỗ trợ cv2.QRCodeEncoder_create().")
    if hasattr(cv2, "QRCodeEncoder_Params"):
        params = cv2.QRCodeEncoder_Params()
        if hasattr(cv2, "QRCodeEncoder_CORRECT_LEVEL_M"):
            params.correction_level = cv2.QRCodeEncoder_CORRECT_LEVEL_M
        encoder = cv2.QRCodeEncoder_create(params)
    else:
        encoder = cv2.QRCodeEncoder_create()
    raw = encoder.encode(str(payload))
    if raw is None or raw.size == 0:
        raise RuntimeError(f"Không mã hóa được chuỗi QR: {payload!r}")
    return np.asarray(raw, dtype=np.uint8)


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
    y_mm: float = 285.0,
    length_mm: float = 100.0,
) -> None:
    """Vẽ thước kiểm tra tỷ lệ in 100.0 mm ở cuối trang."""
    shape = page.new_shape()
    shape.draw_line(pymupdf.Point(_mm(12.0), _mm(277.0)), pymupdf.Point(_mm(198.0), _mm(277.0)))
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
        fontsize=7.8,
        color=_MUTED,
        align=pymupdf.TEXT_ALIGN_RIGHT,
    )


def _draw_dashed_cell(page: pymupdf.Page, x_mm: float, y_mm: float, w_mm: float, h_mm: float) -> None:
    shape = page.new_shape()
    shape.draw_rect(_rect_mm(x_mm, y_mm, w_mm, h_mm))
    shape.finish(color=_BORDER, width=0.65, dashes="[3 3] 0")
    shape.commit()


def build_page_1_overview(doc: pymupdf.Document, dict_name: str, tag_size_mm: float) -> None:
    """Trang 1: Tờ test nhanh song song cả Camera 1 (AprilTag) & Camera 2 (QR)."""
    page = doc.new_page(width=_mm(A4_WIDTH_MM), height=_mm(A4_HEIGHT_MM))
    font_reg, font_bold = _register_page_fonts(page)

    _draw_header(
        page,
        font_reg,
        font_bold,
        "ROBOT HARVESTER — TỜ TEST 2 CAMERA (APRILTAG 35×35 mm & QR)",
        "In đúng tỷ lệ 100% (Actual Size / Không chọn Fit to Page) | Khổ giấy A4 | Trang 1/3",
    )

    # Khu vực Camera 1: AprilTag 35x35 mm (2 hàng x 3 cột = 6 thẻ ID 0..5)
    page.insert_textbox(
        _rect_mm(12.0, 27.0, 186.0, 6.0),
        f"CAMERA 1 (Logitech C930e USB — /video_feed): AprilTag {dict_name} — Chuẩn {tag_size_mm:.1f} × {tag_size_mm:.1f} mm",
        fontname=font_bold,
        fontsize=9.4,
        color=_ACCENT,
        align=pymupdf.TEXT_ALIGN_LEFT,
    )

    margin_x = 12.0
    gap_x = 6.0
    gap_y = 4.0
    cell_w = 58.0
    cell_h = 51.0
    start_y_cam1 = 35.0
    tag_offset_x = (cell_w - tag_size_mm) / 2.0  # 11.5 mm

    for idx, tag_id in enumerate(range(6)):
        r = idx // 3
        c = idx % 3
        cx = margin_x + c * (cell_w + gap_x)
        cy = start_y_cam1 + r * (cell_h + gap_y)
        _draw_dashed_cell(page, cx, cy, cell_w, cell_h)

        matrix = make_apriltag_matrix(dict_name, tag_id)
        draw_binary_matrix_vector(page, matrix, cx + tag_offset_x, cy + 5.5, tag_size_mm)

        page.insert_textbox(
            _rect_mm(cx + 2.0, cy + 43.2, cell_w - 4.0, 6.0),
            f"ID: {tag_id}  |  {tag_size_mm:.0f}×{tag_size_mm:.0f} mm",
            fontname=font_bold,
            fontsize=8.2,
            color=_DARK,
            align=pymupdf.TEXT_ALIGN_CENTER,
        )

    # Đường phân cách khu vực Cam 1 & Cam 2
    shape = page.new_shape()
    shape.draw_line(pymupdf.Point(_mm(12.0), _mm(146.5)), pymupdf.Point(_mm(198.0), _mm(146.5)))
    shape.finish(color=_DIVIDER, width=0.8)
    shape.commit()

    # Khu vực Camera 2: QR định vị cây (2 hàng x 2 cột = 4 thẻ)
    page.insert_textbox(
        _rect_mm(12.0, 150.5, 186.0, 6.0),
        "CAMERA 2 (RPi V1.3 OV5647 CSI — /video_feed_qr): Mã QR định vị cây (test khoảng cách 12–25 cm)",
        fontname=font_bold,
        fontsize=9.4,
        color=_ACCENT,
        align=pymupdf.TEXT_ALIGN_LEFT,
    )

    qr_payloads = ("TREE_1", "TREE_2", "TREE_3", "ID:1")
    qr_cell_w = 90.0
    qr_cell_h = 53.0
    qr_gap_x = 6.0
    qr_gap_y = 4.5
    start_y_cam2 = 159.0
    qr_size_mm = 43.0

    for idx, payload in enumerate(qr_payloads):
        r = idx // 2
        c = idx % 2
        cx = margin_x + c * (qr_cell_w + qr_gap_x)
        cy = start_y_cam2 + r * (qr_cell_h + qr_gap_y)
        _draw_dashed_cell(page, cx, cy, qr_cell_w, qr_cell_h)

        qr_mat = make_qr_matrix(payload)
        draw_binary_matrix_vector(page, qr_mat, cx + 5.0, cy + 5.0, qr_size_mm)

        tree_id = parse_qr_tree_id(payload)
        page.insert_textbox(
            _rect_mm(cx + 51.0, cy + 12.0, 36.0, 8.0),
            payload,
            fontname=font_bold,
            fontsize=12.0,
            color=_DARK,
            align=pymupdf.TEXT_ALIGN_LEFT,
        )
        page.insert_textbox(
            _rect_mm(cx + 51.0, cy + 21.0, 36.0, 6.5),
            f"tree_id = {tree_id}",
            fontname=font_reg,
            fontsize=9.0,
            color=_ACCENT,
            align=pymupdf.TEXT_ALIGN_LEFT,
        )
        page.insert_textbox(
            _rect_mm(cx + 51.0, cy + 29.0, 36.0, 10.0),
            "Cam 2 OV5647\nKhe ray 200 mm",
            fontname=font_reg,
            fontsize=7.8,
            color=_MUTED,
            align=pymupdf.TEXT_ALIGN_LEFT,
        )

    draw_scale_bar(
        page,
        font_reg,
        font_bold,
        "Dashboard: http://rpi-harvester.local:5000/",
    )


def build_page_2_apriltag_set(doc: pymupdf.Document, dict_name: str, tag_size_mm: float) -> None:
    """Trang 2: Bộ cắt dán đủ 15 thẻ AprilTag 35x35 mm cho 3 cây sân nhà (ID 0..14)."""
    page = doc.new_page(width=_mm(A4_WIDTH_MM), height=_mm(A4_HEIGHT_MM))
    font_reg, font_bold = _register_page_fonts(page)

    _draw_header(
        page,
        font_reg,
        font_bold,
        f"CAMERA 1 — BỘ 15 THẺ APRILTAG {tag_size_mm:.1f} × {tag_size_mm:.1f} mm ({dict_name})",
        "Đủ 3 cây sân nhà × 5 trái/cây (ID 0–14) | Cắt theo nét đứt giữ nguyên viền trắng | Trang 2/3",
    )

    margin_x = 12.0
    gap_x = 6.0
    gap_y = 2.5
    cell_w = 58.0
    cell_h = 47.0
    start_y = 28.5
    tag_offset_x = (cell_w - tag_size_mm) / 2.0

    for tag_id in range(15):
        r = tag_id // 3
        c = tag_id % 3
        cx = margin_x + c * (cell_w + gap_x)
        cy = start_y + r * (cell_h + gap_y)
        _draw_dashed_cell(page, cx, cy, cell_w, cell_h)

        matrix = make_apriltag_matrix(dict_name, tag_id)
        draw_binary_matrix_vector(page, matrix, cx + tag_offset_x, cy + 4.8, tag_size_mm)

        tree_num = (tag_id // 5) + 1
        page.insert_textbox(
            _rect_mm(cx + 2.0, cy + 41.2, cell_w - 4.0, 5.2),
            f"ID: {tag_id}  |  Cây {tree_num}  |  {tag_size_mm:.0f}×{tag_size_mm:.0f} mm",
            fontname=font_bold,
            fontsize=7.5,
            color=_DARK,
            align=pymupdf.TEXT_ALIGN_CENTER,
        )

    draw_scale_bar(
        page,
        font_reg,
        font_bold,
        f"Kiểm tra cạnh đen = {tag_size_mm:.1f} mm trước khi test solvePnP",
    )


def build_page_3_qr_set(doc: pymupdf.Document) -> None:
    """Trang 3: Bộ cắt dán 6 thẻ QR định vị cây vừa khe ray 200 mm cho Camera 2 OV5647."""
    page = doc.new_page(width=_mm(A4_WIDTH_MM), height=_mm(A4_HEIGHT_MM))
    font_reg, font_bold = _register_page_fonts(page)

    _draw_header(
        page,
        font_reg,
        font_bold,
        "CAMERA 2 — BỘ 6 THẺ MÃ QR ĐỊNH VỊ CÂY (RPi V1.3 OV5647)",
        "Vừa khe ray 200 mm | Tương thích qr_camera.py (parse_qr_tree_id) | Trang 3/3",
    )

    payloads = ("TREE_1", "TREE_2", "TREE_3", "ID:1", "ID:2", "ID:3")
    margin_x = 12.0
    gap_x = 6.0
    gap_y = 5.5
    cell_w = 90.0
    cell_h = 77.0
    start_y = 29.5
    qr_size_mm = 60.0
    qr_offset_x = (cell_w - qr_size_mm) / 2.0

    for idx, payload in enumerate(payloads):
        r = idx // 2
        c = idx % 2
        cx = margin_x + c * (cell_w + gap_x)
        cy = start_y + r * (cell_h + gap_y)
        _draw_dashed_cell(page, cx, cy, cell_w, cell_h)

        qr_mat = make_qr_matrix(payload)
        draw_binary_matrix_vector(page, qr_mat, cx + qr_offset_x, cy + 4.5, qr_size_mm)

        tree_id = parse_qr_tree_id(payload)
        page.insert_textbox(
            _rect_mm(cx + 2.0, cy + 67.0, cell_w - 4.0, 8.0),
            f"{payload}  (tree_id = {tree_id} — Cây {tree_id})",
            fontname=font_bold,
            fontsize=10.0,
            color=_DARK,
            align=pymupdf.TEXT_ALIGN_CENTER,
        )

    draw_scale_bar(
        page,
        font_reg,
        font_bold,
        "Test ở khoảng cách 12–25 cm | /video_feed_qr & /api/qr",
    )


def generate_dual_cam_test_pdf(
    output_path: Path = DEFAULT_PDF_PATH,
    dict_name: str = APRILTAG_DICT_NAME,
    tag_size_mm: float = APRILTAG_SIZE_MM,
) -> Path:
    """Tạo file PDF 3 trang A4 chứa AprilTag 35x35 mm và QR để test đồng thời 2 camera."""
    doc = pymupdf.open()
    try:
        build_page_1_overview(doc, dict_name=dict_name, tag_size_mm=tag_size_mm)
        build_page_2_apriltag_set(doc, dict_name=dict_name, tag_size_mm=tag_size_mm)
        build_page_3_qr_set(doc)

        out = Path(output_path)
        out.parent.mkdir(parents=True, exist_ok=True)
        doc.save(str(out), garbage=4, deflate=True)
        return out
    finally:
        doc.close()


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Sinh file PDF A4 (vector 1:1) chứa AprilTag 35x35 mm và QR test 2 camera"
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=DEFAULT_PDF_PATH,
        help="Đường dẫn file PDF đầu ra",
    )
    parser.add_argument(
        "--dict",
        default=APRILTAG_DICT_NAME,
        help=f"Họ mã AprilTag (mặc định: {APRILTAG_DICT_NAME})",
    )
    parser.add_argument(
        "--tag-size-mm",
        type=float,
        default=APRILTAG_SIZE_MM,
        help=f"Kích thước cạnh AprilTag mm (mặc định: {APRILTAG_SIZE_MM})",
    )
    args = parser.parse_args(argv)

    out = generate_dual_cam_test_pdf(
        output_path=args.out,
        dict_name=args.dict,
        tag_size_mm=args.tag_size_mm,
    )
    print(f"[OK] Đã tạo file PDF test 2 camera tại: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
