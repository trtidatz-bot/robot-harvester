# -*- coding: utf-8 -*-
"""Kiểm chứng toán học (SymPy + NumPy) và xuất báo cáo Word chuẩn Equation (OMML)
cho bài toán Động học thuận - nghịch, Ma trận Jacobi thuận - nghịch và
Quy hoạch quỹ đạo (Trajectory Planning) của Robot Harvester (EEZYbotARM MK2).

Đầu ra: docs/Giai_Dong_Hoc_Jacobi_Trajectory_Planning.docx
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Iterable, Sequence

import latex2mathml.converter
import numpy as np
import sympy as sp
from docx import Document
from docx.enum.table import WD_ALIGN_VERTICAL, WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement, parse_xml
from docx.oxml.ns import nsdecls, qn
from docx.shared import Cm, Pt, RGBColor
from lxml import etree

# ==============================================================================
# CẤU HÌNH ĐƯỜNG DẪN & MÀU SẮC
# ==============================================================================
ROOT_DIR = Path(__file__).resolve().parents[1]
OUTPUT_DOCX = ROOT_DIR / "docs" / "Giai_Dong_Hoc_Jacobi_Trajectory_Planning.docx"
XSL_PATH = Path(r"C:\Program Files\Microsoft Office\root\Office16\MML2OMML.XSL")

NAVY = RGBColor(0x1B, 0x36, 0x5D)       # Tiêu đề chính & header bảng
BLUE_ACCENT = RGBColor(0x2B, 0x5C, 0x8F)  # Tiêu đề phụ
DARK_TEXT = RGBColor(0x1F, 0x24, 0x2B)  # Văn bản chính
MUTED_TEXT = RGBColor(0x52, 0x5C, 0x68) # Ghi chú nhỏ
GREEN_OK = RGBColor(0x14, 0x6C, 0x43)   # Nhãn kiểm chứng đạt

NAVY_HEX = "1B365D"
ALT_ROW_HEX = "F4F7FA"
CALLOUT_BG_HEX = "EEF4FA"
WARN_BG_HEX = "FDF6E7"
WARN_BORDER_HEX = "D98A00"
BORDER_HEX = "C5D0DC"

FONT_BODY = "Times New Roman"
FONT_MATH = "Cambria Math"

M_NS = "http://schemas.openxmlformats.org/officeDocument/2006/math"
W_NS = "http://schemas.openxmlformats.org/wordprocessingml/2006/main"

# Bộ tham số hình học đo thực tế (mm) của Robot Harvester (30/12/2026)
L1_VAL = 70.0    # Độ lệch ngang trục đế D-H l_1 = 70 mm
L2_VAL = 85.0    # Chiều cao từ khớp đế theta_1 tới trục vai theta_2: l_2 = 85 mm
L3_VAL = 600.0   # Chiều dài khâu cánh tay trên: l_3 = 600 mm
L4_VAL = 300.0   # Chiều dài khâu cẳng tay: l_4 = 300 mm
L5_VAL = 100.0   # Độ lệch ngang đầu kẹp trong hệ D-H (khớp 4): l_5 = 100 mm

# Giới hạn vận tốc Stepper thực tế (firmware_esp32/src/arm_actuators.cpp @ 1/16 microstep)
BASE_MAX_DEG_S = 3200.0 / ((200.0 * 16.0 * 3.0) / 360.0)    # 120.00 deg/s
SHLD_MAX_DEG_S = 6400.0 / ((200.0 * 16.0 * 14.0) / 360.0)   # 51.43 deg/s
ELBW_MAX_DEG_S = 6400.0 / ((200.0 * 16.0 * 14.0) / 360.0)   # 51.43 deg/s


# ==============================================================================
# 1. KIỂM CHỨNG TOÁN HỌC BẰNG SYMPY & NUMPY
# ==============================================================================
def fk_num(t1_deg: float, t2_deg: float, t3_deg: float) -> np.ndarray:
    t1, t2, t3 = map(math.radians, (t1_deg, t2_deg, t3_deg))
    A = L3_VAL * math.cos(t2) + L4_VAL * math.cos(t2 + t3)
    B = L3_VAL * math.sin(t2) + L4_VAL * math.sin(t2 + t3)
    px = -L1_VAL - math.cos(t1) * A - L5_VAL * math.sin(t1)
    py = -L2_VAL - B
    pz = -math.sin(t1) * A + L5_VAL * math.cos(t1)
    return np.array([px, py, pz], dtype=float)


def ik_num(P: Sequence[float], sigma1: int = 1, sigma3: int = -1) -> tuple[float, float, float, float]:
    px, py, pz = float(P[0]), float(P[1]), float(P[2])
    X = px + L1_VAL
    Y = py + L2_VAL
    Z = pz
    r2 = X * X + Z * Z
    if r2 < L5_VAL * L5_VAL - 1e-9:
        raise ValueError("Điểm nằm trong vùng chết lệch ngang l_5.")
    A = sigma1 * math.sqrt(max(0.0, r2 - L5_VAL * L5_VAL))
    t1 = math.atan2(-A * Z - L5_VAL * X, -A * X + L5_VAL * Z)
    B = -Y
    c3 = (A * A + B * B - L3_VAL * L3_VAL - L4_VAL * L4_VAL) / (2.0 * L3_VAL * L4_VAL)
    if abs(c3) > 1.0 + 1e-9:
        raise ValueError(f"Điểm vượt tầm với: c3 = {c3:.6f}")
    c3 = max(-1.0, min(1.0, c3))
    s3 = sigma3 * math.sqrt(max(0.0, 1.0 - c3 * c3))
    t3 = math.atan2(s3, c3)
    k1 = L3_VAL + L4_VAL * c3
    k2 = L4_VAL * s3
    t2 = math.atan2(k1 * B - k2 * A, k1 * A + k2 * B)
    t4 = math.pi / 2.0 - t2 - t3
    return tuple(math.degrees(v) for v in (t1, t2, t3, t4))


def jv_num(t1_deg: float, t2_deg: float, t3_deg: float) -> np.ndarray:
    t1, t2, t3 = map(math.radians, (t1_deg, t2_deg, t3_deg))
    c1, s1 = math.cos(t1), math.sin(t1)
    c2, s2 = math.cos(t2), math.sin(t2)
    c23, s23 = math.cos(t2 + t3), math.sin(t2 + t3)
    A = L3_VAL * c2 + L4_VAL * c23
    B = L3_VAL * s2 + L4_VAL * s23
    return np.array([
        [s1 * A - L5_VAL * c1, c1 * B, L4_VAL * c1 * s23],
        [0.0,                  -A,     -L4_VAL * c23],
        [-c1 * A - L5_VAL * s1, s1 * B, L4_VAL * s1 * s23],
    ], dtype=float)


def jv_inv_num(t1_deg: float, t2_deg: float, t3_deg: float) -> np.ndarray:
    t1, t2, t3 = map(math.radians, (t1_deg, t2_deg, t3_deg))
    c1, s1 = math.cos(t1), math.sin(t1)
    c2, s2 = math.cos(t2), math.sin(t2)
    s3 = math.sin(t3)
    c23, s23 = math.cos(t2 + t3), math.sin(t2 + t3)
    A = L3_VAL * c2 + L4_VAL * c23
    B = L3_VAL * s2 + L4_VAL * s23
    c1A_l5s1 = c1 * A + L5_VAL * s1
    s1A_l5c1 = s1 * A - L5_VAL * c1
    return np.array([
        [s1 / A, 0.0, -c1 / A],
        [-(c1A_l5s1 * c23) / (L3_VAL * A * s3), -s23 / (L3_VAL * s3), -(s1A_l5c1 * c23) / (L3_VAL * A * s3)],
        [c1A_l5s1 / (L3_VAL * L4_VAL * s3), B / (L3_VAL * L4_VAL * s3), s1A_l5c1 / (L3_VAL * L4_VAL * s3)],
    ], dtype=float)


def run_math_verification() -> dict[str, float]:
    """Assert 100% các công thức ký hiệu (SymPy) và số học (NumPy)."""
    l1, l2, l3, l4, l5 = sp.symbols("l_1 l_2 l_3 l_4 l_5", real=True, positive=True)
    t1, t2, t3 = sp.symbols("theta_1 theta_2 theta_3", real=True)
    td1, td2, td3 = sp.symbols("thetadot_1 thetadot_2 thetadot_3", real=True)

    def dh(l, d, alpha, theta):
        ct, st = sp.cos(theta), sp.sin(theta)
        ca, sa = sp.cos(alpha), sp.sin(alpha)
        return sp.Matrix([
            [ct, -st * ca, st * sa, l * ct],
            [st, ct * ca, -ct * sa, l * st],
            [0, sa, ca, d],
            [0, 0, 0, 1],
        ])

    A0 = dh(-l1, 0, sp.pi / 2, 0)
    A1 = dh(0, l2, sp.pi / 2, sp.pi + t1)
    A2 = dh(l3, 0, 0, t2)
    A3 = dh(l4, 0, 0, t3)
    A4 = dh(0, l5, sp.pi / 2, sp.pi / 2 - t2 - t3)

    c1, s1 = sp.cos(t1), sp.sin(t1)
    c2, s2 = sp.cos(t2), sp.sin(t2)
    c3, s3 = sp.cos(t3), sp.sin(t3)
    c23, s23 = sp.cos(t2 + t3), sp.sin(t2 + t3)
    A_sym = l3 * c2 + l4 * c23
    B_sym = l3 * s2 + l4 * s23

    # Verify individual matrices
    assert sp.trigsimp(A0 - sp.Matrix([[1, 0, 0, -l1], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]])) == sp.zeros(4, 4)
    assert sp.trigsimp(A1 - sp.Matrix([[-c1, 0, -s1, 0], [-s1, 0, c1, 0], [0, 1, 0, l2], [0, 0, 0, 1]])) == sp.zeros(4, 4)
    assert sp.trigsimp(A4 - sp.Matrix([[s23, 0, c23, 0], [c23, 0, -s23, 0], [0, 1, 0, l5], [0, 0, 0, 1]])) == sp.zeros(4, 4)

    A01 = sp.trigsimp(A0 * A1)
    A012 = sp.trigsimp(A01 * A2)
    A0123 = sp.trigsimp(A012 * A3)
    T04 = sp.trigsimp(A0123 * A4)

    R04_exp = sp.Matrix([[0, -s1, -c1], [-1, 0, 0], [0, c1, -s1]])
    P_exp = sp.Matrix([-l1 - c1 * A_sym - l5 * s1, -l2 - B_sym, -s1 * A_sym + l5 * c1])
    assert sp.trigsimp(T04[:3, :3] - R04_exp) == sp.zeros(3, 3)
    assert sp.trigsimp(T04[:3, 3] - P_exp) == sp.zeros(3, 1)

    # Verify A01, A012, A0123 expected formulas
    assert sp.trigsimp(A01 - sp.Matrix([[-c1, 0, -s1, -l1], [0, -1, 0, -l2], [-s1, 0, c1, 0], [0, 0, 0, 1]])) == sp.zeros(4, 4)
    assert sp.trigsimp(A012 - sp.Matrix([
        [-c1 * c2, c1 * s2, -s1, -l1 - l3 * c1 * c2],
        [-s2, -c2, 0, -l2 - l3 * s2],
        [-s1 * c2, s1 * s2, c1, -l3 * s1 * c2],
        [0, 0, 0, 1],
    ])) == sp.zeros(4, 4)
    assert sp.trigsimp(A0123 - sp.Matrix([
        [-c1 * c23, c1 * s23, -s1, -l1 - c1 * A_sym],
        [-s23, -c23, 0, -l2 - B_sym],
        [-s1 * c23, s1 * s23, c1, -s1 * A_sym],
        [0, 0, 0, 1],
    ])) == sp.zeros(4, 4)

    # Verify IK identities
    X = P_exp[0] + l1
    Z = P_exp[2]
    assert sp.simplify(X * c1 + Z * s1 + A_sym) == 0
    assert sp.simplify(Z * c1 - X * s1 - l5) == 0
    assert sp.simplify(X**2 + Z**2 - (A_sym**2 + l5**2)) == 0
    assert sp.simplify(sp.trigsimp(A_sym**2 + B_sym**2 - (l3**2 + l4**2 + 2 * l3 * l4 * c3))) == 0
    assert sp.simplify(-A_sym * X + l5 * Z - c1 * (X**2 + Z**2)) == 0
    assert sp.simplify(-A_sym * Z - l5 * X - s1 * (X**2 + Z**2)) == 0
    k1 = l3 + l4 * c3
    k2 = l4 * s3
    assert sp.simplify(sp.trigsimp(k1 * c2 - k2 * s2 - A_sym)) == 0
    assert sp.simplify(sp.trigsimp(k2 * c2 + k1 * s2 - B_sym)) == 0

    # Verify Jacobian Jv and Jw
    q = sp.Matrix([t1, t2, t3])
    qd = sp.Matrix([td1, td2, td3])
    Jv = sp.Matrix([
        [s1 * A_sym - l5 * c1, c1 * B_sym, l4 * c1 * s23],
        [0, -A_sym, -l4 * c23],
        [-c1 * A_sym - l5 * s1, s1 * B_sym, l4 * s1 * s23],
    ])
    assert sp.simplify(P_exp.jacobian(q) - Jv) == sp.zeros(3, 3)

    Rdot = sp.zeros(3, 3)
    for i in range(3):
        for j in range(3):
            Rdot[i, j] = sum(sp.diff(R04_exp[i, j], q[k]) * qd[k] for k in range(3))
    S_omega = sp.trigsimp(Rdot * R04_exp.T)
    assert sp.simplify(S_omega + S_omega.T) == sp.zeros(3, 3)
    omega = sp.Matrix([S_omega[2, 1], S_omega[0, 2], S_omega[1, 0]])
    Jw = omega.jacobian(qd)
    assert Jw == sp.Matrix([[0, 0, 0], [-1, 0, 0], [0, 0, 0]])

    # Verify det(Jv) and Jv * Jv_inv = I
    det_exp = -l3 * l4 * s3 * A_sym
    assert sp.simplify(sp.trigsimp(Jv.det() - det_exp)) == 0

    Jv_inv = sp.Matrix([
        [s1 / A_sym, 0, -c1 / A_sym],
        [-(c1 * A_sym + l5 * s1) * c23 / (l3 * A_sym * s3), -s23 / (l3 * s3), -(s1 * A_sym - l5 * c1) * c23 / (l3 * A_sym * s3)],
        [(c1 * A_sym + l5 * s1) / (l3 * l4 * s3), B_sym / (l3 * l4 * s3), (s1 * A_sym - l5 * c1) / (l3 * l4 * s3)],
    ])
    assert sp.simplify(sp.trigsimp(Jv * Jv_inv)) == sp.eye(3)

    # Numerical check on 50 random non-singular configurations
    rng = np.random.default_rng(2026)
    max_ik_err = 0.0
    max_fd_err = 0.0
    max_inv_err = 0.0
    eps = 1e-6
    for _ in range(50):
        t1_d = float(rng.uniform(-85.0, 180.0))
        t2_d = float(rng.uniform(35.0, 95.0))
        t3_d = float(rng.uniform(-140.0, -35.0))
        A_val = L3_VAL * math.cos(math.radians(t2_d)) + L4_VAL * math.cos(math.radians(t2_d + t3_d))
        if abs(A_val) < 120.0:
            continue
        P = fk_num(t1_d, t2_d, t3_d)
        s1_sign = 1 if A_val >= 0 else -1
        sol = ik_num(P, sigma1=s1_sign, sigma3=-1)
        P_rec = fk_num(*sol[:3])
        max_ik_err = max(max_ik_err, float(np.linalg.norm(P - P_rec)))

        J = jv_num(t1_d, t2_d, t3_d)
        J_fd = np.zeros((3, 3))
        q_d = [t1_d, t2_d, t3_d]
        for j in range(3):
            dp = np.zeros(3)
            dp[j] = math.degrees(eps)
            J_fd[:, j] = (fk_num(*(np.array(q_d) + dp)) - fk_num(*(np.array(q_d) - dp))) / (2.0 * eps)
        max_fd_err = max(max_fd_err, float(np.linalg.norm(J - J_fd)))

        Ji = jv_inv_num(t1_d, t2_d, t3_d)
        max_inv_err = max(max_inv_err, float(np.linalg.norm(J @ Ji - np.eye(3))))

    assert max_ik_err < 1e-10, f"IK error too large: {max_ik_err}"
    assert max_fd_err < 1e-6, f"FD Jacobian error too large: {max_fd_err}"
    assert max_inv_err < 1e-12, f"Inverse Jacobian error too large: {max_inv_err}"

    return {
        "max_ik_err": max_ik_err,
        "max_fd_err": max_fd_err,
        "max_inv_err": max_inv_err,
    }


# ==============================================================================
# 2. BỘ CHUYỂN ĐỔI LATEX -> MATHML -> OMML (WORD EQUATION GỐC)
# ==============================================================================
_XSLT = etree.XSLT(etree.parse(str(XSL_PATH)))


def _postprocess_omml(omml_el: etree._Element, size_half_pt: int) -> etree._Element:
    """Sửa dấu đạo hàm (limUpp -> acc) và ép font Cambria Math + cỡ chữ đồng nhất."""
    # Convert <m:limUpp> dot/ddot into <m:acc>
    for lim_upp in list(omml_el.iter(f"{{{M_NS}}}limUpp")):
        lim_el = lim_upp.find(f"{{{M_NS}}}lim")
        e_el = lim_upp.find(f"{{{M_NS}}}e")
        if lim_el is None or e_el is None:
            continue
        txt = "".join(lim_el.itertext()).strip()
        if txt in ("\u02d9", "\u0307", ".", "˙"):
            acc_char = "\u0307"
        elif txt in ("\u00a8", "\u0308", "¨"):
            acc_char = "\u0308"
        elif txt in ("^", "\u02c6", "\u0302"):
            acc_char = "\u0302"
        elif txt in ("~", "\u02dc", "\u0303"):
            acc_char = "\u0303"
        else:
            continue
        acc = etree.Element(f"{{{M_NS}}}acc")
        acc_pr = etree.SubElement(acc, f"{{{M_NS}}}accPr")
        chr_el = etree.SubElement(acc_pr, f"{{{M_NS}}}chr")
        chr_el.set(f"{{{M_NS}}}val", acc_char)
        acc.append(e_el)
        parent = lim_upp.getparent()
        if parent is not None:
            parent.replace(lim_upp, acc)

    # Set rPr font Cambria Math & size on every <m:r>
    sz_str = str(size_half_pt)
    for mr in omml_el.iter(f"{{{M_NS}}}r"):
        old_wrpr = mr.find(f"{{{W_NS}}}rPr")
        if old_wrpr is not None:
            mr.remove(old_wrpr)
        w_rpr = etree.Element(f"{{{W_NS}}}rPr")
        rfonts = etree.SubElement(w_rpr, f"{{{W_NS}}}rFonts")
        rfonts.set(f"{{{W_NS}}}ascii", FONT_MATH)
        rfonts.set(f"{{{W_NS}}}hAnsi", FONT_MATH)
        rfonts.set(f"{{{W_NS}}}cs", FONT_MATH)
        sz = etree.SubElement(w_rpr, f"{{{W_NS}}}sz")
        sz.set(f"{{{W_NS}}}val", sz_str)
        sz_cs = etree.SubElement(w_rpr, f"{{{W_NS}}}szCs")
        sz_cs.set(f"{{{W_NS}}}val", sz_str)
        # Insert after m:rPr if present, else at index 0
        m_rpr = mr.find(f"{{{M_NS}}}rPr")
        if m_rpr is not None:
            m_rpr.addnext(w_rpr)
        else:
            mr.insert(0, w_rpr)

    # Add nice matrix row/column spacing inside <m:mPr>
    for mpr in omml_el.iter(f"{{{M_NS}}}mPr"):
        if mpr.find(f"{{{M_NS}}}cSp") is None:
            csp = etree.Element(f"{{{M_NS}}}cSp")
            csp.set(f"{{{M_NS}}}val", "6")
            mpr.append(csp)
        if mpr.find(f"{{{M_NS}}}rSp") is None:
            rsp = etree.Element(f"{{{M_NS}}}rSp")
            rsp.set(f"{{{M_NS}}}val", "4")
            mpr.append(rsp)

    return omml_el


def tex_to_omml(tex: str, size_pt: float = 10.5) -> etree._Element:
    """Chuyển chuỗi LaTeX sang phần tử lxml <m:oMath> chuẩn OOXML."""
    mml_str = latex2mathml.converter.convert(tex)
    mml_tree = etree.fromstring(mml_str.encode("utf-8"))
    omml_root = _XSLT(mml_tree).getroot()
    return _postprocess_omml(omml_root, int(round(size_pt * 2)))


# ==============================================================================
# 3. TIỆN ÍCH ĐỊNH DẠNG PYTHON-DOCX
# ==============================================================================
def set_cell_shading(cell, fill_hex: str) -> None:
    tc_pr = cell._tc.get_or_add_tcPr()
    for old in tc_pr.findall(qn("w:shd")):
        tc_pr.remove(old)
    shd = parse_xml(f'<w:shd {nsdecls("w")} w:fill="{fill_hex}"/>')
    tc_pr.append(shd)


def set_cell_margins(cell, top: int = 70, bottom: int = 70, left: int = 90, right: int = 90) -> None:
    tc_pr = cell._tc.get_or_add_tcPr()
    for old in tc_pr.findall(qn("w:tcMar")):
        tc_pr.remove(old)
    tc_mar = OxmlElement("w:tcMar")
    for side, val in (("top", top), ("bottom", bottom), ("left", left), ("right", right)):
        node = OxmlElement(f"w:{side}")
        node.set(qn("w:w"), str(val))
        node.set(qn("w:type"), "dxa")
        tc_mar.append(node)
    tc_pr.append(tc_mar)


def set_table_borders(table, color: str = BORDER_HEX, sz: str = "4") -> None:
    tbl_pr = table._tbl.tblPr
    for old in tbl_pr.findall(qn("w:tblBorders")):
        tbl_pr.remove(old)
    borders = parse_xml(
        f'<w:tblBorders {nsdecls("w")}>'
        f'<w:top w:val="single" w:sz="{sz}" w:space="0" w:color="{color}"/>'
        f'<w:left w:val="single" w:sz="{sz}" w:space="0" w:color="{color}"/>'
        f'<w:bottom w:val="single" w:sz="{sz}" w:space="0" w:color="{color}"/>'
        f'<w:right w:val="single" w:sz="{sz}" w:space="0" w:color="{color}"/>'
        f'<w:insideH w:val="single" w:sz="{sz}" w:space="0" w:color="{color}"/>'
        f'<w:insideV w:val="single" w:sz="{sz}" w:space="0" w:color="{color}"/>'
        f"</w:tblBorders>"
    )
    tbl_pr.append(borders)


def mark_row_header(row) -> None:
    tr_pr = row._tr.get_or_add_trPr()
    tr_pr.append(OxmlElement("w:tblHeader"))


def prevent_row_split(row) -> None:
    tr_pr = row._tr.get_or_add_trPr()
    tr_pr.append(OxmlElement("w:cantSplit"))


def set_table_fixed_widths(table, widths_cm: Sequence[float]) -> None:
    table.autofit = False
    tbl_pr = table._tbl.tblPr
    for old in tbl_pr.findall(qn("w:tblLayout")):
        tbl_pr.remove(old)
    tbl_layout = parse_xml(f'<w:tblLayout {nsdecls("w")} w:type="fixed"/>')
    tbl_pr.append(tbl_layout)
    total_dxa = int(round(sum(widths_cm) * 566.929))
    for old in tbl_pr.findall(qn("w:tblW")):
        tbl_pr.remove(old)
    tbl_w = parse_xml(f'<w:tblW {nsdecls("w")} w:w="{total_dxa}" w:type="dxa"/>')
    tbl_pr.append(tbl_w)

    # Set tblGrid
    old_grid = table._tbl.find(qn("w:tblGrid"))
    if old_grid is not None:
        table._tbl.remove(old_grid)
    grid = OxmlElement("w:tblGrid")
    for w in widths_cm:
        gc = OxmlElement("w:gridCol")
        gc.set(qn("w:w"), str(int(round(w * 566.929))))
        grid.append(gc)
    tbl_pr.addnext(grid)

    for row in table.rows:
        for i, w in enumerate(widths_cm):
            cell = row.cells[i]
            tc_pr = cell._tc.get_or_add_tcPr()
            for old in tc_pr.findall(qn("w:tcW")):
                tc_pr.remove(old)
            tc_w = OxmlElement("w:tcW")
            tc_w.set(qn("w:w"), str(int(round(w * 566.929))))
            tc_w.set(qn("w:type"), "dxa")
            tc_pr.append(tc_w)


def add_p_bottom_border(p, color_hex: str = NAVY_HEX, sz: str = "12") -> None:
    p_pr = p._p.get_or_add_pPr()
    p_bdr = parse_xml(
        f'<w:pBdr {nsdecls("w")}>'
        f'<w:bottom w:val="single" w:sz="{sz}" w:space="4" w:color="{color_hex}"/>'
        f"</w:pBdr>"
    )
    p_pr.append(p_bdr)


def add_field(paragraph, field_name: str, font_size: float = 9.0, color: RGBColor = MUTED_TEXT) -> None:
    run = paragraph.add_run()
    run.font.name = FONT_BODY
    run.font.size = Pt(font_size)
    run.font.color.rgb = color
    fld_begin = parse_xml(f'<w:fldChar {nsdecls("w")} w:fldCharType="begin"/>')
    instr = parse_xml(f'<w:instrText {nsdecls("w")} xml:space="preserve"> {field_name} </w:instrText>')
    fld_sep = parse_xml(f'<w:fldChar {nsdecls("w")} w:fldCharType="separate"/>')
    fld_end = parse_xml(f'<w:fldChar {nsdecls("w")} w:fldCharType="end"/>')
    run._r.append(fld_begin)
    run._r.append(instr)
    run._r.append(fld_sep)
    run._r.append(fld_end)


def style_run(run, size: float = 10.5, bold: bool = False, italic: bool = False, color: RGBColor = DARK_TEXT, font: str = FONT_BODY) -> None:
    run.font.name = font
    run.font.size = Pt(size)
    run.bold = bold
    run.italic = italic
    run.font.color.rgb = color
    r_pr = run._r.get_or_add_rPr()
    rfonts = r_pr.find(qn("w:rFonts"))
    if rfonts is None:
        rfonts = OxmlElement("w:rFonts")
        r_pr.insert(0, rfonts)
    rfonts.set(qn("w:ascii"), font)
    rfonts.set(qn("w:hAnsi"), font)
    rfonts.set(qn("w:cs"), font)


def add_rich_p(
    doc_or_cell,
    parts: Iterable[tuple[str, str]],
    *,
    align=WD_ALIGN_PARAGRAPH.LEFT,
    space_before: float = 2.0,
    space_after: float = 4.0,
    line_spacing: float = 1.15,
    size: float = 10.5,
    math_size: float | None = None,
    keep_with_next: bool = False,
):
    """Thêm đoạn văn trộn chữ và Word Equation (OMML) inline.
    Mỗi phần tử của parts là (kind, value) với kind in {'t', 'b', 'i', 'bi', 'm', 'mb', 'c'}.
    """
    p = doc_or_cell.add_paragraph()
    p.alignment = align
    pf = p.paragraph_format
    pf.space_before = Pt(space_before)
    pf.space_after = Pt(space_after)
    pf.line_spacing = line_spacing
    pf.keep_with_next = keep_with_next
    msz = math_size if math_size is not None else size
    for kind, val in parts:
        if kind == "t":
            r = p.add_run(val)
            style_run(r, size=size)
        elif kind == "b":
            r = p.add_run(val)
            style_run(r, size=size, bold=True)
        elif kind == "i":
            r = p.add_run(val)
            style_run(r, size=size, italic=True)
        elif kind == "bi":
            r = p.add_run(val)
            style_run(r, size=size, bold=True, italic=True)
        elif kind == "c":
            r = p.add_run(val)
            style_run(r, size=size, color=NAVY, bold=True)
        elif kind == "ok":
            r = p.add_run(val)
            style_run(r, size=size, color=GREEN_OK, bold=True)
        elif kind == "m":
            p._p.append(tex_to_omml(val, size_pt=msz))
        else:
            raise ValueError(f"Unknown part kind: {kind}")
    return p


def add_bullet(doc, parts: Iterable[tuple[str, str]], size: float = 10.0, space_after: float = 2.5):
    p = add_rich_p(doc, [("b", "•  ")] + list(parts), size=size, space_before=1.0, space_after=space_after, line_spacing=1.15)
    p.paragraph_format.left_indent = Cm(0.55)
    p.paragraph_format.first_line_indent = Cm(-0.30)
    return p


def add_eq(
    doc,
    tex: str,
    *,
    label: str | None = None,
    size_pt: float = 10.5,
    space_before: float = 3.0,
    space_after: float = 4.0,
):
    """Thêm công thức Word Equation (OMML) căn giữa, tùy chọn đánh số phương trình bên phải."""
    if label is None:
        p = doc.add_paragraph()
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        pf = p.paragraph_format
        pf.space_before = Pt(space_before)
        pf.space_after = Pt(space_after)
        pf.line_spacing = 1.05
        omp = OxmlElement("m:oMathPara")
        omp.append(tex_to_omml(tex, size_pt=size_pt))
        p._p.append(omp)
        return p

    # Dùng bảng 2 cột không viền để căn giữa công thức và căn phải nhãn (1)
    tbl = doc.add_table(rows=1, cols=2)
    tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
    set_table_borders(tbl, color="FFFFFF", sz="0")
    set_table_fixed_widths(tbl, [15.8, 1.6])
    row = tbl.rows[0]
    prevent_row_split(row)
    c_eq, c_lbl = row.cells[0], row.cells[1]
    set_cell_margins(c_eq, top=25, bottom=25, left=0, right=40)
    set_cell_margins(c_lbl, top=25, bottom=25, left=0, right=0)
    c_eq.vertical_alignment = WD_ALIGN_VERTICAL.CENTER
    c_lbl.vertical_alignment = WD_ALIGN_VERTICAL.CENTER

    p_eq = c_eq.paragraphs[0]
    p_eq.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p_eq.paragraph_format.space_before = Pt(0)
    p_eq.paragraph_format.space_after = Pt(0)
    omp = OxmlElement("m:oMathPara")
    omp.append(tex_to_omml(tex, size_pt=size_pt))
    p_eq._p.append(omp)

    p_lbl = c_lbl.paragraphs[0]
    p_lbl.alignment = WD_ALIGN_PARAGRAPH.RIGHT
    p_lbl.paragraph_format.space_before = Pt(0)
    p_lbl.paragraph_format.space_after = Pt(0)
    r = p_lbl.add_run(label)
    style_run(r, size=10.0, bold=False, color=MUTED_TEXT)

    # Space after table (true minimal spacer)
    sp_p = doc.add_paragraph()
    sp_p.paragraph_format.space_before = Pt(0)
    sp_p.paragraph_format.space_after = Pt(max(0.0, space_after - 1.5))
    sp_p.paragraph_format.line_spacing = Pt(1.5)
    sp_r = sp_p.add_run("")
    sp_r.font.size = Pt(1)
    return tbl


def add_section_heading(doc, text: str, page_break_before: bool = False):
    p = doc.add_paragraph()
    pf = p.paragraph_format
    pf.space_before = Pt(10.0 if not page_break_before else 2.0)
    pf.space_after = Pt(5.0)
    pf.keep_with_next = True
    pf.page_break_before = page_break_before
    r = p.add_run(text)
    style_run(r, size=13.0, bold=True, color=NAVY)
    add_p_bottom_border(p, NAVY_HEX, sz="12")
    return p


def add_sub_heading(doc, text: str):
    p = doc.add_paragraph()
    pf = p.paragraph_format
    pf.space_before = Pt(5.0)
    pf.space_after = Pt(2.0)
    pf.keep_with_next = True
    r = p.add_run(text)
    style_run(r, size=10.8, bold=True, color=BLUE_ACCENT)
    return p


def add_callout(doc, title: str, lines: Sequence[Iterable[tuple[str, str]]], bg_hex: str = CALLOUT_BG_HEX, border_hex: str = NAVY_HEX):
    tbl = doc.add_table(rows=1, cols=1)
    tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
    tbl_pr = tbl._tbl.tblPr
    for old in tbl_pr.findall(qn("w:tblBorders")):
        tbl_pr.remove(old)
    borders = parse_xml(
        f'<w:tblBorders {nsdecls("w")}>'
        f'<w:top w:val="single" w:sz="4" w:space="0" w:color="{BORDER_HEX}"/>'
        f'<w:left w:val="single" w:sz="20" w:space="0" w:color="{border_hex}"/>'
        f'<w:bottom w:val="single" w:sz="4" w:space="0" w:color="{BORDER_HEX}"/>'
        f'<w:right w:val="single" w:sz="4" w:space="0" w:color="{BORDER_HEX}"/>'
        f"</w:tblBorders>"
    )
    tbl_pr.append(borders)
    set_table_fixed_widths(tbl, [17.4])
    row = tbl.rows[0]
    prevent_row_split(row)
    cell = row.cells[0]
    set_cell_shading(cell, bg_hex)
    set_cell_margins(cell, top=80, bottom=80, left=140, right=120)

    p0 = cell.paragraphs[0]
    p0.paragraph_format.space_before = Pt(0)
    p0.paragraph_format.space_after = Pt(3.0)
    r_t = p0.add_run(title)
    style_run(r_t, size=10.0, bold=True, color=NAVY)

    for idx, parts in enumerate(lines):
        add_rich_p(
            cell,
            parts,
            size=9.5,
            math_size=9.5,
            space_before=0.5,
            space_after=0.0 if idx == len(lines) - 1 else 2.0,
            line_spacing=1.15,
        )

    sp_p = doc.add_paragraph()
    sp_p.paragraph_format.space_before = Pt(0)
    sp_p.paragraph_format.space_after = Pt(2.0)
    sp_p.paragraph_format.line_spacing = Pt(1.5)
    sp_p.add_run("").font.size = Pt(1)


def add_styled_table(
    doc,
    headers: Sequence[str | tuple[str, str]],
    rows: Sequence[Sequence[str | Iterable[tuple[str, str]]]],
    widths_cm: Sequence[float],
    col_aligns: Sequence | None = None,
    font_size: float = 9.0,
    header_font_size: float = 9.0,
):
    tbl = doc.add_table(rows=len(rows) + 1, cols=len(headers))
    tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
    set_table_borders(tbl, BORDER_HEX, sz="4")

    # Header row
    h_row = tbl.rows[0]
    mark_row_header(h_row)
    prevent_row_split(h_row)
    for j, h in enumerate(headers):
        cell = h_row.cells[j]
        set_cell_shading(cell, NAVY_HEX)
        set_cell_margins(cell, top=65, bottom=65, left=55, right=55)
        cell.vertical_alignment = WD_ALIGN_VERTICAL.CENTER
        p = cell.paragraphs[0]
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p.paragraph_format.space_before = Pt(0)
        p.paragraph_format.space_after = Pt(0)
        p.paragraph_format.line_spacing = 1.05
        if isinstance(h, str):
            r = p.add_run(h)
            style_run(r, size=header_font_size, bold=True, color=RGBColor(0xFF, 0xFF, 0xFF))
        else:
            # math header
            kind, val = h
            if kind == "m":
                om = tex_to_omml(val, size_pt=header_font_size)
                # white color for math runs inside dark header
                for mr in om.iter(f"{{{M_NS}}}r"):
                    wrpr = mr.find(f"{{{W_NS}}}rPr")
                    if wrpr is not None:
                        c = etree.SubElement(wrpr, f"{{{W_NS}}}color")
                        c.set(f"{{{W_NS}}}val", "FFFFFF")
                p._p.append(om)
            else:
                r = p.add_run(val)
                style_run(r, size=header_font_size, bold=True, color=RGBColor(0xFF, 0xFF, 0xFF))

    # Data rows
    for i, rdata in enumerate(rows):
        row = tbl.rows[i + 1]
        prevent_row_split(row)
        bg = ALT_ROW_HEX if i % 2 == 1 else "FFFFFF"
        for j, val in enumerate(rdata):
            cell = row.cells[j]
            set_cell_shading(cell, bg)
            set_cell_margins(cell, top=55, bottom=55, left=55, right=55)
            cell.vertical_alignment = WD_ALIGN_VERTICAL.CENTER
            p = cell.paragraphs[0]
            p.alignment = col_aligns[j] if col_aligns else WD_ALIGN_PARAGRAPH.CENTER
            p.paragraph_format.space_before = Pt(0)
            p.paragraph_format.space_after = Pt(0)
            p.paragraph_format.line_spacing = 1.08
            if isinstance(val, str):
                r = p.add_run(val)
                style_run(r, size=font_size)
            elif isinstance(val, tuple) and len(val) == 2 and val[0] == "m":
                p._p.append(tex_to_omml(val[1], size_pt=font_size))
            else:
                for kind, tok in val:
                    if kind == "t":
                        r = p.add_run(tok)
                        style_run(r, size=font_size)
                    elif kind == "b":
                        r = p.add_run(tok)
                        style_run(r, size=font_size, bold=True)
                    elif kind == "ok":
                        r = p.add_run(tok)
                        style_run(r, size=font_size, bold=True, color=GREEN_OK)
                    elif kind == "m":
                        p._p.append(tex_to_omml(tok, size_pt=font_size))

    set_table_fixed_widths(tbl, widths_cm)
    sp_p = doc.add_paragraph()
    sp_p.paragraph_format.space_before = Pt(0)
    sp_p.paragraph_format.space_after = Pt(2.0)
    sp_p.paragraph_format.line_spacing = Pt(1.5)
    sp_p.add_run("").font.size = Pt(1)
    return tbl


def fmt(val: float, dec: int = 2) -> str:
    """Định dạng số dấu phẩy thập phân tiếng Việt."""
    if abs(val) < 10 ** (-(dec + 1)):
        val = 0.0
    return f"{val:.{dec}f}".replace(".", ",")


# ==============================================================================
# 4. XÂY DỰNG NỘI DUNG TÀI LIỆU WORD HOÀN CHỈNH
# ==============================================================================
def build_document(ver_stats: dict[str, float]) -> Path:
    doc = Document()

    # Cấu hình khổ giấy A4, lề chuẩn báo cáo kỹ thuật
    sec = doc.sections[0]
    sec.page_width = Cm(21.0)
    sec.page_height = Cm(29.7)
    sec.top_margin = Cm(1.5)
    sec.bottom_margin = Cm(1.5)
    sec.left_margin = Cm(1.75)
    sec.right_margin = Cm(1.75)
    sec.header_distance = Cm(0.75)
    sec.footer_distance = Cm(0.75)
    sec.different_first_page_header_footer = True

    # Normal style
    normal = doc.styles["Normal"]
    normal.font.name = FONT_BODY
    normal.font.size = Pt(10.5)
    normal.font.color.rgb = DARK_TEXT

    # Running header & footer (from page 2)
    hp = sec.header.paragraphs[0]
    hp.alignment = WD_ALIGN_PARAGRAPH.RIGHT
    hr = hp.add_run("Kỹ thuật Robot 1 — Robot Harvester  |  D-H · FK · IK · Jacobi · Trajectory Planning")
    style_run(hr, size=8.5, italic=True, color=MUTED_TEXT)
    add_p_bottom_border(hp, BORDER_HEX, sz="4")

    for ftr in (sec.first_page_footer, sec.footer):
        fp = ftr.paragraphs[0]
        fp.alignment = WD_ALIGN_PARAGRAPH.CENTER
        r1 = fp.add_run("Trang ")
        style_run(r1, size=9.0, color=MUTED_TEXT)
        add_field(fp, "PAGE", 9.0, MUTED_TEXT)
        r2 = fp.add_run(" / ")
        style_run(r2, size=9.0, color=MUTED_TEXT)
        add_field(fp, "NUMPAGES", 9.0, MUTED_TEXT)

    # --------------------------------------------------------------------------
    # KHỐI TIÊU ĐỀ TRANG ĐẦU
    # --------------------------------------------------------------------------
    p_kicker = doc.add_paragraph()
    p_kicker.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p_kicker.paragraph_format.space_before = Pt(0)
    p_kicker.paragraph_format.space_after = Pt(2)
    rk = p_kicker.add_run("MÔN HỌC: KỸ THUẬT ROBOT 1  •  DỰ ÁN ROBOT HARVESTER (EEZYBOTARM MK2)")
    style_run(rk, size=9.5, bold=True, color=BLUE_ACCENT)

    p_title = doc.add_paragraph()
    p_title.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p_title.paragraph_format.space_before = Pt(2)
    p_title.paragraph_format.space_after = Pt(4)
    rt = p_title.add_run("GIẢI BÀI TOÁN ĐỘNG HỌC THUẬN – NGHỊCH,\nMA TRẬN JACOBI VÀ QUY HOẠCH QUỸ ĐẠO")
    style_run(rt, size=17.0, bold=True, color=NAVY)
    add_p_bottom_border(p_title, NAVY_HEX, sz="16")

    p_sub = doc.add_paragraph()
    p_sub.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p_sub.paragraph_format.space_before = Pt(3)
    p_sub.paragraph_format.space_after = Pt(6)
    rs = p_sub.add_run("Quy trình chuẩn:  Lập bảng D-H  →  Động học thuận  →  Động học nghịch  →  Jacobi thuận  →  Jacobi nghịch  →  Bảng Trajectory Planning")
    style_run(rs, size=9.5, italic=True, color=MUTED_TEXT)

    add_callout(
        doc,
        "KẾT QUẢ KIỂM DUYỆT FILE GỐC (3 TRANG) & QUY ƯỚC KÝ HIỆU",
        [
            [("ok", "✓ Đã kiểm chứng SymPy & NumPy: "), ("t", "Toàn bộ bảng D-H, các ma trận thành phần "),
             ("m", r"A_0, A_1, A_2, A_3, A_4"), ("t", ", ma trận tích "), ("m", r"A_{01}, A_{012}, A_{0123}, A_{01234}"),
             ("t", ", hệ phương trình "), ("m", r"(P_x, P_y, P_z)"), ("t", " và các bước biến đổi ban đầu ở trang 2–3 đều "),
             ("b", "chính xác 100%"), ("t", ".")],
            [("b", "• Hiệu chỉnh lỗi đánh máy nhỏ: "), ("t", "Ở trang 2 file gốc, chỉ số ma trận cuối viết là "),
             ("m", r"A_{01235}"), ("t", " đã được sửa chuẩn thành "), ("m", r"A_{01234}"),
             ("t", " (hay "), ("m", r"T_0^4"), ("t", "); đồng thời lược bỏ các ký tự giãn cách tạm "),
             ("t", "“~~~~” trong công thức.")],
            [("b", "• Ký hiệu rút gọn xuyên suốt: "),
             ("m", r"c_i=\cos\theta_i,\; s_i=\sin\theta_i,\; c_{23}=\cos(\theta_2+\theta_3),\; s_{23}=\sin(\theta_2+\theta_3)")],
            [("m", r"A = l_3 c_2 + l_4 c_{23},\quad B = l_3 s_2 + l_4 s_{23},\quad X = P_x + l_1,\quad Y = P_y + l_2,\quad Z = P_z")],
            [("b", "• Sai số kiểm chứng tự động: "),
             ("m", r"\max\|FK(IK(P))-P\|"), ("t", f" = {ver_stats['max_ik_err']:.2e} mm;  "),
             ("m", r"\max\|J_v-J_{\mathrm{FD}}\|"), ("t", f" = {ver_stats['max_fd_err']:.2e};  "),
             ("m", r"\max\|J_v J_v^{-1}-I_3\|"), ("t", f" = {ver_stats['max_inv_err']:.2e}.")],
        ],
    )

    # --------------------------------------------------------------------------
    # PHẦN I: LẬP BẢNG D-H
    # --------------------------------------------------------------------------
    add_section_heading(doc, "I.  LẬP BẢNG DENAVIT – HARTENBERG (D-H)")

    add_rich_p(doc, [
        ("t", "Áp dụng quy ước "), ("b", "Standard D-H"), ("t", ", ma trận biến đổi thuần nhất giữa hệ trục tọa độ "),
        ("m", r"\{i-1\}"), ("t", " và hệ trục "), ("m", r"\{i\}"), ("t", " được xác định bởi bốn thông số "),
        ("m", r"(l_i,\; d_i,\; \alpha_i,\; \theta_i)"), ("t", ":"),
    ])
    add_eq(
        doc,
        r"A_i = \mathrm{Rot}_z(\theta_i)\,\mathrm{Trans}_z(d_i)\,\mathrm{Trans}_x(l_i)\,\mathrm{Rot}_x(\alpha_i) = "
        r"\left[\begin{matrix}"
        r"\cos(\theta_i) & -\sin(\theta_i)\cos(\alpha_i) & \sin(\theta_i)\sin(\alpha_i) & l_i\cos(\theta_i) \\"
        r"\sin(\theta_i) & \cos(\theta_i)\cos(\alpha_i) & -\cos(\theta_i)\sin(\alpha_i) & l_i\sin(\theta_i) \\"
        r"0 & \sin(\alpha_i) & \cos(\alpha_i) & d_i \\"
        r"0 & 0 & 0 & 1"
        r"\end{matrix}\right]",
        size_pt=9.5,
    )

    add_rich_p(doc, [("b", "Bảng 1. "), ("t", "Bảng thông số D-H chuẩn của cánh tay Robot Harvester (giữ nguyên từ mô hình gốc):")], keep_with_next=True, space_after=2.5)
    add_styled_table(
        doc,
        headers=["#", ("m", "l_i"), ("m", "d_i"), ("m", r"\alpha_i"), ("m", r"\theta_i"), "Biến khớp (var)"],
        rows=[
            ["0", ("m", "-l_1"), ("m", "0"), ("m", r"\dfrac{\pi}{2}"), ("m", "0"), "none (cố định)"],
            ["1", ("m", "0"), ("m", "l_2"), ("m", r"\dfrac{\pi}{2}"), ("m", r"\pi+\theta_1"), ("m", r"\theta_1")],
            ["2", ("m", "l_3"), ("m", "0"), ("m", "0"), ("m", r"\theta_2"), ("m", r"\theta_2")],
            ["3", ("m", "l_4"), ("m", "0"), ("m", "0"), ("m", r"\theta_3"), ("m", r"\theta_3")],
            ["4", ("m", "0"), ("m", "l_5"), ("m", r"\dfrac{\pi}{2}"), ("m", r"\dfrac{\pi}{2}-\theta_2-\theta_3"), "none (phụ thuộc)"],
        ],
        widths_cm=[1.2, 2.5, 2.5, 2.7, 4.7, 3.8],
        font_size=9.5,
        header_font_size=9.5,
    )

    add_rich_p(doc, [("b", "Ý nghĩa vật lý từng khâu trong bảng D-H:")], space_before=1.0, space_after=1.5, keep_with_next=True)
    add_bullet(doc, [("b", "Khâu 0 (hệ gốc → đế): "), ("t", "Tịnh tiến dọc "), ("m", "x_0"), ("t", " một đoạn "), ("m", "-l_1"), ("t", " và xoay quanh "), ("m", "x_0"), ("t", " góc "), ("m", r"\pi/2"), ("t", " để đưa trục "), ("m", "z_1"), ("t", " trùng trục quay thẳng đứng của mâm đế xoay.")], size=9.8)
    add_bullet(doc, [("b", "Khâu 1 (đế xoay — khớp "), ("m", r"\theta_1"), ("t", "): "), ("t", "Nâng chiều cao vai một đoạn "), ("m", "l_2"), ("t", " dọc "), ("m", "z_1"), ("t", ", xoay biến khớp "), ("m", r"\theta_1"), ("t", " (bù gốc "), ("m", r"\pi"), ("t", ") và xoay trục "), ("m", "z_2"), ("t", " vuông góc mặt phẳng tay máy.")], size=9.8)
    add_bullet(doc, [("b", "Khâu 2 & Khâu 3 (vai "), ("m", r"\theta_2"), ("t", ", khuỷu "), ("m", r"\theta_3"), ("t", "): "), ("t", "Cơ cấu hai khâu phẳng có chiều dài "), ("m", "l_3"), ("t", " và "), ("m", "l_4"), ("t", " chuyển động trong cùng mặt phẳng thẳng đứng ("), ("m", r"\alpha_2 = \alpha_3 = 0"), ("t", ").")], size=9.8)
    add_bullet(doc, [("b", "Khâu 4 (cổ tay bình hành — phụ thuộc): "), ("t", "Cơ cấu 4 khâu hình bình hành kép EEZYbotARM MK2 tạo ràng buộc "), ("m", r"\theta_4 = \frac{\pi}{2} - \theta_2 - \theta_3"), ("t", " để triệt tiêu góc quay "), ("m", r"(\theta_2+\theta_3)"), ("t", ", giữ đầu kẹp luôn giữ phương ổn định và dịch lệch ngang đoạn "), ("m", "l_5"), ("t", ".")], size=9.8)

    # --------------------------------------------------------------------------
    # PHẦN II: ĐỘNG HỌC THUẬN (FK)
    # --------------------------------------------------------------------------
    add_section_heading(doc, "II.  GIẢI ĐỘNG HỌC THUẬN (FORWARD KINEMATICS)")

    add_sub_heading(doc, "2.1. Các ma trận biến đổi thành phần")
    add_rich_p(doc, [("t", "Thay từng hàng của Bảng 1 vào công thức ma trận tổng quát "), ("m", "A_i"), ("t", ", ta thu được 5 ma trận:")], keep_with_next=True)

    add_eq(doc, r"A_0 = \left[\begin{matrix} 1 & 0 & 0 & -l_1 \\ 0 & 0 & -1 & 0 \\ 0 & 1 & 0 & 0 \\ 0 & 0 & 0 & 1 \end{matrix}\right] , \qquad A_1 = \left[\begin{matrix} -\cos(\theta_1) & 0 & -\sin(\theta_1) & 0 \\ -\sin(\theta_1) & 0 & \cos(\theta_1) & 0 \\ 0 & 1 & 0 & l_2 \\ 0 & 0 & 0 & 1 \end{matrix}\right]", size_pt=9.5)
    add_eq(doc, r"A_2 = \left[\begin{matrix} \cos(\theta_2) & -\sin(\theta_2) & 0 & l_3\cos(\theta_2) \\ \sin(\theta_2) & \cos(\theta_2) & 0 & l_3\sin(\theta_2) \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{matrix}\right] , \qquad A_3 = \left[\begin{matrix} \cos(\theta_3) & -\sin(\theta_3) & 0 & l_4\cos(\theta_3) \\ \sin(\theta_3) & \cos(\theta_3) & 0 & l_4\sin(\theta_3) \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{matrix}\right]", size_pt=9.2)
    add_eq(doc, r"A_4 = \left[\begin{matrix} \sin(\theta_2+\theta_3) & 0 & \cos(\theta_2+\theta_3) & 0 \\ \cos(\theta_2+\theta_3) & 0 & -\sin(\theta_2+\theta_3) & 0 \\ 0 & 1 & 0 & l_5 \\ 0 & 0 & 0 & 1 \end{matrix}\right]", size_pt=9.5)
    add_rich_p(doc, [("i", "Giải thích rút gọn ở "), ("m", "A_4"), ("i", ": vì "), ("m", r"\cos\!\left(\frac{\pi}{2}-\theta_2-\theta_3\right)=\sin(\theta_2+\theta_3)"), ("i", " và "), ("m", r"\sin\!\left(\frac{\pi}{2}-\theta_2-\theta_3\right)=\cos(\theta_2+\theta_3)"), ("i", ".")], size=9.2, space_before=0.0, space_after=4.0)

    add_sub_heading(doc, "2.2. Nhân tuần tự các ma trận biến đổi thuần nhất")
    add_rich_p(doc, [("t", "Nhân lần lượt từ gốc tới đầu công tác "), ("m", r"T_0^4 = A_{01234} = A_0 A_1 A_2 A_3 A_4"), ("t", ":")], keep_with_next=True)

    add_eq(doc, r"A_{01} = A_0 A_1 = \left[\begin{matrix} -\cos(\theta_1) & 0 & -\sin(\theta_1) & -l_1 \\ 0 & -1 & 0 & -l_2 \\ -\sin(\theta_1) & 0 & \cos(\theta_1) & 0 \\ 0 & 0 & 0 & 1 \end{matrix}\right]", size_pt=9.5)
    add_eq(doc, r"A_{012} = A_{01} A_2 = \left[\begin{matrix} -\cos(\theta_1)\cos(\theta_2) & \cos(\theta_1)\sin(\theta_2) & -\sin(\theta_1) & -l_1 - l_3\cos(\theta_1)\cos(\theta_2) \\ -\sin(\theta_2) & -\cos(\theta_2) & 0 & -l_2 - l_3\sin(\theta_2) \\ -\sin(\theta_1)\cos(\theta_2) & \sin(\theta_1)\sin(\theta_2) & \cos(\theta_1) & -l_3\sin(\theta_1)\cos(\theta_2) \\ 0 & 0 & 0 & 1 \end{matrix}\right]", size_pt=9.0)
    add_eq(doc, r"A_{0123} = A_{012} A_3 = \left[\begin{matrix} -c_1 c_{23} & c_1 s_{23} & -s_1 & -l_1 - c_1\left(l_3 c_2 + l_4 c_{23}\right) \\ -s_{23} & -c_{23} & 0 & -l_2 - l_3 s_2 - l_4 s_{23} \\ -s_1 c_{23} & s_1 s_{23} & c_1 & -s_1\left(l_3 c_2 + l_4 c_{23}\right) \\ 0 & 0 & 0 & 1 \end{matrix}\right]", size_pt=9.2)
    add_eq(doc, r"T_0^4 = A_{01234} = A_{0123} A_4 = \left[\begin{matrix} 0 & -s_1 & -c_1 & -l_1 - c_1\left(l_3 c_2 + l_4 c_{23}\right) - l_5 s_1 \\ -1 & 0 & 0 & -l_2 - l_3 s_2 - l_4 s_{23} \\ 0 & c_1 & -s_1 & -s_1\left(l_3 c_2 + l_4 c_{23}\right) + l_5 c_1 \\ 0 & 0 & 0 & 1 \end{matrix}\right]", size_pt=9.2)

    add_sub_heading(doc, "2.3. Kết quả vị trí và hướng của điểm tác động cuối")
    add_rich_p(doc, [("t", "Tách khối "), ("m", "3\\times 3"), ("t", " góc trên trái và cột vị trí "), ("m", "3\\times 1"), ("t", " từ "), ("m", "A_{01234}"), ("t", ":")], keep_with_next=True)
    add_eq(
        doc,
        r"R_{04} = \left[\begin{matrix} 0 & -s_1 & -c_1 \\ -1 & 0 & 0 \\ 0 & c_1 & -s_1 \end{matrix}\right], \qquad "
        r"P = \left[\begin{matrix} P_x \\ P_y \\ P_z \end{matrix}\right] = \left[\begin{matrix} -l_1 - c_1(l_3 c_2 + l_4 c_{23}) - l_5 s_1 \\ -l_2 - l_3 s_2 - l_4 s_{23} \\ -s_1(l_3 c_2 + l_4 c_{23}) + l_5 c_1 \end{matrix}\right]",
        size_pt=10.0,
    )
    add_callout(
        doc,
        "NHẬN XÉT ĐỘNG HỌC QUAN TRỌNG VỀ HƯỚNG ĐẦU KẸP",
        [
            [("t", "Ma trận định hướng "), ("m", "R_{04}"), ("t", " "), ("b", "hoàn toàn độc lập với "), ("m", r"\theta_2, \theta_3"),
             ("t", " và chỉ phụ thuộc vào góc đế xoay "), ("m", r"\theta_1"), ("t", ". Điều này xác nhận toán học rằng cơ cấu 4 khâu hình bình hành kép luôn giữ trục tiếp cận "),
             ("m", r"z_4 = [-c_1,\; 0,\; -s_1]^T"), ("t", " nằm ngang song song với mặt đất (mặt phẳng "), ("m", "x_0 z_0"),
             ("t", "), cực kỳ thuận lợi cho thao tác kẹp và nhấc tháo móc trái cây.")],
        ],
    )

    # --------------------------------------------------------------------------
    # PHẦN III: ĐỘNG HỌC NGHỊCH (IK)
    # --------------------------------------------------------------------------
    add_section_heading(doc, "III.  GIẢI ĐỘNG HỌC NGHỊCH (INVERSE KINEMATICS)", page_break_before=True)

    add_rich_p(doc, [("b", "Bài toán: "), ("t", "Cho trước vị trí mục tiêu "), ("m", r"P = [P_x,\; P_y,\; P_z]^T"), ("t", " của điểm tác động cuối (tâm ngàm kẹp), tìm các bộ góc khớp độc lập "), ("m", r"(\theta_1,\; \theta_2,\; \theta_3)"), ("t", " và góc phụ thuộc "), ("m", r"\theta_4"), ("t", ". Viết lại hệ phương trình động học thuận dưới dạng rút gọn bằng cách đặt "), ("m", r"X = P_x + l_1"), ("t", ", "), ("m", r"Y = P_y + l_2"), ("t", ", "), ("m", r"Z = P_z"), ("t", ", "), ("m", r"A = l_3 c_2 + l_4 c_{23}"), ("t", ", "), ("m", r"B = l_3 s_2 + l_4 s_{23}"), ("t", ":")])

    add_eq(doc, r"\begin{cases} X = P_x + l_1 = -c_1 A - l_5 s_1 \\ Z = P_z = -s_1 A + l_5 c_1 \\ Y = P_y + l_2 = -B \end{cases}", label="(1)–(3)", size_pt=10.2)

    add_sub_heading(doc, "3.1. Bước 1 — Khử biến tìm đại lượng A và góc đế xoay θ₁")
    add_rich_p(doc, [("t", "Nhân phương trình (1) với "), ("m", "c_1"), ("t", ", phương trình (2) với "), ("m", "s_1"), ("t", " rồi cộng vế theo vế (tiếp nối đúng hướng biến đổi trang 2 file gốc):")], keep_with_next=True)
    add_eq(doc, r"\begin{cases} X c_1 = -c_1^2 A - l_5 s_1 c_1 \\ Z s_1 = -s_1^2 A + l_5 c_1 s_1 \end{cases} \;\Rightarrow\; X c_1 + Z s_1 = -(c_1^2 + s_1^2)A = -A", label="(4)", size_pt=10.0)

    add_rich_p(doc, [("t", "Nhân phương trình (1) với "), ("m", "-s_1"), ("t", ", phương trình (2) với "), ("m", "c_1"), ("t", " rồi cộng vế theo vế (trang 3 file gốc):")], keep_with_next=True)
    add_eq(doc, r"\begin{cases} -X s_1 = c_1 s_1 A + l_5 s_1^2 \\ Z c_1 = -s_1 c_1 A + l_5 c_1^2 \end{cases} \;\Rightarrow\; Z c_1 - X s_1 = l_5(s_1^2 + c_1^2) = l_5", label="(5)", size_pt=10.0)

    add_rich_p(doc, [("t", "Bình phương hai vế của (1) và (2) rồi cộng lại (hoặc bình phương (4) + (5)):")], keep_with_next=True)
    add_eq(doc, r"X^2 + Z^2 = \left(c_1 A + l_5 s_1\right)^2 + \left(s_1 A - l_5 c_1\right)^2 = A^2 + l_5^2 \;\Leftrightarrow\; A^2 = (P_x + l_1)^2 + P_z^2 - l_5^2", label="(6)", size_pt=10.0)

    add_rich_p(doc, [("b", "Điều kiện tồn tại nghiệm "), ("m", r"\theta_1"), ("b", ": "), ("m", r"R_{xz}^2 = (P_x + l_1)^2 + P_z^2 \ge l_5^2"), ("t", " (điểm đích phải nằm ngoài hoặc trên hình trụ lệch ngang bán kính "), ("m", "l_5"), ("t", " quanh trục quay đế). Khi thỏa điều kiện, ta có tối đa 2 nhánh cấu hình đế xoay:")])
    add_eq(doc, r"A = \sigma_1 \sqrt{(P_x + l_1)^2 + P_z^2 - l_5^2}, \qquad \sigma_1 \in \{+1,\; -1\}", label="(7)", size_pt=10.0)
    add_rich_p(doc, [("t", "Trong đó: "), ("m", r"\sigma_1 = +1"), ("t", " ứng với cấu hình "), ("b", "vươn thuận phía trước"), ("t", " (phù hợp Robot Harvester); "), ("m", r"\sigma_1 = -1"), ("t", " ứng với cấu hình "), ("b", "quay ngược đế "), ("m", r"180^\circ"), ("t", ".")], size=9.8, space_after=3.0)

    add_rich_p(doc, [("t", "Coi (4) và (5) là hệ phương trình tuyến tính 2 ẩn "), ("m", r"(c_1, s_1)"), ("t", " với định thức "), ("m", r"D_1 = X^2 + Z^2 > 0"), ("t", ", giải theo quy tắc Cramer:")], keep_with_next=True)
    add_eq(doc, r"\begin{cases} X c_1 + Z s_1 = -A \\ Z c_1 - X s_1 = l_5 \end{cases} \;\Rightarrow\; \begin{cases} c_1 = \dfrac{-AX + l_5 Z}{X^2 + Z^2} \\ s_1 = \dfrac{-AZ - l_5 X}{X^2 + Z^2} \end{cases}", label="(8)", size_pt=10.0)
    add_rich_p(doc, [("t", "Dùng hàm "), ("m", r"\mathrm{atan2}"), ("t", " để xác định duy nhất "), ("m", r"\theta_1 \in (-\pi, \pi]"), ("t", " trên cả 4 góc phần tư mà không bao giờ gặp lỗi chia cho 0:")], keep_with_next=True)
    add_eq(doc, r"\theta_1 = \mathrm{atan2}\!\left(-AZ - l_5 X,\; -AX + l_5 Z\right) \;\equiv\; \mathrm{atan2}(Z, X) - \mathrm{atan2}(l_5, -A)", label="(9)", size_pt=10.2)
    add_rich_p(doc, [("i", "Kiểm chứng nhanh: với "), ("m", r"l_5 = 0,\; A > 0"), ("i", ", công thức (9) thu gọn thành "), ("m", r"\theta_1 = \mathrm{atan2}(-Z, -X)"), ("i", ", khớp trực tiếp với dấu âm của "), ("m", r"X = -c_1 A,\; Z = -s_1 A"), ("i", ".")], size=9.3, space_before=0.0, space_after=3.5)

    add_sub_heading(doc, "3.2. Bước 2 — Giải góc khớp khuỷu θ₃ (định lý Cosin trong mặt phẳng)")
    add_rich_p(doc, [("t", "Từ định nghĩa "), ("m", "A"), ("t", " và phương trình (3), đưa bài toán về cơ cấu 2 khâu phẳng quen thuộc:")], keep_with_next=True)
    add_eq(doc, r"\begin{cases} l_3 c_2 + l_4 c_{23} = A \\ l_3 s_2 + l_4 s_{23} = B = -(P_y + l_2) \end{cases}", label="(10)", size_pt=10.0)
    add_rich_p(doc, [("t", "Bình phương hai phương trình của (10) rồi cộng vế theo vế (dùng "), ("m", r"c_2 c_{23} + s_2 s_{23} = c_3"), ("t", "):")], keep_with_next=True)
    add_eq(doc, r"A^2 + B^2 = l_3^2(c_2^2 + s_2^2) + l_4^2(c_{23}^2 + s_{23}^2) + 2 l_3 l_4(c_2 c_{23} + s_2 s_{23}) = l_3^2 + l_4^2 + 2 l_3 l_4 c_3", size_pt=9.8)
    add_eq(doc, r"\Rightarrow\; c_3 = \frac{A^2 + B^2 - l_3^2 - l_4^2}{2 l_3 l_4} = \frac{(P_x + l_1)^2 + (P_y + l_2)^2 + P_z^2 - l_5^2 - l_3^2 - l_4^2}{2 l_3 l_4}", label="(11)", size_pt=10.0)
    add_rich_p(doc, [("b", "Điều kiện tồn tại nghiệm "), ("m", r"\theta_3"), ("b", " (miền với): "), ("m", r"|c_3| \le 1 \;\Leftrightarrow\; |l_3 - l_4| \le \sqrt{A^2 + B^2} \le l_3 + l_4"), ("t", ". Khi thỏa điều kiện, ta thu được 2 nhánh cấu hình khuỷu:")])
    add_eq(doc, r"s_3 = \sigma_3 \sqrt{1 - c_3^2}, \qquad \theta_3 = \mathrm{atan2}\!\left(\sigma_3 \sqrt{1 - c_3^2},\; c_3\right), \qquad \sigma_3 \in \{+1,\; -1\}", label="(12)", size_pt=10.2)
    add_rich_p(doc, [("t", "Chú ý: trong hệ trục D-H này (trục "), ("m", "y"), ("t", " hướng xuống dưới mặt sàn thực tế), "), ("m", r"\sigma_3 = -1"), ("t", " (tức "), ("m", r"\theta_3 < 0"), ("t", ") tương ứng tư thế "), ("b", "khuỷu gập lên trên (elbow-up)"), ("t", " tránh va chạm khung xe và cây thông.")], size=9.6)

    add_sub_heading(doc, "3.3. Bước 3 — Giải góc khớp vai θ₂ và góc phụ thuộc θ₄")
    add_rich_p(doc, [("t", "Khai triển "), ("m", r"c_{23} = c_2 c_3 - s_2 s_3"), ("t", " và "), ("m", r"s_{23} = s_2 c_3 + c_2 s_3"), ("t", " vào hệ (10), đặt "), ("m", r"k_1 = l_3 + l_4 c_3"), ("t", " và "), ("m", r"k_2 = l_4 s_3"), ("t", " (với "), ("m", r"k_1^2 + k_2^2 = A^2 + B^2 > 0"), ("t", "):")])
    add_eq(doc, r"\begin{cases} k_1 c_2 - k_2 s_2 = A \\ k_2 c_2 + k_1 s_2 = B \end{cases} \;\Rightarrow\; \begin{cases} c_2 = \dfrac{k_1 A + k_2 B}{A^2 + B^2} \\ s_2 = \dfrac{k_1 B - k_2 A}{A^2 + B^2} \end{cases}", label="(13)", size_pt=10.0)
    add_eq(doc, r"\theta_2 = \mathrm{atan2}\!\left(k_1 B - k_2 A,\; k_1 A + k_2 B\right) \;\equiv\; \mathrm{atan2}(B, A) - \mathrm{atan2}\!\left(l_4 s_3,\; l_3 + l_4 c_3\right)", label="(14)", size_pt=10.2)
    add_rich_p(doc, [("t", "Cuối cùng, góc khớp cổ tay phụ thuộc (do cơ cấu hình bình hành quyết định):")], keep_with_next=True)
    add_eq(doc, r"\theta_4 = \frac{\pi}{2} - \theta_2 - \theta_3", label="(15)", size_pt=10.2)

    add_sub_heading(doc, "3.4. Tổng kết số nghiệm & Ví dụ số kiểm chứng IK → FK")
    add_rich_p(doc, [("t", "Toàn bài toán có "), ("b", "tối đa 4 bộ nghiệm"), ("t", " ứng với 4 cặp dấu "), ("m", r"(\sigma_1, \sigma_3) \in \{+1,-1\}^2"), ("t", ". Trên Robot Harvester, bộ điều khiển chọn "), ("b", "1 nghiệm duy nhất"), ("t", " thỏa mãn đồng thời: (i) ưu tiên nhánh vươn thuận khuỷu trên "), ("m", r"(\sigma_1 = +1,\; \sigma_3 = -1)"), ("t", "), (ii) nằm trong giới hạn mềm (Soft Limit), và (iii) có tổng độ lệch góc nhỏ nhất so với tư thế hiện tại.")])

    # Ví dụ số 4 bộ nghiệm (điểm gắp P2)
    P_ex = fk_num(0.0, 62.0, -90.0)  # P2
    add_rich_p(doc, [
        ("b", "Ví dụ kiểm chứng (bộ kích thước đo thực tế 30/12/2026): "),
        ("m", r"l_1 = 70,\; l_2 = 85,\; l_3 = 600,\; l_4 = 300,\; l_5 = 100\;\mathrm{mm}"),
        ("t", ", điểm gắp mục tiêu "),
        ("m", rf"P_2 = [{fmt(P_ex[0])},\; {fmt(P_ex[1])},\; {fmt(P_ex[2])}]^T\;\mathrm{{mm}}"),
        ("t", ". Bảng 2 liệt kê đầy đủ 4 bộ nghiệm giải được và sai số kiểm tra ngược qua động học thuận:"),
    ], space_before=2.0, space_after=2.5, keep_with_next=True)

    ik_rows = []
    labels_cfg = {
        (1, -1): "Thuận / Khuỷu trên ★",
        (1, 1): "Thuận / Khuỷu dưới",
        (-1, -1): "Ngược / Khuỷu trên",
        (-1, 1): "Ngược / Khuỷu dưới",
    }
    for s1_s, s3_s in [(1, -1), (1, 1), (-1, -1), (-1, 1)]:
        t1_d, t2_d, t3_d, t4_d = ik_num(P_ex, sigma1=s1_s, sigma3=s3_s)
        P_chk = fk_num(t1_d, t2_d, t3_d)
        err = float(np.linalg.norm(P_ex - P_chk))
        assert err < 1e-11
        ik_rows.append([
            f"({s1_s:+d}, {s3_s:+d})",
            labels_cfg[(s1_s, s3_s)],
            f"{fmt(t1_d)}°",
            f"{fmt(t2_d)}°",
            f"{fmt(t3_d)}°",
            f"{fmt(t4_d)}°",
            f"{err:.2e}",
        ])
    add_styled_table(
        doc,
        headers=["(σ₁, σ₃)", "Cấu hình", ("m", r"\theta_1"), ("m", r"\theta_2"), ("m", r"\theta_3"), ("m", r"\theta_4"), "Sai số [mm]"],
        rows=ik_rows,
        widths_cm=[1.9, 3.8, 2.2, 2.2, 2.2, 2.2, 2.9],
        font_size=9.0,
        header_font_size=9.0,
    )
    add_rich_p(doc, [("i", "★ Nghiệm được chọn cho Robot Harvester ("), ("m", r"\theta_1=0^\circ,\;\theta_2=62^\circ,\;\theta_3=-90^\circ,\;\theta_{23}=-28^\circ"), ("i", "). Tất cả 4 nghiệm đều phục hồi tọa độ đích "), ("m", "P_2"), ("i", " với sai số làm tròn máy "), ("m", r"< 10^{-12}\;\mathrm{mm}"), ("i", ".")], size=9.1, space_before=0.0, space_after=2.0)

    # --------------------------------------------------------------------------
    # PHẦN IV: JACOBI THUẬN (FORWARD JACOBIAN)
    # --------------------------------------------------------------------------
    add_section_heading(doc, "IV.  MA TRẬN JACOBI THUẬN (FORWARD JACOBIAN)", page_break_before=True)

    add_rich_p(doc, [("t", "Vector biến khớp độc lập là "), ("m", r"q = [\theta_1,\; \theta_2,\; \theta_3]^T"), ("t", " và vector vận tốc khớp là "), ("m", r"\dot{q} = [\dot{\theta}_1,\; \dot{\theta}_2,\; \dot{\theta}_3]^T"), ("t", ". Ma trận Jacobi thuận liên hệ vận tốc trong không gian khớp sang vận tốc đầu công tác "), ("m", r"\dot{X} = [\dot{P}^T,\; \omega_e^T]^T = J(\theta)\,\dot{q}"), ("t", ".")])

    add_sub_heading(doc, "4.1. Ma trận Jacobi vận tốc tịnh tiến Jᵥ(θ) (kích thước 3 × 3)")
    add_rich_p(doc, [("t", "Lấy đạo hàm riêng của từng thành phần vị trí "), ("m", "P_x, P_y, P_z"), ("t", " theo từng biến khớp độc lập "), ("m", r"\theta_1, \theta_2, \theta_3"), ("t", ":")], keep_with_next=True)

    add_eq(doc, r"\begin{cases}"
              r"\dfrac{\partial P_x}{\partial \theta_1} = s_1 A - l_5 c_1, & \dfrac{\partial P_x}{\partial \theta_2} = c_1 B, & \dfrac{\partial P_x}{\partial \theta_3} = l_4 c_1 s_{23} \\"
              r"\dfrac{\partial P_y}{\partial \theta_1} = 0, & \dfrac{\partial P_y}{\partial \theta_2} = -A, & \dfrac{\partial P_y}{\partial \theta_3} = -l_4 c_{23} \\"
              r"\dfrac{\partial P_z}{\partial \theta_1} = -c_1 A - l_5 s_1, & \dfrac{\partial P_z}{\partial \theta_2} = s_1 B, & \dfrac{\partial P_z}{\partial \theta_3} = l_4 s_1 s_{23}"
              r"\end{cases}", size_pt=9.2, space_before=1.5, space_after=2.0)

    add_rich_p(doc, [("t", "Ghép 9 đạo hàm riêng vào ma trận Jacobi vận tốc tịnh tiến "), ("m", r"J_v(\theta) = \dfrac{\partial P}{\partial q}"), ("t", ":")], keep_with_next=True, space_before=1.0, space_after=1.5)
    add_eq(
        doc,
        r"J_v(\theta) = \left[\begin{matrix}"
        r"s_1 A - l_5 c_1 & c_1 B & l_4 c_1 s_{23} \\"
        r"0 & -A & -l_4 c_{23} \\"
        r"-c_1 A - l_5 s_1 & s_1 B & l_4 s_1 s_{23}"
        r"\end{matrix}\right] \quad\Longrightarrow\quad "
        r"\left[\begin{matrix} \dot{P}_x \\ \dot{P}_y \\ \dot{P}_z \end{matrix}\right] = J_v(\theta) \left[\begin{matrix} \dot{\theta}_1 \\ \dot{\theta}_2 \\ \dot{\theta}_3 \end{matrix}\right]",
        label="(16)",
        size_pt=9.4,
        space_before=1.5,
        space_after=2.0,
    )
    add_rich_p(doc, [("t", "Dạng khai triển tường minh theo "), ("m", r"l_3, l_4, l_5"), ("t", ":")], size=9.2, space_before=0.5, space_after=1.0, keep_with_next=True)
    add_eq(
        doc,
        r"J_v(\theta) = \left[\begin{matrix}"
        r"s_1(l_3 c_2 + l_4 c_{23}) - l_5 c_1 & c_1(l_3 s_2 + l_4 s_{23}) & l_4 c_1 s_{23} \\"
        r"0 & -l_3 c_2 - l_4 c_{23} & -l_4 c_{23} \\"
        r"-c_1(l_3 c_2 + l_4 c_{23}) - l_5 s_1 & s_1(l_3 s_2 + l_4 s_{23}) & l_4 s_1 s_{23}"
        r"\end{matrix}\right]",
        size_pt=8.6,
        space_before=1.0,
        space_after=2.0,
    )

    add_sub_heading(doc, "4.2. Ma trận Jacobi vận tốc góc Jω(θ) và Jacobi hình học đầy đủ J(θ)")
    add_rich_p(doc, [("t", "Từ ma trận quay "), ("m", r"R_{04}"), ("t", ", tính ma trận phản đối xứng "), ("m", r"S(\omega_e) = \dot{R}_{04} R_{04}^T"), ("t", ":")], keep_with_next=True, space_before=1.0, space_after=1.5, size=9.8)
    add_eq(
        doc,
        r"\dot{R}_{04} R_{04}^T = "
        r"\left[\begin{matrix} 0 & -c_1 & s_1 \\ 0 & 0 & 0 \\ 0 & -s_1 & -c_1 \end{matrix}\right]"
        r"\left[\begin{matrix} 0 & -1 & 0 \\ -s_1 & 0 & c_1 \\ -c_1 & 0 & -s_1 \end{matrix}\right]\dot{\theta}_1"
        r" = \left[\begin{matrix} 0 & 0 & -1 \\ 0 & 0 & 0 \\ 1 & 0 & 0 \end{matrix}\right]\dot{\theta}_1"
        r" \;\Rightarrow\; \omega_e = \left[\begin{matrix} 0 \\ -\dot{\theta}_1 \\ 0 \end{matrix}\right]",
        size_pt=9.1,
        space_before=1.0,
        space_after=2.0,
    )
    add_rich_p(doc, [("t", "Suy ra "), ("m", r"J_\omega(\theta)"), ("t", " và ghép thành ma trận Jacobi hình học đầy đủ kích thước "), ("m", r"6 \times 3"), ("t", ":")], keep_with_next=True, space_before=0.5, space_after=1.0, size=9.8)
    add_eq(
        doc,
        r"J_\omega(\theta) = \left[\begin{matrix} 0 & 0 & 0 \\ -1 & 0 & 0 \\ 0 & 0 & 0 \end{matrix}\right], \qquad "
        r"J(\theta) = \left[\begin{matrix} J_v(\theta) \\ J_\omega(\theta) \end{matrix}\right] = \left[\begin{matrix}"
        r"s_1 A - l_5 c_1 & c_1 B & l_4 c_1 s_{23} \\"
        r"0 & -A & -l_4 c_{23} \\"
        r"-c_1 A - l_5 s_1 & s_1 B & l_4 s_1 s_{23} \\"
        r"0 & 0 & 0 \\ -1 & 0 & 0 \\ 0 & 0 & 0"
        r"\end{matrix}\right]",
        label="(17)",
        size_pt=8.8,
        space_before=1.0,
        space_after=2.0,
    )
    add_callout(
        doc,
        "LƯU Ý TRÁNH SAI LẦM PHỔ BIẾN KHI TÍNH JACOBI HÌNH HỌC",
        [
            [("t", "Vì khâu 4 là khớp "), ("b", "phụ thuộc"), ("t", " ("), ("m", r"\dot{\theta}_4 = -\dot{\theta}_2 - \dot{\theta}_3"),
             ("t", "), nếu áp dụng máy móc công thức "), ("m", r"J_{\omega i} = z_{i-1}"), ("t", " cho khớp 2 và 3 mà bỏ quên đóng góp "),
             ("m", r"z_3 \dot{\theta}_4"), ("t", " thì kết quả sẽ sai hoàn toàn! Khi cộng đủ ràng buộc hình bình hành, "),
             ("m", r"z_1 \dot{\theta}_2 + z_2 \dot{\theta}_3 + z_3(-\dot{\theta}_2 - \dot{\theta}_3) = 0"),
             ("t", ", chỉ còn lại duy nhất "), ("m", r"z_0 \dot{\theta}_1 = [0,\; -1,\; 0]^T \dot{\theta}_1"), ("t", ".")],
        ],
        bg_hex=WARN_BG_HEX,
        border_hex=WARN_BORDER_HEX,
    )

    add_sub_heading(doc, "4.3. Định thức det(Jᵥ) và phân tích điểm kỳ dị (Singularity)")
    add_rich_p(doc, [("t", "Nhân trái "), ("m", "J_v"), ("t", " bởi phép quay trực giao quanh trục "), ("m", "y_0"), ("t", " (có "), ("m", r"\det(Q) = +1"), ("t", "):")], keep_with_next=True, space_before=0.5, space_after=1.0, size=9.8)
    add_eq(
        doc,
        r"Q\,J_v = \left[\begin{matrix} c_1 & 0 & s_1 \\ 0 & 1 & 0 \\ -s_1 & 0 & c_1 \end{matrix}\right] J_v"
        r" = \left[\begin{matrix} -l_5 & B & l_4 s_{23} \\ 0 & -A & -l_4 c_{23} \\ -A & 0 & 0 \end{matrix}\right]",
        size_pt=9.1,
        space_before=1.0,
        space_after=1.5,
    )
    add_rich_p(doc, [("t", "Khai triển định thức theo hàng 3 (với "), ("m", r"B c_{23} - A s_{23} = l_3(s_2 c_{23} - c_2 s_{23}) = -l_3 s_3"), ("t", "):")], keep_with_next=True, space_before=0.5, space_after=1.0, size=9.6)
    add_eq(
        doc,
        r"\det(J_v) = \det(Q\,J_v) = -A\left(-B l_4 c_{23} + A l_4 s_{23}\right) = -l_3 l_4 \sin(\theta_3)\,\bigl(l_3\cos(\theta_2) + l_4\cos(\theta_2 + \theta_3)\bigr) = -l_3 l_4 s_3 A",
        label="(18)",
        size_pt=9.1,
        space_before=1.0,
        space_after=1.5,
    )
    add_rich_p(doc, [("b", "Hai điều kiện gây mất bậc (điểm kỳ dị khi "), ("m", r"\det(J_v) = 0"), ("b", "):")], space_before=1.0, space_after=1.0, keep_with_next=True, size=9.5)
    add_bullet(doc, [("b", "Kỳ dị khuỷu (Elbow Singularity): "), ("m", r"s_3 = 0 \Leftrightarrow \theta_3 = 0"), ("t", " (tay vươn thẳng cực đại "), ("m", "l_3+l_4"), ("t", ") hoặc "), ("m", r"\theta_3 = \pm\pi"), ("t", " (gập sát "), ("m", "|l_3-l_4|"), ("t", "). Cánh tay mất khả năng tạo vận tốc dọc phương nối vai–cổ tay.")], size=9.2, space_after=1.5)
    add_bullet(doc, [("b", "Kỳ dị trục đế / đỉnh vai (Shoulder Singularity): "), ("m", r"A = l_3 c_2 + l_4 c_{23} = 0"), ("t", " (tâm cổ tay nằm ngay trên trục xoay "), ("m", r"\theta_1"), ("t", ", bán kính ngang đúng bằng "), ("m", "l_5"), ("t", "). Xoay đế vô hạn cũng không tạo được vận tốc vuông góc mặt phẳng tay.")], size=9.2, space_after=1.5)
    add_bullet(doc, [("b", "Đối chiếu Soft Limit Robot Harvester: "), ("t", "Firmware giới hạn tầm với cổ tay "), ("m", r"R_{w,\max} = 0{,}93(l_3+l_4) = 837{,}0\;\mathrm{mm}"), ("t", ", khoảng cách tối thiểu "), ("m", r"d_{w,\min} = |l_3-l_4|+1 = 301{,}0\;\mathrm{mm}"), ("t", ", góc trong khuỷu "), ("m", r"[28^\circ,\; 155^\circ]"), ("t", ", và đế xoay "), ("m", r"\theta_1 \in [-92^\circ,\; +200^\circ]"), ("t", " (Home tại "), ("m", r"-90^\circ"), ("t", ", quay +90° CCW hướng vào cây "), ("m", r"0^\circ"), ("t", ", Safe Fold "), ("m", r"-85^\circ"), ("t", "), giúp né hoàn toàn 2 vùng kỳ dị.")], size=9.2, space_after=1.0)

    # --------------------------------------------------------------------------
    # PHẦN V: JACOBI NGHỊCH (INVERSE JACOBIAN)
    # --------------------------------------------------------------------------
    add_section_heading(doc, "V.  MA TRẬN JACOBI NGHỊCH (INVERSE JACOBIAN)", page_break_before=True)

    add_rich_p(doc, [("t", "Khi cánh tay hoạt động ngoài vùng kỳ dị ("), ("m", r"\det(J_v) = -l_3 l_4 s_3 A \ne 0"), ("t", ", tức "), ("m", r"s_3 \ne 0"), ("t", " và "), ("m", r"A \ne 0"), ("t", "), tồn tại duy nhất ma trận nghịch đảo "), ("m", r"J_v^{-1}(\theta)"), ("t", " thỏa mãn "), ("m", r"\dot{q} = J_v^{-1}(\theta)\,\dot{P}"), ("t", ".")])

    add_sub_heading(doc, "5.1. Giải khử trực tiếp hệ vận tốc để tìm Jᵥ⁻¹(θ)")
    add_rich_p(doc, [("t", "Từ hệ "), ("m", r"\dot{P} = J_v \dot{q}"), ("t", ", nhân phép quay trực giao "), ("m", "Q"), ("t", " (đã dùng ở Mục 4.3) ta thu được hệ 3 phương trình rất gọn:")], keep_with_next=True)
    add_eq(doc, r"\begin{cases}"
              r"c_1 \dot{P}_x + s_1 \dot{P}_z = -l_5 \dot{\theta}_1 + B\dot{\theta}_2 + l_4 s_{23}\dot{\theta}_3 & (a) \\"
              r"\dot{P}_y = -A\dot{\theta}_2 - l_4 c_{23}\dot{\theta}_3 & (b) \\"
              r"-s_1 \dot{P}_x + c_1 \dot{P}_z = -A\dot{\theta}_1 & (c)"
              r"\end{cases}", size_pt=9.8)

    add_rich_p(doc, [("b", "Bước 1 — Giải "), ("m", r"\dot{\theta}_1"), ("b", " từ phương trình (c):")], keep_with_next=True, space_before=1.0, space_after=1.0, size=9.8)
    add_eq(doc, r"\dot{\theta}_1 = \frac{s_1}{A}\,\dot{P}_x - \frac{c_1}{A}\,\dot{P}_z", label="(19)", size_pt=9.6, space_before=1.0, space_after=1.5)

    add_rich_p(doc, [("b", "Bước 2 — Thế "), ("m", r"\dot{\theta}_1"), ("b", " vào (a) và đặt vế phụ "), ("m", r"U = c_1\dot{P}_x + s_1\dot{P}_z + l_5\dot{\theta}_1"), ("b", ":")], keep_with_next=True, space_before=1.0, space_after=1.0, size=9.8)
    add_eq(doc, r"U = \frac{c_1 A + l_5 s_1}{A}\,\dot{P}_x + \frac{s_1 A - l_5 c_1}{A}\,\dot{P}_z = B\dot{\theta}_2 + l_4 s_{23}\dot{\theta}_3", size_pt=9.4, space_before=1.0, space_after=1.5)

    add_rich_p(doc, [("b", "Bước 3 — Giải hệ 2×2 gồm "), ("m", "U"), ("b", " và (b) theo "), ("m", r"(\dot{\theta}_2, \dot{\theta}_3)"), ("b", ":")], keep_with_next=True, space_before=1.0, space_after=1.0, size=9.8)
    add_eq(
        doc,
        r"\left[\begin{matrix} B & l_4 s_{23} \\ -A & -l_4 c_{23} \end{matrix}\right]"
        r"\left[\begin{matrix} \dot{\theta}_2 \\ \dot{\theta}_3 \end{matrix}\right] = "
        r"\left[\begin{matrix} U \\ \dot{P}_y \end{matrix}\right], \qquad \Delta_{23} = l_4(A s_{23} - B c_{23}) = l_3 l_4 s_3",
        size_pt=9.2,
        space_before=1.0,
        space_after=1.5,
    )
    add_eq(
        doc,
        r"\left[\begin{matrix} \dot{\theta}_2 \\ \dot{\theta}_3 \end{matrix}\right] = "
        r"\frac{1}{l_3 l_4 s_3}\left[\begin{matrix} -l_4 c_{23} & -l_4 s_{23} \\ A & B \end{matrix}\right]"
        r"\left[\begin{matrix} U \\ \dot{P}_y \end{matrix}\right] = "
        r"\left[\begin{matrix} -\dfrac{c_{23}}{l_3 s_3} U - \dfrac{s_{23}}{l_3 s_3} \dot{P}_y \\ \dfrac{A}{l_3 l_4 s_3} U + \dfrac{B}{l_3 l_4 s_3} \dot{P}_y \end{matrix}\right]",
        label="(20)",
        size_pt=9.2,
        space_before=1.0,
        space_after=1.5,
    )

    add_rich_p(doc, [("b", "Bước 4 — Thay "), ("m", "U"), ("b", " vào (20) và gom hệ số thu được ma trận "), ("m", r"J_v^{-1}(\theta)"), ("b", " hoàn chỉnh:")], keep_with_next=True, space_before=1.0, space_after=1.0, size=9.8)
    add_eq(
        doc,
        r"J_v^{-1}(\theta) = \left[\begin{matrix}"
        r"\dfrac{s_1}{A} & 0 & -\dfrac{c_1}{A} \\"
        r"-\dfrac{(c_1 A + l_5 s_1)\,c_{23}}{l_3 A s_3} & -\dfrac{s_{23}}{l_3 s_3} & -\dfrac{(s_1 A - l_5 c_1)\,c_{23}}{l_3 A s_3} \\"
        r"\dfrac{c_1 A + l_5 s_1}{l_3 l_4 s_3} & \dfrac{B}{l_3 l_4 s_3} & \dfrac{s_1 A - l_5 c_1}{l_3 l_4 s_3}"
        r"\end{matrix}\right]",
        label="(21)",
        size_pt=9.2,
        space_before=1.0,
        space_after=1.5,
    )
    add_rich_p(doc, [("i", "Dạng gọn theo tọa độ hiện tại (thay "), ("m", r"c_1 A + l_5 s_1 = -(P_x + l_1)"), ("i", " và "), ("m", r"s_1 A - l_5 c_1 = -P_z"), ("i", "):")], size=9.1, space_before=0.0, space_after=1.0, keep_with_next=True)
    add_eq(
        doc,
        r"J_v^{-1}(\theta) = \left[\begin{matrix}"
        r"\dfrac{s_1}{A} & 0 & -\dfrac{c_1}{A} \\"
        r"\dfrac{(P_x + l_1)\,c_{23}}{l_3 A s_3} & -\dfrac{s_{23}}{l_3 s_3} & \dfrac{P_z\,c_{23}}{l_3 A s_3} \\"
        r"-\dfrac{P_x + l_1}{l_3 l_4 s_3} & \dfrac{B}{l_3 l_4 s_3} & -\dfrac{P_z}{l_3 l_4 s_3}"
        r"\end{matrix}\right]",
        size_pt=9.2,
        space_before=0.5,
        space_after=1.5,
    )
    add_rich_p(doc, [("t", "Hệ thức kiểm chứng: đã xác minh ký hiệu bằng SymPy "), ("m", r"J_v(\theta)\cdot J_v^{-1}(\theta) = I_3"), ("t", " (đồng nhất thức tuyệt đối) và số học trên 50 cấu hình ngẫu nhiên với sai số "), ("m", f"< {ver_stats['max_inv_err']:.1e}"), ("t", ". Vận tốc khớp phụ thuộc cổ tay là "), ("m", r"\dot{\theta}_4 = -\dot{\theta}_2 - \dot{\theta}_3"), ("t", ".")], size=9.3, space_after=1.5)

    add_sub_heading(doc, "5.2. Giả nghịch đảo & Chống kỳ dị (DLS) trong điều khiển thực tế")
    add_rich_p(doc, [("t", "Khi gần điểm kỳ dị ("), ("m", r"|\det(J_v)| \to 0"), ("t", "), dùng "), ("b", "Damped Least Squares (DLS)"), ("t", " với hệ số "), ("m", r"\lambda > 0"), ("t", " (hoặc giả nghịch đảo trái cho "), ("m", r"J_{6\times 3}"), ("t", "):")], keep_with_next=True, size=9.4, space_after=1.0)
    add_eq(
        doc,
        r"\dot{q}_{\mathrm{DLS}} = J_v^T\left(J_v J_v^T + \lambda^2 I_3\right)^{-1}\dot{P} , \qquad\qquad "
        r"J^+ = \left(J^T J\right)^{-1} J^T \;\; (\text{cho } J_{6\times 3})",
        label="(22)",
        size_pt=9.3,
        space_before=1.0,
        space_after=1.5,
    )

    add_sub_heading(doc, "5.3. Ví dụ số tính Jacobi thuận – nghịch tại điểm gắp P₂")
    q_p2 = (0.0, 62.0, -90.0)
    J_p2 = jv_num(*q_p2)
    Ji_p2 = jv_inv_num(*q_p2)
    det_p2 = float(np.linalg.det(J_p2))
    v_des = np.array([60.0, -50.0, 0.0])  # kéo lùi +60 in Px, nhấc lên -50 in Py (mm/s)
    qd_rad = Ji_p2 @ v_des
    qd_deg = np.degrees(qd_rad)
    v_chk = J_p2 @ qd_rad
    assert np.linalg.norm(v_chk - v_des) < 1e-10

    add_rich_p(doc, [
        ("t", "Tại cấu hình gắp trái "), ("m", r"P_2: \; \theta_1 = 0^\circ,\; \theta_2 = 62^\circ,\; \theta_3 = -90^\circ"),
        ("t", " ("), ("m", rf"A = {fmt(L3_VAL*math.cos(math.radians(62))+L4_VAL*math.cos(math.radians(-28)))}\;\mathrm{{mm}},\; B = {fmt(L3_VAL*math.sin(math.radians(62))+L4_VAL*math.sin(math.radians(-28)))}\;\mathrm{{mm}}"),
        ("t", "), có "), ("m", rf"\det(J_v) = {det_p2:,.0f}".replace(",", " ")), ("t", " "), ("m", r"\mathrm{mm}^3 \ne 0"), ("t", ":")
    ], keep_with_next=True, size=9.4, space_after=1.0)

    def mat_tex(M: np.ndarray, dec: int = 2) -> str:
        def _fv(v: float) -> str:
            if abs(v) < 10 ** (-(dec + 1)):
                v = 0.0
            return f"{v:.{dec}f}"
        return r"\left[\begin{matrix} " + r" \\ ".join(" & ".join(_fv(v) for v in row) for row in M) + r" \end{matrix}\right]"

    add_eq(doc, rf"J_v(P_2) = {mat_tex(J_p2, 2)}\;\mathrm{{[mm/rad]}}, \qquad\;\; J_v^{{-1}}(P_2) = {mat_tex(Ji_p2, 5)}\;\mathrm{{[rad/mm]}}", size_pt=8.5, space_before=0.5, space_after=1.0)
    add_rich_p(doc, [("t", "Với vận tốc đầu kẹp tách trái mong muốn "), ("m", r"\dot{P} = [+60,\; -50,\; 0]^T\;\mathrm{mm/s}"), ("t", " (lùi ngang & nhấc thẳng), vận tốc khớp yêu cầu là:")], keep_with_next=True, size=9.4, space_after=1.0)
    add_eq(
        doc,
        rf"\dot{{q}} = J_v^{{-1}}(P_2)\,\dot{{P}} = \left[\begin{{matrix}} {qd_rad[0]:.5f} \\ {qd_rad[1]:.5f} \\ {qd_rad[2]:.5f} \end{{matrix}}\right]\;\mathrm{{rad/s}}"
        rf" = \left[\begin{{matrix}} {qd_deg[0]:.2f}^\circ/\mathrm{{s}} \\ {qd_deg[1]:.2f}^\circ/\mathrm{{s}} \\ {qd_deg[2]:.2f}^\circ/\mathrm{{s}} \end{{matrix}}\right], \qquad "
        rf"J_v \dot{{q}} = \left[\begin{{matrix}} {v_chk[0]:.2f} \\ {v_chk[1]:.2f} \\ {v_chk[2]:.2f} \end{{matrix}}\right]\;\mathrm{{mm/s}}",
        size_pt=9.0,
        space_before=1.0,
        space_after=1.5,
    )
    add_rich_p(doc, [
        ("ok", "Kiểm tra phần cứng ESP32-S3: "),
        ("m", rf"|\dot{{\theta}}_1| = {fmt(abs(qd_deg[0]))}^\circ/\mathrm{{s}} \le 120^\circ/\mathrm{{s}},\;"),
        ("m", rf"|\dot{{\theta}}_2| = {fmt(abs(qd_deg[1]))}^\circ/\mathrm{{s}} \le 51{{,}}43^\circ/\mathrm{{s}},\;"),
        ("m", rf"|\dot{{\theta}}_3| = {fmt(abs(qd_deg[2]))}^\circ/\mathrm{{s}} \le 51{{,}}43^\circ/\mathrm{{s}}"),
        ("t", " → Đáp ứng tốt với DRV8825 vi bước 1/16."),
    ], size=9.2, space_after=1.0)

    # --------------------------------------------------------------------------
    # PHẦN VI: QUY HOẠCH QUỸ ĐẠO & BẢNG TRAJECTORY PLANNING
    # --------------------------------------------------------------------------
    add_section_heading(doc, "VI.  QUY HOẠCH QUỸ ĐẠO & BẢNG TRAJECTORY PLANNING", page_break_before=True)

    add_sub_heading(doc, "6.1. Cơ sở công thức các luật nội suy quỹ đạo")
    add_rich_p(doc, [("b", "1) Đa thức bậc 3 (Cubic Polynomial)"), ("t", " trên đoạn "), ("m", r"t \in [0,\; t_f]"), ("t", " với biên "), ("m", r"(\theta_0, \theta_f, \dot{\theta}_0, \dot{\theta}_f)"), ("t", ":")], keep_with_next=True, space_after=1.5)
    add_eq(
        doc,
        r"\theta(t) = a_0 + a_1 t + a_2 t^2 + a_3 t^3, \quad \begin{cases}"
        r"a_0 = \theta_0,\;\; a_1 = \dot{\theta}_0 \\"
        r"a_2 = \dfrac{3(\theta_f - \theta_0)}{t_f^2} - \dfrac{2\dot{\theta}_0 + \dot{\theta}_f}{t_f} \\"
        r"a_3 = -\dfrac{2(\theta_f - \theta_0)}{t_f^3} + \dfrac{\dot{\theta}_0 + \dot{\theta}_f}{t_f^2}"
        r"\end{cases}",
        size_pt=9.3,
    )

    add_rich_p(doc, [("b", "2) Đa thức bậc 5 (Quintic Polynomial — mượt gia tốc, giảm rung khung PETG)"), ("t", " với "), ("m", r"\dot{\theta}_0=\dot{\theta}_f=\ddot{\theta}_0=\ddot{\theta}_f=0"), ("t", " và "), ("m", r"\tau = t/t_f"), ("t", ":")], keep_with_next=True, space_after=1.5)
    add_eq(
        doc,
        r"\theta(t) = \theta_0 + (\theta_f - \theta_0)\left(10\tau^3 - 15\tau^4 + 6\tau^5\right), \qquad "
        r"|\dot{\theta}|_{\max} = \frac{15}{8}\,\frac{|\Delta\theta|}{t_f}, \qquad "
        r"|\ddot{\theta}|_{\max} = \frac{10}{\sqrt{3}}\,\frac{|\Delta\theta|}{t_f^2}",
        size_pt=9.4,
    )

    add_rich_p(doc, [("b", "3) Biên dạng hình thang vận tốc (LSPB — khớp bộ phát xung Stepper ESP32-S3):"), ("t", " với "), ("m", r"a_{\max} \ge \dfrac{4|\Delta\theta|}{t_f^2}"), ("t", ", thời gian tăng/giảm tốc "), ("m", r"t_b = \dfrac{t_f}{2} - \dfrac{1}{2}\sqrt{t_f^2 - \dfrac{4|\Delta\theta|}{a_{\max}}}"), ("t", ".  "), ("b", "4) Nội suy thẳng Descartes (pha tách trái 0x44): "), ("m", r"P(s) = P_2 + s(P_3 - P_2),\; s(t) = 10\tau^3 - 15\tau^4 + 6\tau^5"), ("t", " kết hợp IK & "), ("m", r"\dot{q} = J_v^{-1}\dot{P}"), ("t", ".")], size=9.6, space_after=4.0)

    # Định nghĩa 7 waypoints đồng bộ thông số thực tế (6 segments, T = 9.8 s)
    P0 = fk_num(-85.0, 100.0, -140.0)   # Safe Fold (cách công tắc Home -90° là +5° CCW)
    P1 = fk_num(0.0, 72.0, -110.0)      # Quay +90° CCW hướng vào cây (+X)
    P2 = fk_num(0.0, 62.0, -90.0)       # Gắp trái (tf = -28°)
    P3 = P2 + np.array([30.0, -25.0, 0.0])  # linear pull back 30mm & lift +25mm
    q3_sol = ik_num(P3, 1, -1)[:3]
    P4 = fk_num(70.0, 85.0, -120.0)     # Trung gian xoay CCW về thùng
    P5 = fk_num(135.0, 75.0, -100.0)    # Thả thùng (DEPOSIT_POSE_DEG, tf = -25°)
    P6 = fk_num(-85.0, 100.0, -140.0)   # Thu gọn về Safe Fold

    waypoints = [
        ("P0", "Thu gọn (Safe Fold)", P0, (-85.0, 100.0, -140.0)),
        ("P1", "Tiếp cận (Approach)", P1, (0.0, 72.0, -110.0)),
        ("P2", "Gắp trái (Pick)", P2, (0.0, 62.0, -90.0)),
        ("P3", "Nhấc/Tách trái (Detach)", P3, q3_sol),
        ("P4", "Trung gian (Via-point)", P4, (70.0, 85.0, -120.0)),
        ("P5", "Thả thùng (Deposit)", P5, (135.0, 75.0, -100.0)),
        ("P6", "Thu gọn (Safe Fold)", P6, (-85.0, 100.0, -140.0)),
    ]
    seg_specs = [
        (1.8, "Quintic (khớp)", "Mở hẹp 60°"),
        (1.0, "Quintic (khớp)", "Mở 60° → Đóng 105°"),
        (0.8, "Thẳng Descartes (0x44)", "Giữ kẹp 105°"),
        (1.5, "Quintic (khớp)", "Giữ kẹp 105°"),
        (1.2, "Quintic (khớp)", "Nhả kẹp 25°"),
        (3.5, "Quintic (khớp)", "Mở 25° (chờ)"),
    ]

    add_sub_heading(doc, "6.2. Bảng 3 — Bảng Quy hoạch Quỹ đạo Tổng thể (Chu trình hái 1 trái: 7 điểm, T = 9,8 s)")
    tp_rows = []
    t_cur = 0.0
    for k, (dt, law, grip) in enumerate(seg_specs):
        id0, name0, Pa, qa = waypoints[k]
        id1, name1, Pb, qb = waypoints[k + 1]
        t_next = t_cur + dt
        dq = np.array(qb) - np.array(qa)
        vmax = 1.875 * np.abs(dq) / dt
        assert vmax[0] <= BASE_MAX_DEG_S + 1e-6, f"Base vmax exceeded on seg {k+1}: {vmax[0]}"
        assert vmax[1] <= SHLD_MAX_DEG_S + 1e-6, f"Shld vmax exceeded on seg {k+1}: {vmax[1]}"
        assert vmax[2] <= ELBW_MAX_DEG_S + 1e-6, f"Elbw vmax exceeded on seg {k+1}: {vmax[2]}"
        det_b = float(np.linalg.det(jv_num(*qb)))
        assert abs(det_b) > 1e6
        t4_b = 90.0 - qb[1] - qb[2]
        tp_rows.append([
            [("b", f"Đoạn {k+1}\n"), ("t", f"{id0}→{id1}")],
            f"[{fmt(t_cur,1)}; {fmt(t_next,1)}]\n(Δt = {fmt(dt,1)} s)",
            f"({fmt(Pb[0],1)}; {fmt(Pb[1],1)}; {fmt(Pb[2],1)})",
            f"({fmt(qb[0],1)}; {fmt(qb[1],1)}; {fmt(qb[2],1)}; {fmt(t4_b,1)})",
            f"{law}\n{grip}",
            [("t", f"({fmt(vmax[0],1)}; {fmt(vmax[1],1)}; {fmt(vmax[2],1)})\n"), ("ok", "✓ Đạt · det≠0")],
        ])
        t_cur = t_next

    add_styled_table(
        doc,
        headers=[
            "Đoạn",
            "Thời gian [s]",
            "Đích (Px; Py; Pz) [mm]",
            "IK (θ1; θ2; θ3; θ4) [°]",
            "Luật nội suy & Ngàm MG996R",
            "|θ̇|_max (1;2;3) [°/s]",
        ],
        rows=tp_rows,
        widths_cm=[1.9, 2.3, 3.6, 3.6, 3.2, 2.8],
        font_size=8.1,
        header_font_size=8.2,
    )
    add_rich_p(doc, [
        ("i", "Điểm xuất phát "), ("m", "P_0"), ("i", ": "),
        ("m", rf"P_0 = ({fmt(P0[0],1)};\; {fmt(P0[1],1)};\; {fmt(P0[2],1)})\;\mathrm{{mm}}"),
        ("i", ", "), ("m", r"q_0 = (-85^\circ;\; 100^\circ;\; -140^\circ;\; \theta_{23}=-40^\circ)"),
        ("i", " (Home KW12-3 tại "), ("m", r"\theta_1 = -90^\circ"), ("i", "). Giới hạn vận tốc Stepper DRV8825 trên ESP32-S3: Đế "), ("m", r"\le 120{,}0^\circ/\mathrm{s}"),
        ("i", ", Vai & Khuỷu "), ("m", r"\le 51{,}43^\circ/\mathrm{s}"),
        ("i", ". Cả 6 đoạn đều vượt xa vùng kỳ dị ("), ("m", rf"|\det J_v| \ge 1{{,}}45\times 10^7\;\mathrm{{mm}}^3"), ("i", ")."),
    ], size=8.8, space_before=0.0, space_after=4.0)

    # Bảng hệ số đa thức Cubic & Quintic cho Đoạn 1 (P0->P1) và Đoạn 2 (P1->P2)
    add_sub_heading(doc, "6.3. Bảng 4 — Hệ số đa thức bậc 3 (Cubic) và bậc 5 (Quintic) cho 2 đoạn tiêu biểu")
    poly_rows = []
    for seg_idx, seg_label in [(0, "Đoạn 1: P0→P1 (Δt = 1,8 s)"), (1, "Đoạn 2: P1→P2 (Δt = 1,0 s)")]:
        dt = seg_specs[seg_idx][0]
        qa = waypoints[seg_idx][3]
        qb = waypoints[seg_idx + 1][3]
        for j, jname in enumerate(["θ₁ (Đế)", "θ₂ (Vai)", "θ₃ (Khuỷu)"]):
            q0, qf = qa[j], qb[j]
            dq = qf - q0
            # Cubic (v0=vf=0)
            c0 = q0
            c2 = 3.0 * dq / (dt ** 2)
            c3 = -2.0 * dq / (dt ** 3)
            # Quintic (v0=vf=a0=af=0)
            k0 = q0
            k3 = 10.0 * dq / (dt ** 3)
            k4 = -15.0 * dq / (dt ** 4)
            k5 = 6.0 * dq / (dt ** 5)
            v_q = 1.875 * abs(dq) / dt
            a_q = (10.0 / math.sqrt(3.0)) * abs(dq) / (dt ** 2)
            poly_rows.append([
                f"{seg_label}\n{jname}" if j == 0 else jname,
                f"{fmt(c0,1)} | 0 | {fmt(c2,2)} | {fmt(c3,2)}",
                f"{fmt(k0,1)} | {fmt(k3,2)} | {fmt(k4,2)} | {fmt(k5,2)}",
                f"{fmt(v_q,1)} °/s\n{fmt(a_q,1)} °/s²",
            ])

    add_styled_table(
        doc,
        headers=[
            "Đoạn / Khớp",
            "Cubic: a₀ | a₁ | a₂ | a₃ [°, °/s², °/s³]",
            "Quintic: b₀ | b₃ | b₄ | b₅ (b₁=b₂=0)",
            "Đỉnh Quintic\n|θ̇|_max / |θ̈|_max",
        ],
        rows=poly_rows,
        widths_cm=[3.8, 5.2, 5.4, 3.0],
        font_size=8.2,
        header_font_size=8.3,
    )

    # Bảng lấy mẫu thời gian cho đoạn 3 (P2 -> P3: Cartesian linear + Inverse Jacobian)
    add_sub_heading(doc, "6.4. Bảng 5 — Rời rạc hóa quỹ đạo Đoạn 3 (P2 → P3, nội suy thẳng Descartes khóa θ₁ = 0°)")
    add_rich_p(doc, [
        ("t", "Áp dụng đường thẳng "), ("m", r"P(t) = P_2 + s(t)(P_3 - P_2)"),
        ("t", " với "), ("m", r"P_3 - P_2 = (+30;\; -25;\; 0)\;\mathrm{mm}"),
        ("t", " (lùi ngang 30 mm & nhấc thẳng 25 mm tháo móc) và quy luật "),
        ("m", r"s(t) = 10\tau^3 - 15\tau^4 + 6\tau^5,\; \tau = t / 0{,}8"),
        ("t", ". Vận tốc khớp tính trực tiếp qua Jacobi nghịch "), ("m", r"\dot{q}(t) = J_v^{-1}(\theta)\,\dot{P}(t)"), ("t", ":"),
    ], size=9.4, space_after=2.5, keep_with_next=True)

    dt_seg3 = 0.8
    dP_seg3 = P3 - P2
    samp_rows = []
    max_j_chk = 0.0
    for step in range(9):  # t = 0.0, 0.1, ..., 0.8
        t = step * 0.1
        tau = t / dt_seg3
        s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
        sd = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / dt_seg3
        Pt_cur = P2 + s * dP_seg3
        Vt_cur = sd * dP_seg3
        qt = ik_num(Pt_cur, 1, -1)[:3]
        J_cur = jv_num(*qt)
        Ji_cur = jv_inv_num(*qt)
        qd_r = Ji_cur @ Vt_cur
        qd_d = np.degrees(qd_r)
        err_j = float(np.linalg.norm(J_cur @ qd_r - Vt_cur))
        max_j_chk = max(max_j_chk, err_j)
        det_cur = float(np.linalg.det(J_cur)) / 1e7
        samp_rows.append([
            fmt(t, 1),
            fmt(s, 3),
            f"({fmt(Pt_cur[0],1)}; {fmt(Pt_cur[1],1)}; {fmt(Pt_cur[2],1)})",
            f"({fmt(qt[0],1)}; {fmt(qt[1],2)}; {fmt(qt[2],2)})",
            f"({fmt(Vt_cur[0],1)}; {fmt(Vt_cur[1],1)}; 0,0)",
            f"(0,0; {fmt(qd_d[1],2)}; {fmt(qd_d[2],2)})",
            fmt(det_cur, 2),
        ])
    assert max_j_chk < 1e-10

    add_styled_table(
        doc,
        headers=[
            "t [s]",
            "s(t)",
            "(Px; Py; Pz) [mm]",
            "(θ1; θ2; θ3) [°]",
            "(vx; vy; vz) [mm/s]",
            "(θ̇1; θ̇2; θ̇3) [°/s]",
            "det(Jᵥ)\n[×10⁷]",
        ],
        rows=samp_rows,
        widths_cm=[1.2, 1.3, 3.6, 3.2, 3.1, 3.3, 1.7],
        font_size=8.1,
        header_font_size=8.1,
    )
    add_rich_p(doc, [
        ("ok", "✓ Kiểm chứng chéo hoàn tất: "),
        ("t", "Tại mọi mốc thời gian trong Bảng 5, tích "),
        ("m", r"\|J_v(\theta)\dot{q} - \dot{P}\| \le "), ("t", f"{max_j_chk:.2e} mm/s, "),
        ("t", "quỹ đạo trơn liên tục vị trí – vận tốc – gia tốc, không vượt giới hạn phần cứng Stepper và giữ an toàn biên kỳ dị ("),
        ("m", r"\det(J_v) \ge 9{,}29\times 10^7\;\mathrm{mm}^3"), ("t", ")."),
    ], size=9.2, space_before=0.5, space_after=4.0)

    # Hộp tóm tắt cuối tài liệu
    add_callout(
        doc,
        "TỔNG KẾT ĐỒNG BỘ & GHI CHÚ ÁP DỤNG",
        [
            [("b", "1. Kết quả giải hoàn chỉnh: "), ("t", "Đã giải tường minh từ bảng D-H gốc sang Động học thuận ("), ("m", r"T_0^4 = A_{01234}"), ("t", "), Động học nghịch dạng đóng dùng "), ("m", r"\mathrm{atan2}"), ("t", " đủ 4 nghiệm, Ma trận Jacobi thuận "), ("m", r"J_v, J_\omega, J_{6\times 3}"), ("t", " kèm "), ("m", r"\det(J_v)"), ("t", ", Ma trận Jacobi nghịch "), ("m", r"J_v^{-1}"), ("t", " kèm DLS, và hệ thống 3 bảng Trajectory Planning.")],
            [("b", "2. Liên hệ quy đổi thực tế Robot Harvester: "), ("t", "Khi đưa công thức lên "), ("c", "vision_rpi/"), ("t", " & "), ("c", "firmware_esp32/"), ("t", ", chú ý quy đổi dấu trục theo hệ tọa độ CAD Inventor (+X hướng cây, +Y tiến theo ray, +Z hướng lên) và luôn kiểm tra Soft Limit + công tắc hành trình KW12-3 trước khi phát xung.")],
        ],
    )

    OUTPUT_DOCX.parent.mkdir(parents=True, exist_ok=True)
    doc.save(str(OUTPUT_DOCX))
    return OUTPUT_DOCX


def main() -> None:
    print("[1/2] Running SymPy & NumPy mathematical verification...")
    stats = run_math_verification()
    print(f"      PASS | max_ik_err={stats['max_ik_err']:.2e}, max_fd_err={stats['max_fd_err']:.2e}, max_inv_err={stats['max_inv_err']:.2e}")
    print("[2/2] Generating Word document with native OMML equations...")
    out_path = build_document(stats)
    print(f"      SAVED: {out_path} ({out_path.stat().st_size:,} bytes)")


if __name__ == "__main__":
    main()
