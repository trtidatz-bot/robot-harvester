"""
Thư viện hình học đường cong cơ khí chuẩn (100% đơn vị mm) trên Autodesk Inventor 2027 COM API.

Cung cấp các biên dạng cong khép kín nối đỉnh tuyệt đối (`StartSketchPoint`/`EndSketchPoint`):
- `draw_rounded_rect_2d` : Hình chữ nhật bo 4 góc cung tròn R.
- `draw_stadium_slot_2d` : Rãnh bầu dục (stadium/pill slot) 2 đầu bán nguyệt.
- `draw_dogbone_link_2d` : Thân khâu dogbone thuôn tiếp tuyến nối 2 đầu tròn R1, R2.
- `draw_c_jaw_2d`        : Ngàm chữ C hình lưỡi liềm (2 cung đồng tâm + 2 đầu bán nguyệt).
- `draw_concave_gusset_2d`: Gân tăng cứng tam giác có cạnh huyền lượn cung lõm.
- `verify_and_export_part` : Kiểm tra HealthStatus (11778), Solids, BoundingBox, lưu nháp,
  xuất PNG 1280x720, xuất STL High và chốt bản chính vào `Inventor/`.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Any

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from inv_common import apply_appearance, get_xy_plane_at, set_iso_view  # noqa: E402
from inventor_bridge import (  # noqa: E402
    K_CUT_OPERATION,
    K_JOIN_OPERATION,
    K_NEGATIVE_EXTENT_DIRECTION,
    K_POSITIVE_EXTENT_DIRECTION,
    K_SYMMETRIC_EXTENT_DIRECTION,
    _db_len,
    capture_viewport,
    ensure_cad_dirs,
    export_stl_high,
    get_bounding_box_mm,
    pt2d,
    pt3d,
    save_draft,
    save_final,
    step_refresh,
)

K_UP_TO_DATE_HEALTH = 11778
K_PLANE_SURFACE = 5890
K_CYLINDER_SURFACE = 5891


def get_xz_plane_at(comp_def: Any, y_mm: float) -> Any:
    """Lấy XZ Plane hoặc WorkPlane song song tại tọa độ thế giới y_mm (pháp tuyến XZ là +Y)."""
    xz_plane = comp_def.WorkPlanes.Item("XZ Plane")
    if abs(y_mm) < 1e-6:
        return xz_plane
    wp = comp_def.WorkPlanes.AddByPlaneAndOffset(xz_plane, _db_len(y_mm))
    wp.Visible = False
    return wp


def get_yz_plane_at(comp_def: Any, x_mm: float) -> Any:
    """Lấy YZ Plane hoặc WorkPlane song song tại tọa độ x_mm (ẩn khỏi viewport)."""
    yz_plane = comp_def.WorkPlanes.Item("YZ Plane")
    if abs(x_mm) < 1e-6:
        return yz_plane
    wp = comp_def.WorkPlanes.AddByPlaneAndOffset(yz_plane, _db_len(x_mm))
    wp.Visible = False
    return wp


def draw_rounded_rect_2d(
    inv: Any,
    sk: Any,
    x0: float,
    x1: float,
    y0: float,
    y1: float,
    r: float,
) -> list[Any]:
    """Vẽ hình chữ nhật bo 4 góc cung tròn bán kính r (khép kín nối SketchPoint)."""
    if x1 <= x0 or y1 <= y0:
        raise ValueError(f"Khoảng chữ nhật không hợp lệ: X=[{x0},{x1}], Y=[{y0},{y1}]")
    r = min(r, (x1 - x0) / 2.0 - 0.05, (y1 - y0) / 2.0 - 0.05)
    if r <= 0.05:
        lines = sk.SketchLines.AddAsTwoPointRectangle(pt2d(inv, x0, y0), pt2d(inv, x1, y1))
        return [lines]

    # Đi ngược chiều kim đồng hồ từ cạnh đáy trái
    l_bot = sk.SketchLines.AddByTwoPoints(pt2d(inv, x0 + r, y0), pt2d(inv, x1 - r, y0))
    a_br = sk.SketchArcs.AddByCenterStartEndPoint(
        pt2d(inv, x1 - r, y0 + r), l_bot.EndSketchPoint, pt2d(inv, x1, y0 + r), True
    )
    l_right = sk.SketchLines.AddByTwoPoints(a_br.EndSketchPoint, pt2d(inv, x1, y1 - r))
    a_tr = sk.SketchArcs.AddByCenterStartEndPoint(
        pt2d(inv, x1 - r, y1 - r), l_right.EndSketchPoint, pt2d(inv, x1 - r, y1), True
    )
    l_top = sk.SketchLines.AddByTwoPoints(a_tr.EndSketchPoint, pt2d(inv, x0 + r, y1))
    a_tl = sk.SketchArcs.AddByCenterStartEndPoint(
        pt2d(inv, x0 + r, y1 - r), l_top.EndSketchPoint, pt2d(inv, x0, y1 - r), True
    )
    l_left = sk.SketchLines.AddByTwoPoints(a_tl.EndSketchPoint, pt2d(inv, x0, y0 + r))
    a_bl = sk.SketchArcs.AddByCenterStartEndPoint(
        pt2d(inv, x0 + r, y0 + r), l_left.EndSketchPoint, l_bot.StartSketchPoint, True
    )
    return [l_bot, a_br, l_right, a_tr, l_top, a_tl, l_left, a_bl]


def draw_stadium_slot_2d(
    inv: Any,
    sk: Any,
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    r: float,
) -> list[Any]:
    """Vẽ rãnh bầu dục (stadium/pill slot) nối 2 tâm (x1, y1) -> (x2, y2) với bán kính đầu r."""
    dx = x2 - x1
    dy = y2 - y1
    dist = math.hypot(dx, dy)
    if dist < 1e-4:
        return [sk.SketchCircles.AddByCenterRadius(pt2d(inv, x1, y1), _db_len(r))]
    ux, uy = dx / dist, dy / dist
    nx, ny = -uy, ux  # pháp tuyến trái của vector (1->2)

    p1_b = pt2d(inv, x1 - r * nx, y1 - r * ny)
    p2_b = pt2d(inv, x2 - r * nx, y2 - r * ny)
    p2_t = pt2d(inv, x2 + r * nx, y2 + r * ny)
    p1_t = pt2d(inv, x1 + r * nx, y1 + r * ny)

    l1 = sk.SketchLines.AddByTwoPoints(p1_b, p2_b)
    a2 = sk.SketchArcs.AddByCenterStartEndPoint(pt2d(inv, x2, y2), l1.EndSketchPoint, p2_t, True)
    l2 = sk.SketchLines.AddByTwoPoints(a2.EndSketchPoint, p1_t)
    a1 = sk.SketchArcs.AddByCenterStartEndPoint(
        pt2d(inv, x1, y1), l2.EndSketchPoint, l1.StartSketchPoint, True
    )
    return [l1, a2, l2, a1]


def draw_dogbone_link_2d(
    inv: Any,
    sk: Any,
    x1: float,
    y1: float,
    r1: float,
    x2: float,
    y2: float,
    r2: float,
) -> list[Any]:
    """
    Vẽ biên dạng thanh truyền dogbone thuôn tiếp tuyến chính xác nối 2 đầu tròn (r1, r2).
    Sử dụng góc tiếp tuyến chung beta = arcsin((r1 - r2) / L).
    """
    dx = x2 - x1
    dy = y2 - y1
    dist = math.hypot(dx, dy)
    if dist <= abs(r1 - r2) + 0.1:
        raise ValueError("Khoảng cách 2 tâm dogbone quá ngắn so với bán kính.")

    theta = math.atan2(dy, dx)
    sin_b = max(-0.99, min(0.99, (r1 - r2) / dist))
    beta = math.asin(sin_b)

    # Hai góc pháp tuyến tiếp điểm (đi ngược chiều kim đồng hồ: cung 2 bên (2) -> line trên -> cung 1 -> line dưới)
    ang_top = theta + math.pi / 2.0 - beta
    ang_bot = theta - math.pi / 2.0 + beta

    p1_bot = pt2d(inv, x1 + r1 * math.cos(ang_bot), y1 + r1 * math.sin(ang_bot))
    p2_bot = pt2d(inv, x2 + r2 * math.cos(ang_bot), y2 + r2 * math.sin(ang_bot))
    p2_top = pt2d(inv, x2 + r2 * math.cos(ang_top), y2 + r2 * math.sin(ang_top))
    p1_top = pt2d(inv, x1 + r1 * math.cos(ang_top), y1 + r1 * math.sin(ang_top))

    l_bot = sk.SketchLines.AddByTwoPoints(p1_bot, p2_bot)
    a2 = sk.SketchArcs.AddByCenterStartEndPoint(pt2d(inv, x2, y2), l_bot.EndSketchPoint, p2_top, True)
    l_top = sk.SketchLines.AddByTwoPoints(a2.EndSketchPoint, p1_top)
    a1 = sk.SketchArcs.AddByCenterStartEndPoint(
        pt2d(inv, x1, y1), l_top.EndSketchPoint, l_bot.StartSketchPoint, True
    )
    return [l_bot, a2, l_top, a1]


def draw_c_jaw_2d(
    inv: Any,
    sk: Any,
    cx: float,
    cy: float,
    r_in: float,
    r_out: float,
    start_deg: float,
    end_deg: float,
) -> list[Any]:
    """
    Vẽ ngàm chữ C hình lưỡi liềm giữa góc start_deg -> end_deg (end_deg > start_deg)
    dùng `add_arc_3pt_endpoints` bảo đảm khép kín 100% không phụ thuộc chiều CCW/CW.
    """
    a0 = math.radians(start_deg)
    a1 = math.radians(end_deg)
    a_mid = 0.5 * (a0 + a1)
    r_mid = 0.5 * (r_in + r_out)
    r_tip = 0.5 * (r_out - r_in)

    p_out_0 = pt2d(inv, cx + r_out * math.cos(a0), cy + r_out * math.sin(a0))
    p_out_m = pt2d(inv, cx + r_out * math.cos(a_mid), cy + r_out * math.sin(a_mid))
    p_out_1 = pt2d(inv, cx + r_out * math.cos(a1), cy + r_out * math.sin(a1))

    p_in_0 = pt2d(inv, cx + r_in * math.cos(a0), cy + r_in * math.sin(a0))
    p_in_m = pt2d(inv, cx + r_in * math.cos(a_mid), cy + r_in * math.sin(a_mid))
    p_in_1 = pt2d(inv, cx + r_in * math.cos(a1), cy + r_in * math.sin(a1))

    # Điểm đỉnh bán nguyệt bo ở 2 đầu mút lưỡi liềm (hướng tiếp tuyến ra ngoài)
    p_tip_1 = pt2d(
        inv,
        cx + r_mid * math.cos(a1) - r_tip * math.sin(a1),
        cy + r_mid * math.sin(a1) + r_tip * math.cos(a1),
    )
    p_tip_0 = pt2d(
        inv,
        cx + r_mid * math.cos(a0) + r_tip * math.sin(a0),
        cy + r_mid * math.sin(a0) - r_tip * math.cos(a0),
    )

    arc_out, sk_o0, sk_o1 = add_arc_3pt_endpoints(sk, p_out_0, p_out_m, p_out_1)
    arc_in, sk_i0, sk_i1 = add_arc_3pt_endpoints(sk, p_in_0, p_in_m, p_in_1)
    arc_tip1 = sk.SketchArcs.AddByThreePoints(sk_o1, p_tip_1, sk_i1)
    arc_tip0 = sk.SketchArcs.AddByThreePoints(sk_i0, p_tip_0, sk_o0)
    return [arc_out, arc_tip1, arc_in, arc_tip0]


def add_arc_3pt_endpoints(
    sk: Any,
    p_start_2d: Any,
    p_mid_2d: Any,
    p_end_2d: Any,
) -> tuple[Any, Any, Any]:
    """
    Vẽ cung tròn 3 điểm `AddByThreePoints` và tự động trả về `(arc, skpt_at_start, skpt_at_end)`
    khớp đúng với `p_start_2d` và `p_end_2d` (tránh lỗi Inventor tự đảo Start/End theo chiều CCW).
    """
    arc = sk.SketchArcs.AddByThreePoints(p_start_2d, p_mid_2d, p_end_2d)
    gs = arc.StartSketchPoint.Geometry
    ge = arc.EndSketchPoint.Geometry
    d_start_to_start = (gs.X - p_start_2d.X) ** 2 + (gs.Y - p_start_2d.Y) ** 2
    d_end_to_start = (ge.X - p_start_2d.X) ** 2 + (ge.Y - p_start_2d.Y) ** 2
    if d_start_to_start <= d_end_to_start:
        return arc, arc.StartSketchPoint, arc.EndSketchPoint
    return arc, arc.EndSketchPoint, arc.StartSketchPoint


def draw_concave_gusset_3d_pts(
    inv: Any,
    sk: Any,
    p_corner: tuple[float, float, float],
    p_base: tuple[float, float, float],
    p_vert: tuple[float, float, float],
    bulge_frac: float = 0.22,
) -> list[Any]:
    """
    Vẽ gân tam giác tăng cứng trên bất kỳ mặt phẳng 3D nào với cạnh huyền lượn cung lõm.
    Tính độ võng theo góc nhỏ nhất `alpha_min` và vector pháp tuyến vuông góc dây cung
    để cung lõm luôn nằm lọt 100% trong tam giác, không bao giờ tự cắt với mọi tỷ lệ w x h.
    """
    _ = bulge_frac
    q_corner = sk.ModelToSketchSpace(pt3d(inv, *p_corner))
    q_base = sk.ModelToSketchSpace(pt3d(inv, *p_base))
    q_vert = sk.ModelToSketchSpace(pt3d(inv, *p_vert))

    w = math.hypot(q_base.X - q_corner.X, q_base.Y - q_corner.Y)
    h = math.hypot(q_vert.X - q_corner.X, q_vert.Y - q_corner.Y)
    dx = q_vert.X - q_base.X
    dy = q_vert.Y - q_base.Y
    l_chord = math.hypot(dx, dy)
    if l_chord < 1e-6:
        raise ValueError("Dây cung gân tăng cứng quá ngắn.")

    # Vector pháp tuyến đơn vị vuông góc dây cung, hướng vào phía q_corner
    nx, ny = -dy / l_chord, dx / l_chord
    if nx * (q_corner.X - q_base.X) + ny * (q_corner.Y - q_base.Y) < 0:
        nx, ny = -nx, -ny

    alpha_min = math.atan2(min(w, h), max(w, h))
    sagitta = 0.5 * l_chord * math.tan(0.32 * alpha_min)

    mx = 0.5 * (q_base.X + q_vert.X) + sagitta * nx
    my = 0.5 * (q_base.Y + q_vert.Y) + sagitta * ny
    q_mid = inv.TransientGeometry.CreatePoint2d(mx, my)

    arc_hyp, skpt_base, skpt_vert = add_arc_3pt_endpoints(sk, q_base, q_mid, q_vert)
    l1 = sk.SketchLines.AddByTwoPoints(q_corner, skpt_base)
    l2 = sk.SketchLines.AddByTwoPoints(skpt_vert, l1.StartSketchPoint)
    return [l1, arc_hyp, l2]


def extrude_sketch_at_z(
    comp_def: Any,
    sk: Any,
    dz_mm: float,
    op: int = K_JOIN_OPERATION,
    symmetric: bool = False,
    through_all: bool = False,
) -> Any:
    """Đùn biên dạng từ sketch theo chiều cao dz_mm hoặc ThroughAll."""
    prof = sk.Profiles.AddForSolid()
    ext_def = comp_def.Features.ExtrudeFeatures.CreateExtrudeDefinition(prof, op)
    if through_all:
        ext_def.SetThroughAllExtent(K_SYMMETRIC_EXTENT_DIRECTION if symmetric else K_POSITIVE_EXTENT_DIRECTION)
    elif symmetric:
        ext_def.SetDistanceExtent(_db_len(abs(dz_mm)), K_SYMMETRIC_EXTENT_DIRECTION)
    else:
        direction = K_POSITIVE_EXTENT_DIRECTION if dz_mm > 0 else K_NEGATIVE_EXTENT_DIRECTION
        ext_def.SetDistanceExtent(_db_len(abs(dz_mm)), direction)
    return comp_def.Features.ExtrudeFeatures.Add(ext_def)


def verify_feature_health(comp_def: Any, label: str) -> None:
    """Kiểm tra toàn bộ feature đạt kUpToDateHealth (11778)."""
    bad: list[tuple[str, int]] = []
    for feat in comp_def.Features:
        try:
            hs = int(feat.HealthStatus)
            if hs != K_UP_TO_DATE_HEALTH:
                bad.append((feat.Name, hs))
        except Exception as exc:
            bad.append((f"{feat.Name} ({exc})", -1))
    if bad:
        raise RuntimeError(f"[{label}] Feature lỗi khi rebuild: {bad}")


def apply_petg_appearance(inv: Any, doc: Any, palette: str = "dark") -> str | None:
    """Gán ngoại quan PETG rõ nét theo nhóm màu (dark / orange / gray / blue)."""
    palettes = {
        "dark": ["Plastic - Matte (Black)", "Smooth - Black", "Dark Gray", "Black"],
        "orange": ["Orange", "Smooth - Orange", "Plastic - Matte (Orange)", "Red"],
        "gray": ["Light Gray", "Gray", "Smooth - Light Gray", "Aluminum - Flat"],
        "blue": ["Blue", "Dark Blue", "Smooth - Blue", "Plastic - Matte (Blue)"],
    }
    return apply_appearance(inv, doc, palettes.get(palette, palettes["dark"]))


def verify_and_export_part(
    inv: Any,
    doc: Any,
    stem: str,
    expected_bbox_mm: tuple[float, float, float],
    tol_mm: float = 1.0,
    close_after: bool = True,
) -> dict[str, Any]:
    """
    Kiểm tra Feature Health (11778), Solid = 1, BoundingBox, sau đó lưu:
    - Bản nháp vào `cad/drafts/ipt/<stem>_vN.ipt`
    - Ảnh preview 1280x720 vào `cad/media/<stem>_preview.png`
    - File STL (mm, High) vào `cad/stl/<stem>.stl`
    - Bản chính vào `Inventor/<stem>.ipt`
    """
    ensure_cad_dirs()
    cd = doc.ComponentDefinition
    set_iso_view(inv)
    step_refresh(inv, doc, fit=True, pause_sec=0.3)

    verify_feature_health(cd, stem)
    solid_count = cd.SurfaceBodies.Count
    if solid_count != 1:
        raise RuntimeError(f"[{stem}] SurfaceBodies.Count = {solid_count} != 1")

    bbox = get_bounding_box_mm(cd)
    for actual, exp, axis in zip(bbox, expected_bbox_mm, ("X", "Y", "Z")):
        if not math.isclose(actual, exp, abs_tol=tol_mm):
            raise RuntimeError(
                f"[{stem}] BoundingBox trục {axis} sai lệch: {actual} != {exp} (bbox={bbox})"
            )

    prev_silent = getattr(inv, "SilentOperation", False)
    try:
        inv.SilentOperation = True
        draft_path = save_draft(doc, stem, versioned=True)
        set_iso_view(inv)
        step_refresh(inv, doc, fit=True, pause_sec=0.2)
        preview_path = capture_viewport(inv, f"{stem}_preview.png", width=1280, height=720)
        stl_path = export_stl_high(inv, doc, stem)
        final_path = save_final(doc, f"{stem}.ipt", save_copy_only=False)
    finally:
        try:
            inv.SilentOperation = prev_silent
        except Exception:
            pass

    for p in (draft_path, preview_path, stl_path, final_path):
        if not p.exists() or p.stat().st_size <= 0:
            raise RuntimeError(f"[{stem}] File đầu ra không tồn tại hoặc rỗng: {p}")

    print(
        f"  OK {stem:<30} | BBox={bbox[0]}x{bbox[1]}x{bbox[2]} mm | "
        f"STL={stl_path.stat().st_size // 1024} KB | Final={final_path.stat().st_size // 1024} KB"
    )
    if close_after:
        try:
            doc.Close(True)
        except Exception:
            pass

    return {
        "stem": stem,
        "bbox_mm": bbox,
        "draft": draft_path,
        "preview": preview_path,
        "stl": stl_path,
        "final": final_path,
    }
