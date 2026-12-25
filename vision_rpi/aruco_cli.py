"""Công cụ CLI thực địa hợp nhất cho hệ thống thuần ArUco 2 camera (Robot Harvester).

Tự động đọc mặc định từ `vision_rpi/aruco_config.json` (fallback chuẩn PDF `DICT_4X4_100`:
cây `75x75 mm` ID `1..6`, trái `15x15 mm` ID `10..99`).

Lệnh hỗ trợ:
  scan | fuse-scan | tune-lab | probe-dict | verify-hand-eye
  generate-sheet | verify-tree-sheet | watch-tree
"""

from __future__ import annotations

import argparse
import json
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path
from typing import Optional, Sequence

import cv2
import numpy as np

from aruco_detector import ArucoDetector, auto_detect_dictionary, verify_eye_to_hand
from camera_stream import capture_still_frames, detection_to_dict, open_camera
from tree_aruco_camera import decode_tree_aruco_markers
from vision_config import (
    CAM_PORTRAIT_ROTATION,
    CAM_POS_ROBOT_MM,
    DEFAULT_ARUCO_CONFIG_PATH,
    DEFAULT_FRUIT_LAB_CONFIG_PATH,
    FRUIT_ARUCO_DICT_NAME,
    FRUIT_ARUCO_SIZE_MM,
    STILL_RESOLUTION,
    STILL_STABILIZE_FRAMES,
    SUPPORTED_ARUCO_DICTS,
    TREE_ARUCO_DICT_NAME,
    TREE_ARUCO_SIZE_MM,
    TREE_MARKER_IDS,
    VALID_ROTATIONS,
    VISION_DIR,
    load_aruco_config,
    load_fruit_lab_config,
    rotate_frame,
    save_fruit_lab_config,
)
from vision_fusion import VisionFusionEngine, frame_quality_to_dict, harvest_target_to_dict

DEFAULT_TREE_SHEET_PATH: Path = VISION_DIR / "sheets" / "aruco_trees_1_to_6.png"
DEFAULT_TREE_IDS: tuple[int, ...] = tuple(sorted(TREE_MARKER_IDS))


def _encode_aruco_matrix(marker_id: int, dict_name: str) -> np.ndarray:
    if not hasattr(cv2.aruco, dict_name):
        raise ValueError(f"Họ mã ArUco '{dict_name}' không được hỗ trợ trong cv2.aruco.")
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    grid_n = int(dictionary.markerSize) + 2
    return np.asarray(cv2.aruco.generateImageMarker(dictionary, int(marker_id), grid_n), dtype=np.uint8)


def generate_aruco_sheet_image(
    dict_name: str = FRUIT_ARUCO_DICT_NAME,
    marker_ids: Sequence[int] = (10, 11, 12, 13, 14, 15),
    marker_size_mm: float = FRUIT_ARUCO_SIZE_MM,
    dpi: int = 300,
) -> np.ndarray:
    """Tạo ảnh A4 (300 DPI) chứa các mã ArUco đúng kích thước vật lý `marker_size_mm`."""
    if not hasattr(cv2.aruco, dict_name):
        raise ValueError(f"Họ mã '{dict_name}' không được hỗ trợ trong cv2.aruco.")

    px_per_mm = float(dpi) / 25.4
    a4_w, a4_h = int(round(210.0 * px_per_mm)), int(round(297.0 * px_per_mm))
    canvas = np.full((a4_h, a4_w, 3), 255, dtype=np.uint8)

    tag_px = int(round(marker_size_mm * px_per_mm))
    quiet_px = int(round(8.0 * px_per_mm))
    cell_w = tag_px + 2 * quiet_px + int(round(12.0 * px_per_mm))
    cell_h = tag_px + 2 * quiet_px + int(round(18.0 * px_per_mm))
    cols = max(1, (a4_w - int(round(20.0 * px_per_mm))) // cell_w)
    margin_x, margin_y = int(round(15.0 * px_per_mm)), int(round(26.0 * px_per_mm))

    cv2.putText(
        canvas,
        f"ROBOT HARVESTER | {dict_name} | {marker_size_mm:.1f}x{marker_size_mm:.1f}mm @ {dpi}DPI (PRINT 100%)",
        (margin_x, int(round(14.0 * px_per_mm))),
        cv2.FONT_HERSHEY_SIMPLEX, 0.72 * (dpi / 300.0), (0, 0, 0), 2, cv2.LINE_AA,
    )
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    for idx, mid in enumerate(marker_ids):
        r, c = idx // cols, idx % cols
        x0 = margin_x + c * cell_w + quiet_px
        y0 = margin_y + r * cell_h + quiet_px
        if y0 + tag_px + quiet_px >= a4_h - int(round(20.0 * px_per_mm)):
            break
        marker = cv2.aruco.generateImageMarker(dictionary, int(mid), tag_px)
        canvas[y0 : y0 + tag_px, x0 : x0 + tag_px] = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)
        cv2.rectangle(canvas, (x0 - quiet_px, y0 - quiet_px), (x0 + tag_px + quiet_px, y0 + tag_px + quiet_px), (185, 185, 185), 1)
        cv2.putText(canvas, f"ID:{mid} ({marker_size_mm:.0f}mm)", (x0 - 4, y0 + tag_px + int(round(7.0 * px_per_mm))), cv2.FONT_HERSHEY_SIMPLEX, 0.55 * (dpi / 300.0), (30, 30, 30), 2, cv2.LINE_AA)

    bar_x, bar_y, bar_w = margin_x, a4_h - int(round(14.0 * px_per_mm)), int(round(100.0 * px_per_mm))
    cv2.line(canvas, (bar_x, bar_y), (bar_x + bar_w, bar_y), (0, 0, 0), 3)
    cv2.line(canvas, (bar_x, bar_y - 12), (bar_x, bar_y + 12), (0, 0, 0), 3)
    cv2.line(canvas, (bar_x + bar_w, bar_y - 12), (bar_x + bar_w, bar_y + 12), (0, 0, 0), 3)
    cv2.putText(canvas, "100 mm scale check", (bar_x + bar_w + 18, bar_y + 8), cv2.FONT_HERSHEY_SIMPLEX, 0.65 * (dpi / 300.0), (0, 0, 0), 2, cv2.LINE_AA)
    return canvas


def render_tree_aruco_card(
    tree_id: int,
    dict_name: str = TREE_ARUCO_DICT_NAME,
    card_size: int = 440,
    quiet_px: int = 48,
    label: Optional[str] = None,
) -> np.ndarray:
    """Vẽ 1 thẻ ArUco cây nền trắng (kèm quiet-zone và nhãn) định dạng BGR."""
    mat_small = _encode_aruco_matrix(int(tree_id), dict_name)
    box = max(120, int(card_size) - 2 * int(quiet_px))
    scaled = cv2.resize(mat_small, (box, box), interpolation=cv2.INTER_NEAREST)
    card = np.full((int(card_size) + 54, int(card_size), 3), 255, dtype=np.uint8)
    card[quiet_px : quiet_px + box, quiet_px : quiet_px + box] = cv2.cvtColor(scaled, cv2.COLOR_GRAY2BGR)
    cv2.rectangle(card, (6, 6), (int(card_size) - 7, int(card_size) + 47), (180, 180, 180), 2)
    text_label = label or f"T{int(tree_id)}  (ID:{int(tree_id)} | {TREE_ARUCO_SIZE_MM:.0f}mm)"
    cv2.putText(card, text_label, (20, int(card_size) + 30), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (15, 23, 42), 2, cv2.LINE_AA)
    return card


def generate_tree_aruco_sheet(
    output_path: Path = DEFAULT_TREE_SHEET_PATH,
    tree_ids: Sequence[int] = DEFAULT_TREE_IDS,
    dict_name: str = TREE_ARUCO_DICT_NAME,
    card_size: int = 420,
    gap_px: int = 36,
) -> Path:
    """Sinh tờ ảnh lưới 3x2 gồm các thẻ ArUco cây T1..T6 phục vụ quét thử."""
    if not tree_ids:
        raise ValueError("Danh sách tree_ids không được rỗng.")
    cards = [render_tree_aruco_card(tid, dict_name=dict_name, card_size=card_size) for tid in tree_ids]
    card_h, card_w = cards[0].shape[:2]
    cols, rows = 2, (len(cards) + 1) // 2
    margin, header_h = 40, 64
    sheet = np.full((margin * 2 + header_h + rows * card_h + (rows - 1) * gap_px, margin * 2 + cols * card_w + (cols - 1) * gap_px, 3), 255, dtype=np.uint8)
    cv2.putText(sheet, f"ROBOT HARVESTER - TREE ARUCO SHEET ({dict_name} | {TREE_ARUCO_SIZE_MM:.0f}x{TREE_ARUCO_SIZE_MM:.0f}mm)", (margin, margin + 28), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (15, 23, 42), 2, cv2.LINE_AA)
    cv2.putText(sheet, "Camera 2 OV5647: theo doi /video_feed_tree va /api/tree", (margin, margin + 52), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (71, 85, 105), 1, cv2.LINE_AA)
    for idx, card in enumerate(cards):
        r, c = idx // cols, idx % cols
        x, y = margin + c * (card_w + gap_px), margin + header_h + r * (card_h + gap_px)
        sheet[y : y + card_h, x : x + card_w] = card
    out = Path(output_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(out), sheet):
        raise RuntimeError(f"Không ghi được file ArUco tree sheet tại {out}")
    return out


def verify_tree_aruco_sheet(
    sheet_path: Path = DEFAULT_TREE_SHEET_PATH,
    expected_ids: Sequence[int] = DEFAULT_TREE_IDS,
    dict_name: str = TREE_ARUCO_DICT_NAME,
) -> list[dict[str, object]]:
    img = cv2.imread(str(sheet_path))
    if img is None or img.size == 0:
        raise FileNotFoundError(f"Không đọc được file ảnh: {sheet_path}")
    detections = decode_tree_aruco_markers(img, dict_name=dict_name, allowed_ids=expected_ids)
    found = {int(d["tree_id"]): d for d in detections}
    missing = [int(tid) for tid in expected_ids if int(tid) not in found]
    if missing:
        raise AssertionError(f"Thiếu mã ArUco cây khi giải mã sheet {sheet_path}: {missing}")
    return [{"text": found[int(tid)]["text"], "tree_id": int(tid)} for tid in expected_ids]


def generate_chessboard_image(cols: int = 9, rows: int = 6, square_mm: float = 25.0, dpi: int = 300) -> np.ndarray:
    px_per_mm = float(dpi) / 25.4
    a4_w, a4_h = int(round(297.0 * px_per_mm)), int(round(210.0 * px_per_mm))
    canvas = np.full((a4_h, a4_w, 3), 255, dtype=np.uint8)
    sq_px = int(round(square_mm * px_per_mm))
    board_w, board_h = (cols + 1) * sq_px, (rows + 1) * sq_px
    if board_w > a4_w or board_h > a4_h:
        raise ValueError("Kích thước bàn cờ vượt khổ giấy A4 ngang.")
    ox, oy = (a4_w - board_w) // 2, (a4_h - board_h) // 2
    for r in range(rows + 1):
        for c in range(cols + 1):
            if (r + c) % 2 == 0:
                canvas[oy + r * sq_px : oy + (r + 1) * sq_px, ox + c * sq_px : ox + (c + 1) * sq_px] = (0, 0, 0)
    cv2.putText(canvas, f"CALIBRATION CHESSBOARD {cols}x{rows} | square={square_mm:.1f}mm @ {dpi}DPI (PRINT 100%)", (ox, max(28, oy - 16)), cv2.FONT_HERSHEY_SIMPLEX, 0.6 * (dpi / 300.0), (0, 0, 0), 2, cv2.LINE_AA)
    return canvas


def _build_detector_from_args(args: argparse.Namespace) -> ArucoDetector:
    cfg = load_aruco_config(args.aruco_config)["cam1_fruit"]
    return ArucoDetector(
        dict_name=args.dict or cfg["dict_name"],
        marker_size_mm=args.marker_size_mm if args.marker_size_mm is not None else cfg["marker_size_mm"],
        id_min=cfg["id_min"],
        id_max=cfg["id_max"],
        corner_win_size=cfg["corner_win_size"],
        min_marker_perimeter_rate=cfg["min_marker_perimeter_rate"],
        error_correction_rate=cfg["error_correction_rate"],
        max_reproj_error_px=cfg["max_reproj_error_px"],
        portrait_rotation=args.rotation,
    )


def _acquire_frames(args: argparse.Namespace) -> list[np.ndarray]:
    if getattr(args, "image", None) is not None:
        img = cv2.imread(str(args.image))
        if img is None:
            raise FileNotFoundError(f"Không thể đọc ảnh: {args.image}")
        return [img]
    raw_src = str(args.source).strip()
    src = int(raw_src) if raw_src.isdigit() else raw_src
    cap = open_camera(source=src, width=args.width, height=args.height)
    try:
        return capture_still_frames(cap=cap, num_frames=getattr(args, "still_frames", 1), width=args.width, height=args.height, restore_preview=False, source=src)
    finally:
        cap.release()


def _cmd_scan(args: argparse.Namespace) -> int:
    frames = _acquire_frames(args)
    detector = _build_detector_from_args(args)
    detections = detector.detect_multi_frame(frames, apply_portrait_rotation=True, min_hits=1 if len(frames) == 1 else None)
    if args.save_annotated is not None and frames:
        annotated = detector.draw_detections(rotate_frame(frames[-1], args.rotation).copy(), detections, draw_axes=True)
        args.save_annotated.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(args.save_annotated), annotated)
    if args.json:
        print(json.dumps([detection_to_dict(d) for d in detections], indent=2, ensure_ascii=False))
        return 0
    if not detections:
        print(f"[SCAN] Không phát hiện ArUco ({detector.dict_name}).")
        return 1
    print(f"[SCAN] Phát hiện {len(detections)} ArUco ({detector.dict_name}, {detector.marker_size_mm:.1f}mm):")
    for det in detections:
        ax, ay, az = det.fruit_arm_mm
        rx, ry, rz = det.fruit_robot_mm
        ik_txt = f"IK=({det.ik_angles_deg[0]:+.1f}, {det.ik_angles_deg[1]:+.1f}, {det.ik_angles_deg[2]:+.1f})deg" if det.ik_angles_deg is not None else "IK=N/A"
        print(f"  - ID={det.marker_id} [{det.fruit_origin}] ws={'OK' if det.in_workspace else 'OUT'} err={det.reproj_error_px:.2f}px Robot=({rx:+.1f},{ry:+.1f},{rz:+.1f})mm Arm=({ax:+.1f},{ay:+.1f},{az:+.1f})mm {ik_txt}")
    return 0


def _cmd_fuse_scan(args: argparse.Namespace) -> int:
    frames = _acquire_frames(args)
    detector = _build_detector_from_args(args)
    engine = VisionFusionEngine(aruco_detector=detector)
    targets, marker_dets, fruit_dets, fq = engine.detect_and_fuse_multi_frame(
        frames, apply_portrait_rotation=True, enable_fruit_fallback=not args.no_fruit_fallback, min_hits=1 if len(frames) == 1 else None
    )
    if args.save_annotated is not None and frames:
        annotated = engine.draw_fused_overlay(rotate_frame(frames[-1], args.rotation).copy(), targets, marker_dets, fruit_dets, fq)
        args.save_annotated.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(args.save_annotated), annotated)
    if args.json:
        print(json.dumps({"frame_quality": frame_quality_to_dict(fq), "count": len(targets), "targets": [harvest_target_to_dict(t) for t in targets]}, indent=2, ensure_ascii=False))
        return 0
    print(f"[FUSE-SCAN] Quality={fq.status} | Targets={len(targets)} (Markers={len(marker_dets)}, Fruits={len(fruit_dets)})")
    return 0 if targets else 1


def _cmd_tune_lab(args: argparse.Namespace) -> int:
    frames = _acquire_frames(args)
    if not frames:
        return 1
    work = rotate_frame(frames[-1], args.rotation)
    h, w = work.shape[:2]
    half = max(8, int(args.roi_size) // 2)
    roi = work[max(0, h // 2 - half) : min(h, h // 2 + half), max(0, w // 2 - half) : min(w, w // 2 + half)]
    lab_roi = cv2.cvtColor(roi, cv2.COLOR_BGR2Lab)
    pad = max(0, int(args.pad))
    suggested: dict[str, list[int]] = {}
    for ch_idx, ch_name in enumerate(("L", "a", "b")):
        vals = lab_roi[:, :, ch_idx].ravel()
        lo = max(0, int(round(float(np.percentile(vals, 2)))) - pad)
        hi = min(255, int(round(float(np.percentile(vals, 98)))) + pad)
        suggested[ch_name] = [lo, hi]
        print(f"  {ch_name}: suggested=[{lo}, {hi}]")
    if args.save:
        cfg = load_fruit_lab_config(args.config)
        cfg[args.color] = suggested
        save_fruit_lab_config(cfg, args.config)
        print(f"[TUNE-LAB] Đã lưu '{args.color}' vào {args.config}")
    return 0


def _cmd_probe_dict(args: argparse.Namespace) -> int:
    frames = _acquire_frames(args)
    if not frames:
        return 1
    hits = auto_detect_dictionary(frames[-1], portrait_rotation=args.rotation)
    if not hits:
        print("[PROBE] Không tìm thấy mã ArUco thuộc họ nào trong:", ", ".join(SUPPORTED_ARUCO_DICTS))
        return 1
    for dict_name, ids in hits.items():
        print(f"[PROBE] {dict_name}: IDs = {ids}")
    return 0


def _cmd_verify_hand_eye(args: argparse.Namespace) -> int:
    frames = _acquire_frames(args)
    detector = _build_detector_from_args(args)
    allowed = [args.marker_id] if args.marker_id is not None else None
    detections = detector.detect_multi_frame(frames, allowed_ids=allowed, apply_portrait_rotation=True, min_hits=1 if len(frames) == 1 else None)
    if not detections:
        print("[VERIFY] Không phát hiện mã ArUco mục tiêu.", file=sys.stderr)
        return 1
    det = detections[0]
    err_vec, norm_mm = verify_eye_to_hand(det, tuple(float(v) for v in args.expected_robot))
    suggested = tuple(round(c - e, 1) for c, e in zip(CAM_POS_ROBOT_MM, err_vec))
    print(f"[VERIFY] ID={det.marker_id} | L2 err={norm_mm:.1f} mm | Gợi ý CAM_POS_ROBOT_MM={suggested}")
    return 0


def _cmd_generate_sheet(args: argparse.Namespace) -> int:
    out_dir: Path = args.out_dir
    out_dir.mkdir(parents=True, exist_ok=True)
    if args.mode == "tree":
        tids = [int(x.strip()) for x in (args.ids or "1,2,3,4,5,6").split(",") if x.strip()]
        out_path = out_dir / "aruco_trees_1_to_6.png"
        generate_tree_aruco_sheet(output_path=out_path, tree_ids=tids, dict_name=args.dict)
        print(f"[SHEET] Đã tạo bộ thẻ ArUco cây: {out_path}")
    else:
        mids = [int(x.strip()) for x in (args.ids or "10,11,12,13,14,15").split(",") if x.strip()]
        sheet = generate_aruco_sheet_image(dict_name=args.dict, marker_ids=mids, marker_size_mm=args.marker_size_mm, dpi=args.dpi)
        out_path = out_dir / f"aruco_{args.dict}_{int(round(args.marker_size_mm))}mm_{args.dpi}dpi.png"
        cv2.imwrite(str(out_path), sheet)
        print(f"[SHEET] Đã tạo tờ in ArUco trái ({args.marker_size_mm:.1f}mm @ {args.dpi}DPI): {out_path}")
    if args.chessboard:
        board = generate_chessboard_image(cols=args.cols, rows=args.rows, square_mm=args.square_mm, dpi=args.dpi)
        board_path = out_dir / f"chessboard_{args.cols}x{args.rows}_{int(round(args.square_mm))}mm_{args.dpi}dpi.png"
        cv2.imwrite(str(board_path), board)
        print(f"[SHEET] Đã tạo bàn cờ hiệu chuẩn: {board_path}")
    return 0


def _cmd_watch_tree(args: argparse.Namespace) -> int:
    url = args.url.rstrip("/") + "/api/tree"
    print(f"[TREE ARUCO WATCH] Theo dõi {url} (Ctrl+C để dừng)...", flush=True)
    started = time.monotonic()
    last_snap = None
    try:
        while True:
            if args.duration > 0.0 and (time.monotonic() - started) >= args.duration:
                break
            try:
                with urllib.request.urlopen(url, timeout=2.0) as resp:
                    data = json.loads(resp.read().decode("utf-8"))
                snap = (data.get("status"), data.get("tree_id"), data.get("last_text"), data.get("active_count"))
                if snap != last_snap:
                    print(f"[{time.strftime('%H:%M:%S')}] status={snap[0]} tree_id={snap[1]} text={snap[2]!r} fps={float(data.get('fps', 0.0)):.1f}", flush=True)
                    last_snap = snap
            except (urllib.error.URLError, TimeoutError, json.JSONDecodeError) as exc:
                print(f"[TREE ARUCO WATCH] Lỗi: {exc}", flush=True)
            time.sleep(max(0.05, float(args.interval)))
    except KeyboardInterrupt:
        pass
    return 0


def build_parser() -> argparse.ArgumentParser:
    default_out = Path("/tmp") if sys.platform.startswith("linux") else Path("vision_rpi/sheets")
    parser = argparse.ArgumentParser(description="CLI thực địa thuần ArUco (Robot Harvester)")
    sub = parser.add_subparsers(dest="command", required=True)

    def _add_input_args(p: argparse.ArgumentParser) -> None:
        p.add_argument("--image", type=Path, default=None)
        p.add_argument("--source", default="auto")
        p.add_argument("--width", type=int, default=STILL_RESOLUTION[0])
        p.add_argument("--height", type=int, default=STILL_RESOLUTION[1])
        p.add_argument("--rotation", default=CAM_PORTRAIT_ROTATION, choices=VALID_ROTATIONS)
        p.add_argument("--aruco-config", type=Path, default=DEFAULT_ARUCO_CONFIG_PATH)

    p_scan = sub.add_parser("scan", help="Quét ArUco trái & xuất tọa độ 3D + góc IK")
    _add_input_args(p_scan)
    p_scan.add_argument("--dict", default=None)
    p_scan.add_argument("--marker-size-mm", type=float, default=None)
    p_scan.add_argument("--still-frames", type=int, default=STILL_STABILIZE_FRAMES)
    p_scan.add_argument("--json", action="store_true")
    p_scan.add_argument("--save-annotated", type=Path, default=None)
    p_scan.set_defaults(func=_cmd_scan)

    p_fuse = sub.add_parser("fuse-scan", help="Quét hợp nhất ArUco + CIE Lab đa khung hình")
    _add_input_args(p_fuse)
    p_fuse.add_argument("--dict", default=None)
    p_fuse.add_argument("--marker-size-mm", type=float, default=None)
    p_fuse.add_argument("--still-frames", type=int, default=STILL_STABILIZE_FRAMES)
    p_fuse.add_argument("--no-fruit-fallback", action="store_true")
    p_fuse.add_argument("--json", action="store_true")
    p_fuse.add_argument("--save-annotated", type=Path, default=None)
    p_fuse.set_defaults(func=_cmd_fuse_scan)

    p_tune = sub.add_parser("tune-lab", help="Hiệu chỉnh ngưỡng CIE Lab từ ROI tâm ảnh")
    _add_input_args(p_tune)
    p_tune.add_argument("--color", choices=("red", "yellow"), default="red")
    p_tune.add_argument("--roi-size", type=int, default=80)
    p_tune.add_argument("--pad", type=int, default=10)
    p_tune.add_argument("--save", action="store_true")
    p_tune.add_argument("--config", type=Path, default=DEFAULT_FRUIT_LAB_CONFIG_PATH)
    p_tune.set_defaults(func=_cmd_tune_lab)

    p_probe = sub.add_parser("probe-dict", help="Tự dò họ mã ArUco trong khung hình")
    _add_input_args(p_probe)
    p_probe.set_defaults(func=_cmd_probe_dict)

    p_verify = sub.add_parser("verify-hand-eye", help="Đối chiếu tọa độ 3D Eye-to-Hand với thước đo")
    _add_input_args(p_verify)
    p_verify.add_argument("--dict", default=None)
    p_verify.add_argument("--marker-size-mm", type=float, default=None)
    p_verify.add_argument("--marker-id", type=int, default=None)
    p_verify.add_argument("--still-frames", type=int, default=STILL_STABILIZE_FRAMES)
    p_verify.add_argument("--expected-robot", nargs=3, type=float, required=True, metavar=("X", "Y", "Z"))
    p_verify.set_defaults(func=_cmd_verify_hand_eye)

    p_sheet = sub.add_parser("generate-sheet", help="Tạo ảnh in ArUco trái/cây & bàn cờ hiệu chuẩn")
    p_sheet.add_argument("--mode", choices=("fruit", "tree"), default="fruit")
    p_sheet.add_argument("--out-dir", type=Path, default=default_out)
    p_sheet.add_argument("--dict", default=FRUIT_ARUCO_DICT_NAME)
    p_sheet.add_argument("--ids", default=None)
    p_sheet.add_argument("--marker-size-mm", type=float, default=FRUIT_ARUCO_SIZE_MM)
    p_sheet.add_argument("--dpi", type=int, default=300)
    p_sheet.add_argument("--chessboard", action="store_true")
    p_sheet.add_argument("--cols", type=int, default=9)
    p_sheet.add_argument("--rows", type=int, default=6)
    p_sheet.add_argument("--square-mm", type=float, default=25.0)
    p_sheet.set_defaults(func=_cmd_generate_sheet)

    p_vt = sub.add_parser("verify-tree-sheet", help="Xác minh giải mã bộ thẻ ArUco cây T1..T6")
    p_vt.add_argument("--path", type=Path, default=DEFAULT_TREE_SHEET_PATH)
    p_vt.add_argument("--dict", default=TREE_ARUCO_DICT_NAME)
    p_vt.set_defaults(func=lambda a: (print(f"[OK] {verify_tree_aruco_sheet(a.path, dict_name=a.dict)}"), 0)[1])

    p_watch = sub.add_parser("watch-tree", help="Theo dõi trực tiếp /api/tree từ RPi")
    p_watch.add_argument("--url", default="http://rpi-harvester.local:5000")
    p_watch.add_argument("--interval", type=float, default=0.25)
    p_watch.add_argument("--duration", type=float, default=0.0)
    p_watch.set_defaults(func=_cmd_watch_tree)
    return parser


def main(argv: Optional[list[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
