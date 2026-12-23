"""Công cụ CLI thực địa cho hệ thống AprilTag 35x35 mm & CIE Lab (scan, fuse-scan, tune-lab, probe-dict, verify-hand-eye, generate-sheet)."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Optional, Sequence

import cv2
import numpy as np

from apriltag_detector import (
    AprilTagDetector,
    auto_detect_dictionary,
    verify_eye_to_hand,
)
from camera_stream import capture_still_frames, detection_to_dict, open_camera
from vision_config import (
    APRILTAG_DICT_NAME,
    APRILTAG_SIZE_MM,
    CAM_PORTRAIT_ROTATION,
    CAM_POS_ROBOT_MM,
    DEFAULT_FRUIT_LAB_CONFIG_PATH,
    STILL_RESOLUTION,
    STILL_STABILIZE_FRAMES,
    SUPPORTED_APRILTAG_DICTS,
    VALID_ROTATIONS,
    load_fruit_lab_config,
    rotate_frame,
    save_fruit_lab_config,
)
from vision_fusion import (
    VisionFusionEngine,
    frame_quality_to_dict,
    harvest_target_to_dict,
)


def generate_apriltag_sheet_image(
    dict_name: str = APRILTAG_DICT_NAME,
    tag_ids: Sequence[int] = (0, 1, 2, 3, 4, 5),
    tag_size_mm: float = APRILTAG_SIZE_MM,
    dpi: int = 300,
) -> np.ndarray:
    """Tạo ảnh A4 (300 DPI) chứa các thẻ AprilTag đúng kích thước vật lý `tag_size_mm`."""
    if not hasattr(cv2.aruco, dict_name):
        raise ValueError(f"Họ mã '{dict_name}' không được hỗ trợ trong cv2.aruco.")

    px_per_mm = float(dpi) / 25.4
    a4_w = int(round(210.0 * px_per_mm))
    a4_h = int(round(297.0 * px_per_mm))
    canvas = np.full((a4_h, a4_w, 3), 255, dtype=np.uint8)

    tag_px = int(round(tag_size_mm * px_per_mm))
    quiet_px = int(round(8.0 * px_per_mm))
    cell_w = tag_px + 2 * quiet_px + int(round(12.0 * px_per_mm))
    cell_h = tag_px + 2 * quiet_px + int(round(18.0 * px_per_mm))

    cols = max(1, (a4_w - int(round(20.0 * px_per_mm))) // cell_w)
    margin_x = int(round(15.0 * px_per_mm))
    margin_y = int(round(26.0 * px_per_mm))

    cv2.putText(
        canvas,
        f"ROBOT HARVESTER | {dict_name} | {tag_size_mm:.1f}x{tag_size_mm:.1f}mm @ {dpi}DPI (PRINT 100% SCALE)",
        (margin_x, int(round(14.0 * px_per_mm))),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.75 * (dpi / 300.0),
        (0, 0, 0),
        2,
        cv2.LINE_AA,
    )

    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    for idx, tid in enumerate(tag_ids):
        r = idx // cols
        c = idx % cols
        x0 = margin_x + c * cell_w + quiet_px
        y0 = margin_y + r * cell_h + quiet_px
        if y0 + tag_px + quiet_px >= a4_h - int(round(20.0 * px_per_mm)):
            break

        marker = cv2.aruco.generateImageMarker(dictionary, int(tid), tag_px)
        marker_bgr = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)
        canvas[y0 : y0 + tag_px, x0 : x0 + tag_px] = marker_bgr

        # Khung viền cắt nhẹ bên ngoài vùng trắng quiet zone (không chạm marker)
        cv2.rectangle(
            canvas,
            (x0 - quiet_px, y0 - quiet_px),
            (x0 + tag_px + quiet_px, y0 + tag_px + quiet_px),
            (185, 185, 185),
            1,
        )
        cv2.putText(
            canvas,
            f"ID:{tid} ({tag_size_mm:.0f}mm)",
            (x0 - 4, y0 + tag_px + int(round(7.0 * px_per_mm))),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55 * (dpi / 300.0),
            (30, 30, 30),
            2,
            cv2.LINE_AA,
        )

    # Thước kiểm tra tỷ lệ in 100 mm
    bar_x = margin_x
    bar_y = a4_h - int(round(14.0 * px_per_mm))
    bar_w = int(round(100.0 * px_per_mm))
    cv2.line(canvas, (bar_x, bar_y), (bar_x + bar_w, bar_y), (0, 0, 0), 3)
    cv2.line(canvas, (bar_x, bar_y - 12), (bar_x, bar_y + 12), (0, 0, 0), 3)
    cv2.line(canvas, (bar_x + bar_w, bar_y - 12), (bar_x + bar_w, bar_y + 12), (0, 0, 0), 3)
    cv2.putText(
        canvas,
        "100 mm scale check",
        (bar_x + bar_w + 18, bar_y + 8),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65 * (dpi / 300.0),
        (0, 0, 0),
        2,
        cv2.LINE_AA,
    )
    return canvas


def generate_chessboard_image(
    cols: int = 9,
    rows: int = 6,
    square_mm: float = 25.0,
    dpi: int = 300,
) -> np.ndarray:
    """Tạo ảnh bàn cờ A4 ngang (300 DPI) dùng để hiệu chuẩn Logitech C930e/C930c."""
    px_per_mm = float(dpi) / 25.4
    a4_w = int(round(297.0 * px_per_mm))
    a4_h = int(round(210.0 * px_per_mm))
    canvas = np.full((a4_h, a4_w, 3), 255, dtype=np.uint8)

    sq_px = int(round(square_mm * px_per_mm))
    num_sq_x = cols + 1
    num_sq_y = rows + 1
    board_w = num_sq_x * sq_px
    board_h = num_sq_y * sq_px
    if board_w > a4_w or board_h > a4_h:
        raise ValueError("Kích thước bàn cờ vượt khổ giấy A4 ngang.")

    ox = (a4_w - board_w) // 2
    oy = (a4_h - board_h) // 2

    for r in range(num_sq_y):
        for c in range(num_sq_x):
            if (r + c) % 2 == 0:
                x0 = ox + c * sq_px
                y0 = oy + r * sq_px
                canvas[y0 : y0 + sq_px, x0 : x0 + sq_px] = (0, 0, 0)

    cv2.putText(
        canvas,
        f"CALIBRATION CHESSBOARD {cols}x{rows} inner corners | square={square_mm:.1f}mm @ {dpi}DPI (PRINT 100%)",
        (ox, max(28, oy - 16)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6 * (dpi / 300.0),
        (0, 0, 0),
        2,
        cv2.LINE_AA,
    )
    return canvas


def _acquire_frames(args: argparse.Namespace) -> list[np.ndarray]:
    if getattr(args, "image", None) is not None:
        img = cv2.imread(str(args.image))
        if img is None:
            raise FileNotFoundError(f"Không thể đọc ảnh: {args.image}")
        return [img]

    raw_src = str(args.source).strip()
    src = int(raw_src) if raw_src.isdigit() else raw_src
    try:
        from camera_stream import resolve_usb_camera_source
        src = resolve_usb_camera_source(src)
    except Exception:
        pass
    cap = open_camera(source=src, width=args.width, height=args.height)
    try:
        num = getattr(args, "still_frames", 1)
        return capture_still_frames(
            cap=cap,
            num_frames=num,
            width=args.width,
            height=args.height,
            restore_preview=False,
            source=src,
        )
    finally:
        cap.release()


def _cmd_scan(args: argparse.Namespace) -> int:
    frames = _acquire_frames(args)
    detector = AprilTagDetector(
        dict_name=args.dict,
        portrait_rotation=args.rotation,
    )
    detections = detector.detect_multi_frame(
        frames,
        apply_portrait_rotation=True,
        min_hits=1 if len(frames) == 1 else None,
    )

    if args.save_annotated is not None and frames:
        base = rotate_frame(frames[-1], args.rotation)
        annotated = detector.draw_detections(base.copy(), detections, draw_axes=True)
        args.save_annotated.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(args.save_annotated), annotated)
        print(f"[CLI] Đã lưu ảnh kết quả: {args.save_annotated}")

    if args.json:
        print(json.dumps([detection_to_dict(d) for d in detections], indent=2, ensure_ascii=False))
        return 0

    if not detections:
        print(f"[SCAN] Không phát hiện AprilTag ({args.dict}).")
        return 1

    print(f"[SCAN] Phát hiện {len(detections)} AprilTag ({args.dict}, rot={args.rotation}):")
    for det in detections:
        ax, ay, az = det.fruit_arm_mm
        rx, ry, rz = det.fruit_robot_mm
        ik_txt = (
            f"IK=({det.ik_angles_deg[0]:+.1f}, {det.ik_angles_deg[1]:+.1f}, {det.ik_angles_deg[2]:+.1f})deg"
            if det.ik_angles_deg is not None
            else "IK=N/A"
        )
        print(
            f"  - ID={det.tag_id} [{det.fruit_origin}] | ws={'OK' if det.in_workspace else 'OUT'} "
            f"| samples={det.samples_used} | err={det.reproj_error_px:.2f}px "
            f"| Robot=({rx:+.1f},{ry:+.1f},{rz:+.1f})mm | Arm=({ax:+.1f},{ay:+.1f},{az:+.1f})mm | {ik_txt}"
        )
    return 0


def _cmd_probe_dict(args: argparse.Namespace) -> int:
    frames = _acquire_frames(args)
    if not frames:
        print("[PROBE] Không đọc được khung hình.", file=sys.stderr)
        return 1

    hits = auto_detect_dictionary(frames[-1], portrait_rotation=args.rotation)
    if not hits:
        print("[PROBE] Không tìm thấy AprilTag ở bất kỳ họ mã nào:", ", ".join(SUPPORTED_APRILTAG_DICTS))
        return 1

    for dict_name, ids in hits.items():
        print(f"[PROBE] {dict_name}: IDs = {ids}")
    return 0


def _cmd_verify_hand_eye(args: argparse.Namespace) -> int:
    frames = _acquire_frames(args)
    detector = AprilTagDetector(dict_name=args.dict, portrait_rotation=args.rotation)
    allowed = [args.tag_id] if args.tag_id is not None else None
    detections = detector.detect_multi_frame(
        frames,
        allowed_ids=allowed,
        apply_portrait_rotation=True,
        min_hits=1 if len(frames) == 1 else None,
    )
    if not detections:
        print("[VERIFY] Không phát hiện tag mục tiêu để đối chiếu.", file=sys.stderr)
        return 1

    det = detections[0]
    expected = tuple(float(v) for v in args.expected_robot)
    err_vec, norm_mm = verify_eye_to_hand(det, expected)
    suggested_cam_pos = tuple(round(c - e, 1) for c, e in zip(CAM_POS_ROBOT_MM, err_vec))

    print(f"[VERIFY] Tag ID={det.tag_id} (samples={det.samples_used}, reproj={det.reproj_error_px:.2f}px)")
    print(f"  Đo từ Vision Robot Base : ({det.fruit_robot_mm[0]:+.1f}, {det.fruit_robot_mm[1]:+.1f}, {det.fruit_robot_mm[2]:+.1f}) mm")
    print(f"  Thực đo thước Robot Base : ({expected[0]:+.1f}, {expected[1]:+.1f}, {expected[2]:+.1f}) mm")
    print(f"  Sai số (đo - thực)       : ({err_vec[0]:+.1f}, {err_vec[1]:+.1f}, {err_vec[2]:+.1f}) mm | L2 = {norm_mm:.1f} mm")
    print(f"  Gợi ý CAM_POS_ROBOT_MM   : {suggested_cam_pos} (nếu không lệch góc)")
    return 0


def _cmd_generate_sheet(args: argparse.Namespace) -> int:
    out_dir: Path = args.out_dir
    out_dir.mkdir(parents=True, exist_ok=True)
    tag_ids = [int(x.strip()) for x in args.ids.split(",") if x.strip()]

    tag_sheet = generate_apriltag_sheet_image(
        dict_name=args.dict,
        tag_ids=tag_ids,
        tag_size_mm=args.tag_size_mm,
        dpi=args.dpi,
    )
    tag_path = out_dir / f"apriltag_{args.dict}_{int(round(args.tag_size_mm))}mm_{args.dpi}dpi.png"
    cv2.imwrite(str(tag_path), tag_sheet)
    print(f"[SHEET] Đã tạo tờ in AprilTag ({args.tag_size_mm:.1f}mm @ {args.dpi}DPI): {tag_path}")

    if args.chessboard:
        board = generate_chessboard_image(
            cols=args.cols,
            rows=args.rows,
            square_mm=args.square_mm,
            dpi=args.dpi,
        )
        board_path = out_dir / f"chessboard_{args.cols}x{args.rows}_{int(round(args.square_mm))}mm_{args.dpi}dpi.png"
        cv2.imwrite(str(board_path), board)
        print(f"[SHEET] Đã tạo tờ bàn cờ ({args.cols}x{args.rows}, ô {args.square_mm:.1f}mm): {board_path}")

    return 0


def _cmd_fuse_scan(args: argparse.Namespace) -> int:
    frames = _acquire_frames(args)
    tag_det = AprilTagDetector(dict_name=args.dict, portrait_rotation=args.rotation)
    engine = VisionFusionEngine(tag_detector=tag_det)
    targets, tag_dets, fruit_dets, fq = engine.detect_and_fuse_multi_frame(
        frames,
        apply_portrait_rotation=True,
        enable_fruit_fallback=not args.no_fruit_fallback,
        min_hits=1 if len(frames) == 1 else None,
    )

    if args.save_annotated is not None and frames:
        base = rotate_frame(frames[-1], args.rotation)
        annotated = engine.draw_fused_overlay(base.copy(), targets, tag_dets, fruit_dets, fq)
        args.save_annotated.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(args.save_annotated), annotated)
        print(f"[CLI] Đã lưu ảnh fuse-scan: {args.save_annotated}")

    if args.json:
        payload = {
            "frame_quality": frame_quality_to_dict(fq),
            "count": len(targets),
            "targets": [harvest_target_to_dict(t) for t in targets],
        }
        print(json.dumps(payload, indent=2, ensure_ascii=False))
        return 0

    print(
        f"[FUSE-SCAN] Quality={fq.status} (sharp={fq.laplacian_var:.1f}, luma={fq.mean_luma:.1f}) "
        f"| Targets={len(targets)} (Tags={len(tag_dets)}, Fruits={len(fruit_dets)}):"
    )
    if not targets:
        print("  (Không phát hiện mục tiêu hợp lệ)")
        return 1

    for idx, t in enumerate(targets, start=1):
        ax, ay, az = t.fruit_arm_mm
        rx, ry, rz = t.fruit_robot_mm
        ik_txt = (
            f"IK=({t.ik_angles_deg[0]:+.1f}, {t.ik_angles_deg[1]:+.1f}, {t.ik_angles_deg[2]:+.1f})deg"
            if t.ik_angles_deg is not None
            else "IK=N/A"
        )
        print(
            f"  #{idx} {t.target_id} [{t.source}] color={t.fruit_color} verified={t.fruit_verified} "
            f"refined={t.auto_offset_refined} | ws={'OK' if t.in_workspace else 'OUT'} "
            f"| jitter={t.pose_jitter_mm:.1f}mm samples={t.samples_used} "
            f"| Robot=({rx:+.1f},{ry:+.1f},{rz:+.1f})mm Arm=({ax:+.1f},{ay:+.1f},{az:+.1f})mm | {ik_txt}"
        )
    return 0


def _cmd_tune_lab(args: argparse.Namespace) -> int:
    frames = _acquire_frames(args)
    if not frames:
        print("[TUNE-LAB] Không đọc được khung hình.", file=sys.stderr)
        return 1

    work = rotate_frame(frames[-1], args.rotation)
    h, w = work.shape[:2]
    half = max(8, int(args.roi_size) // 2)
    cx, cy = w // 2, h // 2
    x0, x1 = max(0, cx - half), min(w, cx + half)
    y0, y1 = max(0, cy - half), min(h, cy + half)
    roi = work[y0:y1, x0:x1]
    if roi.size == 0:
        print("[TUNE-LAB] ROI tâm ảnh rỗng.", file=sys.stderr)
        return 1

    lab_roi = cv2.cvtColor(roi, cv2.COLOR_BGR2Lab)
    pad = max(0, int(args.pad))
    stats: dict[str, dict[str, int]] = {}
    suggested: dict[str, list[int]] = {}
    for ch_idx, ch_name in enumerate(("L", "a", "b")):
        vals = lab_roi[:, :, ch_idx].ravel()
        v_min = int(np.min(vals))
        v_max = int(np.max(vals))
        p2 = int(round(float(np.percentile(vals, 2))))
        p98 = int(round(float(np.percentile(vals, 98))))
        lo = max(0, p2 - pad)
        hi = min(255, p98 + pad)
        stats[ch_name] = {"min": v_min, "p2": p2, "p98": p98, "max": v_max}
        suggested[ch_name] = [lo, hi]

    print(f"[TUNE-LAB] Color='{args.color}' | ROI=({x0}:{x1}, {y0}:{y1}) [{roi.shape[1]}x{roi.shape[0]}]:")
    for ch_name in ("L", "a", "b"):
        st = stats[ch_name]
        lo, hi = suggested[ch_name]
        print(
            f"  {ch_name}: min={st['min']:3d} p2={st['p2']:3d} p98={st['p98']:3d} max={st['max']:3d} "
            f"-> suggested=[{lo}, {hi}]"
        )

    if args.save:
        cfg_path = Path(args.config)
        cfg = load_fruit_lab_config(cfg_path)
        cfg[args.color] = suggested
        save_fruit_lab_config(cfg, cfg_path)
        print(f"[TUNE-LAB] Đã lưu ngưỡng '{args.color}' vào {cfg_path}")

    return 0


def build_parser() -> argparse.ArgumentParser:
    default_out = Path("/tmp") if sys.platform.startswith("linux") else Path("vision_rpi/sheets")
    parser = argparse.ArgumentParser(description="CLI thực địa AprilTag 35x35mm (Robot Harvester)")
    sub = parser.add_subparsers(dest="command", required=True)

    def _add_input_args(p: argparse.ArgumentParser) -> None:
        p.add_argument("--image", type=Path, default=None, help="Ảnh đầu vào (bỏ qua camera)")
        p.add_argument("--source", default="auto", help="auto | camera index (0) | /dev/videoX")
        p.add_argument("--width", type=int, default=STILL_RESOLUTION[0], help="Chiều rộng chụp tĩnh")
        p.add_argument("--height", type=int, default=STILL_RESOLUTION[1], help="Chiều cao chụp tĩnh")
        p.add_argument("--rotation", default=CAM_PORTRAIT_ROTATION, choices=VALID_ROTATIONS, help="Xoay Portrait")

    p_scan = sub.add_parser("scan", help="Quét AprilTag & xuất tọa độ 3D + góc IK")
    _add_input_args(p_scan)
    p_scan.add_argument("--dict", default=APRILTAG_DICT_NAME, help="Họ mã AprilTag")
    p_scan.add_argument("--still-frames", type=int, default=STILL_STABILIZE_FRAMES, help="Số frame lọc trung vị")
    p_scan.add_argument("--json", action="store_true", help="Xuất JSON")
    p_scan.add_argument("--save-annotated", type=Path, default=None, help="Lưu ảnh vẽ khung (DEV)")
    p_scan.set_defaults(func=_cmd_scan)

    p_fuse = sub.add_parser("fuse-scan", help="Quét hợp nhất AprilTag + CIE Lab đa khung hình 1280x720")
    _add_input_args(p_fuse)
    p_fuse.add_argument("--dict", default=APRILTAG_DICT_NAME, help="Họ mã AprilTag")
    p_fuse.add_argument("--still-frames", type=int, default=STILL_STABILIZE_FRAMES, help="Số frame lọc trung vị")
    p_fuse.add_argument("--no-fruit-fallback", action="store_true", help="Tắt mục tiêu fruit_only khi không có tag")
    p_fuse.add_argument("--json", action="store_true", help="Xuất JSON targets + frame_quality")
    p_fuse.add_argument("--save-annotated", type=Path, default=None, help="Lưu ảnh overlay hợp nhất (DEV)")
    p_fuse.set_defaults(func=_cmd_fuse_scan)

    p_tune = sub.add_parser("tune-lab", help="Lấy mẫu CIE Lab (p2..p98) từ ROI tâm ảnh để hiệu chỉnh màu trái")
    _add_input_args(p_tune)
    p_tune.add_argument("--color", choices=("red", "yellow"), default="red", help="Loại trái cần lấy mẫu")
    p_tune.add_argument("--roi-size", type=int, default=80, help="Kích thước cạnh ROI tâm ảnh (px)")
    p_tune.add_argument("--pad", type=int, default=10, help="Biên đệm cộng thêm vào p2..p98")
    p_tune.add_argument("--save", action="store_true", help="Lưu ngưỡng mới vào fruit_lab_config.json")
    p_tune.add_argument("--config", type=Path, default=DEFAULT_FRUIT_LAB_CONFIG_PATH, help="Đường dẫn file JSON ngưỡng Lab")
    p_tune.set_defaults(func=_cmd_tune_lab)

    p_probe = sub.add_parser("probe-dict", help="Tự dò họ mã AprilTag trong khung hình")
    _add_input_args(p_probe)
    p_probe.set_defaults(func=_cmd_probe_dict)

    p_verify = sub.add_parser("verify-hand-eye", help="Đối chiếu tọa độ 3D Eye-to-Hand với thước đo")
    _add_input_args(p_verify)
    p_verify.add_argument("--dict", default=APRILTAG_DICT_NAME, help="Họ mã AprilTag")
    p_verify.add_argument("--tag-id", type=int, default=None, help="Lọc theo ID tag cụ thể")
    p_verify.add_argument("--still-frames", type=int, default=STILL_STABILIZE_FRAMES, help="Số frame lọc trung vị")
    p_verify.add_argument("--expected-robot", nargs=3, type=float, required=True, metavar=("X", "Y", "Z"), help="Tọa độ thước đo (mm)")
    p_verify.set_defaults(func=_cmd_verify_hand_eye)

    p_sheet = sub.add_parser("generate-sheet", help="Tạo ảnh A4 300DPI in AprilTag 35x35mm & bàn cờ")
    p_sheet.add_argument("--out-dir", type=Path, default=default_out, help="Thư mục lưu ảnh PNG")
    p_sheet.add_argument("--dict", default=APRILTAG_DICT_NAME, help="Họ mã AprilTag")
    p_sheet.add_argument("--ids", default="0,1,2,3,4,5", help="Danh sách ID cách nhau dấu phẩy")
    p_sheet.add_argument("--tag-size-mm", type=float, default=APRILTAG_SIZE_MM, help="Kích thước cạnh tag (mm)")
    p_sheet.add_argument("--dpi", type=int, default=300, help="Độ phân giải in (mặc định 300 DPI)")
    p_sheet.add_argument("--chessboard", action="store_true", help="Tạo thêm tờ bàn cờ hiệu chuẩn")
    p_sheet.add_argument("--cols", type=int, default=9, help="Số góc trong ngang bàn cờ")
    p_sheet.add_argument("--rows", type=int, default=6, help="Số góc trong dọc bàn cờ")
    p_sheet.add_argument("--square-mm", type=float, default=25.0, help="Kích thước ô bàn cờ (mm)")
    p_sheet.set_defaults(func=_cmd_generate_sheet)

    return parser


def main(argv: Optional[list[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
