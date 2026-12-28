#!/usr/bin/env python3
"""Công cụ thu thập Dataset trực quan cho Logitech C930c (`vision_rpi/collect_dataset.py`).

Chạy trực tiếp trên Laptop Windows (mặc định `--index 1`, `1920×1080 MJPG`, `focus=30`, `--rotate 90_cw`):
    python vision_rpi/collect_dataset.py --index 1 --rotate 90_cw --out dataset_raw

Phím tắt trong cửa sổ preview:
    1       -> Nhóm A1_tree_fruits       (150–300 ảnh trái trên cây 1 lớp 0: fruit gộp 4 loại trái mẫu)
    2       -> Nhóm A2_aruco_magnet_light (60–120 ảnh trái kèm ArUco 15×15 mm + khớp nam châm + đa ánh sáng)
    3       -> Nhóm A3_hard_negatives     (50–100 ảnh label rỗng: berry đỏ, tuyết, nam châm/ArUco lẻ, nền sân)
    4       -> Nhóm B_verify_3d_gt        (5–8 bộ × 3 điểm -150/0/+150 mm × 2 burst + JSON đo thước tay)
    SPACE   -> Chụp tay 1 ảnh (hoặc 1 cặp burst ở nhóm 4)
    A       -> Bật/tắt Auto-Burst mỗi 0.7s (tự bỏ qua ảnh BLUR/DARK/GLARE)
    R       -> Đổi góc xoay (90_cw -> 90_ccw -> none -> 180)
    N       -> Bắt đầu bộ kiểm chứng 3D mới (tăng set_id khi ở nhóm 4)
    Q / ESC -> Thoát và cập nhật manifest.csv + dataset_yolo.yaml
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
import time
from pathlib import Path

import cv2

VISION_DIR = Path(__file__).resolve().parent
REPO_ROOT = VISION_DIR.parent
DEFAULT_DATASET_DIR = REPO_ROOT / "dataset_raw"
if str(VISION_DIR) not in sys.path:
    sys.path.insert(0, str(VISION_DIR))

from fruit_detector import analyze_frame_quality
from vision_config import (
    CAM_DEFAULT_PORTRAIT_ROTATION,
    FIXED_FOCUS_VALUE,
    FRUIT_SAMPLE_CLASSES,
    STILL_RESOLUTION,
    VALID_ROTATIONS,
    rotate_frame,
)

CATEGORIES: dict[str, str] = {
    "1": "A1_tree_fruits",
    "2": "A2_aruco_magnet_light",
    "3": "A3_hard_negatives",
    "4": "B_verify_3d_gt",
}

VERIFY_STOP_LABELS: tuple[str, ...] = ("stop0_minus150mm", "stop1_0mm", "stop2_plus150mm")


def write_dataset_yaml(out_dir: Path) -> Path:
    """Sinh file `dataset_yolo.yaml` chuẩn Ultralytics cho 1 lớp `0: fruit` (gộp 4 loại trái mẫu 30–40 mm)."""
    yaml_path = out_dir / "dataset_yolo.yaml"
    names_lines = "\n".join(f"  {idx}: {cls}" for idx, cls in enumerate(FRUIT_SAMPLE_CLASSES))
    content = (
        f"path: {out_dir.resolve().as_posix()}\n"
        "train: images/train\n"
        "val: images/val\n\n"
        "names:\n"
        f"{names_lines}\n"
    )
    yaml_path.write_text(content, encoding="utf-8")
    return yaml_path


def _ensure_manifest(manifest_path: Path) -> None:
    if not manifest_path.exists():
        with manifest_path.open("w", encoding="utf-8", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    "file",
                    "category",
                    "timestamp_ms",
                    "width",
                    "height",
                    "rotation",
                    "focus",
                    "quality_status",
                    "laplacian_var",
                    "mean_luma",
                    "note",
                ]
            )


def _append_manifest(manifest_path: Path, row: list[object]) -> None:
    with manifest_path.open("a", encoding="utf-8", newline="") as f:
        csv.writer(f).writerow(row)


def _count_images_per_category(out_dir: Path) -> dict[str, int]:
    counts: dict[str, int] = {}
    for cat in CATEGORIES.values():
        cdir = out_dir / cat
        counts[cat] = sum(1 for p in cdir.rglob("*.jpg")) if cdir.exists() else 0
    return counts


def open_collector_camera(index: int, width: int, height: int, focus: int) -> cv2.VideoCapture:
    backend = cv2.CAP_DSHOW if sys.platform.startswith("win") else cv2.CAP_V4L2
    cap = cv2.VideoCapture(index, backend)
    if not cap.isOpened():
        cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        raise RuntimeError(f"Không mở được camera index={index}.")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(width))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(height))
    cap.set(cv2.CAP_PROP_FPS, 30.0)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1.0)
    if focus >= 0:
        cap.set(cv2.CAP_PROP_AUTOFOCUS, 0.0)
        cap.set(cv2.CAP_PROP_FOCUS, float(focus))
    return cap


def _save_verify_template(set_dir: Path, set_id: int, rotation: str, focus: int) -> None:
    tmpl_path = set_dir / "ground_truth.json"
    if tmpl_path.exists():
        return
    data = {
        "set_id": f"set_{set_id:02d}",
        "rotation": rotation,
        "focus": focus,
        "stereo_step_mm": 150.0,
        "note": "Dien toa do do thuoc tay (mm) theo he Robot Base truoc khi chay kiem chung 3D.",
        "fruits": [
            {
                "label": "fruit",
                "marker_id": None,
                "gt_robot_xyz_mm": [0.0, 0.0, 0.0],
                "measured_height_zone": "low_350 | mid_650 | high_1050",
            }
        ],
    }
    tmpl_path.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Thu thập Dataset Logitech C930c (1920x1080 MJPG)")
    parser.add_argument("--index", type=int, default=1, help="Index camera USB (Windows: 1 cho Logitech C930c)")
    parser.add_argument("--width", type=int, default=STILL_RESOLUTION[0])
    parser.add_argument("--height", type=int, default=STILL_RESOLUTION[1])
    parser.add_argument("--focus", type=int, default=FIXED_FOCUS_VALUE, help="Khóa focus (-1 = bỏ qua)")
    parser.add_argument("--rotate", choices=VALID_ROTATIONS, default=CAM_DEFAULT_PORTRAIT_ROTATION)
    parser.add_argument(
        "--out",
        type=str,
        default=str(DEFAULT_DATASET_DIR),
        help="Thư mục lưu dataset (mặc định: <repo>/dataset_raw)",
    )
    parser.add_argument("--burst-interval", type=float, default=0.7, help="Chu kỳ Auto-Burst (giây)")
    args = parser.parse_args(argv)

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    for cat in CATEGORIES.values():
        (out_dir / cat).mkdir(parents=True, exist_ok=True)
    manifest_path = out_dir / "manifest.csv"
    _ensure_manifest(manifest_path)
    yaml_path = write_dataset_yaml(out_dir)

    cap = open_collector_camera(args.index, args.width, args.height, args.focus)
    rotation = args.rotate
    active_key = "1"
    auto_burst = False
    last_auto_t = 0.0
    verify_set_id = 1
    verify_stop_idx = 0
    counts = _count_images_per_category(out_dir)
    last_saved_msg = "San sang. Nhan SPACE de chup, A bat Auto-Burst, Q thoat."

    def _save_single(frame_rot, note: str = "") -> bool:
        nonlocal last_saved_msg, verify_stop_idx
        q = analyze_frame_quality(frame_rot)
        cat = CATEGORIES[active_key]
        ts_ms = int(time.time() * 1000)

        if active_key == "4":
            set_dir = out_dir / cat / f"set_{verify_set_id:02d}"
            set_dir.mkdir(parents=True, exist_ok=True)
            _save_verify_template(set_dir, verify_set_id, rotation, args.focus)
            stop_name = VERIFY_STOP_LABELS[verify_stop_idx % 3]
            img_path = set_dir / f"{stop_name}_{ts_ms}.jpg"
            note = f"set_{verify_set_id:02d}/{stop_name}"
        else:
            img_path = out_dir / cat / f"{cat}_{ts_ms}.jpg"

        ok = cv2.imwrite(str(img_path), frame_rot, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
        if not ok:
            last_saved_msg = "Loi ghi anh!"
            return False
        counts[cat] = counts.get(cat, 0) + 1
        rel = str(img_path.relative_to(out_dir)).replace("\\", "/")
        _append_manifest(
            manifest_path,
            [
                rel,
                cat,
                ts_ms,
                frame_rot.shape[1],
                frame_rot.shape[0],
                rotation,
                args.focus,
                q.status,
                round(q.laplacian_var, 1),
                round(q.mean_luma, 1),
                note,
            ],
        )
        last_saved_msg = f"Saved {rel} [{q.status}]"
        return True

    win_name = "Robot Harvester - Dataset Collector (C930c)"
    print(f"[DATASET] Lưu tại: {out_dir.resolve()} | YAML: {yaml_path.name}", flush=True)
    print(f"[DATASET] Camera index={args.index} {args.width}x{args.height} focus={args.focus} rotate={rotation}", flush=True)

    try:
        while True:
            ok, raw = cap.read()
            if not ok or raw is None:
                continue
            frame_rot = rotate_frame(raw, rotation)
            q = analyze_frame_quality(frame_rot)
            now = time.monotonic()

            if auto_burst and active_key != "4" and (now - last_auto_t) >= float(args.burst_interval):
                last_auto_t = now
                if q.is_usable:
                    _save_single(frame_rot, note="auto_burst")
                else:
                    last_saved_msg = f"Auto skip ({q.status}, sharp={q.laplacian_var:.0f})"

            # Thu nhỏ cửa sổ preview cho vừa màn hình laptop
            h, w = frame_rot.shape[:2]
            scale = min(1.0, 920.0 / float(max(h, w)))
            preview = cv2.resize(frame_rot, (int(w * scale), int(h * scale)), interpolation=cv2.INTER_AREA)

            cat_name = CATEGORIES[active_key]
            q_color = (0, 255, 0) if q.is_usable else (0, 120, 255)
            lines = [
                f"CAT [{active_key}]: {cat_name} | ROT: {rotation} | AUTO: {'ON' if auto_burst else 'OFF'}",
                f"QUAL: {q.status} | Sharp: {q.laplacian_var:.0f} | Luma: {q.mean_luma:.0f} | Res: {w}x{h}",
                f"COUNTS  A1:{counts['A1_tree_fruits']}  A2:{counts['A2_aruco_magnet_light']}  A3:{counts['A3_hard_negatives']}  B:{counts['B_verify_3d_gt']}",
                f"MSG: {last_saved_msg}",
            ]
            if active_key == "4":
                lines.append(f"3D SET #{verify_set_id:02d} -> NEXT: {VERIFY_STOP_LABELS[verify_stop_idx % 3]} (N=new set)")
            for i, text in enumerate(lines):
                y = 26 + i * 24
                cv2.putText(preview, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (0, 0, 0), 3, cv2.LINE_AA)
                cv2.putText(preview, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.56, q_color if i == 1 else (240, 240, 240), 1, cv2.LINE_AA)

            cv2.imshow(win_name, preview)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), ord("Q"), 27):
                break
            elif key in (ord("1"), ord("2"), ord("3"), ord("4")):
                active_key = chr(key)
                if active_key == "4":
                    auto_burst = False
                last_saved_msg = f"Switched to {CATEGORIES[active_key]}"
            elif key == ord(" "):
                if active_key == "4":
                    # Chụp 2 khung burst cách 350 ms tại điểm dừng hiện tại rồi chuyển điểm dừng tiếp
                    _save_single(frame_rot, note="burst_1")
                    time.sleep(0.35)
                    ok2, raw2 = cap.read()
                    if ok2 and raw2 is not None:
                        _save_single(rotate_frame(raw2, rotation), note="burst_2")
                    verify_stop_idx += 1
                    if verify_stop_idx >= 3:
                        verify_stop_idx = 0
                        verify_set_id += 1
                else:
                    _save_single(frame_rot, note="manual")
            elif key in (ord("a"), ord("A")):
                if active_key != "4":
                    auto_burst = not auto_burst
                    last_auto_t = 0.0
            elif key in (ord("r"), ord("R")):
                idx = VALID_ROTATIONS.index(rotation)
                rotation = VALID_ROTATIONS[(idx + 1) % len(VALID_ROTATIONS)]
            elif key in (ord("n"), ord("N")) and active_key == "4":
                verify_set_id += 1
                verify_stop_idx = 0
                last_saved_msg = f"Started 3D GT set_{verify_set_id:02d}"
    finally:
        cap.release()
        cv2.destroyAllWindows()

    print(f"[DATASET] Hoàn tất. Thống kê: {counts}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
