#!/usr/bin/env python3
"""Làm sạch & xoay chuẩn dataset chụp từ Logitech C930c (`dataset_raw/` -> `dataset_clean/`).

Nguyên tắc an toàn:
- KHÔNG chỉnh sửa hay xóa bất kỳ file nào trong `dataset_raw/`.
- Tái tạo sạch thư mục `dataset_clean/` mỗi lần chạy.
- Mọi quyết định xoay/loại đều được ghi đầy đủ vào `manifest_clean.csv`,
  `rejected_log.csv` và `cleanup_report.md`.
"""

from __future__ import annotations

import csv
import shutil
import sys
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
RAW_DIR = REPO_ROOT / "dataset_raw"
CLEAN_DIR = REPO_ROOT / "dataset_clean"
MANIFEST_RAW = RAW_DIR / "manifest.csv"

# Mốc thời gian (ms) tách hướng trong A1_tree_fruits (đã kiểm chứng trực quan ngày 27/12/2026)
A1_WRONG_90_MAX_TS = 1798360561631        # idx 0..14  (15 ảnh nghiêng ngang 90°)
A1_ROT180_MIN_TS = 1798360565615          # idx 15..393 (đoạn lộn ngược 180°)
A1_ROT180_MAX_TS = 1798361099309
A1_UPRIGHT_IN_S01_MIN_TS = 1798360603906  # 10 ảnh vốn đã đứng thẳng trong A1_s01
A1_UPRIGHT_IN_S01_MAX_TS = 1798360619858
A1_FLIP_TRANSITION_MIN_TS = 1798361101709  # idx 394..397 (4 ảnh chuyển tiếp lúc tay xoay camera)
A1_FLIP_TRANSITION_MAX_TS = 1798361104893
# idx 398..819 (>= 1798361105693): đúng chiều 0°

SESSION_GAP_MS = 10_000
VERIFY_STOPS = ("stop0_minus150mm", "stop1_0mm", "stop2_plus150mm")
FRUIT_CLASSES = ("fruit",)

CLEAN_COLUMNS = [
    "file",
    "source_file",
    "category",
    "timestamp_ms",
    "session_id",
    "split",
    "width",
    "height",
    "rotation_applied",
    "focus",
    "lap_half",
    "p95_lap",
    "aniso_ratio",
    "overexposed_pct",
    "mean_luma",
    "note",
]

REJECT_COLUMNS = [
    "source_file",
    "category",
    "timestamp_ms",
    "reason",
    "lap_half",
    "p95_lap",
    "aniso_ratio",
    "overexposed_pct",
    "mean_luma",
    "note",
]


def compute_metrics(img_bgr: np.ndarray) -> dict[str, float]:
    """Tính chỉ số độ nét, motion-blur hướng và ánh sáng trên ảnh gốc & bản thu 2×."""
    gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY) if img_bgr.ndim == 3 else img_bgr
    half = cv2.resize(gray, (540, 960), interpolation=cv2.INTER_AREA)

    lap_map = cv2.Laplacian(half, cv2.CV_64F)
    lap_half = float(lap_map.var())
    p95_lap = float(np.percentile(np.abs(lap_map), 95))

    gx = cv2.Sobel(half, cv2.CV_64F, 1, 0, ksize=3)
    gy = cv2.Sobel(half, cv2.CV_64F, 0, 1, ksize=3)
    ex = float(np.mean(gx * gx))
    ey = float(np.mean(gy * gy))
    aniso_ratio = max(ex, ey) / (min(ex, ey) + 1e-6)

    overexposed_pct = float(np.mean(gray > 245)) * 100.0
    mean_luma = float(np.mean(gray))
    return {
        "lap_half": lap_half,
        "p95_lap": p95_lap,
        "aniso_ratio": aniso_ratio,
        "overexposed_pct": overexposed_pct,
        "mean_luma": mean_luma,
    }


def evaluate_quality(
    metrics: dict[str, float],
    *,
    min_lap: float,
    min_p95: float,
    max_aniso: float,
    max_over: float,
    min_luma: float,
    max_luma: float,
    raw_quality_status: str | None = None,
) -> list[str]:
    reasons: list[str] = []
    if raw_quality_status is not None and raw_quality_status != "OK":
        reasons.append(f"raw_status_{raw_quality_status.lower()}")
    if metrics["lap_half"] < min_lap:
        reasons.append("blur_low_lap")
    if metrics["p95_lap"] < min_p95:
        reasons.append("blur_low_p95")
    if metrics["aniso_ratio"] > max_aniso:
        reasons.append("motion_blur_aniso")
    if metrics["overexposed_pct"] > max_over:
        reasons.append("glare_overexposed")
    if not (min_luma <= metrics["mean_luma"] <= max_luma):
        reasons.append("luma_out_of_range")
    return reasons


def assign_sessions(rows: list[dict[str, str]]) -> dict[str, str]:
    """Gắn `session_id` theo khoảng dừng > 10s trong mỗi nhóm, tính trước khi lọc."""
    by_cat: dict[str, list[dict[str, str]]] = defaultdict(list)
    for r in rows:
        by_cat[r["category"]].append(r)

    mapping: dict[str, str] = {}
    for cat, items in by_cat.items():
        items_sorted = sorted(items, key=lambda x: int(x["timestamp_ms"]))
        prefix = cat.split("_", 1)[0]
        sess_idx = 1
        prev_ts: int | None = None
        for r in items_sorted:
            ts = int(r["timestamp_ms"])
            if prev_ts is not None and (ts - prev_ts) > SESSION_GAP_MS:
                sess_idx += 1
            mapping[r["file"]] = f"{prefix}_s{sess_idx:02d}"
            prev_ts = ts
    return mapping


def _fmt_metrics(m: dict[str, float]) -> dict[str, str]:
    return {
        "lap_half": f"{m['lap_half']:.1f}",
        "p95_lap": f"{m['p95_lap']:.1f}",
        "aniso_ratio": f"{m['aniso_ratio']:.2f}",
        "overexposed_pct": f"{m['overexposed_pct']:.2f}",
        "mean_luma": f"{m['mean_luma']:.1f}",
    }


def _save_clean_image(src: Path, dst: Path, rotate_180: bool, img_bgr: np.ndarray | None = None) -> tuple[int, int]:
    dst.parent.mkdir(parents=True, exist_ok=True)
    if rotate_180:
        if img_bgr is None:
            img_bgr = cv2.imread(str(src))
        rotated = cv2.rotate(img_bgr, cv2.ROTATE_180)
        ok = cv2.imwrite(str(dst), rotated, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
        if not ok:
            raise RuntimeError(f"Không ghi được ảnh đã xoay: {dst}")
        h, w = rotated.shape[:2]
        return w, h
    shutil.copy2(src, dst)
    if img_bgr is None:
        img_bgr = cv2.imread(str(src))
    h, w = img_bgr.shape[:2]
    return w, h


def _parse_stop_name(rel_file: str) -> str:
    fname = Path(rel_file).name
    for stop in VERIFY_STOPS:
        if fname.startswith(stop):
            return stop
    return "unknown_stop"


def write_dataset_yaml(clean_dir: Path) -> Path:
    yaml_path = clean_dir / "dataset_yolo.yaml"
    names_lines = "\n".join(f"  {idx}: {cls}" for idx, cls in enumerate(FRUIT_CLASSES))
    content = (
        f"path: {clean_dir.resolve().as_posix()}\n"
        "train: images/train\n"
        "val: images/val\n\n"
        "names:\n"
        f"{names_lines}\n"
    )
    yaml_path.write_text(content, encoding="utf-8")
    return yaml_path


def build_yolo_train_val_split(clean_dir: Path, clean_rows: list[dict[str, str]]) -> dict[str, dict[str, int]]:
    """Chia sẵn `images/{train,val}` và tạo file `.txt` rỗng cho `A3_hard_negatives` theo phiên chụp."""
    for sub in ("images/train", "images/val", "labels/train", "labels/val"):
        (clean_dir / sub).mkdir(parents=True, exist_ok=True)

    # Xác định ranh giới chia sạch trong A3_s02 (gap >= 4.0s gần mốc 50%, không cắt ngang burst)
    a3_s02 = sorted(
        [r for r in clean_rows if r["category"] == "A3_hard_negatives" and r["session_id"] == "A3_s02"],
        key=lambda x: int(x["timestamp_ms"]),
    )
    a3_s02_split_ts: int | None = None
    if len(a3_s02) >= 2:
        mid = len(a3_s02) // 2
        candidates: list[tuple[int, int, int]] = []
        for i in range(1, len(a3_s02)):
            dt_ms = int(a3_s02[i]["timestamp_ms"]) - int(a3_s02[i - 1]["timestamp_ms"])
            if dt_ms >= 4000:
                candidates.append((abs(i - mid), -dt_ms, int(a3_s02[i]["timestamp_ms"])))
        if candidates:
            candidates.sort()
            a3_s02_split_ts = candidates[0][2]

    summary: dict[str, dict[str, int]] = {
        "train": {"A1_tree_fruits": 0, "A3_hard_negatives": 0, "empty_labels": 0},
        "val": {"A1_tree_fruits": 0, "A3_hard_negatives": 0, "empty_labels": 0},
    }

    for r in clean_rows:
        cat = r["category"]
        if cat == "B_verify_3d_gt":
            r["split"] = "verify_3d_only"
            continue

        if cat == "A1_tree_fruits":
            split = "val" if r["session_id"] == "A1_s01" else "train"
        elif cat == "A3_hard_negatives":
            ts = int(r["timestamp_ms"])
            if r["session_id"] == "A3_s02" and a3_s02_split_ts is not None and ts >= a3_s02_split_ts:
                split = "val"
            else:
                split = "train"
        else:
            r["split"] = "unused"
            continue

        r["split"] = split
        src = clean_dir / r["file"]
        dst_img = clean_dir / "images" / split / src.name
        shutil.copy2(src, dst_img)
        summary[split][cat] += 1

        if cat == "A3_hard_negatives":
            lbl_path = clean_dir / "labels" / split / f"{src.stem}.txt"
            lbl_path.write_bytes(b"")
            summary[split]["empty_labels"] += 1

    return summary


def write_cleanup_report(
    report_path: Path,
    raw_counts: Counter[str],
    clean_rows: list[dict[str, str]],
    rejected_rows: list[dict[str, str]],
    b_set_summary: list[dict[str, object]],
    split_summary: dict[str, dict[str, int]],
) -> None:
    clean_counts = Counter(r["category"] for r in clean_rows)
    reject_counts = Counter(r["category"] for r in rejected_rows)
    rot_counts = Counter((r["category"], r["rotation_applied"]) for r in clean_rows)

    sess_counts: dict[str, Counter[str]] = defaultdict(Counter)
    for r in clean_rows:
        sess_counts[r["category"]][r["session_id"]] += 1

    reason_counts_by_cat: dict[str, Counter[str]] = defaultdict(Counter)
    for r in rejected_rows:
        for part in r["reason"].split(";"):
            reason_counts_by_cat[r["category"]][part] += 1

    lines: list[str] = [
        "# Báo cáo Làm sạch & Xoay chuẩn Dataset (`dataset_raw/` → `dataset_clean/`)",
        "",
        "> **Lưu ý:** Dữ liệu gốc trong `dataset_raw/` được giữ nguyên 100%, không chỉnh sửa hoặc xóa.",
        "",
        "## 1. Tổng hợp trước / sau lọc",
        "",
        "| Nhóm | Ảnh gốc (`dataset_raw`) | Giữ lại (`dataset_clean`) | Bị loại | Tỷ lệ giữ | Xoay `180°` | Giữ `0°` |",
        "|---|---:|---:|---:|---:|---:|---:|",
    ]
    total_raw = sum(raw_counts.values())
    total_clean = len(clean_rows)
    total_rej = len(rejected_rows)
    for cat in ("A1_tree_fruits", "A2_aruco_magnet_light", "A3_hard_negatives", "B_verify_3d_gt"):
        rc = raw_counts.get(cat, 0)
        cc = clean_counts.get(cat, 0)
        xc = reject_counts.get(cat, 0)
        pct = f"{100.0 * cc / rc:.1f}%" if rc else "—"
        r180 = rot_counts.get((cat, "180"), 0)
        r0 = rot_counts.get((cat, "0"), 0)
        lines.append(f"| `{cat}` | {rc} | **{cc}** | {xc} | {pct} | {r180} | {r0} |")
    lines.append(
        f"| **Tổng cộng** | **{total_raw}** | **{total_clean}** | **{total_rej}** | "
        f"**{100.0 * total_clean / total_raw:.1f}%** | "
        f"{sum(v for (_, rot), v in rot_counts.items() if rot == '180')} | "
        f"{sum(v for (_, rot), v in rot_counts.items() if rot == '0')} |"
    )

    lines += [
        "",
        "## 2. Phân bố ảnh sạch theo phiên chụp (`session_id`)",
        "",
        "Dùng `session_id` trong `manifest_clean.csv` để chia Train/Val (80/20) theo phiên chụp nhằm tránh *data leakage* giữa các khung Auto-Burst liền kề.",
        "",
    ]
    for cat in ("A1_tree_fruits", "A3_hard_negatives", "B_verify_3d_gt"):
        if sess_counts.get(cat):
            parts = [f"`{sid}`: **{cnt}**" for sid, cnt in sorted(sess_counts[cat].items())]
            lines.append(f"- **`{cat}`:** " + " · ".join(parts))

    lines += [
        "",
        "## 3. Thống kê lý do loại ảnh (`rejected_log.csv`)",
        "",
        "> Một ảnh có thể vi phạm nhiều điều kiện cùng lúc nên tổng số lần xuất hiện lý do ≥ số ảnh bị loại.",
        "",
    ]
    for cat in ("A1_tree_fruits", "A3_hard_negatives", "B_verify_3d_gt"):
        if reason_counts_by_cat.get(cat):
            lines.append(f"### `{cat}` ({reject_counts.get(cat, 0)} ảnh bị loại)")
            lines.append("| Lý do | Số lượt |")
            lines.append("|---|---:|")
            for reason, cnt in reason_counts_by_cat[cat].most_common():
                lines.append(f"| `{reason}` | {cnt} |")
            lines.append("")

    lines += [
        "## 4. Chi tiết kiểm duyệt 12 bộ `B_verify_3d_gt`",
        "",
        "| Bộ | Ảnh gốc | Thời gian (s) | stop0 `-150` đạt | stop1 `0` đạt | stop2 `+150` đạt | Trạng thái | Ghi chú |",
        "|---|---:|---:|---:|---:|---:|---|---|",
    ]
    for item in b_set_summary:
        lines.append(
            f"| `{item['set_id']}` | {item['total']} | {item['span_s']:.1f} | "
            f"{item['s0']} | {item['s1']} | {item['s2']} | **{item['status']}** | {item['note']} |"
        )

    lines += [
        "",
        "## 5. Phân chia sẵn YOLO `Train / Val` (`0: fruit`, chống data leakage)",
        "",
        "> Cấu trúc chuẩn Ultralytics tạo sẵn trong `dataset_clean/images/{train,val}` & `dataset_clean/labels/{train,val}` (KHÔNG chứa `B_verify_3d_gt`). Đã tự tạo sẵn file `.txt` rỗng `0 byte` cho 100% ảnh `A3_hard_negatives`.",
        "",
        "| Tập | `A1_tree_fruits` | `A3_hard_negatives` | Tổng ảnh | Label `.txt` rỗng tạo sẵn | Tỷ lệ |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    tr_a1 = split_summary["train"]["A1_tree_fruits"]
    tr_a3 = split_summary["train"]["A3_hard_negatives"]
    tr_lbl = split_summary["train"]["empty_labels"]
    va_a1 = split_summary["val"]["A1_tree_fruits"]
    va_a3 = split_summary["val"]["A3_hard_negatives"]
    va_lbl = split_summary["val"]["empty_labels"]
    tot_yolo = tr_a1 + tr_a3 + va_a1 + va_a3
    lines += [
        f"| `train` | {tr_a1} | {tr_a3} | **{tr_a1 + tr_a3}** | {tr_lbl} | {100.0 * (tr_a1 + tr_a3) / max(1, tot_yolo):.1f}% |",
        f"| `val` | {va_a1} | {va_a3} | **{va_a1 + va_a3}** | {va_lbl} | {100.0 * (va_a1 + va_a3) / max(1, tot_yolo):.1f}% |",
        f"| **Tổng YOLO** | **{tr_a1 + va_a1}** | **{tr_a3 + va_a3}** | **{tot_yolo}** | **{tr_lbl + va_lbl}** | **100.0%** |",
        "",
        "- **Chiến lược chia:** `A1_s01` → `val`, `A1_s02 + A1_s03` → `train`; `A3_s01` + nửa đầu `A3_s02` → `train`, nửa sau `A3_s02` (cắt tại gap `>= 4.0s`) → `val`.",
        "- **Mapping lớp:** **`0: fruit`** (gộp 4 loại trái mẫu: bí ngô, hồng, xoài, ớt chuông vàng). Chùm cherry/berry đỏ trang trí là nhiễu background, KHÔNG gán nhãn.",
        "",
        "## 6. Lưu ý trước bước gán nhãn & Train",
        "- **Kiểm tra `set_01` / `set_02`:** Cả 3 điểm chụp quá nhanh (`1.4s` và `2.8s`) → cần xác nhận lại thực tế có trượt đúng `-150 / 0 / +150 mm` không trước khi dùng đo sai số 3D.",
        "- **Điền `ground_truth.json`:** Toàn bộ bộ `B_verify_3d_gt` được giữ lại vẫn đang chứa tọa độ mẫu `[0.0, 0.0, 0.0]` — bắt buộc điền tọa độ đo thước tay (`mm`) trước khi chạy script kiểm chứng 3D.",
        "- **Còn thiếu Đợt 2 & Cam 2:** `A2_aruco_magnet_light/` hiện trống (chờ in & gắn thẻ `ArUco 15×15 mm` thật + chụp đa ánh sáng) và chưa gộp `C_cam2_ov5647/` từ RPi 4B.",
        "- **Tuyệt đối không đưa `B_verify_3d_gt/` vào tập Train/Val của YOLO.**",
    ]
    report_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> int:
    if not MANIFEST_RAW.exists():
        print(f"[ERROR] Không tìm thấy {MANIFEST_RAW}", file=sys.stderr)
        return 1

    with MANIFEST_RAW.open("r", encoding="utf-8-sig", newline="") as f:
        raw_rows = list(csv.DictReader(f))

    raw_counts = Counter(r["category"] for r in raw_rows)
    session_map = assign_sessions(raw_rows)

    # Dọn sạch file cũ trong dataset_clean/ (bỏ qua desktop.ini & tránh lỗi khóa thư mục Google Drive)
    CLEAN_DIR.mkdir(parents=True, exist_ok=True)
    for existing in list(CLEAN_DIR.rglob("*")):
        if existing.is_file() and existing.name.lower() != "desktop.ini":
            existing.unlink()
    for cat in ("A1_tree_fruits", "A2_aruco_magnet_light", "A3_hard_negatives", "B_verify_3d_gt"):
        (CLEAN_DIR / cat).mkdir(parents=True, exist_ok=True)

    clean_rows: list[dict[str, str]] = []
    rejected_rows: list[dict[str, str]] = []

    # Xử lý A1_tree_fruits và A3_hard_negatives
    a1_a3_rows = sorted(
        [r for r in raw_rows if r["category"] in ("A1_tree_fruits", "A3_hard_negatives")],
        key=lambda x: (x["category"], int(x["timestamp_ms"])),
    )

    for r in a1_a3_rows:
        cat = r["category"]
        ts = int(r["timestamp_ms"])
        rel = r["file"].replace("\\", "/")
        src = RAW_DIR / rel
        if not src.exists():
            raise FileNotFoundError(f"Thiếu file ảnh gốc: {src}")

        img = cv2.imread(str(src))
        if img is None:
            rejected_rows.append(
                {
                    "source_file": rel,
                    "category": cat,
                    "timestamp_ms": str(ts),
                    "reason": "unreadable_image",
                    "lap_half": "",
                    "p95_lap": "",
                    "aniso_ratio": "",
                    "overexposed_pct": "",
                    "mean_luma": "",
                    "note": r.get("note", ""),
                }
            )
            continue

        metrics = compute_metrics(img)
        fm = _fmt_metrics(metrics)

        if cat == "A1_tree_fruits":
            if ts <= A1_WRONG_90_MAX_TS:
                rejected_rows.append(
                    {
                        "source_file": rel,
                        "category": cat,
                        "timestamp_ms": str(ts),
                        "reason": "wrong_orientation_90deg",
                        **fm,
                        "note": r.get("note", ""),
                    }
                )
                continue
            if A1_FLIP_TRANSITION_MIN_TS <= ts <= A1_FLIP_TRANSITION_MAX_TS:
                rejected_rows.append(
                    {
                        "source_file": rel,
                        "category": cat,
                        "timestamp_ms": str(ts),
                        "reason": "transition_flip_hand",
                        **fm,
                        "note": r.get("note", ""),
                    }
                )
                continue

            rotate_180 = (
                A1_ROT180_MIN_TS <= ts <= A1_ROT180_MAX_TS
                and not (A1_UPRIGHT_IN_S01_MIN_TS <= ts <= A1_UPRIGHT_IN_S01_MAX_TS)
            )
            reasons = evaluate_quality(
                metrics,
                min_lap=200.0,
                min_p95=28.0,
                max_aniso=2.15,
                max_over=18.0,
                min_luma=50.0,
                max_luma=180.0,
            )
        else:
            rotate_180 = False
            reasons = evaluate_quality(
                metrics,
                min_lap=140.0,
                min_p95=22.0,
                max_aniso=2.15,
                max_over=18.0,
                min_luma=50.0,
                max_luma=180.0,
            )

        if reasons:
            rejected_rows.append(
                {
                    "source_file": rel,
                    "category": cat,
                    "timestamp_ms": str(ts),
                    "reason": ";".join(reasons),
                    **fm,
                    "note": r.get("note", ""),
                }
            )
            continue

        dst = CLEAN_DIR / rel
        w, h = _save_clean_image(src, dst, rotate_180=rotate_180, img_bgr=img)
        clean_rows.append(
            {
                "file": rel,
                "source_file": rel,
                "category": cat,
                "timestamp_ms": str(ts),
                "session_id": session_map[r["file"]],
                "width": str(w),
                "height": str(h),
                "rotation_applied": "180" if rotate_180 else "0",
                "focus": r.get("focus", "30"),
                **fm,
                "note": r.get("note", ""),
            }
        )

    # Xử lý B_verify_3d_gt theo từng bộ set_XX
    b_rows = [r for r in raw_rows if r["category"] == "B_verify_3d_gt"]
    b_by_set: dict[str, list[dict[str, str]]] = defaultdict(list)
    for r in b_rows:
        rel = r["file"].replace("\\", "/")
        set_id = Path(rel).parts[1]
        b_by_set[set_id].append(r)

    b_set_summary: list[dict[str, object]] = []
    for set_id in sorted(b_by_set.keys()):
        items = sorted(b_by_set[set_id], key=lambda x: int(x["timestamp_ms"]))
        span_s = (int(items[-1]["timestamp_ms"]) - int(items[0]["timestamp_ms"])) / 1000.0
        stops_present = {_parse_stop_name(r["file"]) for r in items}
        missing_stops = [s for s in VERIFY_STOPS if s not in stops_present]

        evaluated: list[tuple[dict[str, str], str, dict[str, float], list[str], np.ndarray | None]] = []
        passing_by_stop: dict[str, list[dict[str, str]]] = {s: [] for s in VERIFY_STOPS}

        for r in items:
            rel = r["file"].replace("\\", "/")
            src = RAW_DIR / rel
            img = cv2.imread(str(src))
            stop = _parse_stop_name(rel)
            if img is None:
                evaluated.append((r, stop, {"lap_half": 0.0, "p95_lap": 0.0, "aniso_ratio": 0.0, "overexposed_pct": 0.0, "mean_luma": 0.0}, ["unreadable_image"], None))
                continue
            metrics = compute_metrics(img)
            reasons = evaluate_quality(
                metrics,
                min_lap=200.0,
                min_p95=24.0,
                max_aniso=2.20,
                max_over=18.0,
                min_luma=55.0,
                max_luma=180.0,
                raw_quality_status=r.get("quality_status", "OK"),
            )
            evaluated.append((r, stop, metrics, reasons, img))
            if not reasons and stop in passing_by_stop:
                passing_by_stop[stop].append(r)

        failed_stops = [s for s in VERIFY_STOPS if len(passing_by_stop[s]) == 0]
        if missing_stops:
            set_status = "LOẠI"
            set_reason = "incomplete_stops"
            set_note = f"Thiếu stop: {', '.join(missing_stops)}"
            keep_set = False
        elif failed_stops:
            set_status = "LOẠI"
            set_reason = f"stop_failed_quality:{','.join(failed_stops)}"
            set_note = f"Không có ảnh đạt ở: {', '.join(failed_stops)}"
            keep_set = False
        else:
            set_status = "GIỮ"
            set_reason = ""
            notes = []
            if span_s < 3.5:
                notes.append(f"Cảnh báo chụp nhanh ({span_s:.1f}s) — kiểm tra lại bước trượt 150 mm")
            if set_id == "set_05":
                notes.append("Kiểm tra trực quan stop2_plus150mm (có thể nhòe/lệch khung)")
            notes.append("Chưa điền ground_truth.json")
            set_note = "; ".join(notes)
            keep_set = True

        if keep_set:
            # Copy ground_truth.json
            gt_src = RAW_DIR / "B_verify_3d_gt" / set_id / "ground_truth.json"
            gt_dst = CLEAN_DIR / "B_verify_3d_gt" / set_id / "ground_truth.json"
            if gt_src.exists():
                gt_dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(gt_src, gt_dst)

        for r, stop, metrics, reasons, img in evaluated:
            rel = r["file"].replace("\\", "/")
            fm = _fmt_metrics(metrics)
            if keep_set and not reasons and img is not None:
                dst = CLEAN_DIR / rel
                w, h = _save_clean_image(RAW_DIR / rel, dst, rotate_180=False, img_bgr=img)
                clean_rows.append(
                    {
                        "file": rel,
                        "source_file": rel,
                        "category": "B_verify_3d_gt",
                        "timestamp_ms": str(int(r["timestamp_ms"])),
                        "session_id": f"B_{set_id}",
                        "width": str(w),
                        "height": str(h),
                        "rotation_applied": "0",
                        "focus": r.get("focus", "30"),
                        **fm,
                        "note": r.get("note", ""),
                    }
                )
            else:
                if reasons:
                    final_reason = ";".join(reasons) if keep_set else ";".join([set_reason, *reasons])
                else:
                    final_reason = set_reason
                rejected_rows.append(
                    {
                        "source_file": rel,
                        "category": "B_verify_3d_gt",
                        "timestamp_ms": str(int(r["timestamp_ms"])),
                        "reason": final_reason,
                        **fm,
                        "note": r.get("note", ""),
                    }
                )

        b_set_summary.append(
            {
                "set_id": set_id,
                "total": len(items),
                "span_s": span_s,
                "s0": len(passing_by_stop[VERIFY_STOPS[0]]),
                "s1": len(passing_by_stop[VERIFY_STOPS[1]]),
                "s2": len(passing_by_stop[VERIFY_STOPS[2]]),
                "status": set_status,
                "note": set_note,
            }
        )

    # Chia sẵn YOLO images/{train,val} + labels/{train,val} (file .txt rỗng cho A3)
    split_summary = build_yolo_train_val_split(CLEAN_DIR, clean_rows)

    # Ghi manifest_clean.csv
    manifest_clean_path = CLEAN_DIR / "manifest_clean.csv"
    with manifest_clean_path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=CLEAN_COLUMNS)
        writer.writeheader()
        writer.writerows(clean_rows)

    # Ghi rejected_log.csv
    rejected_log_path = CLEAN_DIR / "rejected_log.csv"
    with rejected_log_path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=REJECT_COLUMNS)
        writer.writeheader()
        writer.writerows(rejected_rows)

    # Ghi dataset_yolo.yaml & cleanup_report.md
    write_dataset_yaml(CLEAN_DIR)
    report_path = CLEAN_DIR / "cleanup_report.md"
    write_cleanup_report(report_path, raw_counts, clean_rows, rejected_rows, b_set_summary, split_summary)

    # In tóm tắt
    clean_counts = Counter(r["category"] for r in clean_rows)
    rot180_cnt = sum(1 for r in clean_rows if r["rotation_applied"] == "180")
    print(f"[CLEAN] Raw={len(raw_rows)} | Clean={len(clean_rows)} | Rejected={len(rejected_rows)} | Rotated180={rot180_cnt}")
    for cat in ("A1_tree_fruits", "A3_hard_negatives", "B_verify_3d_gt"):
        print(f"  - {cat:20s}: {clean_counts.get(cat, 0):4d} / {raw_counts.get(cat, 0):4d} kept")
    for sp in ("train", "val"):
        s = split_summary[sp]
        print(f"  - YOLO {sp:5s}        : A1={s['A1_tree_fruits']:3d}, A3={s['A3_hard_negatives']:3d}, empty_txt={s['empty_labels']:3d}")
    kept_sets = [x["set_id"] for x in b_set_summary if x["status"] == "GIỮ"]
    drop_sets = [x["set_id"] for x in b_set_summary if x["status"] == "LOẠI"]
    print(f"  - B sets kept ({len(kept_sets)}): {kept_sets}")
    print(f"  - B sets dropped ({len(drop_sets)}): {drop_sets}")
    print(f"[CLEAN] Report: {report_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
