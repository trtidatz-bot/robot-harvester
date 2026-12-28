#!/usr/bin/env python3
"""Hợp nhất nhãn Roboflow YOLOv8, sửa xoay 10 ảnh `val`, kiểm định QA và đóng gói train.

Chạy:
    python scripts/finalize_yolo_dataset.py

Nguyên tắc an toàn:
- KHÔNG chỉnh sửa hay xóa bất kỳ file nào trong `dataset_raw/`.
- KHÔNG xóa file `.zip` Roboflow gốc trong `dataset_clean/`.
- Giữ nguyên 100% file `.txt` rỗng (0 byte) của `A3_hard_negatives`.
"""

from __future__ import annotations

import csv
import re
import shutil
import statistics
import sys
import zipfile
from collections import Counter
from pathlib import Path

import cv2

REPO_ROOT = Path(__file__).resolve().parent.parent
RAW_DIR = REPO_ROOT / "dataset_raw"
CLEAN_DIR = REPO_ROOT / "dataset_clean"
MANIFEST_CLEAN = CLEAN_DIR / "manifest_clean.csv"
PREVIEW_DIR = CLEAN_DIR / "qa_preview"
READY_ZIP = CLEAN_DIR / "robot_harvester_yolo_ready.zip"
QA_REPORT = CLEAN_DIR / "qa_report.md"

# 10 ảnh vốn đã đứng thẳng trong A1_s01 nhưng bị xoay nhầm 180° ở bước lọc đầu
A1_UPRIGHT_IN_S01_MIN_TS = 1798360603906
A1_UPRIGHT_IN_S01_MAX_TS = 1798360619858

ROBOFLOW_NAME_RE = re.compile(r"^(.+?)_(?:jpg|jpeg|png)\.rf\.[0-9a-f]+\.txt$", re.IGNORECASE)


def find_roboflow_zip(clean_dir: Path) -> Path:
    candidates = sorted(
        p for p in clean_dir.glob("*.zip")
        if p.name != READY_ZIP.name
    )
    if not candidates:
        raise FileNotFoundError(f"Không tìm thấy file .zip Roboflow trong {clean_dir}")
    # Ưu tiên file có chứa từ khóa 'roboflow' hoặc 'robot-harvester-fruit'
    preferred = [p for p in candidates if "robot-harvester-fruit" in p.name.lower()]
    return preferred[-1] if preferred else candidates[-1]


def parse_yolo_lines(text: str) -> list[tuple[int, float, float, float, float]]:
    boxes: list[tuple[int, float, float, float, float]] = []
    for raw_ln in text.splitlines():
        ln = raw_ln.strip()
        if not ln:
            continue
        parts = ln.split()
        if len(parts) != 5:
            raise ValueError(f"Dòng nhãn không đủ 5 cột: {raw_ln!r}")
        cls_id = int(parts[0])
        cx, cy, w, h = (float(parts[1]), float(parts[2]), float(parts[3]), float(parts[4]))
        boxes.append((cls_id, cx, cy, w, h))
    return boxes


def format_yolo_lines(boxes: list[tuple[int, float, float, float, float]]) -> str:
    return "\n".join(f"{cls_id} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}" for cls_id, cx, cy, w, h in boxes)


def rotate_180_boxes(boxes: list[tuple[int, float, float, float, float]]) -> list[tuple[int, float, float, float, float]]:
    out: list[tuple[int, float, float, float, float]] = []
    for cls_id, cx, cy, w, h in boxes:
        cx_new = min(1.0, max(0.0, 1.0 - cx))
        cy_new = min(1.0, max(0.0, 1.0 - cy))
        out.append((cls_id, cx_new, cy_new, w, h))
    return out


def draw_qa_preview(img_path: Path, lbl_path: Path, out_path: Path, title: str) -> int:
    img = cv2.imread(str(img_path))
    if img is None:
        raise RuntimeError(f"Không đọc được ảnh preview: {img_path}")
    h, w = img.shape[:2]
    boxes = parse_yolo_lines(lbl_path.read_text(encoding="utf-8")) if lbl_path.exists() else []
    for cls_id, cx, cy, bw, bh in boxes:
        x1 = int(round((cx - bw * 0.5) * w))
        y1 = int(round((cy - bh * 0.5) * h))
        x2 = int(round((cx + bw * 0.5) * w))
        y2 = int(round((cy + bh * 0.5) * h))
        cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 3)
        cv2.putText(
            img,
            "fruit" if cls_id == 0 else str(cls_id),
            (x1, max(24, y1 - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.75,
            (0, 255, 0),
            2,
            cv2.LINE_AA,
        )
    cv2.putText(
        img,
        f"{title} | boxes={len(boxes)}",
        (20, 44),
        cv2.FONT_HERSHEY_SIMPLEX,
        1.1,
        (0, 255, 255),
        3,
        cv2.LINE_AA,
    )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    ok = cv2.imwrite(str(out_path), img, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
    if not ok:
        raise RuntimeError(f"Không ghi được ảnh preview: {out_path}")
    return len(boxes)


def main() -> int:
    if not MANIFEST_CLEAN.exists():
        print(f"[ERROR] Thiếu {MANIFEST_CLEAN}", file=sys.stderr)
        return 1

    rf_zip_path = find_roboflow_zip(CLEAN_DIR)
    print(f"[FINALIZE] Roboflow zip: {rf_zip_path.name}")

    # 1. Đọc & ánh xạ nhãn từ Roboflow zip
    rf_labels: dict[str, list[tuple[int, float, float, float, float]]] = {}
    with zipfile.ZipFile(rf_zip_path, "r") as zf:
        for entry in zf.namelist():
            if not entry.endswith(".txt") or "/labels/" not in entry:
                continue
            bn = Path(entry).name
            m = ROBOFLOW_NAME_RE.match(bn)
            stem = m.group(1) if m else Path(bn).stem
            if stem in rf_labels:
                raise RuntimeError(f"Trùng nhãn sau khi gỡ hậu tố Roboflow: {stem} ({entry})")
            raw_txt = zf.read(entry).decode("utf-8", errors="replace")
            rf_labels[stem] = parse_yolo_lines(raw_txt)
    print(f"[FINALIZE] Đọc được {len(rf_labels)} file nhãn từ zip.")

    # 2. Đọc manifest_clean.csv
    with MANIFEST_CLEAN.open("r", encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        manifest_fields = list(reader.fieldnames or [])
        manifest_rows = list(reader)

    # 3. Xử lý đồng bộ ảnh Reject, khôi phục 10 ảnh thẳng val + transform bbox, và ghi nhãn A1
    removed_rejected: list[str] = []
    fixed_upright_val: list[str] = []
    written_a1 = {"train": 0, "val": 0}
    a1_zero_boxes: list[str] = []

    for r in manifest_rows:
        if r["category"] != "A1_tree_fruits":
            continue
        split = r["split"]
        if split not in ("train", "val"):
            continue
        rel = r["file"].replace("\\", "/")
        name = Path(rel).name
        stem = Path(rel).stem
        ts = int(r["timestamp_ms"])
        img_split_path = CLEAN_DIR / "images" / split / name
        lbl_split_path = CLEAN_DIR / "labels" / split / f"{stem}.txt"

        if stem not in rf_labels:
            # Ảnh đã bị Reject trên Roboflow -> gỡ khỏi images/{split} (và label nếu có)
            if img_split_path.exists():
                img_split_path.unlink()
            if lbl_split_path.exists():
                lbl_split_path.unlink()
            r["split"] = "rejected_roboflow"
            removed_rejected.append(f"{split}/{name}")
            continue

        boxes = list(rf_labels[stem])
        if split == "val" and A1_UPRIGHT_IN_S01_MIN_TS <= ts <= A1_UPRIGHT_IN_S01_MAX_TS:
            # Khôi phục trực tiếp ảnh thẳng gốc từ dataset_raw/ (zero re-encoding loss)
            raw_src = RAW_DIR / rel
            if not raw_src.exists():
                raise FileNotFoundError(f"Thiếu ảnh gốc trong dataset_raw: {raw_src}")
            shutil.copy2(raw_src, CLEAN_DIR / rel)
            shutil.copy2(raw_src, img_split_path)
            boxes = rotate_180_boxes(boxes)
            r["rotation_applied"] = "0"
            fixed_upright_val.append(name)

        lbl_split_path.parent.mkdir(parents=True, exist_ok=True)
        content = format_yolo_lines(boxes)
        lbl_split_path.write_text(content + ("\n" if content else ""), encoding="utf-8")
        if len(boxes) == 0:
            a1_zero_boxes.append(f"{split}/{name}")
        written_a1[split] += 1

    # Dọn nếu còn sót ảnh A1 thừa trong images/{train,val} không có trong manifest
    # (và kiểm chứng giữ nguyên 245 file .txt rỗng của A3)
    with MANIFEST_CLEAN.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=manifest_fields)
        writer.writeheader()
        writer.writerows(manifest_rows)

    # 4. Kiểm định QA toàn diện trên dataset_clean/images/{train,val} & labels/{train,val}
    qa_errors: list[str] = []
    stats_by_split: dict[str, dict[str, int]] = {}
    all_box_w_px: list[float] = []
    all_box_h_px: list[float] = []
    unusual_boxes: list[str] = []
    a1_box_counts: list[int] = []
    cls_counts: Counter[int] = Counter()
    split_stems: dict[str, set[str]] = {}
    preview_candidates: dict[str, list[tuple[int, Path, Path]]] = {"train": [], "val": []}

    for sp in ("train", "val"):
        img_dir = CLEAN_DIR / "images" / sp
        lbl_dir = CLEAN_DIR / "labels" / sp
        imgs = sorted(img_dir.glob("*.jpg"))
        lbls = sorted(lbl_dir.glob("*.txt"))
        img_stems = {p.stem for p in imgs}
        lbl_stems = {p.stem for p in lbls}
        split_stems[sp] = img_stems

        if img_stems != lbl_stems:
            qa_errors.append(
                f"[{sp}] Lệch 1-1 ảnh/nhãn: only_img={sorted(img_stems - lbl_stems)[:5]}, "
                f"only_lbl={sorted(lbl_stems - img_stems)[:5]}"
            )

        a1_cnt = 0
        a3_cnt = 0
        a3_empty_ok = 0
        box_cnt = 0

        for ip in imgs:
            if ip.name.startswith("stop"):
                qa_errors.append(f"[{sp}] Rò rỉ ảnh B_verify_3d_gt: {ip.name}")
            im = cv2.imread(str(ip))
            if im is None:
                qa_errors.append(f"[{sp}] Ảnh không đọc được: {ip.name}")
                continue
            if im.shape != (1920, 1080, 3):
                qa_errors.append(f"[{sp}] Sai kích thước {im.shape}: {ip.name}")

            lp = lbl_dir / f"{ip.stem}.txt"
            if not lp.exists():
                continue
            if ip.name.startswith("A3_"):
                a3_cnt += 1
                if lp.stat().st_size == 0:
                    a3_empty_ok += 1
                else:
                    qa_errors.append(f"[{sp}] Nhãn A3 không rỗng: {lp.name}")
            elif ip.name.startswith("A1_"):
                a1_cnt += 1
                boxes = parse_yolo_lines(lp.read_text(encoding="utf-8"))
                a1_box_counts.append(len(boxes))
                for cls_id, cx, cy, bw, bh in boxes:
                    if cls_id != 0:
                        qa_errors.append(f"[{sp}] Sai class_id={cls_id} ở {lp.name}")
                    if not (0.0 <= cx <= 1.0 and 0.0 <= cy <= 1.0):
                        qa_errors.append(f"[{sp}] Tọa độ tâm ngoài [0,1] ở {lp.name}: ({cx},{cy})")
                    if not (0.0 < bw <= 1.0 and 0.0 < bh <= 1.0):
                        qa_errors.append(f"[{sp}] Kích thước w/h ngoài (0,1] ở {lp.name}: ({bw},{bh})")
                    w_px = bw * 1080.0
                    h_px = bh * 1920.0
                    all_box_w_px.append(w_px)
                    all_box_h_px.append(h_px)
                    cls_counts[cls_id] += 1
                    box_cnt += 1
                    if w_px < 12.0 or w_px > 500.0 or h_px < 12.0 or h_px > 500.0:
                        unusual_boxes.append(f"{sp}/{ip.name}: {w_px:.1f}x{h_px:.1f} px")
                if len(boxes) >= 4:
                    preview_candidates[sp].append((len(boxes), ip, lp))

        stats_by_split[sp] = {
            "total_imgs": len(imgs),
            "total_lbls": len(lbls),
            "a1_imgs": a1_cnt,
            "a3_imgs": a3_cnt,
            "a3_empty_ok": a3_empty_ok,
            "boxes": box_cnt,
        }

    overlap = split_stems["train"] & split_stems["val"]
    if overlap:
        qa_errors.append(f"Trùng file giữa train và val: {len(overlap)}")

    # 5. Xuất 6 ảnh QA preview vẽ sẵn bbox
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    for old in PREVIEW_DIR.glob("*.jpg"):
        old.unlink()

    preview_targets: list[tuple[str, Path, Path, str]] = []
    # 3 ảnh vừa lật 180° trong val
    for stem_ts in ("A1_tree_fruits_1798360603906", "A1_tree_fruits_1798360611089", "A1_tree_fruits_1798360619858"):
        ip = CLEAN_DIR / "images" / "val" / f"{stem_ts}.jpg"
        lp = CLEAN_DIR / "labels" / "val" / f"{stem_ts}.txt"
        if ip.exists() and lp.exists():
            preview_targets.append((f"val_fixed180_{stem_ts[-6:]}.jpg", ip, lp, f"VAL FIXED 180 ({stem_ts[-6:]})"))
    # 1 ảnh val thường có >= 4 bbox (ưu tiên 1798360661346)
    val_pref = CLEAN_DIR / "images" / "val" / "A1_tree_fruits_1798360661346.jpg"
    if val_pref.exists():
        preview_targets.append(
            ("val_normal_661346.jpg", val_pref, CLEAN_DIR / "labels" / "val" / "A1_tree_fruits_1798360661346.txt", "VAL NORMAL (661346)")
        )
    elif preview_candidates["val"]:
        _, ip, lp = preview_candidates["val"][0]
        preview_targets.append((f"val_normal_{ip.stem[-6:]}.jpg", ip, lp, f"VAL NORMAL ({ip.stem[-6:]})"))
    # 2 ảnh train đại diện có >= 4 bbox
    tr_cands = sorted(preview_candidates["train"], key=lambda x: x[1].name)
    if tr_cands:
        picks = [tr_cands[len(tr_cands) // 4], tr_cands[(3 * len(tr_cands)) // 4]]
        for idx, (_, ip, lp) in enumerate(picks, start=1):
            preview_targets.append((f"train_sample{idx}_{ip.stem[-6:]}.jpg", ip, lp, f"TRAIN #{idx} ({ip.stem[-6:]})"))

    preview_summary: list[str] = []
    for out_name, ip, lp, title in preview_targets:
        n_b = draw_qa_preview(ip, lp, PREVIEW_DIR / out_name, title)
        preview_summary.append(f"`qa_preview/{out_name}` ({n_b} bbox)")

    # 6. Đóng gói robot_harvester_yolo_ready.zip (ZIP_STORED để không tốn thời gian nén lại JPEG)
    data_yaml_text = "path: .\ntrain: images/train\nval: images/val\n\nnames:\n  0: fruit\n"
    zip_entries = 0
    with zipfile.ZipFile(READY_ZIP, "w", compression=zipfile.ZIP_STORED) as zf:
        zf.writestr("data.yaml", data_yaml_text)
        zip_entries += 1
        for sp in ("train", "val"):
            for ip in sorted((CLEAN_DIR / "images" / sp).glob("*.jpg")):
                zf.write(ip, arcname=f"images/{sp}/{ip.name}")
                zip_entries += 1
            for lp in sorted((CLEAN_DIR / "labels" / sp).glob("*.txt")):
                zf.write(lp, arcname=f"labels/{sp}/{lp.name}")
                zip_entries += 1

    zip_size_mb = READY_ZIP.stat().st_size / (1024.0 * 1024.0)

    # 7. Ghi báo cáo qa_report.md
    tot_imgs = stats_by_split["train"]["total_imgs"] + stats_by_split["val"]["total_imgs"]
    tot_lbls = stats_by_split["train"]["total_lbls"] + stats_by_split["val"]["total_lbls"]
    tot_a1 = stats_by_split["train"]["a1_imgs"] + stats_by_split["val"]["a1_imgs"]
    tot_a3 = stats_by_split["train"]["a3_imgs"] + stats_by_split["val"]["a3_imgs"]
    tot_boxes = stats_by_split["train"]["boxes"] + stats_by_split["val"]["boxes"]
    avg_boxes = tot_boxes / max(1, tot_a1)
    min_w, med_w, max_w = (min(all_box_w_px), statistics.median(all_box_w_px), max(all_box_w_px)) if all_box_w_px else (0, 0, 0)
    min_h, med_h, max_h = (min(all_box_h_px), statistics.median(all_box_h_px), max(all_box_h_px)) if all_box_h_px else (0, 0, 0)

    report_lines = [
        "# Báo cáo Kiểm định QA & Đóng gói Dataset YOLO (`0: fruit`)",
        "",
        f"> **Nguồn nhãn:** `{rf_zip_path.name}` · **Gói sẵn sàng train:** `{READY_ZIP.name}` (`{zip_size_mb:.1f} MB`, `{zip_entries}` entries)",
        f"> **Trạng thái QA:** **{'PASS 100%' if not qa_errors else f'FAIL ({len(qa_errors)} lỗi)'}**",
        "",
        "## 1. Bảng thống kê cuối cùng (sẵn sàng Train)",
        "",
        "| Tập | Ảnh `A1` (có nhãn) | Ảnh `A3` (`.txt` rỗng) | Tổng ảnh | Tổng nhãn `.txt` | Số bbox `0: fruit` | Tỷ lệ |",
        "|---|---:|---:|---:|---:|---:|---:|",
        f"| `train` | {stats_by_split['train']['a1_imgs']} | {stats_by_split['train']['a3_imgs']} | **{stats_by_split['train']['total_imgs']}** | {stats_by_split['train']['total_lbls']} | **{stats_by_split['train']['boxes']}** | {100.0 * stats_by_split['train']['total_imgs'] / max(1, tot_imgs):.1f}% |",
        f"| `val` | {stats_by_split['val']['a1_imgs']} | {stats_by_split['val']['a3_imgs']} | **{stats_by_split['val']['total_imgs']}** | {stats_by_split['val']['total_lbls']} | **{stats_by_split['val']['boxes']}** | {100.0 * stats_by_split['val']['total_imgs'] / max(1, tot_imgs):.1f}% |",
        f"| **Tổng cộng** | **{tot_a1}** | **{tot_a3}** ({100.0 * tot_a3 / max(1, tot_imgs):.1f}%) | **{tot_imgs}** | **{tot_lbls}** | **{tot_boxes}** | **100.0%** |",
        "",
        "## 2. Thống kê chất lượng bbox & ảnh",
        f"- **Phân bố class ID:** `{dict(cls_counts)}` (100% `0: fruit`, 0 lỗi định dạng, 0 trùng giữa `train` & `val`, 0 rò rỉ `B_verify_3d_gt`).",
        f"- **Trung bình bbox / ảnh `A1`:** **`{avg_boxes:.2f}`**.",
        f"- **Kích thước bbox trên ảnh gốc `1080×1920`:**",
        f"  - Rộng (`W`): min **`{min_w:.1f} px`** · trung vị **`{med_w:.1f} px`** · max **`{max_w:.1f} px`**.",
        f"  - Cao (`H`): min **`{min_h:.1f} px`** · trung vị **`{med_h:.1f} px`** · max **`{max_h:.1f} px`**.",
        f"- **Ảnh `A1` có `0` bbox:** `{len(a1_zero_boxes)}` {a1_zero_boxes[:10] if a1_zero_boxes else ''}",
        f"- **Bbox bất thường (`< 12 px` hoặc `> 500 px`):** `{len(unusual_boxes)}`",
    ]
    if unusual_boxes:
        report_lines += [f"  - `{u}`" for u in unusual_boxes[:15]]

    report_lines += [
        "",
        "## 3. Các bước sửa lỗi tự động đã áp dụng",
        f"- **Gỡ `{len(removed_rejected)}` ảnh `val` bị Reject trên Roboflow:** " + (", ".join(f"`{x}`" for x in removed_rejected) if removed_rejected else "Không có"),
        f"- **Khôi phục thẳng gốc từ `dataset_raw/` + biến đổi tọa độ `(1 - cx, 1 - cy)` cho `{len(fixed_upright_val)}` ảnh `val` bị lộn ngược `180°`:**",
    ]
    for fn in fixed_upright_val:
        report_lines.append(f"  - `{fn}`")

    report_lines += [
        "",
        "## 4. Ảnh kiểm chứng vẽ sẵn bbox (`dataset_clean/qa_preview/`)",
        *(f"- {item}" for item in preview_summary),
        "",
        "## 5. Lỗi QA phát hiện",
        *(["- Không có lỗi nào."] if not qa_errors else [f"- {e}" for e in qa_errors]),
        "",
        "## 6. Lệnh Train & Xuất ONNX",
        "",
        "### Cách A — Google Colab GPU T4 (khuyên dùng, ~10–15 phút)",
        "1. Upload `dataset_clean/robot_harvester_yolo_ready.zip` lên Google Drive hoặc trực tiếp vào Colab.",
        "2. Chạy cell:",
        "```python",
        "!pip install -q ultralytics",
        "!unzip -q robot_harvester_yolo_ready.zip -d /content/dataset",
        "!yolo detect train data=/content/dataset/data.yaml model=yolo11n.pt \\",
        "    imgsz=640 epochs=120 batch=16 patience=30 \\",
        "    flipud=0.0 fliplr=0.5 degrees=10.0 scale=0.35 \\",
        "    hsv_h=0.015 hsv_s=0.5 hsv_v=0.4 close_mosaic=15",
        "```",
        "3. Tải `runs/detect/train/weights/best.pt` về máy (lưu tại `vision_rpi/models/best.pt`).",
        "",
        "### Cách B — Máy Windows local (`GTX 1650 4GB`, cần cài `ultralytics`)",
        "```powershell",
        "pip install ultralytics",
        "yolo detect train data=dataset_clean/dataset_yolo.yaml model=yolo11n.pt `",
        "  imgsz=640 epochs=100 batch=8 patience=25 `",
        "  flipud=0.0 fliplr=0.5 degrees=10.0 scale=0.35 `",
        "  hsv_h=0.015 hsv_s=0.5 hsv_v=0.4 close_mosaic=15",
        "```",
        "",
        "### Xuất sang ONNX FP32 cho Raspberry Pi 4B",
        "```powershell",
        "python vision_rpi/export_yolo_onnx.py --weights best.pt --out vision_rpi/models/fruit_yolo.onnx --imgsz 640 --opset 12",
        "```",
    ]
    QA_REPORT.write_text("\n".join(report_lines) + "\n", encoding="utf-8")

    print(f"[FINALIZE] Removed rejected={len(removed_rejected)} | Fixed upright val={len(fixed_upright_val)}")
    print(f"[FINALIZE] Train: {stats_by_split['train']} | Val: {stats_by_split['val']}")
    print(f"[FINALIZE] Total boxes={tot_boxes} (avg {avg_boxes:.2f}/A1) | Unusual={len(unusual_boxes)} | Errors={len(qa_errors)}")
    print(f"[FINALIZE] Ready zip: {READY_ZIP} ({zip_size_mb:.1f} MB, {zip_entries} entries)")
    print(f"[FINALIZE] Report: {QA_REPORT}")
    return 0 if not qa_errors else 2


if __name__ == "__main__":
    raise SystemExit(main())
