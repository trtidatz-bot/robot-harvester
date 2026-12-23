"""Công cụ sinh bộ thẻ QR mẫu `TREE_1..3`, kiểm tra giải mã và theo dõi `/api/qr`.

Sử dụng thuần OpenCV (`cv2.QRCodeEncoder_create`) + NumPy để không phụ thuộc thêm gói ngoài:
  python vision_rpi/qr_test_tool.py generate-sheet
  python vision_rpi/qr_test_tool.py verify-sheet
  python vision_rpi/qr_test_tool.py watch --url http://rpi-harvester.local:5000 --interval 0.25
"""

from __future__ import annotations

import argparse
import json
import time
import urllib.error
import urllib.request
from pathlib import Path
from typing import Optional, Sequence

import cv2
import numpy as np

from qr_camera import decode_qr_codes, parse_qr_tree_id

VISION_DIR: Path = Path(__file__).resolve().parent
DEFAULT_QR_SHEET_PATH: Path = VISION_DIR / "sheets" / "qr_test_trees_1_2_3.png"
DEFAULT_QR_PAYLOADS: tuple[str, ...] = ("TREE_1", "TREE_2", "TREE_3", "ID:1")


def _encode_qr_matrix(payload: str) -> np.ndarray:
    """Tạo ma trận nhị phân QR (uint8 0/255) bằng OpenCV QRCodeEncoder."""
    if not hasattr(cv2, "QRCodeEncoder_create"):
        raise RuntimeError("OpenCV hiện tại không hỗ trợ cv2.QRCodeEncoder_create().")
    encoder = cv2.QRCodeEncoder_create()
    if hasattr(cv2, "QRCodeEncoder_Params"):
        params = cv2.QRCodeEncoder_Params()
        if hasattr(cv2, "QRCodeEncoder_CORRECT_LEVEL_M"):
            params.correction_level = cv2.QRCodeEncoder_CORRECT_LEVEL_M
        encoder = cv2.QRCodeEncoder_create(params)
    raw = encoder.encode(str(payload))
    if raw is None or raw.size == 0:
        raise RuntimeError(f"Không mã hóa được chuỗi QR: {payload!r}")
    return np.asarray(raw, dtype=np.uint8)


def render_qr_card(
    payload: str,
    card_size: int = 440,
    quiet_px: int = 44,
    label: Optional[str] = None,
) -> np.ndarray:
    """Vẽ 1 thẻ QR nền trắng (kèm quiet-zone và nhãn ASCII) kích thước vuông/chữ nhật BGR."""
    qr_small = _encode_qr_matrix(payload)
    qr_box = max(120, int(card_size) - 2 * int(quiet_px))
    qr_scaled = cv2.resize(qr_small, (qr_box, qr_box), interpolation=cv2.INTER_NEAREST)

    label_h = 54
    total_w = int(card_size)
    total_h = int(card_size) + label_h
    card = np.full((total_h, total_w, 3), 255, dtype=np.uint8)

    y0 = int(quiet_px)
    x0 = int(quiet_px)
    qr_bgr = cv2.cvtColor(qr_scaled, cv2.COLOR_GRAY2BGR)
    card[y0 : y0 + qr_box, x0 : x0 + qr_box] = qr_bgr

    cv2.rectangle(card, (6, 6), (total_w - 7, total_h - 7), (180, 180, 180), 2)
    tree_id = parse_qr_tree_id(payload)
    text_label = label or (f"{payload}  (tree_id={tree_id})" if tree_id is not None else payload)
    cv2.putText(
        card,
        text_label,
        (20, int(card_size) + 28),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.72,
        (15, 23, 42),
        2,
        cv2.LINE_AA,
    )
    return card


def generate_qr_sheet(
    output_path: Path = DEFAULT_QR_SHEET_PATH,
    payloads: Sequence[str] = DEFAULT_QR_PAYLOADS,
    card_size: int = 440,
    gap_px: int = 36,
) -> Path:
    """Sinh tờ ảnh lưới 2x2 gồm các thẻ QR mẫu phục vụ quét thử trên màn hình/giấy in."""
    if not payloads:
        raise ValueError("Danh sách payloads không được rỗng.")

    cards = [render_qr_card(p, card_size=card_size) for p in payloads]
    card_h, card_w = cards[0].shape[:2]
    cols = 2
    rows = (len(cards) + cols - 1) // cols

    margin = 40
    header_h = 64
    sheet_w = margin * 2 + cols * card_w + (cols - 1) * gap_px
    sheet_h = margin * 2 + header_h + rows * card_h + (rows - 1) * gap_px
    sheet = np.full((sheet_h, sheet_w, 3), 255, dtype=np.uint8)

    cv2.putText(
        sheet,
        "ROBOT HARVESTER - QR TEST SHEET (CAM2 OV5647)",
        (margin, margin + 28),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.82,
        (15, 23, 42),
        2,
        cv2.LINE_AA,
    )
    cv2.putText(
        sheet,
        "Giu khoang cach 12-25cm truoc ong kinh OV5647 va theo doi /video_feed_qr",
        (margin, margin + 52),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.52,
        (71, 85, 105),
        1,
        cv2.LINE_AA,
    )

    for idx, card in enumerate(cards):
        r = idx // cols
        c = idx % cols
        x = margin + c * (card_w + gap_px)
        y = margin + header_h + r * (card_h + gap_px)
        sheet[y : y + card_h, x : x + card_w] = card

    out = Path(output_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    ok = cv2.imwrite(str(out), sheet)
    if not ok:
        raise RuntimeError(f"Không ghi được file QR sheet tại {out}")
    return out


def verify_qr_sheet(
    sheet_path: Path = DEFAULT_QR_SHEET_PATH,
    expected_payloads: Sequence[str] = DEFAULT_QR_PAYLOADS,
) -> list[dict[str, object]]:
    """Đọc lại ảnh QR sheet và xác minh `decode_qr_codes()` giải mã đủ mọi thẻ."""
    img = cv2.imread(str(sheet_path))
    if img is None or img.size == 0:
        raise FileNotFoundError(f"Không đọc được file ảnh: {sheet_path}")

    detections = decode_qr_codes(img, allow_cv_fallback=True)
    found_texts = {d["text"]: d for d in detections}

    missing = [p for p in expected_payloads if p not in found_texts]
    if missing:
        raise AssertionError(f"Thiếu mã QR khi giải mã sheet {sheet_path}: {missing}")
    return [
        {"text": p, "tree_id": found_texts[p].get("tree_id")}
        for p in expected_payloads
    ]


def watch_qr_api(
    base_url: str = "http://rpi-harvester.local:5000",
    interval_s: float = 0.25,
    duration_s: float = 0.0,
) -> int:
    """Theo dõi endpoint `GET /api/qr` liên tục qua terminal để test quét thẻ QR."""
    url = base_url.rstrip("/") + "/api/qr"
    print(f"[QR WATCH] Đang theo dõi {url} (Ctrl+C để dừng)...", flush=True)
    started = time.monotonic()
    last_snapshot: Optional[tuple[object, ...]] = None

    try:
        while True:
            if duration_s > 0.0 and (time.monotonic() - started) >= duration_s:
                break
            try:
                with urllib.request.urlopen(url, timeout=2.0) as resp:
                    data = json.loads(resp.read().decode("utf-8"))
                status = data.get("status", "?")
                fps = float(data.get("fps", 0.0))
                luma = data.get("mean_luma", "--")
                mode = data.get("exposure_mode", "--")
                tree_id = data.get("qr_tree_id", 0)
                last_text = data.get("last_text")
                active_cnt = int(data.get("active_count", 0))
                active_texts = [d.get("text") for d in (data.get("detections") or [])]

                snap = (status, tree_id, last_text, active_cnt, tuple(active_texts))
                if snap != last_snapshot:
                    ts = time.strftime("%H:%M:%S")
                    if active_cnt > 0:
                        print(
                            f"[{ts}] >>> PHÁT HIỆN QR: texts={active_texts} | "
                            f"qr_tree_id={tree_id} | {fps:.1f} fps | Luma={luma} ({mode})",
                            flush=True,
                        )
                    else:
                        print(
                            f"[{ts}] status={status} | {fps:.1f} fps | Luma={luma} ({mode}) | "
                            f"last_tree_id={tree_id} | last_text={last_text!r}",
                            flush=True,
                        )
                    last_snapshot = snap
            except (urllib.error.URLError, TimeoutError, json.JSONDecodeError) as exc:
                print(f"[QR WATCH] Lỗi đọc {url}: {exc}", flush=True)
            time.sleep(max(0.05, float(interval_s)))
    except KeyboardInterrupt:
        print("\n[QR WATCH] Đã dừng.", flush=True)
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Công cụ sinh & kiểm tra quét QR cho Camera 2 OV5647")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_gen = sub.add_parser("generate-sheet", help="Sinh tờ ảnh lưới 2x2 các thẻ QR mẫu")
    p_gen.add_argument("--out", type=Path, default=DEFAULT_QR_SHEET_PATH, help="Đường dẫn ảnh PNG đầu ra")

    p_ver = sub.add_parser("verify-sheet", help="Kiểm tra giải mã lại toàn bộ tờ ảnh QR mẫu")
    p_ver.add_argument("--path", type=Path, default=DEFAULT_QR_SHEET_PATH, help="Đường dẫn ảnh PNG cần kiểm tra")

    p_watch = sub.add_parser("watch", help="Theo dõi trực tiếp /api/qr từ RPi trong lúc quét thử")
    p_watch.add_argument("--url", default="http://rpi-harvester.local:5000", help="URL gốc của dashboard RPi")
    p_watch.add_argument("--interval", type=float, default=0.25, help="Chu kỳ poll giây")
    p_watch.add_argument("--duration", type=float, default=0.0, help="Giới hạn thời gian chạy (0 = vô hạn)")

    args = parser.parse_args(argv)
    if args.cmd == "generate-sheet":
        out = generate_qr_sheet(output_path=args.out)
        print(f"[OK] Đã tạo bộ QR mẫu tại: {out}")
        return 0
    if args.cmd == "verify-sheet":
        res = verify_qr_sheet(sheet_path=args.path)
        print(f"[OK] Giải mã thành công {len(res)} thẻ QR: {res}")
        return 0
    if args.cmd == "watch":
        return watch_qr_api(base_url=args.url, interval_s=args.interval, duration_s=args.duration)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
