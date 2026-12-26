#!/usr/bin/env python3
"""Xuất mô hình Ultralytics YOLO `.pt` sang ONNX FP32 (`opset=12`, `imgsz=640`) & benchmark `onnxruntime`.

Cách dùng (trên máy train GPU hoặc CPU):
    python vision_rpi/export_yolo_onnx.py --weights best.pt --out vision_rpi/models/fruit_yolo.onnx
"""

from __future__ import annotations

import argparse
import shutil
import time
from pathlib import Path

import numpy as np


def export_pt_to_onnx(weights: Path, out_path: Path, imgsz: int = 640, opset: int = 12) -> Path:
    from ultralytics import YOLO  # type: ignore

    model = YOLO(str(weights))
    exported = model.export(
        format="onnx",
        imgsz=int(imgsz),
        opset=int(opset),
        simplify=True,
        dynamic=False,
        half=False,
    )
    exported_path = Path(str(exported))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    if exported_path.resolve() != out_path.resolve():
        shutil.copy2(exported_path, out_path)
    return out_path


def benchmark_onnxruntime(onnx_path: Path, imgsz: int = 640, runs: int = 10) -> dict[str, object]:
    import onnxruntime as ort  # type: ignore

    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 4
    opts.inter_op_num_threads = 1
    opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
    sess = ort.InferenceSession(str(onnx_path), sess_options=opts, providers=["CPUExecutionProvider"])
    inp = sess.get_inputs()[0]
    dummy = np.zeros((1, 3, int(imgsz), int(imgsz)), dtype=np.float32)

    # Warmup
    out = sess.run(None, {inp.name: dummy})[0]
    t0 = time.perf_counter()
    for _ in range(max(1, int(runs))):
        sess.run(None, {inp.name: dummy})
    avg_ms = (time.perf_counter() - t0) * 1000.0 / float(max(1, int(runs)))
    return {
        "input_name": inp.name,
        "input_shape": list(inp.shape),
        "output_shape": list(np.asarray(out).shape),
        "avg_latency_ms": round(avg_ms, 2),
        "providers": sess.get_providers(),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Xuất YOLO .pt -> ONNX FP32 (imgsz=640, opset=12)")
    parser.add_argument("--weights", type=str, default="", help="Đường dẫn file best.pt để xuất")
    parser.add_argument("--out", type=str, default="vision_rpi/models/fruit_yolo.onnx")
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--opset", type=int, default=12)
    parser.add_argument("--benchmark-only", action="store_true", help="Chỉ chạy kiểm chứng ONNX có sẵn")
    parser.add_argument("--runs", type=int, default=10)
    args = parser.parse_args(argv)

    out_path = Path(args.out)
    if not args.benchmark_only:
        if not args.weights:
            raise SystemExit("Cần truyền --weights <best.pt> hoặc dùng --benchmark-only.")
        w_path = Path(args.weights)
        if not w_path.is_file():
            raise SystemExit(f"Không tìm thấy weights: {w_path}")
        exported = export_pt_to_onnx(w_path, out_path, imgsz=args.imgsz, opset=args.opset)
        print(f"[EXPORT] Đã xuất ONNX: {exported}", flush=True)

    if not out_path.is_file():
        raise SystemExit(f"Không tìm thấy file ONNX để kiểm chứng: {out_path}")
    stats = benchmark_onnxruntime(out_path, imgsz=args.imgsz, runs=args.runs)
    print(f"[BENCH] {stats}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
