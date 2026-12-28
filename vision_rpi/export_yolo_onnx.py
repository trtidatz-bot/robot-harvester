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
    opts.intra_op_num_threads = 2
    opts.inter_op_num_threads = 1
    opts.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
    opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
    opts.add_session_config_entry("session.intra_op.allow_spinning", "0")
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
        "backend": "onnxruntime",
        "threads": 2,
        "input_name": inp.name,
        "input_shape": list(inp.shape),
        "output_shape": list(np.asarray(out).shape),
        "avg_latency_ms": round(avg_ms, 2),
        "providers": sess.get_providers(),
    }


def benchmark_ncnn(param_path: Path, imgsz: int = 640, runs: int = 10) -> dict[str, object]:
    import ncnn  # type: ignore

    bin_path = param_path.with_suffix(".bin")
    if not bin_path.is_file():
        raise SystemExit(f"Không tìm thấy file weights NCNN: {bin_path}")
    net = ncnn.Net()
    net.opt.use_vulkan_compute = False
    net.opt.num_threads = 2
    net.opt.use_fp16_packed = True
    net.opt.use_fp16_storage = True
    net.opt.use_fp16_arithmetic = False
    net.opt.use_packing_layout = True
    net.opt.use_winograd_convolution = True
    net.opt.use_sgemm_convolution = True
    net.opt.lightmode = True
    if net.load_param(str(param_path)) != 0 or net.load_model(str(bin_path)) != 0:
        raise SystemExit(f"Lỗi nạp model NCNN: {param_path}")
    in_names = list(net.input_names()) if hasattr(net, "input_names") else []
    out_names = list(net.output_names()) if hasattr(net, "output_names") else []
    in_name = "in0" if "in0" in in_names else (in_names[0] if in_names else "in0")
    out_name = "out0" if "out0" in out_names else (out_names[-1] if out_names else "out0")
    dummy = np.zeros((int(imgsz), int(imgsz), 3), dtype=np.uint8)
    mat_in = ncnn.Mat.from_pixels(dummy, ncnn.Mat.PixelType.PIXEL_BGR2RGB, int(imgsz), int(imgsz))
    mat_in.substract_mean_normalize([], [1.0 / 255.0, 1.0 / 255.0, 1.0 / 255.0])

    ex = net.create_extractor()
    ex.input(in_name, mat_in)
    ret, mat_out = ex.extract(out_name)
    if ret != 0:
        raise SystemExit(f"Lỗi extract output NCNN '{out_name}' (ret={ret})")
    out_shape = list(np.array(mat_out).shape)

    t0 = time.perf_counter()
    for _ in range(max(1, int(runs))):
        ex = net.create_extractor()
        ex.input(in_name, mat_in)
        ex.extract(out_name)
    avg_ms = (time.perf_counter() - t0) * 1000.0 / float(max(1, int(runs)))
    return {
        "backend": "ncnn",
        "threads": 2,
        "input_name": in_name,
        "output_name": out_name,
        "output_shape": out_shape,
        "avg_latency_ms": round(avg_ms, 2),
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
        raise SystemExit(f"Không tìm thấy file model để kiểm chứng: {out_path}")
    if out_path.suffix.lower() == ".param":
        stats = benchmark_ncnn(out_path, imgsz=args.imgsz, runs=args.runs)
    else:
        stats = benchmark_onnxruntime(out_path, imgsz=args.imgsz, runs=args.runs)
    print(f"[BENCH] {stats}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
