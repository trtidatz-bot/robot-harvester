"""Script hiệu chuẩn nội tham số (K, dist) cho Logitech C930e/C930c bằng bàn cờ.

Lưu kết quả hiệu chuẩn vào `vision_rpi/calib_c930e.json` (đã nằm trong `.gitignore`
để không bị ghi đè khi đồng bộ GitHub). Hỗ trợ hiệu chuẩn không cần màn hình (headless)
trên Raspberry Pi OS Lite thông qua chụp tự động theo chu kỳ hoặc nhấn Enter từng ảnh.
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path
from typing import Optional, Union

import cv2
import numpy as np

from vision_config import (
    CAM_PORTRAIT_ROTATION,
    DEFAULT_CALIB_PATH,
    FIXED_EXPOSURE_VALUE,
    FIXED_FOCUS_VALUE,
    VALID_ROTATIONS,
    CameraCalibration,
    rotate_frame,
    save_calibration,
)


def _find_corners(gray: np.ndarray, pattern_size: tuple[int, int]) -> tuple[bool, Optional[np.ndarray]]:
    """Tìm góc bàn cờ ưu tiên findChessboardCornersSB (OpenCV 4.10) và fallback cornerSubPix."""
    if hasattr(cv2, "findChessboardCornersSB"):
        found_sb, corners_sb = cv2.findChessboardCornersSB(
            gray,
            pattern_size,
            cv2.CALIB_CB_EXHAUSTIVE + cv2.CALIB_CB_NORMALIZE_IMAGE,
        )
        if found_sb and corners_sb is not None:
            return True, np.asarray(corners_sb, dtype=np.float32)

    found, corners = cv2.findChessboardCorners(
        gray,
        pattern_size,
        cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE,
    )
    if found and corners is not None:
        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
        refined = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
        return True, refined
    return False, None


def calibrate_from_frames(
    frames: list[np.ndarray],
    cols: int,
    rows: int,
    square_size_mm: float,
    portrait_rotation: str = CAM_PORTRAIT_ROTATION,
) -> tuple[CameraCalibration, float]:
    """Tính ma trận nội tham số K và hệ số méo dist từ danh sách ảnh bàn cờ (có lọc outlier)."""
    pattern_size = (cols, rows)
    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * float(square_size_mm)

    obj_points: list[np.ndarray] = []
    img_points: list[np.ndarray] = []
    img_shape: tuple[int, int] | None = None

    for idx, frame in enumerate(frames):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        if img_shape is None:
            img_shape = (gray.shape[1], gray.shape[0])

        found, corners = _find_corners(gray, pattern_size)
        if found and corners is not None:
            obj_points.append(objp)
            img_points.append(corners)
            print(f"[CALIB] Ảnh #{idx + 1}: Đã nhận diện góc bàn cờ OK.")
        else:
            print(f"[CALIB] Ảnh #{idx + 1}: Bỏ qua (không thấy đủ {cols}x{rows} góc).")

    if len(obj_points) < 8 or img_shape is None:
        raise RuntimeError(
            f"Chỉ tìm thấy {len(obj_points)} ảnh hợp lệ (cần tối thiểu 8 ảnh). "
            "Hãy xoay/nghiêng bàn cờ ở nhiều góc hơn."
        )

    rms, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
        obj_points, img_points, img_shape, None, None
    )

    # Lọc các ảnh outlier có sai số reprojection cao bất thường (vd rung tay/mờ)
    per_view_err: list[float] = []
    for ob, im, rv, tv in zip(obj_points, img_points, rvecs, tvecs):
        proj, _ = cv2.projectPoints(ob, rv, tv, camera_matrix, dist_coeffs)
        err = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - im.reshape(-1, 2)) ** 2, axis=1))))
        per_view_err.append(err)

    med_err = float(np.median(per_view_err))
    keep_idx = [i for i, e in enumerate(per_view_err) if e <= max(1.5, 2.5 * med_err)]
    if 8 <= len(keep_idx) < len(obj_points):
        dropped = len(obj_points) - len(keep_idx)
        print(f"[CALIB] Loại bỏ {dropped} ảnh outlier (lỗi > {max(1.5, 2.5 * med_err):.2f} px), tính lại...")
        obj_points = [obj_points[i] for i in keep_idx]
        img_points = [img_points[i] for i in keep_idx]
        rms, camera_matrix, dist_coeffs, _, _ = cv2.calibrateCamera(
            obj_points, img_points, img_shape, None, None
        )

    calib = CameraCalibration(
        width=img_shape[0],
        height=img_shape[1],
        camera_matrix=np.asarray(camera_matrix, dtype=np.float64),
        dist_coeffs=np.asarray(dist_coeffs, dtype=np.float64).ravel(),
        is_default_estimate=False,
        portrait_rotation=portrait_rotation,
        rms_px=float(rms),
    )
    return calib, float(rms)


def capture_chessboard_frames(
    source: Union[int, str],
    width: int,
    height: int,
    count: int,
    interval_sec: float,
    focus_val: int,
    rotation: str,
    interactive: bool = False,
    disable_auto_exposure: bool = False,
    exposure_val: int = FIXED_EXPOSURE_VALUE,
) -> list[np.ndarray]:
    """Chụp `count` khung hình từ webcam (V4L2/DSHOW) ở chế độ khóa focus."""
    backend = cv2.CAP_V4L2 if sys.platform.startswith("linux") else (
        cv2.CAP_DSHOW if sys.platform.startswith("win") else cv2.CAP_ANY
    )
    cap = cv2.VideoCapture(source, backend)
    if not cap.isOpened():
        raise RuntimeError(f"Không thể mở camera {source} (backend={backend}).")

    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(width))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(height))
    cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
    cap.set(cv2.CAP_PROP_FOCUS, float(focus_val))
    if disable_auto_exposure:
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1.0 if sys.platform.startswith("linux") else 0.0)
        cap.set(cv2.CAP_PROP_EXPOSURE, float(exposure_val))
    for _ in range(3):
        cap.read()
    cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
    cap.set(cv2.CAP_PROP_FOCUS, float(focus_val))

    captured: list[np.ndarray] = []
    mode_txt = "nhấn Enter từng ảnh" if interactive else f"mỗi {interval_sec:.1f}s"
    print(f"[CALIB] Bắt đầu chụp {count} ảnh tại {width}x{height} ({mode_txt})...")
    try:
        for i in range(count):
            if interactive:
                input(f"[CALIB] Đặt bàn cờ vị trí #{i + 1}/{count} rồi nhấn Enter...")
                # Xả 2 frame đệm cũ để lấy frame mới nhất
                for _ in range(2):
                    cap.read()
            else:
                time.sleep(interval_sec)

            ok, frame = cap.read()
            if not ok or frame is None:
                print(f"[CALIB] Lỗi đọc frame #{i + 1}", file=sys.stderr)
                continue
            captured.append(rotate_frame(frame, rotation))
            print(f"[CALIB] Đã chụp {len(captured)}/{count} ảnh. Hãy đổi góc bàn cờ...")
    finally:
        cap.release()

    return captured


def main() -> int:
    parser = argparse.ArgumentParser(description="Hiệu chuẩn camera Logitech C930e/C930c")
    parser.add_argument("--source", default="auto", help="auto | device index (0) | /dev/videoX")
    parser.add_argument("--width", type=int, default=1920, help="Chiều rộng trước khi xoay (mặc định 1920)")
    parser.add_argument("--height", type=int, default=1080, help="Chiều cao trước khi xoay (mặc định 1080)")
    parser.add_argument("--cols", type=int, default=9, help="Số góc trong theo chiều ngang bàn cờ")
    parser.add_argument("--rows", type=int, default=6, help="Số góc trong theo chiều dọc bàn cờ")
    parser.add_argument("--square-mm", type=float, default=25.0, help="Kích thước 1 ô bàn cờ (mm)")
    parser.add_argument("--count", type=int, default=15, help="Số ảnh cần chụp")
    parser.add_argument("--interval", type=float, default=2.0, help="Khoảng nghỉ giữa 2 lần chụp (giây)")
    parser.add_argument("--interactive", action="store_true", help="Nhấn Enter qua SSH để chụp từng ảnh")
    parser.add_argument("--focus", type=int, default=FIXED_FOCUS_VALUE, help="Giá trị focus_absolute khóa cứng")
    parser.add_argument("--disable-auto-exposure", action="store_true", help="Khóa phơi sáng khi hiệu chuẩn")
    parser.add_argument("--exposure", type=int, default=FIXED_EXPOSURE_VALUE, help="Giá trị exposure_time_absolute")
    parser.add_argument("--rotation", default=CAM_PORTRAIT_ROTATION, choices=VALID_ROTATIONS, help="none | 90_cw | 90_ccw | 180")
    parser.add_argument("--images-dir", type=Path, default=None, help="Thư mục ảnh có sẵn (nếu không chụp live)")
    parser.add_argument("--out", type=Path, default=DEFAULT_CALIB_PATH, help="File JSON lưu kết quả")
    args = parser.parse_args()

    if args.images_dir is not None:
        img_paths = sorted(
            [p for p in args.images_dir.iterdir() if p.suffix.lower() in {".jpg", ".jpeg", ".png", ".bmp"}]
        )
        frames = []
        for p in img_paths:
            raw_img = cv2.imread(str(p))
            if raw_img is None:
                continue
            frames.append(rotate_frame(raw_img, args.rotation))
    else:
        raw_src = str(args.source).strip()
        src: int | str = int(raw_src) if raw_src.isdigit() else raw_src
        try:
            from camera_stream import resolve_usb_camera_source
            src = resolve_usb_camera_source(src)
        except Exception:
            pass
        frames = capture_chessboard_frames(
            source=src,
            width=args.width,
            height=args.height,
            count=args.count,
            interval_sec=args.interval,
            focus_val=args.focus,
            rotation=args.rotation,
            interactive=args.interactive,
            disable_auto_exposure=args.disable_auto_exposure,
            exposure_val=args.exposure,
        )

    calib, rms = calibrate_from_frames(
        frames, args.cols, args.rows, args.square_mm, portrait_rotation=args.rotation
    )
    save_calibration(calib, args.out)
    print(
        f"[CALIB] THÀNH CÔNG! RMS={rms:.4f} px | Profile={calib.width}x{calib.height} "
        f"(rot={calib.portrait_rotation}) -> {args.out}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
