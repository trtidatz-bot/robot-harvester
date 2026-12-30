"""Dual-camera pure ArUco capture, MJPEG web dashboard, live config & UART1 health service.

Designed for headless Raspberry Pi OS Lite (minimal disk writes to protect MicroSD).
Supports:
- Camera 1: Logitech C930e/C930c (USB UVC, pure `cv2.aruco`, default `DICT_4X4_100` 15x15 mm ID 10-99, still 1920x1080)
- Camera 2: RPi V1.3 OV5647 (CSI-2 via `picamera2` or USB fallback via `--tree-source`, default `DICT_4X4_100` 75x75 mm ID 1-6)
- Live hot-reload ArUco parameters for both cameras via `GET`/`POST /api/aruco/config` (locked HTTP 403 during match)
- Non-crashing auto-reconnect every 3.0s & UART1 health reporting (`0x11 MSG_VISION_HEALTH`)
"""

from __future__ import annotations

import argparse
import glob
import http.server
import io
import json
import math
import os
import shutil
import signal
import socket
import socketserver
import subprocess
import sys
import threading
import time
import traceback
import unicodedata
import zipfile
from dataclasses import asdict
from pathlib import Path
from typing import Any, Callable, Optional, Union
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

from uart_health import (
    DEFAULT_CRUISE_SPEED_MM_S,
    DEFAULT_DIFF_RATIO_X1000,
    MAX_CRUISE_SPEED_MM_S,
    MAX_SAFE_PWM_PCT,
    CamStatus,
    FsmState,
    HwErrMask,
    NackErrCode,
    UartHealthReporter,
    VisionFlags,
    VisionHealthPayload,
)
from vision_config import (
    ARM_ELBOW_INTERIOR_LIM,
    ARM_THETA_BASE_LIM,
    ARM_THETA_FA_LIM,
    ARM_THETA_SH_LIM,
    CAM_MAIN_MIN_STABLE_FPS,
    CAM_MAX_CONSECUTIVE_FAILS,
    CAM_PORTRAIT_ROTATION,
    CAM_RECONNECT_INTERVAL_S,
    DEFAULT_ARUCO_CONFIG_PATH,
    DEFAULT_CAMERA_POSE_CONFIG_PATH,
    DISABLE_AUTO_EXPOSURE,
    DISABLE_AUTOFOCUS,
    FIXED_EXPOSURE_VALUE,
    FIXED_FOCUS_VALUE,
    FRUIT_PREVIEW_DOWNSCALE,
    HOME_BASE_DEG,
    PREVIEW_RESOLUTION,
    SAFE_FOLD_BASE_DEG,
    SAFE_FOLD_ELBW_DEG,
    SAFE_FOLD_SHLD_DEG,
    STILL_RESOLUTION,
    STILL_STABILIZE_FRAMES,
    SUPPORTED_ARUCO_DICTS,
    TREE_CAMERA_ANALOGUE_GAIN,
    TREE_CAMERA_EV,
    TREE_CAMERA_EXPOSURE_US,
    UART_BAUDRATE,
    UART_DEFAULT_PORT,
    UART_HEALTH_INTERVAL_S,
    VALID_ROTATIONS,
    VISION_DIR,
    compute_elbow_interior_deg,
    default_aruco_config,
    default_camera_pose_config,
    load_aruco_config,
    load_camera_pose_config,
    rotate_frame,
    save_aruco_config,
    save_camera_pose_config,
    validate_arm_joint_angles,
    validate_aruco_config,
    validate_camera_pose_config,
)

# ==============================================================================
# CẤU HÌNH NHANH (Có thể ghi đè qua CLI flags)
# ==============================================================================
ENABLE_STREAM: bool = True
ENABLE_ARUCO_PREVIEW: bool = True
ENABLE_CIRCLE_VERIFY_PREVIEW: bool = False
ENABLE_FRUIT_PREVIEW: bool = False
CAMERA_SOURCE: Union[int, str] = "auto"

FRAME_WIDTH: int = PREVIEW_RESOLUTION[0]
FRAME_HEIGHT: int = PREVIEW_RESOLUTION[1]
TARGET_FPS: int = 30
STILL_ARUCO_WIDTH: int = STILL_RESOLUTION[0]
STILL_ARUCO_HEIGHT: int = STILL_RESOLUTION[1]

STREAM_HOST: str = "0.0.0.0"
STREAM_PORT: int = 5000
JPEG_QUALITY: int = 75
CAPTURE_BUFFER_SIZE: int = 1

_DASHBOARD_HTML_PATH: Path = VISION_DIR / "dashboard.html"
_DASHBOARD_HTML_CACHE: Optional[bytes] = None
_DATASET_TMP_DIR: Path = Path("/tmp/robot_dataset")
_DATASET_LOCK = threading.Lock()


class Camera1SessionManager:
    """Quản lý khóa độ phân giải `1920×1080` trọn pha cây (0 UVC thrashing)."""

    def __init__(
        self,
        cap_provider: Callable[[], Optional[cv2.VideoCapture]],
        still_width: int = STILL_ARUCO_WIDTH,
        still_height: int = STILL_ARUCO_HEIGHT,
        preview_width: int = FRAME_WIDTH,
        preview_height: int = FRAME_HEIGHT,
    ) -> None:
        self._cap_provider = cap_provider
        self._still_size = (int(still_width), int(still_height))
        self._preview_size = (int(preview_width), int(preview_height))
        self._lock = threading.Lock()
        self._locked_1080 = False

    def is_locked_1080(self) -> bool:
        with self._lock:
            return self._locked_1080

    def lock_still_1080(self) -> bool:
        cap = self._cap_provider()
        if cap is None:
            return False
        with self._lock:
            if self._locked_1080:
                return True
            with _CAP_LOCK:
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(self._still_size[0]))
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(self._still_size[1]))
                for _ in range(2):
                    cap.grab()
            self._locked_1080 = True
            return True

    def unlock_preview_640(self) -> None:
        cap = self._cap_provider()
        with self._lock:
            if not self._locked_1080:
                return
            self._locked_1080 = False
        if cap is not None:
            with _CAP_LOCK:
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(self._preview_size[0]))
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(self._preview_size[1]))

    def capture_burst_frames(self, n_frames: int, interval_s: float) -> list[np.ndarray]:
        cap = self._cap_provider()
        if cap is None:
            return []
        frames: list[np.ndarray] = []
        count = max(1, min(5, int(n_frames)))
        dt = max(0.0, min(0.6, float(interval_s)))
        with self._lock:
            locked = self._locked_1080
        for idx in range(count):
            if idx > 0 and dt > 0.0:
                time.sleep(dt)
            if locked:
                with _CAP_LOCK:
                    ok, frame = cap.read()
                if ok and frame is not None and frame.size > 0:
                    frames.append(frame.copy())
            else:
                got = capture_still_frames(
                    cap=cap,
                    num_frames=1,
                    width=self._still_size[0],
                    height=self._still_size[1],
                )
                if got:
                    frames.append(got[-1])
        return frames


def _save_dataset_capture_ram(
    cam: str,
    category: str,
    frame: np.ndarray,
    meta: dict[str, Any],
) -> dict[str, Any]:
    """Lưu ảnh gốc & metadata JSON vào RAM `/tmp/robot_dataset` (bảo vệ MicroSD)."""
    safe_cat = "".join(ch for ch in str(category) if ch.isalnum() or ch in ("_", "-")).strip() or "A1_tree_fruits"
    safe_cam = "cam2" if str(cam).lower() in ("cam2", "tree", "ov5647") else "cam1"
    ts_ms = int(time.time() * 1000)
    with _DATASET_LOCK:
        target_dir = _DATASET_TMP_DIR / safe_cat
        target_dir.mkdir(parents=True, exist_ok=True)
        img_name = f"{safe_cam}_{ts_ms}.jpg"
        meta_name = f"{safe_cam}_{ts_ms}.json"
        img_path = target_dir / img_name
        meta_path = target_dir / meta_name
        ok_enc, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
        if not ok_enc:
            return {"ok": False, "error": "Không nén được ảnh JPEG."}
        img_path.write_bytes(buf.tobytes())
        full_meta = dict(meta)
        full_meta.update(
            {
                "file": f"{safe_cat}/{img_name}",
                "cam": safe_cam,
                "category": safe_cat,
                "resolution": [int(frame.shape[1]), int(frame.shape[0])],
                "timestamp_ms": ts_ms,
            }
        )
        meta_path.write_text(json.dumps(full_meta, indent=2, ensure_ascii=False), encoding="utf-8")
        total_images = sum(1 for p in _DATASET_TMP_DIR.rglob("*.jpg"))
    return {
        "ok": True,
        "file": f"{safe_cat}/{img_name}",
        "category": safe_cat,
        "cam": safe_cam,
        "resolution": [int(frame.shape[1]), int(frame.shape[0])],
        "total_images": total_images,
        "storage_dir": str(_DATASET_TMP_DIR),
    }


def _build_dataset_zip_bytes() -> tuple[bytes, int]:
    """Đóng gói toàn bộ `/tmp/robot_dataset` thành file zip trong bộ nhớ RAM."""
    buf = io.BytesIO()
    count = 0
    with _DATASET_LOCK:
        with zipfile.ZipFile(buf, "w", compression=zipfile.ZIP_STORED) as zf:
            if _DATASET_TMP_DIR.exists():
                for fpath in sorted(_DATASET_TMP_DIR.rglob("*")):
                    if fpath.is_file():
                        zf.write(fpath, arcname=str(fpath.relative_to(_DATASET_TMP_DIR)))
                        if fpath.suffix.lower() == ".jpg":
                            count += 1
    return buf.getvalue(), count


def _get_dashboard_html() -> bytes:
    global _DASHBOARD_HTML_CACHE
    if _DASHBOARD_HTML_CACHE is None:
        _DASHBOARD_HTML_CACHE = _DASHBOARD_HTML_PATH.read_bytes()
    return _DASHBOARD_HTML_CACHE


_CAP_LOCK = threading.Lock()
_TELEMETRY_LOCK = threading.Lock()
_LATEST_TELEMETRY: dict[str, Any] = {
    "fps": 0.0,
    "resolution": [0, 0],
    "rotation": CAM_PORTRAIT_ROTATION,
    "count": 0,
    "detections": [],
    "timestamp": 0.0,
}
_LATEST_TARGETS_TELEMETRY: dict[str, Any] = {
    "fps": 0.0,
    "resolution": [0, 0],
    "rotation": CAM_PORTRAIT_ROTATION,
    "count": 0,
    "fused_count": 0,
    "fruit_only_count": 0,
    "fruit_count": 0,
    "frame_quality": None,
    "targets": [],
    "timestamp": 0.0,
}


class ArucoConfigController:
    """Quản lý & cập nhật nóng cấu hình ArUco cho cả 2 camera (thread-safe)."""

    def __init__(
        self,
        config_path: Path = DEFAULT_ARUCO_CONFIG_PATH,
        initial_config: Optional[dict[str, dict[str, Any]]] = None,
        aruco_detector=None,
        tree_worker=None,
    ) -> None:
        self._lock = threading.Lock()
        self.config_path = Path(config_path)
        self._config = (
            validate_aruco_config(initial_config)
            if initial_config is not None
            else load_aruco_config(self.config_path)
        )
        self._aruco_detector = aruco_detector
        self._tree_worker = tree_worker

    def bind(self, *, aruco_detector=None, tree_worker=None) -> None:
        with self._lock:
            if aruco_detector is not None:
                self._aruco_detector = aruco_detector
            if tree_worker is not None:
                self._tree_worker = tree_worker

    def get_config(self) -> dict[str, dict[str, Any]]:
        with self._lock:
            return {
                "cam1_fruit": dict(self._config["cam1_fruit"]),
                "cam2_tree": dict(self._config["cam2_tree"]),
            }

    def get_payload(self) -> dict[str, Any]:
        return {
            "ok": True,
            "config": self.get_config(),
            "defaults": default_aruco_config(),
            "supported_dicts": list(SUPPORTED_ARUCO_DICTS),
            "config_path": str(self.config_path),
        }

    def apply_update(self, body: dict[str, Any]) -> dict[str, Any]:
        if not isinstance(body, dict):
            return {"ok": False, "http_status": 400, "error": "JSON body phải là object."}

        reset_defaults = bool(body.get("reset_defaults", False))
        with self._lock:
            base = self._config
            try:
                if reset_defaults:
                    candidate = default_aruco_config()
                else:
                    if "cam1_fruit" not in body and "cam2_tree" not in body:
                        raise ValueError("Cần truyền 'cam1_fruit', 'cam2_tree' hoặc 'reset_defaults: true'.")
                    candidate = validate_aruco_config(body, base=base)
            except ValueError as exc:
                return {"ok": False, "http_status": 400, "error": str(exc)}

            cam1_det = self._aruco_detector
            cam2_wrk = self._tree_worker
            if cam1_det is not None:
                cam1_det.update_config(candidate["cam1_fruit"])
            if cam2_wrk is not None:
                cam2_wrk.update_aruco_config(candidate["cam2_tree"])

            try:
                saved = save_aruco_config(candidate, self.config_path)
            except OSError as exc:
                return {
                    "ok": False,
                    "http_status": 500,
                    "error": f"Không ghi được {self.config_path}: {exc}",
                }
            self._config = saved

        msg = (
            "Đã khôi phục chuẩn PDF (DICT_4X4_100: Trái 15mm ID 10-99, Cây 75mm ID 1-6) và áp dụng ngay."
            if reset_defaults
            else "Đã lưu & áp dụng thông số ArUco cho cả 2 camera (không cần khởi động lại)."
        )
        return {
            "ok": True,
            "http_status": 200,
            "reset_defaults": reset_defaults,
            "message": msg,
            "config": self.get_config(),
            "defaults": default_aruco_config(),
            "supported_dicts": list(SUPPORTED_ARUCO_DICTS),
            "config_path": str(self.config_path),
        }


class CameraPoseConfigController:
    """Quản lý & cập nhật nóng độ cao `Z_cam`, góc đặt & tham số Motion-Stereo (thread-safe)."""

    def __init__(
        self,
        config_path: Path = DEFAULT_CAMERA_POSE_CONFIG_PATH,
        initial_config: Optional[dict[str, Any]] = None,
        scan_pipeline=None,
        aruco_detector=None,
        fusion_engine=None,
        fsm_controller=None,
    ) -> None:
        self._lock = threading.Lock()
        self.config_path = Path(config_path)
        self._config = (
            validate_camera_pose_config(initial_config)
            if initial_config is not None
            else load_camera_pose_config(self.config_path)
        )
        self._scan_pipeline = scan_pipeline
        self._aruco_detector = aruco_detector
        self._fusion_engine = fusion_engine
        self._fsm_controller = fsm_controller

    def bind(
        self,
        *,
        scan_pipeline=None,
        aruco_detector=None,
        fusion_engine=None,
        fsm_controller=None,
    ) -> None:
        with self._lock:
            if scan_pipeline is not None:
                self._scan_pipeline = scan_pipeline
            if aruco_detector is not None:
                self._aruco_detector = aruco_detector
            if fusion_engine is not None:
                self._fusion_engine = fusion_engine
            if fsm_controller is not None:
                self._fsm_controller = fsm_controller

    def get_config(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._config)

    def get_payload(self) -> dict[str, Any]:
        return {
            "ok": True,
            "config": self.get_config(),
            "defaults": default_camera_pose_config(),
            "valid_rotations": list(VALID_ROTATIONS),
            "config_path": str(self.config_path),
        }

    def apply_update(self, body: dict[str, Any]) -> dict[str, Any]:
        if not isinstance(body, dict):
            return {"ok": False, "http_status": 400, "error": "JSON body phải là object."}

        reset_defaults = bool(body.get("reset_defaults", False))
        with self._lock:
            try:
                candidate = (
                    default_camera_pose_config()
                    if reset_defaults
                    else validate_camera_pose_config(body, base=self._config)
                )
            except ValueError as exc:
                return {"ok": False, "http_status": 400, "error": str(exc)}

            try:
                saved = save_camera_pose_config(candidate, self.config_path)
            except OSError as exc:
                return {
                    "ok": False,
                    "http_status": 500,
                    "error": f"Không ghi được {self.config_path}: {exc}",
                }

            self._config = saved
            pipe = self._scan_pipeline
            ar_det = self._aruco_detector
            fus = self._fusion_engine
            fsm_ctrl = self._fsm_controller

        if fsm_ctrl is not None and hasattr(fsm_ctrl, "update_tree_config"):
            fsm_ctrl.update_tree_config(saved)

        if pipe is not None:
            pipe.update_camera_pose(saved)
        else:
            from vision_config import camera_pose_to_matrix

            t_cam = camera_pose_to_matrix(saved)
            rot = str(saved["portrait_rotation"])
            if ar_det is not None:
                ar_det.update_extrinsics(t_cam, portrait_rotation=rot)
            if fus is not None:
                fus.aruco_detector.update_extrinsics(t_cam, portrait_rotation=rot)
                fus.fruit_detector.update_extrinsics(t_cam, portrait_rotation=rot)

        msg = (
            f"Đã khôi phục vị trí camera mặc định (Z={saved['z_mm']:.0f} mm, pitch={saved['pitch_deg']:.1f}°)."
            if reset_defaults
            else f"Đã lưu & áp dụng vị trí camera (Z={saved['z_mm']:.0f} mm, pitch={saved['pitch_deg']:.1f}°)."
        )
        return {
            "ok": True,
            "http_status": 200,
            "reset_defaults": reset_defaults,
            "message": msg,
            "config": self.get_config(),
            "defaults": default_camera_pose_config(),
            "valid_rotations": list(VALID_ROTATIONS),
            "config_path": str(self.config_path),
        }


def evaluate_camera_health(
    opened: bool,
    consecutive_fails: int,
    ema_fps: float,
    min_stable_fps: float,
    max_consecutive_fails: int,
    started_at: float,
    grace_s: float = 3.0,
    now: Optional[float] = None,
) -> CamStatus:
    """Đánh giá trạng thái ổn định camera (`INIT`, `OK`, `UNSTABLE`, `FAIL`)."""
    cur = time.monotonic() if now is None else now
    if consecutive_fails >= max_consecutive_fails:
        return CamStatus.FAIL
    if not opened:
        return CamStatus.INIT if ((cur - started_at) < grace_s and consecutive_fails == 0) else CamStatus.FAIL
    if consecutive_fails > 0:
        return CamStatus.UNSTABLE
    if ema_fps <= 0.0 and (cur - started_at) < grace_s:
        return CamStatus.INIT
    return CamStatus.UNSTABLE if ema_fps < min_stable_fps else CamStatus.OK


def _to_ascii_hud(text: str) -> str:
    replaced = str(text).replace("đ", "d").replace("Đ", "D")
    return unicodedata.normalize("NFKD", replaced).encode("ascii", "ignore").decode("ascii")


def make_status_placeholder_frame(
    title: str,
    detail: str,
    width: int = 640,
    height: int = 480,
) -> np.ndarray:
    """Tạo khung hình cảnh báo khi camera chưa kết nối hoặc bị rớt (không ghi đĩa)."""
    w, h = max(320, int(width)), max(240, int(height))
    canvas = np.full((h, w, 3), (30, 20, 18), dtype=np.uint8)
    cv2.rectangle(canvas, (10, 10), (w - 11, h - 11), (0, 69, 255), 3)
    font = cv2.FONT_HERSHEY_SIMPLEX
    title_text = _to_ascii_hud(title)[:48]
    detail_text = _to_ascii_hud(detail)[:64]

    (tw, _), _ = cv2.getTextSize(title_text, font, 0.78, 2)
    tx, ty = max(20, (w - tw) // 2), max(60, h // 2 - 14)
    cv2.putText(canvas, title_text, (tx, ty), font, 0.78, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(canvas, title_text, (tx, ty), font, 0.78, (68, 68, 239), 2, cv2.LINE_AA)

    (dw, _), _ = cv2.getTextSize(detail_text, font, 0.5, 1)
    cv2.putText(canvas, detail_text, (max(20, (w - dw) // 2), min(h - 40, ty + 36)), font, 0.5, (203, 213, 225), 1, cv2.LINE_AA)
    cv2.putText(canvas, "ROBOT HARVESTER | DUAL ARUCO | AUTO-RECONNECT 3.0s", (16, h - 18), font, 0.44, (148, 163, 184), 1, cv2.LINE_AA)
    return canvas


def get_capture_backend() -> int:
    if sys.platform.startswith("linux"):
        return cv2.CAP_V4L2
    if sys.platform.startswith("win"):
        return cv2.CAP_DSHOW
    return cv2.CAP_ANY


def _decode_fourcc(fourcc_val: float) -> str:
    code = int(fourcc_val)
    if code <= 0:
        return "UNKNOWN"
    chars = [chr((code >> (8 * i)) & 0xFF) for i in range(4)]
    return "".join(c if 32 <= ord(c) < 127 else "?" for c in chars)


def _resolve_v4l2_device(source: Union[int, str]) -> Optional[str]:
    if not sys.platform.startswith("linux"):
        return None
    if isinstance(source, int):
        return f"/dev/video{source}"
    s = str(source)
    return f"/dev/video{s}" if s.isdigit() else s


_NON_USB_V4L2_KEYWORDS = ("unicam", "bcm2835", "rpi-hevc", "pispbe", "rp1-cfe", "csi")


def _is_non_usb_v4l2_device(dev_path: str) -> bool:
    if not sys.platform.startswith("linux"):
        return False
    video_name = os.path.basename(os.path.realpath(dev_path))
    try:
        with open(f"/sys/class/video4linux/{video_name}/name", "r", encoding="utf-8", errors="ignore") as f:
            dev_name = f.read().strip().lower()
    except OSError:
        return False
    return any(kw in dev_name for kw in _NON_USB_V4L2_KEYWORDS)


def resolve_usb_camera_source(source: Union[int, str]) -> Union[int, str]:
    """Tự động chọn node USB UVC (Logitech C930), tránh mở nhầm /dev/video0 của CSI unicam."""
    if not sys.platform.startswith("linux"):
        return 0 if str(source).lower() == "auto" else source

    is_auto = str(source).lower() == "auto"
    is_video0 = source in (0, "0", "/dev/video0")
    if not is_auto and (not is_video0 or not _is_non_usb_v4l2_device("/dev/video0")):
        return source

    by_id = [p for p in sorted(glob.glob("/dev/v4l/by-id/*-video-index0")) if not _is_non_usb_v4l2_device(p)]
    if by_id:
        for p in by_id:
            if any(kw in p.lower() for kw in ("c930", "c93", "logitech", "046d")):
                return p
        return by_id[0]

    video_nodes: list[tuple[int, str]] = []
    for sys_path in glob.glob("/sys/class/video4linux/video*"):
        suffix = os.path.basename(sys_path)[len("video"):]
        if suffix.isdigit():
            video_nodes.append((int(suffix), f"/dev/video{suffix}"))
    for idx_num, dev_path in sorted(video_nodes, key=lambda item: item[0]):
        if _is_non_usb_v4l2_device(dev_path):
            continue
        try:
            with open(f"/sys/class/video4linux/video{idx_num}/index", "r", encoding="utf-8", errors="ignore") as f:
                if f.read().strip() != "0":
                    continue
        except OSError:
            pass
        return dev_path

    raise RuntimeError("Không tìm thấy Webcam USB UVC (Logitech C930); tránh mở nhầm /dev/video0 (unicam CSI).")


def _apply_v4l2_cli_controls(
    source: Union[int, str],
    disable_autofocus: bool,
    fixed_focus: int,
    disable_auto_exposure: bool,
    fixed_exposure: int,
) -> None:
    v4l2_bin = shutil.which("v4l2-ctl")
    dev = _resolve_v4l2_device(source)
    if not v4l2_bin or not dev:
        return
    ctrls: list[str] = []
    if disable_autofocus:
        ctrls.extend(("focus_automatic_continuous=0", f"focus_absolute={int(fixed_focus)}"))
    if disable_auto_exposure:
        ctrls.extend(("auto_exposure=1", f"exposure_time_absolute={int(fixed_exposure)}"))
    if ctrls:
        subprocess.run(
            [v4l2_bin, "-d", dev, f"--set-ctrl={','.join(ctrls)}"],
            check=False,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )


def _apply_camera_controls(
    cap: cv2.VideoCapture,
    source: Union[int, str],
    disable_autofocus: bool,
    fixed_focus: int,
    disable_auto_exposure: bool = DISABLE_AUTO_EXPOSURE,
    fixed_exposure: int = FIXED_EXPOSURE_VALUE,
) -> None:
    if disable_autofocus:
        cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
        cap.set(cv2.CAP_PROP_FOCUS, float(fixed_focus))
    if disable_auto_exposure:
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1.0 if sys.platform.startswith("linux") else 0.0)
        cap.set(cv2.CAP_PROP_EXPOSURE, float(fixed_exposure))
    _apply_v4l2_cli_controls(source, disable_autofocus, fixed_focus, disable_auto_exposure, fixed_exposure)


_ACTIVE_CAMERA_SOURCE: Optional[Union[int, str]] = None


def open_camera(
    source: Union[int, str] = CAMERA_SOURCE,
    width: int = FRAME_WIDTH,
    height: int = FRAME_HEIGHT,
    fps: int = TARGET_FPS,
    disable_autofocus: bool = DISABLE_AUTOFOCUS,
    fixed_focus: int = FIXED_FOCUS_VALUE,
    buffer_size: int = CAPTURE_BUFFER_SIZE,
    disable_auto_exposure: bool = DISABLE_AUTO_EXPOSURE,
    fixed_exposure: int = FIXED_EXPOSURE_VALUE,
) -> cv2.VideoCapture:
    global _ACTIVE_CAMERA_SOURCE
    resolved = resolve_usb_camera_source(source)
    _ACTIVE_CAMERA_SOURCE = resolved
    backend = get_capture_backend()
    cap = cv2.VideoCapture(resolved, backend)
    if not cap.isOpened():
        cap.release()
        raise RuntimeError(f"Không thể mở camera '{resolved}' qua backend={backend}.")

    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(width))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(height))
    cap.set(cv2.CAP_PROP_FPS, float(fps))
    cap.set(cv2.CAP_PROP_BUFFERSIZE, float(buffer_size))
    _apply_camera_controls(cap, resolved, disable_autofocus, fixed_focus, disable_auto_exposure, fixed_exposure)
    for _ in range(2):
        cap.read()
    _apply_camera_controls(cap, resolved, disable_autofocus, fixed_focus, disable_auto_exposure, fixed_exposure)

    print(
        f"[CAMERA] source={resolved} | FOURCC={_decode_fourcc(cap.get(cv2.CAP_PROP_FOURCC))} | "
        f"{int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))} @ "
        f"{cap.get(cv2.CAP_PROP_FPS):.1f} FPS | autofocus={cap.get(cv2.CAP_PROP_AUTOFOCUS)} | "
        f"focus={cap.get(cv2.CAP_PROP_FOCUS)}",
        flush=True,
    )
    return cap


def capture_still_frames(
    cap: cv2.VideoCapture,
    num_frames: int = STILL_STABILIZE_FRAMES,
    width: int = STILL_ARUCO_WIDTH,
    height: int = STILL_ARUCO_HEIGHT,
    disable_autofocus: bool = DISABLE_AUTOFOCUS,
    fixed_focus: int = FIXED_FOCUS_VALUE,
    flush_frames: int = 3,
    restore_preview: bool = True,
    source: Union[int, str] = CAMERA_SOURCE,
    disable_auto_exposure: bool = DISABLE_AUTO_EXPOSURE,
    fixed_exposure: int = FIXED_EXPOSURE_VALUE,
) -> list[np.ndarray]:
    """Chụp chuỗi `num_frames` khung hình tĩnh (1920x1080) an toàn đa luồng."""
    frames: list[np.ndarray] = []
    effective_source: Union[int, str] = source
    if isinstance(effective_source, str) and effective_source.strip().lower() == "auto":
        effective_source = _ACTIVE_CAMERA_SOURCE if _ACTIVE_CAMERA_SOURCE is not None else resolve_usb_camera_source(effective_source)

    with _CAP_LOCK:
        prev_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        prev_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        need_switch = (prev_w != width) or (prev_h != height)
        if need_switch:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(width))
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(height))
            _apply_camera_controls(cap, effective_source, disable_autofocus, fixed_focus, disable_auto_exposure, fixed_exposure)
        for _ in range(max(1, flush_frames)):
            cap.read()
        for _ in range(max(1, num_frames)):
            ok, frame = cap.read()
            if ok and frame is not None:
                frames.append(frame)
        if need_switch and restore_preview:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(prev_w))
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(prev_h))
            _apply_camera_controls(cap, effective_source, disable_autofocus, fixed_focus, disable_auto_exposure, fixed_exposure)
    return frames


def capture_and_detect_still(
    cap: cv2.VideoCapture,
    detector=None,
    num_frames: int = STILL_STABILIZE_FRAMES,
    allowed_ids=None,
    width: int = STILL_ARUCO_WIDTH,
    height: int = STILL_ARUCO_HEIGHT,
):
    if detector is None:
        detector = _get_preview_detector()
    frames = capture_still_frames(cap=cap, num_frames=num_frames, width=width, height=height)
    if not frames:
        return [], None
    detections = detector.detect_multi_frame(frames, allowed_ids=allowed_ids, apply_portrait_rotation=True)
    return detections, rotate_frame(frames[-1], detector.portrait_rotation)


def capture_and_fuse_still(
    cap: cv2.VideoCapture,
    engine=None,
    num_frames: int = STILL_STABILIZE_FRAMES,
    allowed_ids=None,
    width: int = STILL_ARUCO_WIDTH,
    height: int = STILL_ARUCO_HEIGHT,
):
    from fruit_detector import analyze_frame_quality

    if engine is None:
        engine = _get_fusion_engine()
    frames = capture_still_frames(cap=cap, num_frames=num_frames, width=width, height=height)
    if not frames:
        return [], [], [], analyze_frame_quality(None), None
    targets, marker_dets, fruit_dets, fq = engine.detect_and_fuse_multi_frame(
        frames, allowed_ids=allowed_ids, apply_portrait_rotation=True
    )
    return targets, marker_dets, fruit_dets, fq, rotate_frame(frames[-1], engine.aruco_detector.portrait_rotation)


_ARUCO_DETECTOR = None
_FUSION_ENGINE = None
_FRUIT_DETECTOR = None
_LAST_FRAME_QUALITY = None


def _get_preview_detector(
    cam1_cfg: Optional[dict[str, Any]] = None,
    portrait_rotation: str = CAM_PORTRAIT_ROTATION,
):
    global _ARUCO_DETECTOR
    if _ARUCO_DETECTOR is None:
        from aruco_detector import ArucoDetector

        cfg = cam1_cfg if cam1_cfg is not None else load_aruco_config()["cam1_fruit"]
        _ARUCO_DETECTOR = ArucoDetector(
            dict_name=cfg["dict_name"],
            marker_size_mm=cfg["marker_size_mm"],
            id_min=cfg["id_min"],
            id_max=cfg["id_max"],
            corner_win_size=cfg["corner_win_size"],
            min_marker_perimeter_rate=cfg["min_marker_perimeter_rate"],
            error_correction_rate=cfg["error_correction_rate"],
            max_reproj_error_px=cfg["max_reproj_error_px"],
            portrait_rotation=portrait_rotation,
        )
    return _ARUCO_DETECTOR


def _get_fusion_engine(portrait_rotation: str = CAM_PORTRAIT_ROTATION, detector=None):
    global _FUSION_ENGINE
    from vision_fusion import VisionFusionEngine

    if detector is not None:
        if _FUSION_ENGINE is not None and _FUSION_ENGINE.aruco_detector is detector:
            return _FUSION_ENGINE
        return VisionFusionEngine(aruco_detector=detector)
    if _FUSION_ENGINE is None:
        _FUSION_ENGINE = VisionFusionEngine(
            aruco_detector=_get_preview_detector(portrait_rotation=portrait_rotation)
        )
    return _FUSION_ENGINE


def _get_fruit_detector(portrait_rotation: str = CAM_PORTRAIT_ROTATION):
    global _FRUIT_DETECTOR
    if _FRUIT_DETECTOR is None:
        from fruit_detector import FruitDetector

        _FRUIT_DETECTOR = FruitDetector(portrait_rotation=portrait_rotation)
    return _FRUIT_DETECTOR


def detection_to_dict(det) -> dict[str, Any]:
    """Chuyển `ArucoDetection` thành dictionary tuần tự hóa JSON."""
    return {
        "marker_id": int(det.marker_id),
        "dict_name": det.dict_name,
        "fruit_origin": det.fruit_origin,
        "in_workspace": bool(det.in_workspace),
        "lift_reachable": bool(det.lift_reachable),
        "reproj_error_px": round(float(det.reproj_error_px), 3),
        "samples_used": int(det.samples_used),
        "distance_cam_mm": round(float(det.distance_cam_mm), 2),
        "radial_arm_xy_mm": round(float(det.radial_arm_xy_mm), 2),
        "tvec_cam_mm": [round(float(v), 2) for v in det.tvec_mm],
        "fruit_cam_mm": [round(float(v), 2) for v in det.fruit_cam_mm],
        "fruit_robot_mm": [round(float(v), 2) for v in det.fruit_robot_mm],
        "fruit_arm_mm": [round(float(v), 2) for v in det.fruit_arm_mm],
        "ik_angles_deg": (
            [round(float(v), 2) for v in det.ik_angles_deg] if det.ik_angles_deg is not None else None
        ),
    }


def _draw_text_with_outline(
    frame,
    text: str,
    origin: tuple[int, int],
    font_scale: float = 0.6,
    color: tuple[int, int, int] = (0, 255, 0),
    thickness: int = 2,
) -> None:
    font = cv2.FONT_HERSHEY_SIMPLEX
    cv2.putText(frame, text, origin, font, font_scale, (0, 0, 0), thickness + 2, cv2.LINE_AA)
    cv2.putText(frame, text, origin, font, font_scale, color, thickness, cv2.LINE_AA)


def process_frame(
    frame,
    fps: float = 0.0,
    detector=None,
    portrait_rotation: Optional[str] = None,
    enable_aruco: bool = ENABLE_ARUCO_PREVIEW,
    enable_fruit: bool = ENABLE_FRUIT_PREVIEW,
    fusion_engine=None,
    fruit_scale: float = FRUIT_PREVIEW_DOWNSCALE,
    enable_circle_verify: bool = ENABLE_CIRCLE_VERIFY_PREVIEW,
    compute_quality: bool = True,
    live_yolo_worker=None,
):
    """Xoay ảnh, nhận diện thuần ArUco (+ Circle ROI / CIE Lab tùy chọn) và vẽ overlay tối giản."""
    global _LAST_FRAME_QUALITY
    if frame is None or frame.size == 0:
        return frame

    rot = portrait_rotation if portrait_rotation is not None else (
        fusion_engine.aruco_detector.portrait_rotation
        if fusion_engine is not None
        else (detector.portrait_rotation if detector is not None else CAM_PORTRAIT_ROTATION)
    )
    work = rotate_frame(frame, rot)
    height, width = work.shape[:2]
    cx, cy = width // 2, height // 2

    from fruit_detector import analyze_frame_quality, draw_fruits
    from vision_fusion import (
        build_targets_from_markers_with_circle_verify,
        draw_aruco_circle_overlay,
        frame_quality_to_dict,
        harvest_target_to_dict,
    )

    detections, fruit_detections, targets = [], [], []
    frame_quality = None

    try:
        if enable_aruco and enable_fruit:
            eng = fusion_engine if fusion_engine is not None else _get_fusion_engine(portrait_rotation=rot, detector=detector)
            targets, detections, fruit_detections, frame_quality = eng.detect_and_fuse(
                work, apply_portrait_rotation=False, fruit_scale=fruit_scale
            )
            _LAST_FRAME_QUALITY = frame_quality
            eng.draw_fused_overlay(work, targets, detections, fruit_detections, frame_quality, draw_quality_hud=False)
        elif enable_aruco:
            if compute_quality or _LAST_FRAME_QUALITY is None:
                _LAST_FRAME_QUALITY = analyze_frame_quality(work)
            frame_quality = _LAST_FRAME_QUALITY
            det_obj = detector if detector is not None else _get_preview_detector(portrait_rotation=rot)
            detections = det_obj.detect(work, apply_portrait_rotation=False)
            if detections:
                targets = build_targets_from_markers_with_circle_verify(
                    work, detections, det_obj, enable_circle_verify=enable_circle_verify
                )
                if enable_circle_verify:
                    draw_aruco_circle_overlay(work, targets, detections, det_obj)
                else:
                    det_obj.draw_detections(work, detections, draw_axes=True)
        elif enable_fruit:
            frame_quality = analyze_frame_quality(work)
            _LAST_FRAME_QUALITY = frame_quality
            fruit_detections = _get_fruit_detector(portrait_rotation=rot).detect(
                work, apply_portrait_rotation=False, depth_scale=fruit_scale
            )
            if fruit_detections:
                draw_fruits(work, fruit_detections)
        else:
            if compute_quality or _LAST_FRAME_QUALITY is None:
                _LAST_FRAME_QUALITY = analyze_frame_quality(work)
            frame_quality = _LAST_FRAME_QUALITY
    except Exception as exc:
        if frame_quality is None:
            frame_quality = analyze_frame_quality(work)
            _LAST_FRAME_QUALITY = frame_quality
        _draw_text_with_outline(work, _to_ascii_hud(f"VISION ERR: {exc}")[:60], (12, 56), font_scale=0.48, color=(0, 0, 255))

    if live_yolo_worker is not None:
        try:
            live_yolo_worker.submit_frame(work)
            live_yolo_worker.draw_overlay(work)
        except Exception:
            pass

    fq_dict = frame_quality_to_dict(frame_quality) if frame_quality is not None else None
    now_ts = time.time()
    with _TELEMETRY_LOCK:
        _LATEST_TELEMETRY.update(
            {
                "fps": round(float(fps), 2),
                "resolution": [int(width), int(height)],
                "rotation": rot,
                "count": len(detections),
                "detections": [detection_to_dict(d) for d in detections],
                "timestamp": now_ts,
            }
        )
        _LATEST_TARGETS_TELEMETRY.update(
            {
                "fps": round(float(fps), 2),
                "resolution": [int(width), int(height)],
                "rotation": rot,
                "count": len(targets),
                "fused_count": sum(1 for t in targets if t.source == "fused"),
                "fruit_only_count": sum(1 for t in targets if t.source == "fruit_only"),
                "fruit_count": len(fruit_detections),
                "frame_quality": fq_dict,
                "targets": [harvest_target_to_dict(t) for t in targets],
                "timestamp": now_ts,
            }
        )

    cv2.line(work, (cx - 16, cy), (cx + 16, cy), (0, 255, 255), 1, cv2.LINE_AA)
    cv2.line(work, (cx, cy - 16), (cx, cy + 16), (0, 255, 255), 1, cv2.LINE_AA)
    cv2.circle(work, (cx, cy), 4, (0, 0, 255), 1, cv2.LINE_AA)
    _draw_text_with_outline(work, "Camera 1", (12, 28), font_scale=0.58, color=(0, 255, 0))
    return work


class FrameBuffer:
    """Thread-safe container holding the latest JPEG-encoded frame for MJPEG clients."""

    def __init__(self) -> None:
        self._condition = threading.Condition()
        self._stop_event = threading.Event()
        self._jpeg_bytes: Optional[bytes] = None
        self._frame_id: int = 0
        self._client_count: int = 0

    @property
    def has_clients(self) -> bool:
        with self._condition:
            return self._client_count > 0

    @property
    def is_stopped(self) -> bool:
        return self._stop_event.is_set()

    def add_client(self) -> None:
        with self._condition:
            self._client_count += 1

    def remove_client(self) -> None:
        with self._condition:
            if self._client_count > 0:
                self._client_count -= 1

    def update(self, jpeg_bytes: bytes) -> None:
        with self._condition:
            self._jpeg_bytes = jpeg_bytes
            self._frame_id += 1
            self._condition.notify_all()

    def wait_for_frame(self, last_id: int, timeout: float = 1.0) -> tuple[int, Optional[bytes]]:
        with self._condition:
            self._condition.wait_for(
                lambda: self._stop_event.is_set() or self._frame_id != last_id, timeout=timeout
            )
            if self._stop_event.is_set() or self._jpeg_bytes is None or self._frame_id == last_id:
                return last_id, None
            return self._frame_id, self._jpeg_bytes

    def stop(self) -> None:
        with self._condition:
            self._stop_event.set()
            self._condition.notify_all()


class ThreadedHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True
    request_queue_size = 64

    def handle_error(self, request, client_address) -> None:
        exc = sys.exc_info()[1]
        if isinstance(
            exc,
            (
                ConnectionResetError,
                BrokenPipeError,
                ConnectionAbortedError,
                TimeoutError,
                socket.timeout,
            ),
        ):
            return
        super().handle_error(request, client_address)


class DualStackHTTPServer(ThreadedHTTPServer):
    address_family = socket.AF_INET6

    def server_bind(self) -> None:
        try:
            self.socket.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 0)
        except OSError:
            pass
        super().server_bind()


def _default_tree_payload() -> dict[str, Any]:
    cfg = default_aruco_config()["cam2_tree"]
    return {
        "status": "INIT",
        "status_code": int(CamStatus.INIT),
        "fps": 0.0,
        "mean_luma": 0.0,
        "exposure_mode": "auto",
        "consecutive_fails": 0,
        "tree_id": 0,
        "last_text": None,
        "active_count": 0,
        "detections": [],
        "last_seen_age_s": None,
        "dict_name": cfg["dict_name"],
        "marker_size_mm": cfg["marker_size_mm"],
        "id_min": cfg["id_min"],
        "id_max": cfg["id_max"],
        "confirm_frames": cfg["confirm_frames"],
        "aruco_config": cfg,
        "source": "auto",
        "backend": "none",
        "last_error": None,
    }


_LATEST_SCAN_LOCK = threading.Lock()
_LATEST_SCAN_JPEG: bytes = b""
_LATEST_SCAN_RESULT: dict[str, Any] = {
    "ok": False,
    "mode": "none",
    "targets_count": 0,
    "targets": [],
    "steps": [],
    "has_snapshot": False,
    "camera_pose": default_camera_pose_config(),
    "timestamp": 0.0,
}


class LiveYoloOverlayWorker:
    """Thread nền chạy `fruit_yolo.onnx` không chặn luồng MJPEG Camera 1.

    Tự động tạm dừng khi `match_active == 1`, không có client xem hoặc Camera 1 đang
    chụp tĩnh `1920×1080`. Dùng chung `infer_lock` với `_handle_scan_trigger` để
    không gọi `onnxruntime` đồng thời từ 2 luồng (tránh race `_last_letterbox`).
    """

    def __init__(
        self,
        scan_pipeline,
        *,
        match_locked_provider: Callable[[], bool] = lambda: False,
        has_clients_provider: Callable[[], bool] = lambda: True,
        is_still_locked_provider: Callable[[], bool] = lambda: False,
        min_interval_s: float = 0.75,
        max_age_s: float = 4.0,
        enabled: bool = True,
    ) -> None:
        self._pipeline = scan_pipeline
        self._match_locked_provider = match_locked_provider
        self._has_clients_provider = has_clients_provider
        self._is_still_locked_provider = is_still_locked_provider
        self._min_interval_s = float(min_interval_s)
        self._max_age_s = float(max_age_s)

        self.infer_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._frame_lock = threading.Lock()
        self._result_lock = threading.Lock()
        self._enabled = bool(enabled)
        self._pending_frame: Optional[np.ndarray] = None
        self._pending_seq: int = 0
        self._done_seq: int = 0
        self._inferring: bool = False
        self._detections: list[dict[str, Any]] = []
        self._last_infer_ms: float = 0.0
        self._last_ts: float = 0.0
        self._last_error: Optional[str] = None
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._loop, name="live-yolo-overlay", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def is_enabled(self) -> bool:
        with self._state_lock:
            return self._enabled

    def set_enabled(self, flag: bool) -> dict[str, Any]:
        with self._state_lock:
            self._enabled = bool(flag)
        if not self._enabled:
            with self._frame_lock:
                self._pending_frame = None
        return self.get_status()

    def _safe_call(self, fn: Callable[[], bool]) -> bool:
        try:
            return bool(fn())
        except Exception:
            return False

    def submit_frame(self, work_bgr: Optional[np.ndarray]) -> None:
        if work_bgr is None or work_bgr.size == 0:
            return
        if not self.is_enabled():
            return
        if self._safe_call(self._match_locked_provider):
            return
        if not self._safe_call(self._has_clients_provider):
            return
        if self._safe_call(self._is_still_locked_provider):
            return
        yolo_det = getattr(self._pipeline, "yolo_detector", None) if self._pipeline is not None else None
        if yolo_det is None or not yolo_det.is_loaded:
            return
        if self._inferring:
            return
        with self._frame_lock:
            self._pending_frame = work_bgr.copy()
            self._pending_seq += 1

    def _loop(self) -> None:
        from fruit_detector import refine_fruit_centroid_opencv

        last_run_t = 0.0
        while not self._stop_event.is_set():
            if (
                not self.is_enabled()
                or self._safe_call(self._match_locked_provider)
                or not self._safe_call(self._has_clients_provider)
                or self._safe_call(self._is_still_locked_provider)
            ):
                self._stop_event.wait(timeout=0.15)
                continue

            yolo_det = getattr(self._pipeline, "yolo_detector", None) if self._pipeline is not None else None
            if yolo_det is None or not yolo_det.is_loaded:
                self._stop_event.wait(timeout=0.3)
                continue

            now_m = time.monotonic()
            if (now_m - last_run_t) < self._min_interval_s:
                self._stop_event.wait(timeout=0.05)
                continue

            with self._frame_lock:
                if self._pending_frame is None or self._pending_seq == self._done_seq:
                    frame = None
                    seq = self._done_seq
                else:
                    frame = self._pending_frame
                    self._pending_frame = None
                    seq = self._pending_seq

            if frame is None:
                self._stop_event.wait(timeout=0.05)
                continue

            self._inferring = True
            t0 = time.perf_counter()
            try:
                with self.infer_lock:
                    raw_dets = yolo_det.detect(frame, apply_portrait_rotation=False)
                fh, fw = frame.shape[:2]
                fw_f, fh_f = max(1.0, float(fw)), max(1.0, float(fh))
                items: list[dict[str, Any]] = []
                for d in raw_dets:
                    bx, by, bw, bh = d.bbox_xywh
                    (cu, cv_y), _rad, refined = refine_fruit_centroid_opencv(
                        frame, d.bbox_xywh, fruit_class=d.fruit_color
                    )
                    items.append(
                        {
                            "fruit_class": str(d.fruit_color),
                            "confidence": round(float(d.confidence), 3),
                            "bbox_norm": [bx / fw_f, by / fh_f, bw / fw_f, bh / fh_f],
                            "center_norm": [cu / fw_f, cv_y / fh_f],
                            "refined": bool(refined),
                        }
                    )
                infer_ms = (time.perf_counter() - t0) * 1000.0
                with self._result_lock:
                    self._detections = items
                    self._last_infer_ms = infer_ms
                    self._last_ts = time.time()
                    self._last_error = None
                self._done_seq = seq
                last_run_t = time.monotonic()
            except Exception as exc:
                with self._result_lock:
                    self._last_error = str(exc)
                self._stop_event.wait(timeout=0.25)
            finally:
                self._inferring = False

    def draw_overlay(self, frame_bgr: np.ndarray) -> dict[str, Any]:
        if frame_bgr is None or frame_bgr.size == 0:
            return {"count": 0, "status": "empty"}
        h, w = frame_bgr.shape[:2]
        match_paused = self._safe_call(self._match_locked_provider)
        enabled = self.is_enabled()
        yolo_det = getattr(self._pipeline, "yolo_detector", None) if self._pipeline is not None else None
        model_loaded = bool(yolo_det is not None and yolo_det.is_loaded)

        with self._result_lock:
            dets = list(self._detections)
            infer_ms = float(self._last_infer_ms)
            ts = float(self._last_ts)

        now = time.time()
        age_s = (now - ts) if ts > 0.0 else 9999.0
        drawn_count = 0

        if not enabled:
            hud_text = "AI: OFF"
            hud_color = (148, 163, 184)
        elif match_paused:
            hud_text = "AI: PAUSED (MATCH)"
            hud_color = (0, 215, 255)
        elif not model_loaded:
            hud_text = "AI: NO MODEL"
            hud_color = (0, 120, 255)
        else:
            if age_s <= self._max_age_s:
                for item in dets:
                    bx_n, by_n, bw_n, bh_n = item["bbox_norm"]
                    cx_n, cy_n = item["center_norm"]
                    x1 = max(0, min(w - 1, int(round(bx_n * w))))
                    y1 = max(0, min(h - 1, int(round(by_n * h))))
                    x2 = max(0, min(w - 1, int(round((bx_n + bw_n) * w))))
                    y2 = max(0, min(h - 1, int(round((by_n + bh_n) * h))))
                    cx_px = max(0, min(w - 1, int(round(cx_n * w))))
                    cy_px = max(0, min(h - 1, int(round(cy_n * h))))
                    cv2.rectangle(frame_bgr, (x1, y1), (x2, y2), (0, 255, 0), 2)
                    cv2.circle(frame_bgr, (cx_px, cy_px), 3, (0, 255, 255), -1, cv2.LINE_AA)
                    label = _to_ascii_hud(f"{item['fruit_class']} {item['confidence']:.2f}")
                    ty = max(16, y1 - 6)
                    cv2.putText(frame_bgr, label, (x1, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
                    cv2.putText(frame_bgr, label, (x1, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1, cv2.LINE_AA)
                    drawn_count += 1
            backend_tag = "ncnn" if getattr(yolo_det, "backend_name", "") == "ncnn" else ("ort" if getattr(yolo_det, "backend_name", "") == "onnxruntime" else "ai")
            if infer_ms > 0.0:
                hud_text = f"AI[{backend_tag}]: fruit({drawn_count}) {infer_ms:.0f}ms"
            else:
                hud_text = f"AI[{backend_tag}]: WARMING..."
            hud_color = (0, 255, 0)

        _draw_text_with_outline(frame_bgr, hud_text, (12, max(20, h - 14)), font_scale=0.52, color=hud_color)
        return {"count": drawn_count, "hud": hud_text, "age_s": round(age_s, 2) if ts > 0.0 else None}

    def get_status(self) -> dict[str, Any]:
        yolo_det = getattr(self._pipeline, "yolo_detector", None) if self._pipeline is not None else None
        model_loaded = bool(yolo_det is not None and yolo_det.is_loaded)
        backend = str(yolo_det.backend_name) if yolo_det is not None else "none"
        classes = list(yolo_det.class_names) if yolo_det is not None else []
        conf_th = float(yolo_det.conf_threshold) if yolo_det is not None else 0.0
        with self._result_lock:
            dets = list(self._detections)
            infer_ms = round(float(self._last_infer_ms), 1)
            ts = float(self._last_ts)
            last_err = self._last_error
        age_s = round(time.time() - ts, 2) if ts > 0.0 else None
        return {
            "ok": True,
            "enabled": self.is_enabled(),
            "model_loaded": model_loaded,
            "backend": backend,
            "classes": classes,
            "conf_threshold": conf_th,
            "match_paused": self._safe_call(self._match_locked_provider),
            "count": len(dets) if (age_s is not None and age_s <= self._max_age_s) else 0,
            "last_infer_ms": infer_ms,
            "age_s": age_s,
            "last_error": last_err,
            "detections": dets if (age_s is not None and age_s <= self._max_age_s) else [],
        }


def render_scan_snapshot_jpeg(
    frame_rot_bgr: np.ndarray,
    targets: Sequence[Any],
    observations: Sequence[Any] = (),
    aruco_detector=None,
    max_width: int = 720,
    jpeg_quality: int = 85,
) -> bytes:
    """Vẽ khung kết quả quét tĩnh 1080p (`fruit` 2-Crop + tâm OpenCV + tọa độ 3D + ArUco) trong RAM."""
    if frame_rot_bgr is None or frame_rot_bgr.size == 0:
        return b""
    canvas = frame_rot_bgr.copy()
    h, w = canvas.shape[:2]

    if aruco_detector is not None:
        try:
            markers = aruco_detector.detect(canvas, apply_portrait_rotation=False)
            if markers:
                aruco_detector.draw_detections(canvas, markers, draw_axes=True)
        except Exception:
            pass

    # Vẽ observation 2D (nét mảnh cyan)
    for obs in observations or ():
        bbox = getattr(obs, "bbox_xywh", None)
        if not bbox or len(bbox) != 4:
            continue
        bx, by, bw, bh = [int(v) for v in bbox]
        cv2.rectangle(canvas, (bx, by), (bx + bw, by + bh), (255, 220, 0), 2)
        cxy = getattr(obs, "center_px", None)
        if cxy and len(cxy) == 2:
            cv2.circle(canvas, (int(round(cxy[0])), int(round(cxy[1]))), 4, (255, 220, 0), -1, cv2.LINE_AA)
        olbl = _to_ascii_hud(f"{getattr(obs, 'fruit_class', 'fruit')} {float(getattr(obs, 'confidence', 0.0)):.2f}")
        cv2.putText(canvas, olbl, (bx, max(20, by - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 220, 0), 2, cv2.LINE_AA)

    # Vẽ target 3D (khung xanh lá đậm + tọa độ + IK)
    for t in targets or ():
        bbox = getattr(t, "bbox_xywh", None)
        if bbox and len(bbox) == 4:
            bx, by, bw, bh = [int(v) for v in bbox]
        else:
            continue
        in_ws = bool(getattr(t, "in_workspace", False))
        col = (0, 255, 0) if in_ws else (0, 165, 255)
        cv2.rectangle(canvas, (bx, by), (bx + bw, by + bh), col, 3)
        cpx = getattr(t, "center_px", None)
        if cpx and len(cpx) == 2:
            cv2.circle(canvas, (int(round(cpx[0])), int(round(cpx[1]))), 5, (0, 0, 255), -1, cv2.LINE_AA)
        xyz = getattr(t, "aim_arm_mm", None)
        if xyz is None:
            xyz = getattr(t, "fruit_arm_mm", None)
        xyz_txt = f"({float(xyz[0]):.0f},{float(xyz[1]):.0f},{float(xyz[2]):.0f})" if xyz is not None else ""
        mid = getattr(t, "marker_id", None)
        id_txt = f" ID:{mid}" if mid is not None else ""
        lbl = _to_ascii_hud(
            f"#{getattr(t, 'pick_order', '?')} {getattr(t, 'fruit_class', 'fruit')} "
            f"{float(getattr(t, 'confidence', 0.0)):.2f}{id_txt} {xyz_txt} {'OK' if in_ws else 'OUT'}"
        )
        ty = max(24, by - 10)
        cv2.putText(canvas, lbl, (max(4, bx), ty), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(canvas, lbl, (max(4, bx), ty), cv2.FONT_HERSHEY_SIMPLEX, 0.58, col, 2, cv2.LINE_AA)

    if w > int(max_width) and int(max_width) > 0:
        new_h = max(1, int(round(h * (float(max_width) / float(w)))))
        canvas = cv2.resize(canvas, (int(max_width), new_h), interpolation=cv2.INTER_AREA)

    ok_enc, buf = cv2.imencode(".jpg", canvas, [int(cv2.IMWRITE_JPEG_QUALITY), int(jpeg_quality)])
    return buf.tobytes() if ok_enc else b""


def _default_status_payload(
    aruco_cfg: Optional[dict[str, dict[str, Any]]] = None,
    camera_pose_cfg: Optional[dict[str, Any]] = None,
) -> dict[str, Any]:
    with _TELEMETRY_LOCK:
        ar = dict(_LATEST_TELEMETRY)
        tg = dict(_LATEST_TARGETS_TELEMETRY)
    return {
        "read_only": True,
        "uptime_s": 0,
        "frame_quality": tg.get("frame_quality"),
        "targets_count": int(tg.get("count", 0)),
        "fused_count": int(tg.get("fused_count", 0)),
        "fruit_only_count": int(tg.get("fruit_only_count", 0)),
        "aruco_config": aruco_cfg or default_aruco_config(),
        "camera_pose": camera_pose_cfg or default_camera_pose_config(),
        "cam_main": {
            "status": "INIT",
            "status_code": int(CamStatus.INIT),
            "fps": ar.get("fps", 0.0),
            "consecutive_fails": 0,
            "aruco_count": ar.get("count", 0),
            "targets_count": int(tg.get("count", 0)),
            "fused_count": int(tg.get("fused_count", 0)),
            "fruit_only_count": int(tg.get("fruit_only_count", 0)),
            "frame_quality": tg.get("frame_quality"),
            "resolution": ar.get("resolution", [0, 0]),
            "rotation": ar.get("rotation", CAM_PORTRAIT_ROTATION),
            "source": str(CAMERA_SOURCE),
            "last_error": None,
        },
        "cam_tree": _default_tree_payload(),
        "uart": {
            "pyserial_available": False,
            "port": UART_DEFAULT_PORT,
            "baudrate": UART_BAUDRATE,
            "port_open": False,
            "esp32_connected": False,
            "uart_ever_connected": False,
            "tx_count": 0,
            "rx_count": 0,
            "esp_telemetry": None,
            "imu_odom": None,
            "drive_config": {
                "cruise_speed_mm_s": DEFAULT_CRUISE_SPEED_MM_S,
                "max_pwm_pct": MAX_SAFE_PWM_PCT,
                "diff_ratio_x1000": DEFAULT_DIFF_RATIO_X1000,
                "diff_ratio": round(DEFAULT_DIFF_RATIO_X1000 / 1000.0, 3),
            },
            "drive_config_synced": True,
            "last_error": None,
        },
        "vision_health": asdict(VisionHealthPayload()),
    }


def _build_sensors_payload(
    uart_reporter: UartHealthReporter,
    state_provider: Optional[Callable[[], dict[str, Any]]] = None,
    camera_pose_controller: Optional[CameraPoseConfigController] = None,
) -> dict[str, Any]:
    uart_info = uart_reporter.get_status()
    ext_status = state_provider() if state_provider is not None else None
    ext_uart = (ext_status or {}).get("uart") or {}
    esp = uart_info.get("esp_telemetry") if uart_info.get("esp_telemetry") is not None else ext_uart.get("esp_telemetry")
    imu = uart_info.get("imu_odom") if uart_info.get("imu_odom") is not None else (ext_uart.get("imu_odom") or (ext_status or {}).get("imu_odom"))
    drive_cfg = uart_info.get("drive_config") or {
        "cruise_speed_mm_s": DEFAULT_CRUISE_SPEED_MM_S,
        "max_pwm_pct": MAX_SAFE_PWM_PCT,
        "diff_ratio_x1000": DEFAULT_DIFF_RATIO_X1000,
        "diff_ratio": round(DEFAULT_DIFF_RATIO_X1000 / 1000.0, 3),
    }
    esp_d, imu_d = esp or {}, imu or {}
    ext_saf = (ext_status or {}).get("safety") or {}
    match_active = bool(esp_d.get("match_active", 0)) or bool(ext_saf.get("match_active", False))
    pose_cfg = (
        camera_pose_controller.get_config()
        if camera_pose_controller is not None
        else default_camera_pose_config()
    )
    if esp is not None:
        base_deg = round(float(esp_d.get("arm_base_deg_x10", 0)) / 10.0, 1)
        sh_deg = round(float(esp_d.get("arm_sh_deg_x10", 0)) / 10.0, 1)
        el_deg = round(float(esp_d.get("arm_el_deg_x10", 0)) / 10.0, 1)
        elbow_interior_deg: Optional[float] = round(compute_elbow_interior_deg(sh_deg, el_deg), 1)
    else:
        base_deg = None
        sh_deg = None
        el_deg = None
        elbow_interior_deg = None
    hw_mask = int(esp_d.get("hw_err_mask", 0))
    return {
        "imu_odom": imu,
        "esp_telemetry": esp,
        "esp_net": uart_info.get("esp_net") or ext_uart.get("esp_net"),
        "drive_config": drive_cfg,
        "arm": {
            "connected": bool(uart_info.get("esp32_connected", False)),
            "base_deg": base_deg,
            "sh_deg": sh_deg,
            "el_deg": el_deg,
            "elbow_interior_deg": elbow_interior_deg,
            "arm_busy": bool(imu_d.get("arm_busy", False)),
            "arm_homed": bool(imu_d.get("arm_homed", False)),
            "estop_latched": bool(imu_d.get("estop_latched", False)) or bool(ext_saf.get("estop_latched", False)),
            "hw_err_mask": hw_mask,
            "limit_base": bool(hw_mask & int(HwErrMask.LIMIT_BASE)),
            "limit_shld": bool(hw_mask & int(HwErrMask.LIMIT_SHLD)),
            "limit_elbw": bool(hw_mask & int(HwErrMask.LIMIT_ELBW)),
            "home_timeout": bool(hw_mask & int(HwErrMask.HOME_TIMEOUT)),
            "i2c_err": bool(hw_mask & int(HwErrMask.I2C_BUS)),
            "latest_arm_done": uart_info.get("latest_arm_done"),
            "soft_limits": {
                "base": list(ARM_THETA_BASE_LIM),
                "sh": list(ARM_THETA_SH_LIM),
                "el": list(ARM_THETA_FA_LIM),
                "elbow_interior": list(ARM_ELBOW_INTERIOR_LIM),
            },
            "home_ref_deg": {
                "base": float(HOME_BASE_DEG),
                "sh": 135.0,
                "el": -110.0,
            },
            "scan_park_pose_deg": [
                float(pose_cfg.get("scan_park_base_deg", SAFE_FOLD_BASE_DEG)),
                float(pose_cfg.get("scan_park_shld_deg", SAFE_FOLD_SHLD_DEG)),
                float(pose_cfg.get("scan_park_elbw_deg", SAFE_FOLD_ELBW_DEG)),
            ],
        },
        "safety": {
            "estop_latched": bool(imu_d.get("estop_latched", False)) or bool(ext_saf.get("estop_latched", False)),
            "match_active": match_active,
            "match_elapsed_s": int(esp_d.get("match_elapsed_s", ext_saf.get("match_elapsed_s", 0))),
            "drive_active": bool(imu_d.get("drive_active", False)),
            "in_curve_180": bool(imu_d.get("in_curve_180", False)),
            "imu_ok": bool(imu_d.get("imu_ok", False)),
            "controls_locked": match_active,
        },
        "uart": {
            "pyserial_available": bool(uart_info.get("pyserial_available", False)),
            "port": uart_info.get("port", UART_DEFAULT_PORT),
            "baudrate": int(uart_info.get("baudrate", UART_BAUDRATE)),
            "port_open": bool(uart_info.get("port_open", False)),
            "esp32_connected": bool(uart_info.get("esp32_connected", False)),
            "uart_ever_connected": bool(uart_info.get("uart_ever_connected", False)),
            "tx_count": int(uart_info.get("tx_count", 0)),
            "rx_count": int(uart_info.get("rx_count", 0)),
            "last_error": uart_info.get("last_error"),
            "drive_config_synced": bool(uart_info.get("drive_config_synced", True)),
        },
    }


_GIT_SYNC_LOCK = threading.Lock()


def _default_repo_dir() -> Path:
    return Path(__file__).resolve().parents[1]


def get_git_repo_status(repo_dir: Optional[Path] = None) -> dict[str, Any]:
    target_dir = Path(repo_dir) if repo_dir is not None else _default_repo_dir()
    base: dict[str, Any] = {
        "is_git_repo": False, "branch": None, "commit": None,
        "commit_short": None, "subject": None, "remote_url": None, "repo_dir": str(target_dir),
    }

    def _run_git(*args: str) -> Optional[str]:
        try:
            proc = subprocess.run(["git", "-C", str(target_dir), *args], capture_output=True, text=True, timeout=3.0, check=False)
            return proc.stdout.strip() if proc.returncode == 0 else None
        except (OSError, subprocess.SubprocessError):
            return None

    if _run_git("rev-parse", "--is-inside-work-tree") != "true":
        return base
    commit = _run_git("rev-parse", "HEAD")
    base.update(
        {
            "is_git_repo": True,
            "branch": _run_git("rev-parse", "--abbrev-ref", "HEAD") or None,
            "commit": commit or None,
            "commit_short": commit[:7] if commit else None,
            "subject": _run_git("log", "-1", "--pretty=%s") or None,
            "remote_url": _run_git("remote", "get-url", "origin") or None,
        }
    )
    return base


def _restart_systemd_service(service_name: str = "robot-vision.service") -> None:
    try:
        subprocess.run(["sudo", "-n", "systemctl", "restart", service_name], capture_output=True, text=True, timeout=10.0, check=False)
    except (OSError, subprocess.SubprocessError):
        pass


def run_github_sync(
    repo_dir: Optional[Path] = None,
    branch: Optional[str] = None,
    restart_service: bool = True,
    service_name: str = "robot-vision.service",
) -> dict[str, Any]:
    target_dir = Path(repo_dir) if repo_dir is not None else _default_repo_dir()
    sync_script = target_dir / "vision_rpi" / "sync_github.sh"
    if not _GIT_SYNC_LOCK.acquire(blocking=False):
        return {"ok": False, "http_status": 409, "updated": False, "error": "Đang có tiến trình đồng bộ GitHub khác chạy."}
    try:
        if not sync_script.exists():
            return {"ok": False, "http_status": 500, "updated": False, "error": f"Không tìm thấy script {sync_script}."}
        cmd = ["bash", str(sync_script), "--repo-dir", str(target_dir), "--service", service_name, "--no-restart", "--force-during-match"]
        if branch:
            cmd.extend(["--branch", str(branch)])
        try:
            proc = subprocess.run(cmd, capture_output=True, text=True, timeout=45.0, check=False)
        except (OSError, subprocess.SubprocessError) as exc:
            return {"ok": False, "http_status": 500, "updated": False, "error": f"Không thể chạy sync_github.sh: {exc}"}
        output = ((proc.stdout or "") + "\n" + (proc.stderr or "")).strip()
        if proc.returncode != 0:
            return {"ok": False, "http_status": 500, "updated": False, "returncode": int(proc.returncode), "error": output or f"sync_github.sh lỗi ({proc.returncode}).", "output": output, "git_status": get_git_repo_status(target_dir)}
        updated = "[GIT-SYNC] UPDATED " in output
        restarting = bool(updated and restart_service)
        if restarting:
            timer = threading.Timer(0.8, _restart_systemd_service, args=(service_name,))
            timer.daemon = True
            timer.start()
        return {
            "ok": True, "http_status": 200, "updated": updated, "restarting": restarting,
            "message": f"Đã cập nhật code từ GitHub và đang khởi động lại {service_name}." if restarting else ("Đã cập nhật code từ GitHub." if updated else "Code trên RPi đã là bản mới nhất."),
            "output": output, "git_status": get_git_repo_status(target_dir),
        }
    finally:
        _GIT_SYNC_LOCK.release()


def get_rpi_network_info() -> dict[str, Any]:
    try:
        hostname = socket.gethostname() or "rpi-harvester"
    except OSError:
        hostname = "rpi-harvester"
    ipv4 = "127.0.0.1"
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.settimeout(0.2)
            sock.connect(("8.8.8.8", 80))
            ipv4 = sock.getsockname()[0] or ipv4
    except OSError:
        pass
    ssid: Optional[str] = None
    if os.name == "posix":
        for cmd in (["iwgetid", "-r"], ["nmcli", "-t", "-f", "active,ssid", "dev", "wifi"]):
            try:
                proc = subprocess.run(cmd, capture_output=True, text=True, timeout=1.5, check=False)
                if proc.returncode == 0 and proc.stdout:
                    if cmd[0] == "iwgetid" and proc.stdout.strip():
                        ssid = proc.stdout.strip()
                        break
                    for line in proc.stdout.splitlines():
                        if line.startswith("yes:") and line.split(":", 1)[1].strip():
                            ssid = line.split(":", 1)[1].strip()
                            break
                    if ssid:
                        break
            except (OSError, subprocess.SubprocessError):
                continue
    mdns = f"{hostname}.local" if not hostname.endswith(".local") else hostname
    return {
        "hostname": hostname, "mdns": mdns, "ipv4": ipv4, "ssid": ssid,
        "dashboard_url": f"http://{ipv4}:5000/" if ipv4 != "127.0.0.1" else f"http://{mdns}:5000/",
    }


def _build_network_payload(
    uart_reporter: UartHealthReporter,
    state_provider: Optional[Callable[[], dict[str, Any]]] = None,
    git_status_provider: Optional[Callable[[], dict[str, Any]]] = None,
) -> dict[str, Any]:
    uart_info = uart_reporter.get_status()
    esp_net = uart_info.get("esp_net")
    ext_saf = ((state_provider() if state_provider is not None else None) or {}).get("safety") or {}
    match_active = bool((uart_info.get("esp_telemetry") or {}).get("match_active", 0)) or bool(ext_saf.get("match_active", False))
    esp_ip = esp_net.get("ip") if isinstance(esp_net, dict) else None
    ota_locked = (bool(esp_net.get("ota_locked_match", False)) if isinstance(esp_net, dict) else False) or match_active
    return {
        "rpi": get_rpi_network_info(),
        "esp32": {
            "uart_connected": bool(uart_info.get("esp32_connected", False)),
            "mdns": "esp32-harvester.local",
            "ip": esp_ip,
            "ota_port": int(esp_net.get("ota_port", 3232)) if isinstance(esp_net, dict) else 3232,
            "ota_ready": bool(esp_net.get("ota_ready", False)) if isinstance(esp_net, dict) else False,
            "ota_locked_match": ota_locked,
            "ota_auth_enabled": bool(esp_net.get("ota_auth_enabled", False)) if isinstance(esp_net, dict) else False,
            "ap_rescue_active": bool(esp_net.get("ap_rescue_active", False)) if isinstance(esp_net, dict) else False,
            "wifi_state": int(esp_net.get("wifi_state", 0)) if isinstance(esp_net, dict) else 0,
            "wifi_state_name": esp_net.get("wifi_state_name", "OFF") if isinstance(esp_net, dict) else "UNKNOWN",
            "rssi_dbm": int(esp_net.get("rssi_dbm", 0)) if isinstance(esp_net, dict) else 0,
            "wifi_profile_idx": int(esp_net.get("wifi_profile_idx", -1)) if isinstance(esp_net, dict) else -1,
            "recommended_upload_port": esp_ip if esp_ip else "esp32-harvester.local",
        },
        "git": git_status_provider() if git_status_provider is not None else get_git_repo_status(),
    }


def _make_handler(
    frame_buffer: FrameBuffer,
    cap: Optional[cv2.VideoCapture] = None,
    detector=None,
    tree_buffer: Optional[FrameBuffer] = None,
    state_provider: Optional[Callable[[], dict[str, Any]]] = None,
    tree_provider: Optional[Callable[[], dict[str, Any]]] = None,
    cap_provider: Optional[Callable[[], Optional[cv2.VideoCapture]]] = None,
    fusion_engine=None,
    uart_reporter: Optional[UartHealthReporter] = None,
    sensors_provider: Optional[Callable[[], dict[str, Any]]] = None,
    git_status_provider: Optional[Callable[[], dict[str, Any]]] = None,
    git_sync_handler: Optional[Callable[[dict[str, Any]], dict[str, Any]]] = None,
    network_provider: Optional[Callable[[], dict[str, Any]]] = None,
    aruco_config_controller: Optional[ArucoConfigController] = None,
    camera_pose_controller: Optional[CameraPoseConfigController] = None,
    scan_pipeline=None,
    fsm_controller=None,
    cam1_session: Optional[Camera1SessionManager] = None,
    tree_worker=None,
    live_yolo_worker: Optional[LiveYoloOverlayWorker] = None,
) -> type[http.server.BaseHTTPRequestHandler]:
    active_uart = uart_reporter if uart_reporter is not None else UartHealthReporter(port=UART_DEFAULT_PORT)
    active_aruco_cfg = aruco_config_controller if aruco_config_controller is not None else ArucoConfigController(aruco_detector=detector)
    active_pose_cfg = (
        camera_pose_controller
        if camera_pose_controller is not None
        else CameraPoseConfigController(scan_pipeline=scan_pipeline, aruco_detector=detector, fusion_engine=fusion_engine)
    )

    class StreamRequestHandler(http.server.BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def setup(self) -> None:
            super().setup()
            try:
                self.connection.settimeout(15.0)
            except OSError:
                pass

        def handle_one_request(self) -> None:
            try:
                super().handle_one_request()
            except (
                socket.timeout,
                TimeoutError,
                ConnectionResetError,
                BrokenPipeError,
                ConnectionAbortedError,
            ):
                self.close_connection = True

        def _get_sensors(self) -> dict[str, Any]:
            return (
                sensors_provider()
                if sensors_provider is not None
                else _build_sensors_payload(
                    active_uart,
                    state_provider=state_provider,
                    camera_pose_controller=active_pose_cfg,
                )
            )

        def _is_match_locked(self) -> bool:
            return bool((self._get_sensors().get("safety") or {}).get("match_active", False))

        def _read_json_body(self) -> Optional[dict[str, Any]]:
            try:
                raw_len = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                self._serve_json(400, {"ok": False, "error": "Content-Length không hợp lệ."})
                return None
            if raw_len < 0 or raw_len > 65536:
                self._serve_json(400, {"ok": False, "error": "Kích thước body không hợp lệ."})
                return None
            if raw_len == 0:
                return {}
            try:
                parsed = json.loads(self.rfile.read(raw_len).decode("utf-8"))
            except Exception:
                self._serve_json(400, {"ok": False, "error": "JSON body không hợp lệ."})
                return None
            if not isinstance(parsed, dict):
                self._serve_json(400, {"ok": False, "error": "JSON body phải là object."})
                return None
            return parsed

        def do_GET(self) -> None:
            try:
                self._dispatch_get()
            except (
                BrokenPipeError,
                ConnectionResetError,
                ConnectionAbortedError,
                TimeoutError,
                socket.timeout,
            ):
                self.close_connection = True
            except Exception as exc:
                traceback.print_exc(file=sys.stderr)
                sys.stderr.flush()
                self.close_connection = True
                try:
                    self._serve_json(500, {"ok": False, "error": f"Lỗi nội bộ RPi server: {exc}"})
                except Exception:
                    pass

        def _dispatch_get(self) -> None:
            parsed = urlparse(self.path)
            path, query = parsed.path, parse_qs(parsed.query)
            if path == "/":
                self._serve_html(_get_dashboard_html())
            elif path == "/video_feed":
                self._serve_mjpeg(frame_buffer)
            elif path == "/video_feed_tree":
                self._serve_mjpeg(tree_buffer if tree_buffer is not None else frame_buffer)
            elif path == "/health":
                self._serve_text(200, "ok")
            elif path == "/api/status":
                payload = (
                    state_provider()
                    if state_provider is not None
                    else _default_status_payload(active_aruco_cfg.get_config(), active_pose_cfg.get_config())
                )
                if live_yolo_worker is not None and "yolo_live" not in payload:
                    payload = dict(payload)
                    payload["yolo_live"] = live_yolo_worker.get_status()
                self._serve_json(200, payload)
            elif path == "/api/sensors":
                self._serve_json(200, self._get_sensors())
            elif path == "/api/aruco":
                with _TELEMETRY_LOCK:
                    self._serve_json(200, dict(_LATEST_TELEMETRY))
            elif path == "/api/aruco/config":
                self._serve_json(200, active_aruco_cfg.get_payload())
            elif path == "/api/camera/pose":
                self._serve_json(200, active_pose_cfg.get_payload())
            elif path == "/api/scan/latest":
                with _LATEST_SCAN_LOCK:
                    self._serve_json(200, dict(_LATEST_SCAN_RESULT))
            elif path == "/api/scan/snapshot":
                with _LATEST_SCAN_LOCK:
                    jpg_data = _LATEST_SCAN_JPEG
                if not jpg_data:
                    self._serve_json(404, {"ok": False, "error": "Chưa có ảnh snapshot quét trái."})
                else:
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Content-Length", str(len(jpg_data)))
                    self.end_headers()
                    self.wfile.write(jpg_data)
            elif path == "/api/yolo/live":
                if live_yolo_worker is not None:
                    self._serve_json(200, live_yolo_worker.get_status())
                else:
                    self._serve_json(
                        200,
                        {
                            "ok": True,
                            "enabled": False,
                            "model_loaded": False,
                            "backend": "none",
                            "classes": [],
                            "conf_threshold": 0.0,
                            "match_paused": self._is_match_locked(),
                            "count": 0,
                            "last_infer_ms": 0.0,
                            "age_s": None,
                            "last_error": None,
                            "detections": [],
                        },
                    )
            elif path == "/api/fsm/status":
                if fsm_controller is not None:
                    self._serve_json(200, fsm_controller.get_status())
                else:
                    self._serve_json(200, {"fsm_state": "READY", "fsm_state_code": int(FsmState.READY), "active": False})
            elif path == "/api/dataset/download.zip":
                zip_bytes, img_cnt = _build_dataset_zip_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "application/zip")
                self.send_header("Content-Disposition", f'attachment; filename="robot_dataset_{img_cnt}.zip"')
                self.send_header("Content-Length", str(len(zip_bytes)))
                self.end_headers()
                self.wfile.write(zip_bytes)
            elif path == "/api/targets":
                with _TELEMETRY_LOCK:
                    self._serve_json(200, dict(_LATEST_TARGETS_TELEMETRY))
            elif path == "/api/tree":
                self._serve_json(200, tree_provider() if tree_provider is not None else _default_tree_payload())
            elif path == "/api/system/git-status":
                self._serve_json(200, git_status_provider() if git_status_provider is not None else get_git_repo_status())
            elif path == "/api/system/network":
                payload = (
                    network_provider()
                    if network_provider is not None
                    else _build_network_payload(active_uart, state_provider=state_provider, git_status_provider=git_status_provider)
                )
                self._serve_json(200, payload)
            elif path == "/snapshot_aruco":
                self._serve_snapshot(query)
            elif path == "/snapshot_targets":
                self._serve_snapshot_targets(query)
            else:
                self.send_error(404, "Not Found")

        def do_POST(self) -> None:
            try:
                self._dispatch_post()
            except (
                BrokenPipeError,
                ConnectionResetError,
                ConnectionAbortedError,
                TimeoutError,
                socket.timeout,
            ):
                self.close_connection = True
            except Exception as exc:
                traceback.print_exc(file=sys.stderr)
                sys.stderr.flush()
                self.close_connection = True
                try:
                    self._serve_json(500, {"ok": False, "error": f"Lỗi nội bộ RPi server: {exc}"})
                except Exception:
                    pass

        def _dispatch_post(self) -> None:
            path = urlparse(self.path).path
            if path not in (
                "/api/drive/config",
                "/api/drive/command",
                "/api/aruco/config",
                "/api/camera/pose",
                "/api/scan/trigger",
                "/api/yolo/live",
                "/api/arm/home",
                "/api/arm/move",
                "/api/arm/stop",
                "/api/arm/gripper",
                "/api/dataset/capture",
                "/api/system/git-sync",
            ):
                self._serve_json(404, {"ok": False, "error": "Not Found"})
                return
            body = self._read_json_body()
            if body is None:
                return
            if self._is_match_locked():
                self._serve_json(
                    403,
                    {"ok": False, "error": "Đã khóa điều khiển & cấu hình web khi trận đấu đang chạy (match_active == 1).", "match_active": True},
                )
                return

            if path == "/api/aruco/config":
                res = active_aruco_cfg.apply_update(body)
                status_code = int(res.get("http_status", 200 if res.get("ok") else 400))
                self._serve_json(status_code, {k: v for k, v in res.items() if k != "http_status"})
            elif path == "/api/camera/pose":
                res = active_pose_cfg.apply_update(body)
                status_code = int(res.get("http_status", 200 if res.get("ok") else 400))
                self._serve_json(status_code, {k: v for k, v in res.items() if k != "http_status"})
            elif path == "/api/scan/trigger":
                self._handle_scan_trigger(body)
            elif path == "/api/yolo/live":
                if live_yolo_worker is None:
                    self._serve_json(503, {"ok": False, "error": "Live YOLO overlay worker chưa được khởi tạo."})
                elif "enabled" not in body:
                    self._serve_json(400, {"ok": False, "error": "Thiếu trường boolean 'enabled'."})
                else:
                    status = live_yolo_worker.set_enabled(bool(body["enabled"]))
                    self._serve_json(200, status)
            elif path == "/api/arm/home":
                self._handle_arm_home(body)
            elif path == "/api/arm/move":
                self._handle_arm_move(body)
            elif path == "/api/arm/stop":
                self._handle_arm_stop(body)
            elif path == "/api/arm/gripper":
                self._handle_arm_gripper(body)
            elif path == "/api/dataset/capture":
                self._handle_dataset_capture(body)
            elif path == "/api/drive/config":
                self._handle_drive_config(body)
            elif path == "/api/drive/command":
                self._handle_drive_command(body)
            else:
                res = (
                    git_sync_handler(body)
                    if git_sync_handler is not None
                    else run_github_sync(branch=str(body["branch"]).strip() if body.get("branch") else None, restart_service=bool(body.get("restart_service", True)))
                )
                status_code = int(res.get("http_status", 200 if res.get("ok") else 500))
                self._serve_json(status_code, {k: v for k, v in res.items() if k != "http_status"})

        @staticmethod
        def _json_safe_arm_res(res: dict[str, Any]) -> dict[str, Any]:
            clean = dict(res)
            if "arm_done" in clean and clean["arm_done"] is not None and not isinstance(clean["arm_done"], dict):
                clean["arm_done"] = clean.get("arm_done_dict") or asdict(clean["arm_done"])
            return clean

        @staticmethod
        def _arm_http_status_from_res(res: dict[str, Any]) -> int:
            if res.get("ok"):
                return 200
            if res.get("busy") or res.get("error_code") == "ARM_CMD_IN_FLIGHT":
                return 409
            cmd_res = res.get("cmd_result") or {}
            nack_code = cmd_res.get("nack_err_code")
            if nack_code == int(NackErrCode.SOFT_LIMIT):
                return 400
            if nack_code == int(NackErrCode.LOCKED) or res.get("estop_latched"):
                return 423
            if res.get("timeout"):
                return 504
            if res.get("aborted"):
                return 409
            return 500

        def _check_arm_estop_locked(self, uart_status: dict[str, Any]) -> bool:
            imu = uart_status.get("imu_odom") or {}
            if imu.get("estop_latched"):
                self._serve_json(
                    423,
                    {
                        "ok": False,
                        "estop_latched": True,
                        "error": "E-Stop đang khóa (LATCHED) — kiểm tra nút E-Stop vật lý và bấm 'Mở khóa E-Stop' trước khi điều khiển cánh tay.",
                    },
                )
                return True
            return False

        def _handle_arm_home(self, body: dict[str, Any]) -> None:
            from uart_health import ArmHomeAction

            raw_action = body.get("action", int(ArmHomeAction.HOME_ALL_AND_FOLD))
            name_map = {
                "all_fold": int(ArmHomeAction.HOME_ALL_AND_FOLD),
                "base": int(ArmHomeAction.HOME_BASE_ONLY),
                "shld": int(ArmHomeAction.HOME_SHLD_ONLY),
                "elbw": int(ArmHomeAction.HOME_ELBW_ONLY),
                "fold": int(ArmHomeAction.FOLD_ONLY),
            }
            is_scan_park = False
            action = -1
            if isinstance(raw_action, str):
                key = raw_action.strip().lower()
                if key == "scan_park":
                    is_scan_park = True
                elif key in name_map:
                    action = name_map[key]
                else:
                    try:
                        action = int(key)
                    except ValueError:
                        self._serve_json(400, {"ok": False, "error": f"action Homing không hợp lệ: {raw_action}"})
                        return
            elif isinstance(raw_action, bool):
                self._serve_json(400, {"ok": False, "error": f"action Homing không hợp lệ: {raw_action}"})
                return
            else:
                try:
                    action = int(raw_action)
                except (TypeError, ValueError):
                    self._serve_json(400, {"ok": False, "error": f"action Homing không hợp lệ: {raw_action}"})
                    return

            uart_status = active_uart.get_status()
            if not uart_status.get("esp32_connected"):
                self._serve_json(503, {"ok": False, "error": "Chưa nối UART1 ESP32-S3 để Homing."})
                return
            if self._check_arm_estop_locked(uart_status):
                return

            arm_homed = bool((uart_status.get("imu_odom") or {}).get("arm_homed", False))

            if is_scan_park:
                if not arm_homed:
                    self._serve_json(
                        409,
                        {
                            "ok": False,
                            "arm_homed": False,
                            "error": "Cánh tay CHƯA HOME đủ 3 trục — hãy bấm Home (3 → 2 → 1 hoặc Home All) trước khi về Tư thế Quét Cam 1.",
                        },
                    )
                    return
                pose = active_pose_cfg.get_config()
                b = float(pose.get("scan_park_base_deg", SAFE_FOLD_BASE_DEG))
                s = float(pose.get("scan_park_shld_deg", SAFE_FOLD_SHLD_DEG))
                e = float(pose.get("scan_park_elbw_deg", SAFE_FOLD_ELBW_DEG))
                ok_lim, el_inter, reason = validate_arm_joint_angles(b, s, e)
                if not ok_lim:
                    self._serve_json(400, {"ok": False, "error": reason, "elbow_interior_deg": el_inter})
                    return
                try:
                    speed_pct = int(round(float(body.get("speed_pct", 45))))
                except (TypeError, ValueError):
                    self._serve_json(400, {"ok": False, "error": "speed_pct phải là số trong [10, 100]."})
                    return
                if not (10 <= speed_pct <= 100):
                    self._serve_json(400, {"ok": False, "error": "speed_pct phải nằm trong [10, 100]."})
                    return
                res = self._json_safe_arm_res(active_uart.send_cmd_arm_move(b, s, e, speed_pct=speed_pct, timeout_s=None))
                res["action"] = "scan_park"
                res["target_deg"] = [round(b, 1), round(s, 1), round(e, 1)]
                res["elbow_interior_deg"] = el_inter
                self._serve_json(self._arm_http_status_from_res(res), res)
                return

            if action < 0 or action > int(ArmHomeAction.FOLD_ONLY):
                self._serve_json(400, {"ok": False, "error": f"action Homing không hợp lệ: {action}"})
                return
            if action == int(ArmHomeAction.FOLD_ONLY) and not arm_homed:
                self._serve_json(
                    409,
                    {
                        "ok": False,
                        "arm_homed": False,
                        "error": "Cánh tay CHƯA HOME đủ 3 trục — không thể chạy FOLD_ONLY vì có nguy cơ va khung.",
                    },
                )
                return
            res = self._json_safe_arm_res(active_uart.send_cmd_arm_home(action=action, timeout_s=None))
            self._serve_json(self._arm_http_status_from_res(res), res)

        def _handle_arm_move(self, body: dict[str, Any]) -> None:
            uart_status = active_uart.get_status()
            if not uart_status.get("esp32_connected"):
                self._serve_json(503, {"ok": False, "error": "Chưa nối UART1 ESP32-S3 để điều khiển cánh tay."})
                return
            if self._check_arm_estop_locked(uart_status):
                return

            arm_homed = bool((uart_status.get("imu_odom") or {}).get("arm_homed", False))
            esp_telem = uart_status.get("esp_telemetry")
            cur_angles: Optional[tuple[float, float, float]] = None
            if isinstance(esp_telem, dict):
                cur_angles = (
                    float(esp_telem.get("arm_base_deg_x10", 0)) / 10.0,
                    float(esp_telem.get("arm_sh_deg_x10", 0)) / 10.0,
                    float(esp_telem.get("arm_el_deg_x10", 0)) / 10.0,
                )

            has_delta = any(k in body and body[k] is not None for k in ("delta_base_deg", "delta_sh_deg", "delta_el_deg"))
            try:
                if has_delta:
                    if cur_angles is None:
                        self._serve_json(503, {"ok": False, "error": "Chưa nhận được góc hiện tại từ ESP32-S3 (0x21)."})
                        return
                    db = float(body.get("delta_base_deg", 0.0) or 0.0)
                    ds = float(body.get("delta_sh_deg", 0.0) or 0.0)
                    de = float(body.get("delta_el_deg", 0.0) or 0.0)
                    base_deg = cur_angles[0] + db
                    sh_deg = cur_angles[1] + ds
                    el_deg = cur_angles[2] + de
                else:
                    if not arm_homed:
                        self._serve_json(
                            409,
                            {
                                "ok": False,
                                "arm_homed": False,
                                "error": "Cánh tay CHƯA HOME — không cho phép đi tới góc tuyệt đối. Chỉ hỗ trợ Jog từng trục (<=15°, <=25%) để test chiều motor hoặc bấm Home 3→2→1 trước.",
                            },
                        )
                        return
                    raw_b = body.get("base_deg")
                    raw_s = body.get("sh_deg")
                    raw_e = body.get("el_deg")
                    if raw_b is None:
                        if cur_angles is None:
                            self._serve_json(400, {"ok": False, "error": "Thiếu base_deg."})
                            return
                        raw_b = cur_angles[0]
                    if raw_s is None:
                        if cur_angles is None:
                            self._serve_json(400, {"ok": False, "error": "Thiếu sh_deg."})
                            return
                        raw_s = cur_angles[1]
                    if raw_e is None:
                        if cur_angles is None:
                            self._serve_json(400, {"ok": False, "error": "Thiếu el_deg."})
                            return
                        raw_e = cur_angles[2]
                    base_deg = float(raw_b)
                    sh_deg = float(raw_s)
                    el_deg = float(raw_e)

                if not (math.isfinite(base_deg) and math.isfinite(sh_deg) and math.isfinite(el_deg)):
                    self._serve_json(400, {"ok": False, "error": "Góc khớp phải là số hữu hạn."})
                    return

                raw_speed = body.get("speed_pct", 35)
                if isinstance(raw_speed, bool):
                    raise ValueError("invalid speed_pct")
                speed_pct_f = float(raw_speed)
                if not math.isfinite(speed_pct_f):
                    raise ValueError("invalid speed_pct")
                speed_pct = int(round(speed_pct_f))
            except (TypeError, ValueError):
                self._serve_json(400, {"ok": False, "error": "Tham số góc hoặc speed_pct không hợp lệ."})
                return

            if not (10 <= speed_pct <= 100):
                self._serve_json(400, {"ok": False, "error": "speed_pct phải nằm trong [10, 100]."})
                return

            unhomed_jog = False
            if not arm_homed:
                deltas = (db, ds, de)
                nonzero = [d for d in deltas if abs(d) > 1e-6]
                if len(nonzero) != 1 or abs(nonzero[0]) > 15.0:
                    self._serve_json(
                        409,
                        {
                            "ok": False,
                            "arm_homed": False,
                            "error": "Cánh tay CHƯA HOME — chỉ cho phép Jog đúng 1 trục với |delta| <= 15° (tốc độ tự kẹp <= 25%) để test chiều motor.",
                        },
                    )
                    return
                if abs(base_deg) > 300.0 or abs(sh_deg) > 300.0 or abs(el_deg) > 300.0:
                    self._serve_json(400, {"ok": False, "error": "Góc tích lũy vượt giới hạn ±300° — vui lòng chạy Homing."})
                    return
                speed_pct = min(speed_pct, 25)
                el_inter = round(compute_elbow_interior_deg(sh_deg, el_deg), 2)
                unhomed_jog = True
            else:
                ok_lim, el_inter, reason = validate_arm_joint_angles(base_deg, sh_deg, el_deg)
                if not ok_lim:
                    self._serve_json(
                        400,
                        {
                            "ok": False,
                            "error": reason,
                            "elbow_interior_deg": el_inter,
                            "target_deg": [round(base_deg, 1), round(sh_deg, 1), round(el_deg, 1)],
                        },
                    )
                    return

            res = self._json_safe_arm_res(active_uart.send_cmd_arm_move(base_deg, sh_deg, el_deg, speed_pct=speed_pct, timeout_s=15.0 if unhomed_jog else None))
            res["target_deg"] = [round(base_deg, 1), round(sh_deg, 1), round(el_deg, 1)]
            res["elbow_interior_deg"] = el_inter
            res["speed_pct"] = speed_pct
            res["unhomed_jog"] = unhomed_jog
            self._serve_json(self._arm_http_status_from_res(res), res)

        def _handle_arm_stop(self, _body: dict[str, Any]) -> None:
            uart_status = active_uart.get_status()
            if not uart_status.get("esp32_connected"):
                self._serve_json(503, {"ok": False, "error": "Chưa nối UART1 ESP32-S3 để dừng phanh tay."})
                return
            res = active_uart.send_stop_arm_only()
            self._serve_json(200 if res.get("ok") else 500, res)

        def _handle_arm_gripper(self, body: dict[str, Any]) -> None:
            from uart_health import GripperAction

            uart_status = active_uart.get_status()
            if not uart_status.get("esp32_connected"):
                self._serve_json(503, {"ok": False, "error": "Chưa nối UART1 ESP32-S3 để điều khiển kẹp MG996R."})
                return
            if self._check_arm_estop_locked(uart_status):
                return

            raw_action = body.get("action", int(GripperAction.OPEN))
            grip_map = {
                "open": int(GripperAction.OPEN),
                "close": int(GripperAction.CLOSE),
                "close_lift": int(GripperAction.CLOSE_AND_LIFT_25MM),
                "soft_relax": int(GripperAction.CLOSE_SOFT_RELAX),
            }
            if isinstance(raw_action, bool):
                self._serve_json(400, {"ok": False, "error": f"action kẹp không hợp lệ: {raw_action}"})
                return
            try:
                if isinstance(raw_action, str):
                    key = raw_action.strip().lower()
                    action = grip_map[key] if key in grip_map else int(key)
                else:
                    action = int(raw_action)
                raw_angle = body.get("angle_deg", 0)
                if isinstance(raw_angle, bool):
                    raise ValueError("invalid angle")
                angle_deg = int(round(float(raw_angle)))
            except (TypeError, ValueError):
                self._serve_json(400, {"ok": False, "error": "action hoặc angle_deg không hợp lệ."})
                return
            if not (0 <= action <= int(GripperAction.CLOSE_SOFT_RELAX)):
                self._serve_json(400, {"ok": False, "error": f"action kẹp không hợp lệ: {action}"})
                return
            if not (0 <= angle_deg <= 180):
                self._serve_json(400, {"ok": False, "error": "angle_deg phải nằm trong [0, 180]."})
                return

            res = self._json_safe_arm_res(active_uart.send_cmd_gripper(action=action, angle_deg=angle_deg, timeout_s=8.0))
            self._serve_json(self._arm_http_status_from_res(res), res)

        def _handle_dataset_capture(self, body: dict[str, Any]) -> None:
            cam = str(body.get("cam", "cam1")).strip().lower()
            category = str(body.get("category", "A1_tree_fruits")).strip()
            pose = active_pose_cfg.get_config()
            if cam in ("cam2", "tree", "ov5647"):
                if tree_worker is None or not hasattr(tree_worker, "capture_raw_frame"):
                    self._serve_json(503, {"ok": False, "error": "Camera 2 chưa sẵn sàng."})
                    return
                frame = tree_worker.capture_raw_frame()
                if frame is None:
                    self._serve_json(503, {"ok": False, "error": "Chưa có khung hình mới từ Camera 2."})
                    return
                res = _save_dataset_capture_ram("cam2", category, frame, {"note": str(body.get("note", ""))})
                self._serve_json(200 if res.get("ok") else 500, res)
                return

            active_cap = cap_provider() if cap_provider is not None else cap
            if active_cap is None:
                self._serve_json(503, {"ok": False, "error": "Camera 1 chưa sẵn sàng."})
                return
            if cam1_session is not None:
                got = cam1_session.capture_burst_frames(1, 0.0)
            else:
                got = capture_still_frames(cap=active_cap, num_frames=1, width=STILL_ARUCO_WIDTH, height=STILL_ARUCO_HEIGHT)
            if not got:
                self._serve_json(500, {"ok": False, "error": "Không chụp được ảnh tĩnh 1920x1080 từ Camera 1."})
                return
            raw = rotate_frame(got[-1], str(body.get("rotate", pose["portrait_rotation"])))
            res = _save_dataset_capture_ram(
                "cam1",
                category,
                raw,
                {"camera_pose": pose, "note": str(body.get("note", ""))},
            )
            self._serve_json(200 if res.get("ok") else 500, res)

        def _handle_scan_trigger(self, body: dict[str, Any]) -> None:
            from fruit_scan_pipeline import FruitScanPipeline, scanned_fruit_to_dict

            active_cap = cap_provider() if cap_provider is not None else cap
            if active_cap is None:
                self._serve_json(503, {"ok": False, "error": "Camera 1 chưa sẵn sàng để quét trái."})
                return
            pipe = scan_pipeline
            if pipe is None:
                pipe = FruitScanPipeline(
                    camera_pose_config=active_pose_cfg.get_config(),
                    aruco_detector=detector,
                )
            pose = active_pose_cfg.get_config()
            mode = str(body.get("mode", "single")).strip().lower()
            burst_n = max(1, min(5, int(body.get("burst_frames", pose["burst_frames"]))))
            interval_s = max(0.05, float(pose["burst_interval_ms"]) / 1000.0)
            last_captured_frame: list[Optional[np.ndarray]] = [None]

            def _capture_burst(n_frames: int, dt_s: float) -> list[np.ndarray]:
                if cam1_session is not None:
                    got_s = cam1_session.capture_burst_frames(n_frames, dt_s)
                    if got_s:
                        last_captured_frame[0] = got_s[-1]
                    return got_s
                out_frames: list[np.ndarray] = []
                for idx in range(max(1, int(n_frames))):
                    if idx > 0 and dt_s > 0.0:
                        time.sleep(min(0.6, dt_s))
                    got = capture_still_frames(cap=active_cap, num_frames=1, width=STILL_ARUCO_WIDTH, height=STILL_ARUCO_HEIGHT)
                    if got:
                        out_frames.append(got[-1])
                        last_captured_frame[0] = got[-1]
                return out_frames

            def _infer_lock_ctx():
                import contextlib

                return live_yolo_worker.infer_lock if live_yolo_worker is not None else contextlib.nullcontext()

            snap_bytes = b""
            if mode == "stereo_3pt":
                uart_status = active_uart.get_status()
                if not uart_status.get("esp32_connected"):
                    self._serve_json(
                        503,
                        {"ok": False, "error": "Chưa nối UART1 ESP32-S3 để chạy bước nhích Motion-Stereo 3 điểm."},
                    )
                    return

                def _step_fn(dist_mm: int):
                    res = active_uart.execute_motion_stereo_step(dist_mm=dist_mm, speed_mm_s=100, timeout_s=5.0)
                    return res.get("step_done") if res.get("ok") else None

                if cam1_session is not None:
                    cam1_session.lock_still_1080()
                try:
                    with _infer_lock_ctx():
                        raw_res = pipe.scan_three_point_stereo(_capture_burst, _step_fn, apply_rotation=True)
                finally:
                    if cam1_session is not None:
                        cam1_session.unlock_preview_640()
                if not raw_res.get("ok"):
                    self._serve_json(500, raw_res)
                    return
                if last_captured_frame[0] is not None:
                    rot_last = rotate_frame(last_captured_frame[0], str(pose["portrait_rotation"]))
                    snap_bytes = render_scan_snapshot_jpeg(
                        rot_last,
                        raw_res["targets"],
                        observations=(),
                        aruco_detector=detector,
                    )
                targets_json = [scanned_fruit_to_dict(t) for t in raw_res["targets"]]
                payload = {
                    "ok": True,
                    "mode": raw_res["mode"],
                    "views_captured": raw_res["views_captured"],
                    "steps": raw_res["steps"],
                    "targets_count": len(targets_json),
                    "targets": targets_json,
                    "has_snapshot": bool(snap_bytes),
                    "camera_pose": pose,
                    "yolo_backend": pipe.yolo_detector.backend_name,
                    "timestamp": time.time(),
                }
            else:
                frames = _capture_burst(burst_n, interval_s)
                if not frames:
                    self._serve_json(500, {"ok": False, "error": "Chụp khung hình tĩnh 1920x1080 thất bại."})
                    return
                with _infer_lock_ctx():
                    targets, _obs = pipe.scan_single_view(frames, apply_rotation=True)
                rot_last = rotate_frame(frames[-1], str(pose["portrait_rotation"]))
                snap_bytes = render_scan_snapshot_jpeg(
                    rot_last,
                    targets,
                    observations=_obs,
                    aruco_detector=detector,
                )
                targets_json = [scanned_fruit_to_dict(t) for t in targets]
                payload = {
                    "ok": True,
                    "mode": "single_burst",
                    "views_captured": 1,
                    "steps": [],
                    "targets_count": len(targets_json),
                    "targets": targets_json,
                    "has_snapshot": bool(snap_bytes),
                    "camera_pose": pose,
                    "yolo_backend": pipe.yolo_detector.backend_name,
                    "timestamp": time.time(),
                }

            global _LATEST_SCAN_JPEG
            with _LATEST_SCAN_LOCK:
                if snap_bytes:
                    _LATEST_SCAN_JPEG = snap_bytes
                _LATEST_SCAN_RESULT.clear()
                _LATEST_SCAN_RESULT.update(payload)
            self._serve_json(200, payload)

        def _handle_drive_config(self, body: dict[str, Any]) -> None:
            cur_cfg = active_uart.get_drive_config()
            try:
                speed = float(body["cruise_speed_mm_s"]) if body.get("cruise_speed_mm_s") is not None else float(cur_cfg["cruise_speed_mm_s"])
                if not (0.0 <= speed <= float(MAX_CRUISE_SPEED_MM_S)):
                    self._serve_json(400, {"ok": False, "error": f"cruise_speed_mm_s phải nằm trong [0, {MAX_CRUISE_SPEED_MM_S}]."})
                    return
                pwm = float(body["max_pwm_pct"]) if body.get("max_pwm_pct") is not None else float(cur_cfg["max_pwm_pct"])
                if pwm < 0.0:
                    self._serve_json(400, {"ok": False, "error": "max_pwm_pct không được âm."})
                    return
                diff_x1000: Optional[int] = None
                diff_ratio: Optional[float] = None
                if body.get("diff_ratio_x1000") is not None:
                    val = float(body["diff_ratio_x1000"])
                    if not (500.0 <= val <= 5000.0):
                        self._serve_json(400, {"ok": False, "error": "diff_ratio_x1000 phải trong [500, 5000]."})
                        return
                    diff_x1000 = int(round(val))
                elif body.get("diff_ratio") is not None:
                    val = float(body["diff_ratio"])
                    if not (0.5 <= val <= 5.0):
                        self._serve_json(400, {"ok": False, "error": "diff_ratio phải trong [0.5, 5.0]."})
                        return
                    diff_ratio = val
            except (TypeError, ValueError):
                self._serve_json(400, {"ok": False, "error": "Tham số cấu hình phải là số hợp lệ."})
                return
            self._serve_json(
                200,
                active_uart.set_drive_config(
                    cruise_speed_mm_s=int(round(speed)),
                    max_pwm_pct=min(MAX_SAFE_PWM_PCT, int(round(pwm))),
                    diff_ratio_x1000=diff_x1000,
                    diff_ratio=diff_ratio,
                ),
            )

        def _handle_drive_command(self, body: dict[str, Any]) -> None:
            action = str(body.get("action", "")).strip().lower()
            valid = ("forward", "reverse", "stop", "soft_estop", "clear_estop")
            if action not in valid:
                self._serve_json(400, {"ok": False, "error": f"action phải là một trong {valid}."})
                return
            speed_mm_s: Optional[int] = None
            if body.get("speed_mm_s") is not None:
                try:
                    sp = float(body["speed_mm_s"])
                except (TypeError, ValueError):
                    self._serve_json(400, {"ok": False, "error": "speed_mm_s không hợp lệ."})
                    return
                if abs(sp) > float(MAX_CRUISE_SPEED_MM_S):
                    self._serve_json(400, {"ok": False, "error": f"|speed_mm_s| phải <= {MAX_CRUISE_SPEED_MM_S}."})
                    return
                speed_mm_s = int(round(sp))
            max_dist_mm = 0
            if body.get("max_dist_mm") is not None:
                try:
                    dist_v = int(round(float(body["max_dist_mm"])))
                except (TypeError, ValueError):
                    self._serve_json(400, {"ok": False, "error": "max_dist_mm không hợp lệ."})
                    return
                if not (0 <= dist_v <= 65535):
                    self._serve_json(400, {"ok": False, "error": "max_dist_mm phải trong [0, 65535]."})
                    return
                max_dist_mm = dist_v
            self._serve_json(
                200,
                active_uart.send_drive_action(
                    action=action, speed_mm_s=speed_mm_s, max_dist_mm=max_dist_mm, use_imu_diff=bool(body.get("use_imu_diff", True))
                ),
            )

        def _serve_text(self, code: int, text: str) -> None:
            body = text.encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _serve_json(self, code: int, payload: dict[str, Any]) -> None:
            body = json.dumps(payload, indent=2, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _serve_html(self, body: bytes) -> None:
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _serve_jpeg(self, img: np.ndarray) -> None:
            ok_enc, encoded = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), int(JPEG_QUALITY)])
            if not ok_enc:
                self._serve_json(500, {"error": "Mã hóa JPEG thất bại."})
                return
            raw = encoded.tobytes()
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def _serve_snapshot(self, query: dict[str, list[str]]) -> None:
            active_cap = cap_provider() if cap_provider is not None else cap
            if active_cap is None:
                self._serve_json(503, {"error": "Camera 1 chưa sẵn sàng để chụp tĩnh."})
                return
            det_obj = detector if detector is not None else _get_preview_detector()
            try:
                num_frames = int(query.get("frames", [str(STILL_STABILIZE_FRAMES)])[0])
            except ValueError:
                self._serve_json(400, {"error": "Tham số 'frames' phải là số nguyên."})
                return
            detections, still_frame = capture_and_detect_still(
                cap=active_cap, detector=det_obj, num_frames=max(1, min(10, num_frames))
            )
            if still_frame is None:
                self._serve_json(500, {"error": "Chụp khung hình tĩnh 1920x1080 thất bại."})
                return
            if query.get("format", ["json"])[0].lower() == "jpg":
                self._serve_jpeg(det_obj.draw_detections(still_frame.copy(), detections, draw_axes=True))
                return
            h, w = still_frame.shape[:2]
            self._serve_json(
                200,
                {
                    "resolution": [w, h], "rotation": det_obj.portrait_rotation,
                    "count": len(detections), "detections": [detection_to_dict(d) for d in detections],
                },
            )

        def _serve_snapshot_targets(self, query: dict[str, list[str]]) -> None:
            from vision_fusion import frame_quality_to_dict, harvest_target_to_dict

            active_cap = cap_provider() if cap_provider is not None else cap
            if active_cap is None:
                self._serve_json(503, {"error": "Camera 1 chưa sẵn sàng để chụp tĩnh."})
                return
            eng = fusion_engine if fusion_engine is not None else _get_fusion_engine(detector=detector)
            try:
                num_frames = int(query.get("frames", [str(STILL_STABILIZE_FRAMES)])[0])
            except ValueError:
                self._serve_json(400, {"error": "Tham số 'frames' phải là số nguyên."})
                return
            targets, marker_dets, fruit_dets, fq, still_frame = capture_and_fuse_still(
                cap=active_cap, engine=eng, num_frames=max(1, min(10, num_frames))
            )
            if still_frame is None:
                self._serve_json(500, {"error": "Chụp khung hình tĩnh 1920x1080 thất bại."})
                return
            if query.get("format", ["json"])[0].lower() == "jpg":
                self._serve_jpeg(eng.draw_fused_overlay(still_frame.copy(), targets, marker_dets, fruit_dets, fq))
                return
            h, w = still_frame.shape[:2]
            self._serve_json(
                200,
                {
                    "resolution": [w, h],
                    "rotation": eng.aruco_detector.portrait_rotation,
                    "count": len(targets),
                    "fused_count": sum(1 for t in targets if t.source == "fused"),
                    "fruit_only_count": sum(1 for t in targets if t.source == "fruit_only"),
                    "fruit_count": len(fruit_dets),
                    "frame_quality": frame_quality_to_dict(fq),
                    "targets": [harvest_target_to_dict(t) for t in targets],
                },
            )

        def _serve_mjpeg(self, target_buffer: FrameBuffer) -> None:
            self.close_connection = True
            try:
                self.connection.settimeout(5.0)
            except OSError:
                pass
            self.send_response(200)
            self.send_header("Connection", "close")
            self.send_header("Age", "0")
            self.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
            self.send_header("Pragma", "no-cache")
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            target_buffer.add_client()
            last_id = -1
            try:
                while not target_buffer.is_stopped:
                    last_id, jpeg_bytes = target_buffer.wait_for_frame(last_id, timeout=1.0)
                    if jpeg_bytes is None:
                        continue
                    self.wfile.write(
                        b"--frame\r\nContent-Type: image/jpeg\r\n"
                        + f"Content-Length: {len(jpeg_bytes)}\r\n\r\n".encode("ascii")
                        + jpeg_bytes + b"\r\n"
                    )
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                pass
            finally:
                target_buffer.remove_client()

        def log_message(self, format: str, *args) -> None:
            return

    return StreamRequestHandler


class MJPEGStreamServer:
    """Daemon-threaded dual-camera ArUco MJPEG & HTTP config server wrapper."""

    def __init__(
        self,
        host: str = STREAM_HOST,
        port: int = STREAM_PORT,
        cap: Optional[cv2.VideoCapture] = None,
        detector=None,
        tree_buffer: Optional[FrameBuffer] = None,
        state_provider: Optional[Callable[[], dict[str, Any]]] = None,
        tree_provider: Optional[Callable[[], dict[str, Any]]] = None,
        cap_provider: Optional[Callable[[], Optional[cv2.VideoCapture]]] = None,
        fusion_engine=None,
        uart_reporter: Optional[UartHealthReporter] = None,
        sensors_provider: Optional[Callable[[], dict[str, Any]]] = None,
        git_status_provider: Optional[Callable[[], dict[str, Any]]] = None,
        git_sync_handler: Optional[Callable[[dict[str, Any]], dict[str, Any]]] = None,
        aruco_config_controller: Optional[ArucoConfigController] = None,
        camera_pose_controller: Optional[CameraPoseConfigController] = None,
        scan_pipeline=None,
        fsm_controller=None,
        cam1_session: Optional[Camera1SessionManager] = None,
        tree_worker=None,
        live_yolo_worker: Optional[LiveYoloOverlayWorker] = None,
    ) -> None:
        self.host = host
        self.buffer = FrameBuffer()
        self.tree_buffer = tree_buffer if tree_buffer is not None else FrameBuffer()
        self.uart_reporter = uart_reporter if uart_reporter is not None else UartHealthReporter(port=UART_DEFAULT_PORT)
        self.aruco_config_controller = (
            aruco_config_controller
            if aruco_config_controller is not None
            else ArucoConfigController(aruco_detector=detector)
        )
        self.camera_pose_controller = (
            camera_pose_controller
            if camera_pose_controller is not None
            else CameraPoseConfigController(scan_pipeline=scan_pipeline, aruco_detector=detector, fusion_engine=fusion_engine)
        )
        handler = _make_handler(
            self.buffer,
            cap=cap,
            detector=detector,
            tree_buffer=self.tree_buffer,
            state_provider=state_provider,
            tree_provider=tree_provider,
            cap_provider=cap_provider,
            fusion_engine=fusion_engine,
            uart_reporter=self.uart_reporter,
            sensors_provider=sensors_provider,
            git_status_provider=git_status_provider,
            git_sync_handler=git_sync_handler,
            aruco_config_controller=self.aruco_config_controller,
            camera_pose_controller=self.camera_pose_controller,
            scan_pipeline=scan_pipeline,
            fsm_controller=fsm_controller,
            cam1_session=cam1_session,
            tree_worker=tree_worker,
            live_yolo_worker=live_yolo_worker,
        )
        if host in ("", "0.0.0.0", "::"):
            try:
                self._httpd = DualStackHTTPServer(("::", port), handler)
            except OSError:
                self._httpd = ThreadedHTTPServer((host, port), handler)
        else:
            self._httpd = ThreadedHTTPServer((host, port), handler)
        self.port = int(self._httpd.server_address[1])
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._thread = threading.Thread(target=self._httpd.serve_forever, name="mjpeg-http-server", daemon=True)
        self._thread.start()
        print(
            f"[STREAM] Dashboard tại http://{self.host}:{self.port}/ "
            f"(Cam1: /video_feed | Cam2: /video_feed_tree | ArUco Config: /api/aruco/config)",
            flush=True,
        )

    def stop(self) -> None:
        self.buffer.stop()
        if self.tree_buffer is not self.buffer:
            self.tree_buffer.stop()
        self._httpd.shutdown()
        self._httpd.server_close()
        if self._thread is not None:
            self._thread.join(timeout=2.0)


def _compute_vision_flags(c1: CamStatus, c2: CamStatus, stream_active: bool) -> int:
    flags = VisionFlags.STREAM_ACTIVE if stream_active else VisionFlags.NONE
    if c1 == CamStatus.FAIL:
        flags |= VisionFlags.CAM_MAIN_ERR
    elif c1 == CamStatus.UNSTABLE:
        flags |= VisionFlags.CAM_MAIN_UNSTABLE
    if c2 == CamStatus.FAIL:
        flags |= VisionFlags.CAM_TREE_ERR
    elif c2 == CamStatus.UNSTABLE:
        flags |= VisionFlags.CAM_TREE_UNSTABLE
    return int(flags)


def run(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Robot Harvester Dual-Camera Pure ArUco & UART1 Health")
    parser.add_argument("--source", default=str(CAMERA_SOURCE), help="Camera 1 ('auto', index, hoặc /dev/video*)")
    parser.add_argument("--tree-source", default="auto", help="Nguồn Camera 2 ArUco cây ('auto' cho OV5647 CSI hoặc index USB)")
    parser.add_argument("--tree-manual-exposure", action="store_true", help="Tắt Auto Exposure cho Camera 2")
    parser.add_argument("--tree-exposure-us", type=int, default=TREE_CAMERA_EXPOSURE_US, help="ExposureTime (us) khi bật --tree-manual-exposure")
    parser.add_argument("--tree-gain", type=float, default=TREE_CAMERA_ANALOGUE_GAIN, help="AnalogueGain Camera 2 khi bật --tree-manual-exposure")
    parser.add_argument("--tree-ev", type=float, default=TREE_CAMERA_EV, help="Bù sáng EV cho Auto Exposure Camera 2")
    parser.add_argument("--no-tree", action="store_true", help="Tắt Camera 2 định danh cây")
    parser.add_argument("--aruco-config", type=Path, default=DEFAULT_ARUCO_CONFIG_PATH, help="File JSON cấu hình ArUco 2 camera")
    parser.add_argument("--camera-pose-config", type=Path, default=DEFAULT_CAMERA_POSE_CONFIG_PATH, help="File JSON cấu hình độ cao/góc đặt Camera 1")
    parser.add_argument("--yolo-model", default="", help="Đường dẫn model YOLO (.param/.onnx) cho pipeline quét trái")
    parser.add_argument("--uart-port", default=UART_DEFAULT_PORT, help="Cổng UART1 tới ESP32-S3 (mặc định /dev/serial0)")
    parser.add_argument("--no-uart", action="store_true", help="Tắt luồng gửi trạng thái UART1")
    parser.add_argument("--rotation", default=CAM_PORTRAIT_ROTATION, choices=VALID_ROTATIONS, help="Góc xoay Portrait")
    parser.add_argument("--port", type=int, default=STREAM_PORT, help="Cổng HTTP stream (mặc định 5000)")
    parser.add_argument("--focus", type=int, default=FIXED_FOCUS_VALUE, help="Giá trị focus_absolute cố định")
    parser.add_argument("--disable-auto-exposure", action="store_true", help="Khóa auto-exposure")
    parser.add_argument("--exposure", type=int, default=FIXED_EXPOSURE_VALUE, help="Giá trị exposure_time_absolute")
    parser.add_argument("--no-stream", action="store_true", help="Không mở HTTP server")
    parser.add_argument("--no-aruco", action="store_true", help="Tắt overlay nhận diện ArUco trên preview Cam 1")
    parser.add_argument("--enable-fruit", action="store_true", help="Bật phân đoạn màu trái CIE Lab dự phòng")
    parser.add_argument("--no-fruit", action="store_true", help="Tắt phân đoạn trái CIE Lab")
    parser.add_argument("--enable-circle-verify", action="store_true", help="Bật xác nhận hình tròn trên ROI cạnh ArUco")
    parser.add_argument("--no-circle-verify", action="store_true", help="Tắt xác nhận hình tròn trên ROI cạnh ArUco")
    args = parser.parse_args(argv)

    source: Union[int, str] = int(args.source) if str(args.source).isdigit() else args.source
    enable_stream = ENABLE_STREAM and not args.no_stream
    enable_aruco = ENABLE_ARUCO_PREVIEW and not args.no_aruco
    enable_fruit = (ENABLE_FRUIT_PREVIEW or args.enable_fruit) and not args.no_fruit
    enable_circle_verify = (ENABLE_CIRCLE_VERIFY_PREVIEW or args.enable_circle_verify) and not args.no_circle_verify

    stop_event = threading.Event()
    signal.signal(signal.SIGINT, lambda _s, _f: stop_event.set())
    signal.signal(signal.SIGTERM, lambda _s, _f: stop_event.set())

    aruco_cfg_ctrl = ArucoConfigController(config_path=args.aruco_config)
    initial_cfg = aruco_cfg_ctrl.get_config()

    pose_init_override = None
    loaded_pose = load_camera_pose_config(args.camera_pose_config)
    if str(args.yolo_model).strip():
        loaded_pose["yolo_model_path"] = str(args.yolo_model).strip()
        pose_init_override = loaded_pose
    camera_pose_ctrl = CameraPoseConfigController(config_path=args.camera_pose_config, initial_config=pose_init_override)
    initial_pose = camera_pose_ctrl.get_config()
    active_rotation = str(args.rotation) if args.rotation else str(initial_pose["portrait_rotation"])

    detector = _get_preview_detector(cam1_cfg=initial_cfg["cam1_fruit"], portrait_rotation=active_rotation) if enable_aruco else None
    fusion_engine = _get_fusion_engine(portrait_rotation=active_rotation, detector=detector) if (enable_aruco and enable_fruit) else None

    from fruit_scan_pipeline import FruitScanPipeline

    scan_pipeline = FruitScanPipeline(camera_pose_config=initial_pose, aruco_detector=detector)
    camera_pose_ctrl.bind(scan_pipeline=scan_pipeline, aruco_detector=detector, fusion_engine=fusion_engine)

    started_at = time.monotonic()
    state_lock = threading.Lock()
    cam1_state: dict[str, Any] = {
        "cap": None, "status": CamStatus.INIT, "fps": 0.0, "consecutive_fails": 0, "last_error": None,
    }

    tree_buffer = FrameBuffer()
    uart_reporter: Optional[UartHealthReporter] = None
    tree_worker = None

    if not args.no_tree:
        from tree_aruco_camera import TreeArucoCameraWorker

        c2 = initial_cfg["cam2_tree"]
        tree_worker = TreeArucoCameraWorker(
            source=args.tree_source,
            exposure_us=args.tree_exposure_us,
            auto_exposure=not args.tree_manual_exposure,
            analogue_gain=args.tree_gain,
            ev=args.tree_ev,
            frame_buffer=tree_buffer,
            jpeg_quality=JPEG_QUALITY,
            on_status_change=lambda _st: uart_reporter.notify_state_change() if uart_reporter is not None else None,
            dict_name=c2["dict_name"],
            marker_size_mm=c2["marker_size_mm"],
            id_min=c2["id_min"],
            id_max=c2["id_max"],
            confirm_frames=c2["confirm_frames"],
            corner_win_size=c2["corner_win_size"],
            min_marker_perimeter_rate=c2["min_marker_perimeter_rate"],
            error_correction_rate=c2["error_correction_rate"],
        )

    aruco_cfg_ctrl.bind(aruco_detector=detector, tree_worker=tree_worker)

    def _get_cam2_status() -> dict[str, Any]:
        if tree_worker is not None:
            return tree_worker.get_status()
        d = _default_tree_payload()
        d.update({"status": "FAIL", "status_code": int(CamStatus.FAIL), "exposure_mode": "disabled", "source": "disabled", "last_error": "Camera 2 đã bị tắt qua --no-tree."})
        return d

    def _build_vision_health() -> VisionHealthPayload:
        with state_lock:
            c1, fps1 = cam1_state["status"], float(cam1_state["fps"])
        with _TELEMETRY_LOCK:
            aruco_cnt = int(_LATEST_TELEMETRY.get("count", 0))
        tree_info = _get_cam2_status()
        c2, fps2, tree_id = CamStatus(int(tree_info["status_code"])), float(tree_info["fps"]), int(tree_info.get("tree_id", 0))
        fsm = FsmState.FAULT if (c1 == CamStatus.FAIL or c2 == CamStatus.FAIL) else (FsmState.READY if (c1 == CamStatus.OK and c2 == CamStatus.OK) else FsmState.BOOT)
        return VisionHealthPayload(
            cam_main_status=int(c1),
            cam_tree_status=int(c2),
            cam_main_fps_x10=min(65535, max(0, int(round(fps1 * 10.0)))),
            cam_tree_fps_x10=min(65535, max(0, int(round(fps2 * 10.0)))),
            fruit_aruco_count=min(255, max(0, aruco_cnt)),
            tree_aruco_id=min(255, max(0, tree_id)),
            fsm_state=int(fsm),
            vision_flags=_compute_vision_flags(c1, c2, enable_stream),
            uptime_s=min(65535, max(0, int(time.monotonic() - started_at))),
        )

    def _build_full_status() -> dict[str, Any]:
        health = _build_vision_health()
        with state_lock:
            c1_status, c1_fps, c1_fails, c1_err = cam1_state["status"], round(float(cam1_state["fps"]), 2), int(cam1_state["consecutive_fails"]), cam1_state["last_error"]
        with _TELEMETRY_LOCK:
            ar_info, tg_info = dict(_LATEST_TELEMETRY), dict(_LATEST_TARGETS_TELEMETRY)
        uart_info = uart_reporter.get_status() if uart_reporter is not None else {
            "pyserial_available": False, "port": args.uart_port, "baudrate": UART_BAUDRATE,
            "port_open": False, "esp32_connected": False, "uart_ever_connected": False,
            "tx_count": 0, "rx_count": 0, "esp_telemetry": None, "last_error": "UART1 đã bị tắt qua --no-uart.",
        }
        return {
            "read_only": True,
            "uptime_s": health.uptime_s,
            "frame_quality": tg_info.get("frame_quality"),
            "targets_count": int(tg_info.get("count", 0)),
            "fused_count": int(tg_info.get("fused_count", 0)),
            "fruit_only_count": int(tg_info.get("fruit_only_count", 0)),
            "aruco_config": aruco_cfg_ctrl.get_config(),
            "camera_pose": camera_pose_ctrl.get_config(),
            "cam_main": {
                "status": c1_status.name, "status_code": int(c1_status), "fps": c1_fps,
                "consecutive_fails": c1_fails, "aruco_count": int(ar_info.get("count", 0)),
                "targets_count": int(tg_info.get("count", 0)), "fused_count": int(tg_info.get("fused_count", 0)),
                "fruit_only_count": int(tg_info.get("fruit_only_count", 0)), "frame_quality": tg_info.get("frame_quality"),
                "resolution": ar_info.get("resolution", [0, 0]), "rotation": args.rotation, "source": str(source), "last_error": c1_err,
            },
            "cam_tree": _get_cam2_status(),
            "uart": uart_info,
            "vision_health": asdict(health),
        }

    if not args.no_uart:
        uart_reporter = UartHealthReporter(
            port=args.uart_port, baudrate=UART_BAUDRATE,
            health_provider=_build_vision_health, health_interval_s=UART_HEALTH_INTERVAL_S,
        )
        uart_reporter.start()

    if tree_worker is not None:
        tree_worker.start()

    cam1_session = Camera1SessionManager(
        cap_provider=lambda: cam1_state["cap"],
        still_width=STILL_ARUCO_WIDTH,
        still_height=STILL_ARUCO_HEIGHT,
        preview_width=FRAME_WIDTH,
        preview_height=FRAME_HEIGHT,
    )

    from fsm_harvest import HarvestFsmController, LiveUartHarvestIo

    fsm_io = LiveUartHarvestIo(uart_reporter=uart_reporter, cam1_session=cam1_session, tree_worker=tree_worker)
    fsm_controller = HarvestFsmController(
        io=fsm_io,
        pipeline=scan_pipeline,
        on_state_change=lambda _st: uart_reporter.notify_state_change() if uart_reporter is not None else None,
    )
    camera_pose_ctrl.bind(fsm_controller=fsm_controller)
    fsm_controller.start()

    def _is_match_active_now() -> bool:
        try:
            u_info = uart_reporter.get_status() if uart_reporter is not None else {}
            esp_t = u_info.get("esp_telemetry") or {}
            return bool(esp_t.get("match_active", False))
        except Exception:
            return False

    live_yolo_worker = LiveYoloOverlayWorker(
        scan_pipeline=scan_pipeline,
        match_locked_provider=_is_match_active_now,
        has_clients_provider=lambda: (server is not None and server.buffer.has_clients),
        is_still_locked_provider=cam1_session.is_locked_1080,
        enabled=True,
    )
    live_yolo_worker.start()

    server: Optional[MJPEGStreamServer] = None
    if enable_stream:
        server = MJPEGStreamServer(
            host=STREAM_HOST, port=args.port, detector=detector, tree_buffer=tree_buffer,
            state_provider=_build_full_status, tree_provider=_get_cam2_status,
            cap_provider=lambda: cam1_state["cap"], fusion_engine=fusion_engine,
            uart_reporter=uart_reporter, aruco_config_controller=aruco_cfg_ctrl,
            camera_pose_controller=camera_pose_ctrl, scan_pipeline=scan_pipeline,
            fsm_controller=fsm_controller, cam1_session=cam1_session, tree_worker=tree_worker,
            live_yolo_worker=live_yolo_worker,
        )
        server.start()
    else:
        print("[STREAM] Đã tắt web server để tối ưu CPU/RAM.", flush=True)

    encode_params = [int(cv2.IMWRITE_JPEG_QUALITY), int(JPEG_QUALITY)]
    last_open_attempt = last_placeholder_push = last_warn_time = 0.0
    prev_time = time.monotonic()
    frame_idx = 0

    def _set_cam1_status(new_status: CamStatus) -> None:
        changed = False
        with state_lock:
            if new_status != cam1_state["status"]:
                cam1_state["status"] = new_status
                changed = True
        if changed and uart_reporter is not None:
            uart_reporter.notify_state_change()

    def _push_cam1_placeholder(detail: str) -> None:
        if server is None:
            return
        ph = make_status_placeholder_frame("CAM1 C930e: NOT DETECTED", detail, FRAME_WIDTH, FRAME_HEIGHT)
        ok_enc, encoded = cv2.imencode(".jpg", ph, encode_params)
        if ok_enc:
            server.buffer.update(encoded.tobytes())

    def _release_cam1() -> None:
        with state_lock:
            cap_obj = cam1_state["cap"]
            cam1_state["cap"] = None
        if cap_obj is not None:
            try:
                cap_obj.release()
            except Exception:
                pass

    try:
        while not stop_event.is_set():
            now = time.monotonic()
            cap_obj = cam1_state["cap"]
            if cap_obj is None:
                if (now - last_open_attempt) >= CAM_RECONNECT_INTERVAL_S or last_open_attempt == 0.0:
                    last_open_attempt = now
                    try:
                        new_cap = open_camera(source=source, fixed_focus=args.focus, disable_auto_exposure=args.disable_auto_exposure, fixed_exposure=args.exposure)
                        with state_lock:
                            cam1_state.update({"cap": new_cap, "consecutive_fails": 0, "fps": 0.0, "last_error": None})
                        prev_time = time.monotonic()
                        cap_obj = new_cap
                    except Exception as exc:
                        with state_lock:
                            cam1_state["consecutive_fails"] += 1
                            cam1_state["last_error"] = str(exc)
                            fails = cam1_state["consecutive_fails"]
                        _set_cam1_status(evaluate_camera_health(False, fails, 0.0, CAM_MAIN_MIN_STABLE_FPS, CAM_MAX_CONSECUTIVE_FAILS, started_at, now=now))
                        if (now - last_warn_time) >= 3.0:
                            print(f"[CAM1] Chưa mở được camera ({exc}), thử lại sau 3.0s...", file=sys.stderr, flush=True)
                            last_warn_time = now
                if cap_obj is None:
                    if (now - last_placeholder_push) >= 0.5:
                        last_placeholder_push = now
                        _push_cam1_placeholder(cam1_state["last_error"] or "Đang chờ Logitech C930e...")
                    stop_event.wait(timeout=0.1)
                    continue

            with _CAP_LOCK:
                ok, frame = cap_obj.read()
            now = time.monotonic()
            if not ok or frame is None:
                with state_lock:
                    cam1_state["consecutive_fails"] += 1
                    fails, ema = cam1_state["consecutive_fails"], float(cam1_state["fps"])
                    cam1_state["last_error"] = "Đọc khung hình C930e thất bại."
                _set_cam1_status(evaluate_camera_health(True, fails, ema, CAM_MAIN_MIN_STABLE_FPS, CAM_MAX_CONSECUTIVE_FAILS, started_at, now=now))
                if fails >= CAM_MAX_CONSECUTIVE_FAILS:
                    _release_cam1()
                    _push_cam1_placeholder("Mất khung hình C930e quá 10 lần liên tiếp.")
                else:
                    stop_event.wait(timeout=0.05)
                continue

            dt = now - prev_time
            prev_time = now
            with state_lock:
                cam1_state["consecutive_fails"] = 0
                cam1_state["last_error"] = None
                if dt > 0:
                    inst_fps = 1.0 / dt
                    prev_ema = float(cam1_state["fps"])
                    cam1_state["fps"] = inst_fps if prev_ema == 0.0 else (0.9 * prev_ema + 0.1 * inst_fps)
                ema = float(cam1_state["fps"])
            _set_cam1_status(evaluate_camera_health(True, 0, ema, CAM_MAIN_MIN_STABLE_FPS, CAM_MAX_CONSECUTIVE_FAILS, started_at, now=now))

            frame_idx += 1
            processed = process_frame(
                frame, fps=ema, detector=detector, portrait_rotation=args.rotation,
                enable_aruco=enable_aruco, enable_fruit=enable_fruit, fusion_engine=fusion_engine,
                fruit_scale=FRUIT_PREVIEW_DOWNSCALE, enable_circle_verify=enable_circle_verify,
                compute_quality=(frame_idx % 10 == 1), live_yolo_worker=live_yolo_worker,
            )
            if server is not None and server.buffer.has_clients:
                out_img = (
                    cv2.resize(processed, (FRAME_WIDTH, FRAME_HEIGHT), interpolation=cv2.INTER_AREA)
                    if cam1_session.is_locked_1080() and processed.shape[1] > FRAME_WIDTH
                    else processed
                )
                ok_enc, encoded = cv2.imencode(".jpg", out_img, encode_params)
                if ok_enc:
                    server.buffer.update(encoded.tobytes())
    except KeyboardInterrupt:
        pass
    finally:
        live_yolo_worker.stop()
        fsm_controller.stop()
        _release_cam1()
        if tree_worker is not None:
            tree_worker.stop()
        if uart_reporter is not None:
            uart_reporter.stop()
        if server is not None:
            server.stop()
        print("[EXIT] Đã giải phóng 2 camera, UART1 và đóng stream server an toàn.", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(run())
