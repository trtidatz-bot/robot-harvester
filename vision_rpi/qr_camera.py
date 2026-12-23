"""Luồng Camera 2 đọc mã QR trong khe ray 200mm (RPi V1.3 OV5647 CSI-2).

Hỗ trợ:
- Mặc định dùng `picamera2` trên Raspberry Pi 4B (`640x480 @ 30fps`, `AeEnable=True`, `AeExposureMode=Short`, `EV=+0.7`; hỗ trợ `--qr-manual-exposure` `16000 us` dự phòng).
- Khi truyền `--qr-source` cụ thể (VD `1` hoặc `/dev/video2`), dùng OpenCV để test bằng webcam USB trên PC.
- Không crash khi chưa cắm camera CSI/USB: chuyển trạng thái `FAIL`, hiển thị khung
  `CAM2 OV5647: NOT DETECTED` trên `/video_feed_qr`, tự thử kết nối lại mỗi 3.0s và báo qua UART1.
"""

from __future__ import annotations

import json
import re
import threading
import time
from typing import Any, Callable, Optional, Union

import cv2
import numpy as np

try:
    from pyzbar import pyzbar as _pyzbar  # type: ignore
    from pyzbar.pyzbar import ZBarSymbol as _ZBarSymbol  # type: ignore
except ImportError:
    _pyzbar = None
    _ZBarSymbol = None

try:
    from picamera2 import Picamera2  # type: ignore
except ImportError:
    Picamera2 = None

try:
    from libcamera import controls as _libcam_controls  # type: ignore
except ImportError:
    _libcam_controls = None

from uart_health import CamStatus
from vision_config import (
    CAM_MAX_CONSECUTIVE_FAILS,
    CAM_QR_MIN_STABLE_FPS,
    CAM_RECONNECT_INTERVAL_S,
    QR_CAMERA_ANALOGUE_GAIN,
    QR_CAMERA_AUTO_EXPOSURE,
    QR_CAMERA_BRIGHTNESS,
    QR_CAMERA_CONTRAST,
    QR_CAMERA_EV,
    QR_CAMERA_EXPOSURE_US,
    QR_CAMERA_FPS,
    QR_CAMERA_RESOLUTION,
)

_TREE_ID_PATTERNS: tuple[re.Pattern[str], ...] = (
    re.compile(r"^\s*(\d+)\s*$"),
    re.compile(r"(?:TREE|CAY|ID)\s*[:=_\-#]?\s*(\d+)", re.IGNORECASE),
    re.compile(r"^T\s*[:=_\-]?\s*(\d+)\b", re.IGNORECASE),
)


def parse_qr_tree_id(raw_text: str) -> Optional[int]:
    """Trích xuất `tree_id` từ chuỗi QR (VD: '1', 'TREE_2', 'ID:3', JSON)."""
    if not raw_text:
        return None
    text = str(raw_text).strip()
    if not text:
        return None

    for pattern in _TREE_ID_PATTERNS:
        match = pattern.search(text)
        if match:
            try:
                val = int(match.group(1))
                return val if 0 <= val <= 255 else None
            except ValueError:
                pass

    if text.startswith("{") and text.endswith("}"):
        try:
            obj = json.loads(text)
            if isinstance(obj, dict):
                for key in ("tree_id", "id", "tree"):
                    if key in obj:
                        val = int(obj[key])
                        return val if 0 <= val <= 255 else None
        except (ValueError, TypeError, json.JSONDecodeError):
            pass

    return None


def decode_qr_codes(
    frame: np.ndarray,
    cv_detector: Optional[cv2.QRCodeDetector] = None,
    allow_cv_fallback: bool = False,
) -> list[dict[str, Any]]:
    """Giải mã toàn bộ thẻ QR trong ảnh bằng `pyzbar` (fallback `cv2.QRCodeDetector`)."""
    if frame is None or frame.size == 0:
        return []

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    results: list[dict[str, Any]] = []

    if _pyzbar is not None:
        try:
            if _ZBarSymbol is not None:
                decoded = _pyzbar.decode(gray, symbols=[_ZBarSymbol.QRCODE])
            else:
                decoded = _pyzbar.decode(gray)
        except Exception:
            decoded = []
        for item in decoded:
            raw = item.data.decode("utf-8", errors="replace").strip()
            pts: list[list[int]] = []
            polygon = getattr(item, "polygon", None)
            if polygon:
                pts = [[int(p.x), int(p.y)] for p in polygon]
            elif getattr(item, "rect", None) is not None:
                r = item.rect
                pts = [
                    [int(r.left), int(r.top)],
                    [int(r.left + r.width), int(r.top)],
                    [int(r.left + r.width), int(r.top + r.height)],
                    [int(r.left), int(r.top + r.height)],
                ]
            results.append(
                {
                    "text": raw,
                    "tree_id": parse_qr_tree_id(raw),
                    "points": pts,
                }
            )
        if not allow_cv_fallback or results:
            return results

    detector = cv_detector if cv_detector is not None else cv2.QRCodeDetector()
    try:
        if hasattr(detector, "detectAndDecodeMulti"):
            ok_multi, decoded_info, points, _ = detector.detectAndDecodeMulti(gray)
            if ok_multi and decoded_info is not None:
                for idx, raw in enumerate(decoded_info):
                    text = str(raw).strip()
                    if not text:
                        continue
                    pts = []
                    if points is not None and idx < len(points):
                        pts = [[int(round(p[0])), int(round(p[1]))] for p in points[idx]]
                    results.append(
                        {
                            "text": text,
                            "tree_id": parse_qr_tree_id(text),
                            "points": pts,
                        }
                    )
                if results:
                    return results

        text_single, pts_single, _ = detector.detectAndDecode(gray)
        text_single = str(text_single).strip() if text_single else ""
        if text_single:
            pts = []
            if pts_single is not None:
                arr = np.asarray(pts_single).reshape(-1, 2)
                pts = [[int(round(p[0])), int(round(p[1]))] for p in arr]
            results.append(
                {
                    "text": text_single,
                    "tree_id": parse_qr_tree_id(text_single),
                    "points": pts,
                }
            )
    except Exception:
        pass

    return results


def select_csi_camera_num(camera_infos: list[dict[str, Any]]) -> Optional[int]:
    """Chọn chỉ số `Num` của camera CSI-2 (loại bỏ webcam USB `usb@` trong libcamera)."""
    for idx, info in enumerate(camera_infos):
        cam_id = str(info.get("Id", "")).lower()
        model = str(info.get("Model", "")).lower()
        if "usb@" in cam_id or "uvc" in cam_id:
            continue
        # Ưu tiên rõ ràng cảm biến CSI / OV5647 / IMX / i2c / unicam
        if any(tok in cam_id or tok in model for tok in ("ov5647", "imx", "i2c", "csi", "unicam")) or cam_id:
            num = info.get("Num", idx)
            return int(num)
    return None


class QrCameraWorker:
    """Daemon worker quản lý Camera 2 OV5647, giải mã QR và cập nhật MJPEG FrameBuffer."""

    def __init__(
        self,
        source: Union[int, str] = "auto",
        resolution: tuple[int, int] = QR_CAMERA_RESOLUTION,
        fps: int = QR_CAMERA_FPS,
        exposure_us: int = QR_CAMERA_EXPOSURE_US,
        auto_exposure: bool = QR_CAMERA_AUTO_EXPOSURE,
        analogue_gain: float = QR_CAMERA_ANALOGUE_GAIN,
        ev: float = QR_CAMERA_EV,
        brightness: float = QR_CAMERA_BRIGHTNESS,
        contrast: float = QR_CAMERA_CONTRAST,
        frame_buffer: Any = None,
        jpeg_quality: int = 75,
        on_status_change: Optional[Callable[[CamStatus], None]] = None,
    ) -> None:
        from camera_stream import FrameBuffer

        self.source: Union[int, str] = (
            int(source) if isinstance(source, str) and source.isdigit() else source
        )
        self.resolution = (int(resolution[0]), int(resolution[1]))
        self.fps = int(fps)
        self.exposure_us = int(exposure_us)
        self.auto_exposure = bool(auto_exposure)
        self.analogue_gain = float(analogue_gain)
        self.ev = float(ev)
        self.brightness = float(brightness)
        self.contrast = float(contrast)
        self.frame_buffer = frame_buffer if frame_buffer is not None else FrameBuffer()
        self.jpeg_quality = int(jpeg_quality)
        self.on_status_change = on_status_change

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._cv_qr_detector = cv2.QRCodeDetector()

        self._started_at: float = time.monotonic()
        self._status: CamStatus = CamStatus.INIT
        self._ema_fps: float = 0.0
        self._mean_luma: float = 0.0
        self._exposure_mode: str = "auto" if self.auto_exposure else "manual"
        self._consecutive_fails: int = 0
        self._qr_tree_id: int = 0
        self._last_text: Optional[str] = None
        self._active_detections: list[dict[str, Any]] = []
        self._last_seen_monotonic: Optional[float] = None
        self._backend: str = "none"
        self._last_error: Optional[str] = None

        self._picam2: Any = None
        self._cap: Optional[cv2.VideoCapture] = None

    def reset_qr(self) -> None:
        """Xóa kết quả QR đã chốt trước đó để test nhiều thẻ liên tiếp."""
        with self._lock:
            self._qr_tree_id = 0
            self._last_text = None
            self._active_detections = []
            self._last_seen_monotonic = None

    @property
    def buffer(self):
        return self.frame_buffer

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._started_at = time.monotonic()
        self._thread = threading.Thread(
            target=self._run_loop,
            name="qr-camera-worker",
            daemon=True,
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.5)
            self._thread = None
        self._close_device()

    def _close_device(self) -> None:
        if self._picam2 is not None:
            try:
                self._picam2.stop()
            except Exception:
                pass
            try:
                self._picam2.close()
            except Exception:
                pass
            self._picam2 = None

        if self._cap is not None:
            try:
                self._cap.release()
            except Exception:
                pass
            self._cap = None

    def _open_device(self) -> bool:
        from camera_stream import get_capture_backend

        self._close_device()

        if str(self.source).lower() == "auto":
            if Picamera2 is None:
                self._backend = "picamera2"
                self._last_error = "picamera2 chưa khả dụng (không tìm thấy camera CSI OV5647)."
                return False
            try:
                infos = Picamera2.global_camera_info() if hasattr(Picamera2, "global_camera_info") else []
                csi_num = select_csi_camera_num(infos)
                if csi_num is None:
                    self._backend = "picamera2"
                    self._last_error = "Không tìm thấy camera CSI OV5647 (chỉ thấy UVC USB hoặc trống)."
                    return False
                picam2 = Picamera2(camera_num=csi_num)
                self._picam2 = picam2
                frame_period_us = max(1000, int(1_000_000 / max(1, self.fps)))
                config = picam2.create_video_configuration(
                    main={"size": self.resolution, "format": "RGB888"},
                )
                picam2.configure(config)
                picam2.start()
                try:
                    picam2.set_controls(
                        {"FrameDurationLimits": (frame_period_us, max(frame_period_us, 33333))}
                    )
                except Exception:
                    pass
                try:
                    picam2.set_controls({"AwbEnable": True})
                except Exception:
                    pass

                if self.auto_exposure:
                    try:
                        picam2.set_controls(
                            {
                                "AeEnable": True,
                                "ExposureValue": float(self.ev),
                            }
                        )
                    except Exception:
                        pass
                    if _libcam_controls is not None and hasattr(_libcam_controls, "AeExposureModeEnum"):
                        try:
                            picam2.set_controls(
                                {"AeExposureMode": _libcam_controls.AeExposureModeEnum.Short}
                            )
                        except Exception:
                            pass
                    ae_desc = f"AE=AUTO EV={self.ev:+.2f}"
                else:
                    try:
                        picam2.set_controls(
                            {
                                "AeEnable": False,
                                "ExposureTime": int(self.exposure_us),
                                "AnalogueGain": float(self.analogue_gain),
                            }
                        )
                    except Exception:
                        pass
                    ae_desc = f"AE=MANUAL exp={self.exposure_us}us gain={self.analogue_gain:.1f}x"

                try:
                    picam2.set_controls(
                        {
                            "Brightness": float(self.brightness),
                            "Contrast": float(self.contrast),
                        }
                    )
                except Exception:
                    pass

                self._backend = "picamera2"
                self._exposure_mode = "auto" if self.auto_exposure else "manual"
                self._last_error = None
                print(
                    f"[CAM2 QR] Đã mở OV5647 CSI (#{csi_num}) qua picamera2 "
                    f"({self.resolution[0]}x{self.resolution[1]} @ {self.fps}fps, {ae_desc}).",
                    flush=True,
                )
                return True
            except Exception as exc:
                self._backend = "picamera2"
                self._last_error = f"Không mở được OV5647 CSI: {exc}"
                self._close_device()
                return False

        # Fallback OpenCV khi truyền chỉ số/đường dẫn USB cụ thể (--qr-source)
        backend = get_capture_backend()
        cap = cv2.VideoCapture(self.source, backend)
        if not cap.isOpened():
            cap.release()
            self._backend = "opencv"
            self._last_error = f"Không mở được QR camera '{self.source}'."
            return False

        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(self.resolution[0]))
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(self.resolution[1]))
        cap.set(cv2.CAP_PROP_FPS, float(self.fps))
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1.0)
        self._cap = cap
        self._backend = "opencv"
        self._last_error = None
        print(
            f"[CAM2 QR] Đã mở nguồn OpenCV '{self.source}' ({self.resolution[0]}x{self.resolution[1]}).",
            flush=True,
        )
        return True

    def _read_frame(self) -> tuple[bool, Optional[np.ndarray]]:
        if self._picam2 is not None:
            try:
                frame = self._picam2.capture_array("main")
                if frame is None or frame.size == 0:
                    return False, None
                return True, np.ascontiguousarray(frame)
            except Exception as exc:
                self._last_error = f"Lỗi đọc picamera2: {exc}"
                return False, None

        if self._cap is not None:
            ok, frame = self._cap.read()
            if not ok or frame is None:
                return False, None
            return True, frame

        return False, None

    def _set_status(self, new_status: CamStatus) -> None:
        changed = False
        with self._lock:
            if new_status != self._status:
                self._status = new_status
                changed = True
        if changed and self.on_status_change is not None:
            try:
                self.on_status_change(new_status)
            except Exception:
                pass

    def _push_placeholder(self, detail: str) -> None:
        from camera_stream import make_status_placeholder_frame

        frame = make_status_placeholder_frame(
            title="CAM2 OV5647: NOT DETECTED",
            detail=detail,
            width=self.resolution[0],
            height=self.resolution[1],
        )
        ok_enc, encoded = cv2.imencode(
            ".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality]
        )
        if ok_enc:
            self.frame_buffer.update(encoded.tobytes())

    def _draw_overlay(
        self,
        frame: np.ndarray,
        detections: list[dict[str, Any]],
        fps: float,
        status: CamStatus,
        qr_tree_id: int,
        mean_luma: float = 0.0,
    ) -> np.ndarray:
        work = frame.copy()
        for det in detections:
            pts = det.get("points") or []
            if len(pts) >= 3:
                poly = np.array(pts, dtype=np.int32).reshape((-1, 1, 2))
                cv2.polylines(work, [poly], True, (0, 255, 0), 2, cv2.LINE_AA)
                anchor = (int(pts[0][0]), max(20, int(pts[0][1]) - 8))
            else:
                anchor = (16, 62)
            label = det["text"]
            if det.get("tree_id") is not None:
                label = f"TREE #{det['tree_id']} ({label})"
            cv2.putText(work, label, anchor, cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(work, label, anchor, cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2, cv2.LINE_AA)

        header = "Camera 2"
        cv2.putText(work, header, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(work, header, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (56, 189, 248), 2, cv2.LINE_AA)
        return work

    def _run_loop(self) -> None:
        from camera_stream import evaluate_camera_health

        encode_params = [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality]
        opened = False
        last_open_attempt = 0.0
        last_placeholder_push = 0.0
        prev_time = time.monotonic()

        while not self._stop_event.is_set():
            now = time.monotonic()

            if not opened:
                if (now - last_open_attempt) >= CAM_RECONNECT_INTERVAL_S or last_open_attempt == 0.0:
                    last_open_attempt = now
                    opened = self._open_device()
                    if opened:
                        with self._lock:
                            self._consecutive_fails = 0
                            self._ema_fps = 0.0
                        prev_time = time.monotonic()
                    else:
                        with self._lock:
                            self._consecutive_fails += 1
                            fails = self._consecutive_fails
                            err = self._last_error or "Đang chờ kết nối OV5647 CSI..."
                        new_status = evaluate_camera_health(
                            opened=False,
                            consecutive_fails=fails,
                            ema_fps=0.0,
                            min_stable_fps=CAM_QR_MIN_STABLE_FPS,
                            max_consecutive_fails=CAM_MAX_CONSECUTIVE_FAILS,
                            started_at=self._started_at,
                            now=now,
                        )
                        self._set_status(new_status)

                if not opened:
                    if (now - last_placeholder_push) >= 0.5:
                        last_placeholder_push = now
                        self._push_placeholder(self._last_error or "Thử kết nối lại mỗi 3.0s...")
                    self._stop_event.wait(timeout=0.1)
                    continue

            ok, frame = self._read_frame()
            now = time.monotonic()
            if not ok or frame is None:
                with self._lock:
                    self._consecutive_fails += 1
                    fails = self._consecutive_fails
                    ema = self._ema_fps
                new_status = evaluate_camera_health(
                    opened=True,
                    consecutive_fails=fails,
                    ema_fps=ema,
                    min_stable_fps=CAM_QR_MIN_STABLE_FPS,
                    max_consecutive_fails=CAM_MAX_CONSECUTIVE_FAILS,
                    started_at=self._started_at,
                    now=now,
                )
                self._set_status(new_status)
                if fails >= CAM_MAX_CONSECUTIVE_FAILS:
                    self._close_device()
                    opened = False
                    self._last_error = "Mất khung hình OV5647 quá 10 lần liên tiếp."
                    self._push_placeholder(self._last_error)
                else:
                    self._stop_event.wait(timeout=0.05)
                continue

            dt = now - prev_time
            prev_time = now
            mean_luma = float(frame[::4, ::4].mean())
            with self._lock:
                self._consecutive_fails = 0
                self._mean_luma = mean_luma
                if dt > 0:
                    inst_fps = 1.0 / dt
                    self._ema_fps = inst_fps if self._ema_fps == 0.0 else (0.9 * self._ema_fps + 0.1 * inst_fps)
                ema = self._ema_fps

            new_status = evaluate_camera_health(
                opened=True,
                consecutive_fails=0,
                ema_fps=ema,
                min_stable_fps=CAM_QR_MIN_STABLE_FPS,
                max_consecutive_fails=CAM_MAX_CONSECUTIVE_FAILS,
                started_at=self._started_at,
                now=now,
            )
            self._set_status(new_status)

            detections = decode_qr_codes(frame, cv_detector=self._cv_qr_detector)
            with self._lock:
                self._active_detections = detections
                if detections:
                    self._last_seen_monotonic = now
                    self._last_text = detections[0]["text"]
                    for det in detections:
                        if det.get("tree_id") is not None and det["tree_id"] > 0:
                            self._qr_tree_id = int(det["tree_id"])
                            break
                tree_id_now = self._qr_tree_id

            if self.frame_buffer.has_clients:
                annotated = self._draw_overlay(
                    frame, detections, ema, new_status, tree_id_now, mean_luma=mean_luma
                )
                ok_enc, encoded = cv2.imencode(".jpg", annotated, encode_params)
                if ok_enc:
                    self.frame_buffer.update(encoded.tobytes())

        self._close_device()

    def get_status(self) -> dict[str, Any]:
        """Trả về trạng thái & dữ liệu QR gần nhất cho `/api/status` và `/api/qr`."""
        now = time.monotonic()
        with self._lock:
            last_seen_age = (
                round(now - self._last_seen_monotonic, 3)
                if self._last_seen_monotonic is not None
                else None
            )
            return {
                "status": self._status.name,
                "status_code": int(self._status),
                "fps": round(float(self._ema_fps), 2),
                "mean_luma": round(float(self._mean_luma), 1),
                "exposure_mode": self._exposure_mode,
                "consecutive_fails": self._consecutive_fails,
                "qr_tree_id": self._qr_tree_id,
                "last_text": self._last_text,
                "active_count": len(self._active_detections),
                "detections": list(self._active_detections),
                "last_seen_age_s": last_seen_age,
                "source": str(self.source),
                "backend": self._backend,
                "last_error": self._last_error,
            }
