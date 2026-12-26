"""Luồng Camera 2 đọc mã ArUco định danh cây trong khe ray 200mm (RPi V1.3 OV5647 CSI-2).

Thuần OpenCV `cv2.aruco` (mặc định `DICT_4X4_100`, cạnh `75x75 mm`, lọc cứng `ID 1..6` = `T1..T6`,
xác nhận liên tiếp >= 2 khung hình chống nhận nhầm).
Hỗ trợ:
- Cập nhật nóng cấu hình ArUco (`update_aruco_config()`) an toàn đa luồng từ Web Dashboard.
- Mặc định dùng `picamera2` trên Raspberry Pi 4B (`640x480 @ 30fps`, `AeEnable=True`,
  `AeExposureMode=Short`, `EV=+0.7`; hỗ trợ `--tree-manual-exposure` dự phòng).
- Khi truyền `--tree-source` cụ thể (VD `1` hoặc `/dev/video2`), dùng OpenCV để test bằng USB webcam.
- Không crash khi chưa cắm camera CSI/USB: chuyển trạng thái `FAIL`, hiển thị placeholder
  `CAM2 OV5647: NOT DETECTED` trên `/video_feed_tree`, tự thử kết nối lại mỗi 3.0s và báo qua UART1.
"""

from __future__ import annotations

import threading
import time
from typing import Any, Callable, Collection, Optional, Union

import cv2
import numpy as np

try:
    from picamera2 import Picamera2  # type: ignore
except ImportError:
    Picamera2 = None

try:
    from libcamera import controls as _libcam_controls  # type: ignore
except ImportError:
    _libcam_controls = None

from aruco_detector import build_aruco_detector_params
from uart_health import CamStatus
from vision_config import (
    ARUCO_CORNER_WIN_SIZE,
    ARUCO_ERROR_CORRECTION_RATE,
    CAM_MAX_CONSECUTIVE_FAILS,
    CAM_RECONNECT_INTERVAL_S,
    CAM_TREE_MIN_STABLE_FPS,
    TREE_ARUCO_DICT_NAME,
    TREE_ARUCO_MIN_PERIMETER_RATE,
    TREE_ARUCO_SIZE_MM,
    TREE_CAMERA_ANALOGUE_GAIN,
    TREE_CAMERA_AUTO_EXPOSURE,
    TREE_CAMERA_BRIGHTNESS,
    TREE_CAMERA_CONTRAST,
    TREE_CAMERA_EV,
    TREE_CAMERA_EXPOSURE_US,
    TREE_CAMERA_FPS,
    TREE_CAMERA_RESOLUTION,
    TREE_CONFIRM_CONSECUTIVE_FRAMES,
    TREE_MARKER_ID_MAX,
    TREE_MARKER_ID_MIN,
    validate_cam2_aruco_config,
)


def build_tree_aruco_detector(
    dict_name: str = TREE_ARUCO_DICT_NAME,
    *,
    corner_win_size: int = ARUCO_CORNER_WIN_SIZE,
    min_marker_perimeter_rate: float = TREE_ARUCO_MIN_PERIMETER_RATE,
    error_correction_rate: float = ARUCO_ERROR_CORRECTION_RATE,
):
    """Khởi tạo bộ giải mã ArUco OpenCV tối ưu cho thẻ cây ở khe ray 200 mm."""
    if not hasattr(cv2, "aruco"):
        raise RuntimeError("OpenCV hiện tại thiếu module cv2.aruco.")
    if not hasattr(cv2.aruco, dict_name):
        raise ValueError(f"Họ mã ArUco '{dict_name}' không được hỗ trợ trong cv2.aruco.")

    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    params = build_aruco_detector_params(
        corner_win_size=corner_win_size,
        min_marker_perimeter_rate=min_marker_perimeter_rate,
        error_correction_rate=error_correction_rate,
    )
    detector = (
        cv2.aruco.ArucoDetector(dictionary, params)
        if hasattr(cv2.aruco, "ArucoDetector")
        else None
    )
    return dictionary, params, detector


def decode_tree_aruco_markers(
    frame: np.ndarray,
    dict_name: str = TREE_ARUCO_DICT_NAME,
    allowed_ids: Optional[Collection[int]] = range(TREE_MARKER_ID_MIN, TREE_MARKER_ID_MAX + 1),
    *,
    corner_win_size: int = ARUCO_CORNER_WIN_SIZE,
    min_marker_perimeter_rate: float = TREE_ARUCO_MIN_PERIMETER_RATE,
    error_correction_rate: float = ARUCO_ERROR_CORRECTION_RATE,
    aruco_dict=None,
    aruco_params=None,
    aruco_detector=None,
) -> list[dict[str, Any]]:
    """Giải mã thẻ ArUco định danh cây (mặc định `DICT_4X4_100`, `75x75 mm`, lọc `ID 1..6`)."""
    if frame is None or frame.size == 0 or not hasattr(cv2, "aruco"):
        return []

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    if aruco_detector is None and (aruco_dict is None or aruco_params is None):
        aruco_dict, aruco_params, aruco_detector = build_tree_aruco_detector(
            dict_name,
            corner_win_size=corner_win_size,
            min_marker_perimeter_rate=min_marker_perimeter_rate,
            error_correction_rate=error_correction_rate,
        )

    try:
        if aruco_detector is not None:
            corners_list, ids, _ = aruco_detector.detectMarkers(gray)
        else:
            corners_list, ids, _ = cv2.aruco.detectMarkers(
                gray, aruco_dict, parameters=aruco_params
            )
    except Exception:
        return []

    if ids is None or len(ids) == 0:
        return []

    allowed_set = {int(v) for v in allowed_ids} if allowed_ids is not None else None
    results: list[dict[str, Any]] = []
    for raw_corners, raw_id in zip(corners_list, ids.ravel()):
        tid = int(raw_id)
        if allowed_set is not None and tid not in allowed_set:
            continue
        pts = np.asarray(raw_corners, dtype=np.float64).reshape(4, 2)
        edges = [float(np.linalg.norm(pts[(i + 1) % 4] - pts[i])) for i in range(4)]
        results.append(
            {
                "text": f"T{tid}",
                "tree_id": tid,
                "marker_id": tid,
                "points": [[int(round(p[0])), int(round(p[1]))] for p in pts],
                "center_px": [round(float(np.mean(pts[:, 0])), 1), round(float(np.mean(pts[:, 1])), 1)],
                "size_px": round(sum(edges) / 4.0, 1),
            }
        )

    results.sort(key=lambda item: float(item["size_px"]), reverse=True)
    return results


def select_csi_camera_num(camera_infos: list[dict[str, Any]]) -> Optional[int]:
    """Chọn chỉ số `Num` của camera CSI-2 (loại bỏ webcam USB `usb@` trong libcamera)."""
    for idx, info in enumerate(camera_infos):
        cam_id = str(info.get("Id", "")).lower()
        model = str(info.get("Model", "")).lower()
        if "usb@" in cam_id or "uvc" in cam_id:
            continue
        if any(tok in cam_id or tok in model for tok in ("ov5647", "imx", "i2c", "csi", "unicam")) or cam_id:
            return int(info.get("Num", idx))
    return None


class TreeArucoCameraWorker:
    """Daemon worker quản lý Camera 2 OV5647, giải mã ArUco cây và cập nhật MJPEG FrameBuffer."""

    def __init__(
        self,
        source: Union[int, str] = "auto",
        resolution: tuple[int, int] = TREE_CAMERA_RESOLUTION,
        fps: int = TREE_CAMERA_FPS,
        exposure_us: int = TREE_CAMERA_EXPOSURE_US,
        auto_exposure: bool = TREE_CAMERA_AUTO_EXPOSURE,
        analogue_gain: float = TREE_CAMERA_ANALOGUE_GAIN,
        ev: float = TREE_CAMERA_EV,
        brightness: float = TREE_CAMERA_BRIGHTNESS,
        contrast: float = TREE_CAMERA_CONTRAST,
        frame_buffer: Any = None,
        jpeg_quality: int = 75,
        on_status_change: Optional[Callable[[CamStatus], None]] = None,
        dict_name: str = TREE_ARUCO_DICT_NAME,
        marker_size_mm: float = TREE_ARUCO_SIZE_MM,
        id_min: int = TREE_MARKER_ID_MIN,
        id_max: int = TREE_MARKER_ID_MAX,
        confirm_frames: int = TREE_CONFIRM_CONSECUTIVE_FRAMES,
        corner_win_size: int = ARUCO_CORNER_WIN_SIZE,
        min_marker_perimeter_rate: float = TREE_ARUCO_MIN_PERIMETER_RATE,
        error_correction_rate: float = ARUCO_ERROR_CORRECTION_RATE,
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

        self._started_at: float = time.monotonic()
        self._status: CamStatus = CamStatus.INIT
        self._ema_fps: float = 0.0
        self._mean_luma: float = 0.0
        self._exposure_mode: str = "auto" if self.auto_exposure else "manual"
        self._consecutive_fails: int = 0
        self._tree_id: int = 0
        self._last_text: Optional[str] = None
        self._active_detections: list[dict[str, Any]] = []
        self._last_seen_monotonic: Optional[float] = None
        self._candidate_tree_id: Optional[int] = None
        self._candidate_streak: int = 0
        self._backend: str = "none"
        self._last_error: Optional[str] = None
        self._picam2: Any = None
        self._cap: Optional[cv2.VideoCapture] = None
        self._low_power_mode: bool = False
        self._low_power_hz: float = 1.0
        self._latest_raw_frame: Optional[np.ndarray] = None

        validated = validate_cam2_aruco_config(
            {
                "dict_name": dict_name,
                "marker_size_mm": marker_size_mm,
                "id_min": id_min,
                "id_max": id_max,
                "confirm_frames": confirm_frames,
                "corner_win_size": corner_win_size,
                "min_marker_perimeter_rate": min_marker_perimeter_rate,
                "error_correction_rate": error_correction_rate,
            }
        )
        self._apply_aruco_config_unlocked(validated)

    def _apply_aruco_config_unlocked(self, cfg: dict[str, Any]) -> None:
        self.dict_name: str = str(cfg["dict_name"])
        self.marker_size_mm: float = float(cfg["marker_size_mm"])
        self.id_min: int = int(cfg["id_min"])
        self.id_max: int = int(cfg["id_max"])
        self.confirm_frames: int = int(cfg["confirm_frames"])
        self.corner_win_size: int = int(cfg["corner_win_size"])
        self.min_marker_perimeter_rate: float = float(cfg["min_marker_perimeter_rate"])
        self.error_correction_rate: float = float(cfg["error_correction_rate"])
        self.allowed_ids: frozenset[int] = frozenset(range(self.id_min, self.id_max + 1))

        if hasattr(cv2, "aruco"):
            self._aruco_dict, self._aruco_params, self._aruco_detector = build_tree_aruco_detector(
                self.dict_name,
                corner_win_size=self.corner_win_size,
                min_marker_perimeter_rate=self.min_marker_perimeter_rate,
                error_correction_rate=self.error_correction_rate,
            )
        else:
            self._aruco_dict, self._aruco_params, self._aruco_detector = None, None, None

        self._candidate_tree_id = None
        self._candidate_streak = 0

    def get_aruco_config(self) -> dict[str, Any]:
        """Trả về bản sao cấu hình ArUco hiện hành của Camera 2."""
        with self._lock:
            return {
                "dict_name": self.dict_name,
                "marker_size_mm": self.marker_size_mm,
                "id_min": self.id_min,
                "id_max": self.id_max,
                "confirm_frames": self.confirm_frames,
                "corner_win_size": self.corner_win_size,
                "min_marker_perimeter_rate": self.min_marker_perimeter_rate,
                "error_correction_rate": self.error_correction_rate,
            }

    def update_aruco_config(self, cfg: dict[str, Any]) -> dict[str, Any]:
        """Validate & cập nhật nóng thông số ArUco Camera 2 (không cần restart camera)."""
        with self._lock:
            cur = {
                "dict_name": self.dict_name,
                "marker_size_mm": self.marker_size_mm,
                "id_min": self.id_min,
                "id_max": self.id_max,
                "confirm_frames": self.confirm_frames,
                "corner_win_size": self.corner_win_size,
                "min_marker_perimeter_rate": self.min_marker_perimeter_rate,
                "error_correction_rate": self.error_correction_rate,
            }
            validated = validate_cam2_aruco_config(cfg, base=cur)
            self._apply_aruco_config_unlocked(validated)
            return dict(validated)

    def reset_tree(self) -> None:
        """Xóa kết quả thẻ cây đã chốt trước đó để test nhiều thẻ liên tiếp."""
        with self._lock:
            self._tree_id = 0
            self._last_text = None
            self._active_detections = []
            self._last_seen_monotonic = None
            self._candidate_tree_id = None
            self._candidate_streak = 0

    def _update_confirmed_tree(self, detections: list[dict[str, Any]], now: float) -> int:
        with self._lock:
            self._active_detections = detections
            if detections:
                top = detections[0]
                tid = top.get("tree_id")
                if tid is not None and int(tid) > 0:
                    tid_int = int(tid)
                    if self._candidate_tree_id == tid_int:
                        self._candidate_streak += 1
                    else:
                        self._candidate_tree_id = tid_int
                        self._candidate_streak = 1
                    if self._candidate_streak >= self.confirm_frames:
                        self._tree_id = tid_int
                        self._last_text = str(top.get("text") or f"T{tid_int}")
                        self._last_seen_monotonic = now
            else:
                self._candidate_tree_id = None
                self._candidate_streak = 0
            return self._tree_id

    @property
    def buffer(self):
        return self.frame_buffer

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._started_at = time.monotonic()
        self._thread = threading.Thread(
            target=self._run_loop, name="tree-aruco-camera-worker", daemon=True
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
                    main={"size": self.resolution, "format": "RGB888"}
                )
                picam2.configure(config)
                picam2.start()
                for ctrl_dict in (
                    {"FrameDurationLimits": (frame_period_us, max(frame_period_us, 33333))},
                    {"AwbEnable": True},
                    (
                        {"AeEnable": True, "ExposureValue": float(self.ev)}
                        if self.auto_exposure
                        else {
                            "AeEnable": False,
                            "ExposureTime": int(self.exposure_us),
                            "AnalogueGain": float(self.analogue_gain),
                        }
                    ),
                    {"Brightness": float(self.brightness), "Contrast": float(self.contrast)},
                ):
                    try:
                        picam2.set_controls(ctrl_dict)
                    except Exception:
                        pass
                if (
                    self.auto_exposure
                    and _libcam_controls is not None
                    and hasattr(_libcam_controls, "AeExposureModeEnum")
                ):
                    try:
                        picam2.set_controls(
                            {"AeExposureMode": _libcam_controls.AeExposureModeEnum.Short}
                        )
                    except Exception:
                        pass
                self._backend = "picamera2"
                self._exposure_mode = "auto" if self.auto_exposure else "manual"
                self._last_error = None
                ae_desc = (
                    f"AE=AUTO EV={self.ev:+.2f}"
                    if self.auto_exposure
                    else f"AE=MANUAL exp={self.exposure_us}us gain={self.analogue_gain:.1f}x"
                )
                print(
                    f"[CAM2 TREE ARUCO] Đã mở OV5647 CSI (#{csi_num}) qua picamera2 "
                    f"({self.resolution[0]}x{self.resolution[1]} @ {self.fps}fps, {ae_desc}).",
                    flush=True,
                )
                return True
            except Exception as exc:
                self._backend = "picamera2"
                self._last_error = f"Không mở được OV5647 CSI: {exc}"
                self._close_device()
                return False

        cap = cv2.VideoCapture(self.source, get_capture_backend())
        if not cap.isOpened():
            cap.release()
            self._backend = "opencv"
            self._last_error = f"Không mở được Camera 2 '{self.source}'."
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
            f"[CAM2 TREE ARUCO] Đã mở nguồn OpenCV '{self.source}' ({self.resolution[0]}x{self.resolution[1]}).",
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
            return (True, frame) if ok and frame is not None else (False, None)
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

    @staticmethod
    def _draw_overlay(frame: np.ndarray, detections: list[dict[str, Any]]) -> np.ndarray:
        work = frame.copy()
        for det in detections:
            pts = det.get("points") or []
            if len(pts) >= 3:
                poly = np.array(pts, dtype=np.int32).reshape((-1, 1, 2))
                cv2.polylines(work, [poly], True, (0, 255, 0), 2, cv2.LINE_AA)
                anchor = (int(pts[0][0]), max(20, int(pts[0][1]) - 8))
            else:
                anchor = (16, 62)
            center = det.get("center_px")
            if isinstance(center, (list, tuple)) and len(center) == 2:
                cv2.circle(
                    work, (int(round(center[0])), int(round(center[1]))), 4, (0, 255, 255), -1, cv2.LINE_AA
                )
            label = f"T{det['tree_id']} (ID:{det['tree_id']})" if det.get("tree_id") is not None else det["text"]
            cv2.putText(work, label, anchor, cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(work, label, anchor, cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2, cv2.LINE_AA)

        cv2.putText(work, "Camera 2", (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(work, "Camera 2", (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (56, 189, 248), 2, cv2.LINE_AA)
        return work

    def set_low_power_mode(self, enabled: bool, hz: float = 1.0) -> None:
        """Hạ tần suất giải mã xuống `hz` (mặc định 1 Hz) khi robot đang hái, giữ `CamStatus.OK`."""
        with self._lock:
            self._low_power_mode = bool(enabled)
            self._low_power_hz = max(0.2, min(15.0, float(hz)))

    def capture_raw_frame(self) -> Optional[np.ndarray]:
        """Trả bản sao frame gốc mới nhất (dùng chụp dataset Cam 2)."""
        with self._lock:
            if self._latest_raw_frame is None:
                return None
            return self._latest_raw_frame.copy()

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
                        self._set_status(
                            evaluate_camera_health(
                                opened=False,
                                consecutive_fails=fails,
                                ema_fps=0.0,
                                min_stable_fps=CAM_TREE_MIN_STABLE_FPS,
                                max_consecutive_fails=CAM_MAX_CONSECUTIVE_FAILS,
                                started_at=self._started_at,
                                now=now,
                            )
                        )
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
                self._set_status(
                    evaluate_camera_health(
                        opened=True,
                        consecutive_fails=fails,
                        ema_fps=ema,
                        min_stable_fps=CAM_TREE_MIN_STABLE_FPS,
                        max_consecutive_fails=CAM_MAX_CONSECUTIVE_FAILS,
                        started_at=self._started_at,
                        now=now,
                    )
                )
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
                self._latest_raw_frame = frame
                if dt > 0:
                    inst_fps = 1.0 / dt
                    self._ema_fps = inst_fps if self._ema_fps == 0.0 else (0.9 * self._ema_fps + 0.1 * inst_fps)
                ema = self._ema_fps
                low_power = self._low_power_mode
                low_hz = self._low_power_hz
                dict_name = self.dict_name
                allowed_ids = self.allowed_ids
                a_dict, a_params, a_det = self._aruco_dict, self._aruco_params, self._aruco_detector

            if low_power:
                self._set_status(CamStatus.OK)
            else:
                self._set_status(
                    evaluate_camera_health(
                        opened=True,
                        consecutive_fails=0,
                        ema_fps=ema,
                        min_stable_fps=CAM_TREE_MIN_STABLE_FPS,
                        max_consecutive_fails=CAM_MAX_CONSECUTIVE_FAILS,
                        started_at=self._started_at,
                        now=now,
                    )
                )
            detections = decode_tree_aruco_markers(
                frame,
                dict_name=dict_name,
                allowed_ids=allowed_ids,
                aruco_dict=a_dict,
                aruco_params=a_params,
                aruco_detector=a_det,
            )
            self._update_confirmed_tree(detections, now)

            if self.frame_buffer.has_clients:
                annotated = self._draw_overlay(frame, detections)
                ok_enc, encoded = cv2.imencode(".jpg", annotated, encode_params)
                if ok_enc:
                    self.frame_buffer.update(encoded.tobytes())

            if low_power:
                self._stop_event.wait(timeout=1.0 / low_hz)

        self._close_device()

    def get_status(self) -> dict[str, Any]:
        """Trả về trạng thái & dữ liệu ArUco cây gần nhất cho `/api/status` và `/api/tree`."""
        now = time.monotonic()
        with self._lock:
            last_seen_age = (
                round(now - self._last_seen_monotonic, 3)
                if self._last_seen_monotonic is not None
                else None
            )
            cfg = {
                "dict_name": self.dict_name,
                "marker_size_mm": self.marker_size_mm,
                "id_min": self.id_min,
                "id_max": self.id_max,
                "confirm_frames": self.confirm_frames,
                "corner_win_size": self.corner_win_size,
                "min_marker_perimeter_rate": self.min_marker_perimeter_rate,
                "error_correction_rate": self.error_correction_rate,
            }
            return {
                "status": self._status.name,
                "status_code": int(self._status),
                "fps": round(float(self._ema_fps), 2),
                "mean_luma": round(float(self._mean_luma), 1),
                "exposure_mode": self._exposure_mode,
                "consecutive_fails": self._consecutive_fails,
                "tree_id": self._tree_id,
                "last_text": self._last_text,
                "active_count": len(self._active_detections),
                "detections": list(self._active_detections),
                "last_seen_age_s": last_seen_age,
                "dict_name": self.dict_name,
                "marker_size_mm": self.marker_size_mm,
                "id_min": self.id_min,
                "id_max": self.id_max,
                "confirm_frames": self.confirm_frames,
                "aruco_config": cfg,
                "source": str(self.source),
                "backend": self._backend,
                "last_error": self._last_error,
            }
