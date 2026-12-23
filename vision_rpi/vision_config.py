"""Cấu hình tập trung cho hệ thống thị giác máy & định vị 3D AprilTag (Raspberry Pi 4B).

Tất cả thông số vật lý được đồng bộ từ `PROJECT_CONTEXT.md`, `docs/arena_specs.md`,
`docs/vision_apriltag_specs.md` và mô hình CAD v2 (`cad/scripts/inv_build_assembly_v2.py`,
`simulate_arm_inventor_v2.py`). Module chỉ dùng NumPy để kiểm thử được cả khi chưa cài OpenCV.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Collection, Optional

import numpy as np

# Đường dẫn file hiệu chuẩn nội tham số camera (nằm trong thư mục vision_rpi/)
VISION_DIR: Path = Path(__file__).resolve().parent
DEFAULT_CALIB_PATH: Path = VISION_DIR / "calib_c930e.json"
DEFAULT_FRUIT_LAB_CONFIG_PATH: Path = VISION_DIR / "fruit_lab_config.json"

# ==============================================================================
# 1. THÔNG SỐ APRILTAG & TRÁI CÂY (SA BÀN)
# ==============================================================================
# Kích thước cạnh đen-trắng ngoài của AprilTag (mm)
APRILTAG_SIZE_MM: float = 35.0

# Đường kính trái mẫu (mm)
FRUIT_DIAMETER_MM: float = 80.0

# Họ mã AprilTag: BTC chưa chốt cứng -> mặc định 36h11, dễ đổi khi thi đấu.
# Hỗ trợ: "DICT_APRILTAG_36h11", "DICT_APRILTAG_25h9", "DICT_APRILTAG_16h5", "DICT_APRILTAG_36h10"
APRILTAG_DICT_NAME: str = "DICT_APRILTAG_36h11"

SUPPORTED_APRILTAG_DICTS: tuple[str, ...] = (
    "DICT_APRILTAG_36h11",
    "DICT_APRILTAG_25h9",
    "DICT_APRILTAG_16h5",
    "DICT_APRILTAG_36h10",
)

# 3 hệ bù lệch tâm từ AprilTag tới tâm trái Ø80mm (mm):
# - TAG_TO_FRUIT_OFFSET_TAG_MM  : theo hệ trục mặt Tag (+X phải, +Y lên, +Z ra ngoài mặt tag)
# - TAG_TO_FRUIT_OFFSET_CAM_MM  : theo hệ trục Camera OpenCV
# - TAG_TO_FRUIT_OFFSET_ROBOT_MM: theo hệ trục Robot Base (+Z hướng lên; vd trái treo dưới tag 45mm -> (0,0,-45))
TAG_TO_FRUIT_OFFSET_TAG_MM: tuple[float, float, float] = (0.0, 0.0, 0.0)
TAG_TO_FRUIT_OFFSET_CAM_MM: tuple[float, float, float] = (0.0, 0.0, 0.0)
TAG_TO_FRUIT_OFFSET_ROBOT_MM: tuple[float, float, float] = (0.0, 0.0, 0.0)

# Phân loại ID theo xuất xứ (None = chưa khóa dải ID sân nhà/đối phương từ BTC)
HOME_TAG_IDS: Optional[frozenset[int]] = None
OPPONENT_TAG_IDS: Optional[frozenset[int]] = None

# Ngưỡng lọc độ tin cậy solvePnP AprilTag 35x35 mm
MAX_REPROJ_ERROR_PX: float = 5.0
MIN_TAG_Z_MM: float = 120.0
MAX_TAG_Z_MM: float = 2000.0
STILL_STABILIZE_FRAMES: int = 5

# Ngưỡng màu CIE Lab (OpenCV uint8 0..255; kênh a, b dịch +128) cho trái Đỏ / Vàng
DEFAULT_FRUIT_LAB_THRESHOLDS: dict[str, dict[str, list[int]]] = {
    "red": {
        "L": [25, 240],
        "a": [148, 255],
        "b": [120, 215],
    },
    "yellow": {
        "L": [55, 255],
        "a": [105, 152],
        "b": [158, 255],
    },
}

# Tham số hình học & lọc nhiễu nhận diện trái Ø80 mm
FRUIT_MIN_RADIUS_PX: int = 8
FRUIT_MAX_RADIUS_PX: int = 180
FRUIT_MIN_AREA_PX: int = 180
FRUIT_MIN_CIRCULARITY: float = 0.50
FRUIT_MIN_SOLIDITY: float = 0.72
FRUIT_MAX_ASPECT_RATIO: float = 1.65
FRUIT_PREVIEW_DOWNSCALE: float = 0.5
FRUIT_TAG_ASSOC_RADIUS_FACTOR: float = 2.2
FRUIT_MAX_REFINE_SHIFT_MM: float = 75.0

# Tối ưu AprilTag preview & Xác nhận hình tròn cục bộ trên ROI (quả châu 24/12)
APRILTAG_QUAD_DECIMATE: float = 2.0
CIRCLE_VERIFY_RADIUS_TOL: float = 0.35
CIRCLE_VERIFY_ROI_SCALE: float = 2.8
CIRCLE_VERIFY_HOUGH_DP: float = 1.2
CIRCLE_VERIFY_PARAM1: float = 100.0
CIRCLE_VERIFY_PARAM2: float = 30.0

# Tham số đánh giá chất lượng khung hình (độ nét / sáng / cháy sáng / tối)
SHARPNESS_MIN_VAR: float = 45.0
LUMA_MIN_MEAN: float = 40.0
LUMA_MAX_MEAN: float = 215.0
GLARE_MAX_RATIO: float = 0.12
DARK_MAX_RATIO: float = 0.75

# ==============================================================================
# 2. THÔNG SỐ CAMERA LOGITECH C930e/C930c & ĐỘ PHÂN GIẢI
# ==============================================================================
PREVIEW_RESOLUTION: tuple[int, int] = (640, 480)
STILL_RESOLUTION: tuple[int, int] = (1280, 720)

# Hướng xoay chuẩn khi gắn camera dọc Portrait trên khung CAD v2 (`inv_build_assembly_v2.py`)
CAD_V2_PORTRAIT_ROTATION: str = "90_ccw"
# Giá trị đang kích hoạt: "none" khi test camera đặt ngang trên bàn; đổi sang "90_ccw" khi lắp lên robot v2.
# Giá trị hợp lệ: "none", "90_cw", "90_ccw", "180"
CAM_PORTRAIT_ROTATION: str = "none"

VALID_ROTATIONS: tuple[str, ...] = ("none", "90_cw", "90_ccw", "180")

# Khóa nét & phơi sáng UVC cho Logitech C930e/C930c
DISABLE_AUTOFOCUS: bool = True
FIXED_FOCUS_VALUE: int = 30
DISABLE_AUTO_EXPOSURE: bool = False
FIXED_EXPOSURE_VALUE: int = 150

# Thông số Camera 2 đọc QR khe ray 200mm (RPi V1.3 OV5647 CSI-2)
QR_CAMERA_RESOLUTION: tuple[int, int] = (640, 480)
QR_CAMERA_FPS: int = 30
QR_CAMERA_AUTO_EXPOSURE: bool = True
QR_CAMERA_EXPOSURE_US: int = 16000
QR_CAMERA_ANALOGUE_GAIN: float = 4.0
QR_CAMERA_EV: float = 0.7
QR_CAMERA_BRIGHTNESS: float = 0.05
QR_CAMERA_CONTRAST: float = 1.15

# Ngưỡng đánh giá ổn định 2 camera & chu kỳ tự phục hồi (SSOT docs/uart_protocol.md)
CAM_MAIN_MIN_STABLE_FPS: float = 10.0
CAM_QR_MIN_STABLE_FPS: float = 15.0
CAM_MAX_CONSECUTIVE_FAILS: int = 10
CAM_RECONNECT_INTERVAL_S: float = 3.0

# Thông số sa bàn & thi đấu (SSOT: AGENTS.md, docs/arena_specs.md, firmware_esp32/include/pinout.h)
NUM_TREES: int = 3
L_STRAIGHT_MM: float = 2400.0
MATCH_CUTOFF_SEC: int = 230
MATCH_DURATION_SEC: int = 300
# Cao độ mặt sàn Base v2 gốc (sẽ cập nhật lại sau đợt thu nhỏ CAD Inventor merging.iam)
Z_DECK_MM: float = 150.0

# Thông số UART1 phần cứng RPi 4B <-> ESP32-S3
UART_DEFAULT_PORT: str = "/dev/serial0"
UART_BAUDRATE: int = 115200
UART_HEALTH_INTERVAL_S: float = 1.0

# ==============================================================================
# 3. HÌNH HỌC EYE-TO-HAND & VÙNG LÀM VIỆC CÁNH TAY MK2 v2 (MM)
# ==============================================================================
# Tọa độ đặt tâm ống kính Logitech C930e trong hệ Robot Base (theo inv_build_assembly_v2.py)
# Robot Base: gốc (0,0,0) tại tâm xe trên sàn; +X sang phải (phía cây), +Y tiến tới, +Z lên trên.
CAM_POS_ROBOT_MM: tuple[float, float, float] = (-115.0, 155.0, 620.0)

# Tọa độ gốc khớp vai cánh tay EEZYbotARM MK2 v2 trong hệ Robot Base
# (trụ nâng 470mm tại X=0, Y=+125, Z_shoulder=675mm)
ARM_ORIGIN_ROBOT_MM: tuple[float, float, float] = (0.0, 125.0, 675.0)

# Giới hạn hình học & Soft Limits đồng bộ `cad/scripts/simulate_arm_inventor_v2.py`
ARM_L1_MM: float = 310.0
ARM_L2_MM: float = 345.0
ARM_L_GRIP_MM: float = 105.0
ARM_RW_MAX_MM: float = 609.15
ARM_RW_MIN_MM: float = 120.0
ARM_LIFT_Z_MM: float = 25.0
ARM_Z_MIN_ROBOT_MM: float = 180.0
ARM_Z_MAX_ROBOT_MM: float = 1250.0

ARM_THETA_BASE_LIM: tuple[float, float] = (-185.0, 185.0)
ARM_THETA_SH_LIM: tuple[float, float] = (-36.0, 140.0)
ARM_THETA_FA_LIM: tuple[float, float] = (-115.0, 70.0)
ARM_ELBOW_INTERIOR_LIM: tuple[float, float] = (28.0, 155.0)


def rotate_frame(frame: np.ndarray, rotation: str) -> np.ndarray:
    """Xoay khung hình theo góc Portrait bằng NumPy (an toàn với OpenCV C-API)."""
    if rotation == "none":
        return frame
    if rotation == "90_cw":
        return np.ascontiguousarray(np.rot90(frame, k=3))
    if rotation == "90_ccw":
        return np.ascontiguousarray(np.rot90(frame, k=1))
    if rotation == "180":
        return np.ascontiguousarray(np.rot90(frame, k=2))
    raise ValueError(f"CAM_PORTRAIT_ROTATION không hợp lệ: '{rotation}'")


@dataclass(frozen=True)
class CameraCalibration:
    """Bộ nội tham số camera khớp một độ phân giải cụ thể."""

    width: int
    height: int
    camera_matrix: np.ndarray  # shape (3, 3), float64
    dist_coeffs: np.ndarray    # shape (5,) or (N,), float64
    is_default_estimate: bool = True
    portrait_rotation: str = "none"
    rms_px: Optional[float] = None

    def rotate(self, rotation: str) -> "CameraCalibration":
        """Biến đổi chính xác nội tham số K và hệ số méo (p1, p2) khi xoay ảnh."""
        if rotation not in VALID_ROTATIONS:
            raise ValueError(f"Góc xoay hiệu chuẩn không hợp lệ: '{rotation}'")
        if rotation == "none":
            return self

        w = float(self.width)
        h = float(self.height)
        fx = float(self.camera_matrix[0, 0])
        fy = float(self.camera_matrix[1, 1])
        cx = float(self.camera_matrix[0, 2])
        cy = float(self.camera_matrix[1, 2])

        dist = np.asarray(self.dist_coeffs, dtype=np.float64).ravel().copy()
        p1 = float(dist[2]) if dist.size >= 4 else 0.0
        p2 = float(dist[3]) if dist.size >= 4 else 0.0

        if rotation == "90_cw":
            new_w, new_h = self.height, self.width
            new_fx, new_fy = fy, fx
            new_cx, new_cy = (h - 1.0) - cy, cx
            new_p1, new_p2 = p2, -p1
        elif rotation == "90_ccw":
            new_w, new_h = self.height, self.width
            new_fx, new_fy = fy, fx
            new_cx, new_cy = cy, (w - 1.0) - cx
            new_p1, new_p2 = -p2, p1
        else:  # "180"
            new_w, new_h = self.width, self.height
            new_fx, new_fy = fx, fy
            new_cx, new_cy = (w - 1.0) - cx, (h - 1.0) - cy
            new_p1, new_p2 = -p1, -p2

        k_rot = np.array(
            [
                [new_fx, 0.0, new_cx],
                [0.0, new_fy, new_cy],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        if dist.size >= 4:
            dist[2] = new_p1
            dist[3] = new_p2

        return CameraCalibration(
            width=int(new_w),
            height=int(new_h),
            camera_matrix=k_rot,
            dist_coeffs=dist,
            is_default_estimate=self.is_default_estimate,
            portrait_rotation=rotation,
            rms_px=self.rms_px,
        )

    def scale_to(self, target_width: int, target_height: int) -> "CameraCalibration":
        """Quy đổi K sang độ phân giải khác, bảo toàn pixel vuông khi crop giữa 16:9 và 4:3."""
        if target_width == self.width and target_height == self.height:
            return self

        r_src = float(self.width) / float(self.height)
        r_dst = float(target_width) / float(target_height)
        k_scaled = self.camera_matrix.copy()

        if abs(r_dst - r_src) < 0.02:
            sx = float(target_width) / float(self.width)
            sy = float(target_height) / float(self.height)
            k_scaled[0, 0] *= sx
            k_scaled[0, 2] *= sx
            k_scaled[1, 1] *= sy
            k_scaled[1, 2] *= sy
        else:
            # Trên C930e, 4:3 là center-crop ngang từ cảm biến 16:9 -> scale đồng nhất theo cạnh ngắn
            s = float(min(target_width, target_height)) / float(min(self.width, self.height))
            dx_src = float(k_scaled[0, 2]) - (self.width - 1.0) / 2.0
            dy_src = float(k_scaled[1, 2]) - (self.height - 1.0) / 2.0
            k_scaled[0, 0] *= s
            k_scaled[1, 1] *= s
            k_scaled[0, 2] = (target_width - 1.0) / 2.0 + dx_src * s
            k_scaled[1, 2] = (target_height - 1.0) / 2.0 + dy_src * s

        return CameraCalibration(
            width=int(target_width),
            height=int(target_height),
            camera_matrix=k_scaled,
            dist_coeffs=self.dist_coeffs.copy(),
            is_default_estimate=self.is_default_estimate,
            portrait_rotation=self.portrait_rotation,
            rms_px=self.rms_px,
        )


def default_c930e_calibration(width: int = 1280, height: int = 720) -> CameraCalibration:
    """Tạo nội tham số ước lượng cho Logitech C930e (~90° DFOV) khi chưa calib bàn cờ.

    Tính theo cạnh ngắn `min(width, height)` để chính xác cho cả 16:9, 4:3 và Portrait 9:16.
    Để đạt sai số solvePnP < 3mm khi thi đấu, bắt buộc chạy `calibrate_camera.py` (file lưu ở `calib_c930e.json`, nằm trong `.gitignore`).
    """
    short_side = float(min(width, height))
    fx_base = 736.0 * (short_side / 720.0)
    fy_base = fx_base
    cx = (width - 1.0) / 2.0
    cy = (height - 1.0) / 2.0
    k = np.array(
        [
            [fx_base, 0.0, cx],
            [0.0, fy_base, cy],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    dist = np.zeros(5, dtype=np.float64)
    return CameraCalibration(
        width=int(width),
        height=int(height),
        camera_matrix=k,
        dist_coeffs=dist,
        is_default_estimate=True,
    )


def _calib_from_entry(entry: dict[str, Any]) -> CameraCalibration:
    return CameraCalibration(
        width=int(entry["width"]),
        height=int(entry["height"]),
        camera_matrix=np.asarray(entry["camera_matrix"], dtype=np.float64).reshape(3, 3),
        dist_coeffs=np.asarray(entry["dist_coeffs"], dtype=np.float64).ravel(),
        is_default_estimate=False,
        portrait_rotation=str(entry.get("portrait_rotation", "none")),
        rms_px=float(entry["rms_px"]) if entry.get("rms_px") is not None else None,
    )


def load_calibration(
    width: int,
    height: int,
    calib_path: Path = DEFAULT_CALIB_PATH,
    rotation: Optional[str] = None,
) -> CameraCalibration:
    """Đọc nội tham số camera từ JSON theo độ phân giải; tự xoay/quy đổi hoặc fallback."""
    if not calib_path.exists():
        return default_c930e_calibration(width, height)

    try:
        data: dict[str, Any] = json.loads(calib_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return default_c930e_calibration(width, height)

    profiles = data.get("profiles", {})
    if not isinstance(profiles, dict) or not profiles:
        return default_c930e_calibration(width, height)

    res_key = f"{width}x{height}"
    if res_key in profiles:
        return _calib_from_entry(profiles[res_key])

    rot_to_apply = rotation if rotation in ("90_cw", "90_ccw") else CAD_V2_PORTRAIT_ROTATION

    swapped_key = f"{height}x{width}"
    if width != height and swapped_key in profiles:
        base = _calib_from_entry(profiles[swapped_key])
        return base.rotate(rot_to_apply)

    target_is_landscape = width >= height
    parsed_entries = []
    for entry in profiles.values():
        try:
            parsed_entries.append(_calib_from_entry(entry))
        except (KeyError, TypeError, ValueError):
            continue

    if not parsed_entries:
        return default_c930e_calibration(width, height)

    same_orient = [c for c in parsed_entries if (c.width >= c.height) == target_is_landscape]
    chosen = same_orient[0] if same_orient else parsed_entries[0].rotate(rot_to_apply)
    return chosen.scale_to(width, height)


def save_calibration(calib: CameraCalibration, calib_path: Path = DEFAULT_CALIB_PATH) -> None:
    """Lưu hoặc cập nhật profile hiệu chuẩn vào file JSON local (đã được `.gitignore` bỏ qua khi sync GitHub)."""
    data: dict[str, Any] = {"camera_model": "Logitech C930e/C930c", "profiles": {}}
    if calib_path.exists():
        try:
            loaded = json.loads(calib_path.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                data.update(loaded)
                data.setdefault("profiles", {})
        except (OSError, json.JSONDecodeError):
            pass

    res_key = f"{calib.width}x{calib.height}"
    entry: dict[str, Any] = {
        "width": int(calib.width),
        "height": int(calib.height),
        "camera_matrix": calib.camera_matrix.tolist(),
        "dist_coeffs": calib.dist_coeffs.tolist(),
        "portrait_rotation": calib.portrait_rotation,
    }
    if calib.rms_px is not None:
        entry["rms_px"] = round(float(calib.rms_px), 6)

    data["profiles"][res_key] = entry
    calib_path.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")


def _copy_lab_thresholds(
    thresholds: dict[str, dict[str, list[int]]],
) -> dict[str, dict[str, list[int]]]:
    """Sao chép sâu bảng ngưỡng CIE Lab và ép kiểu int an toàn trong [0, 255]."""
    out: dict[str, dict[str, list[int]]] = {}
    for color_name, channels in thresholds.items():
        if not isinstance(channels, dict):
            continue
        parsed_ch: dict[str, list[int]] = {}
        for ch_key in ("L", "a", "b"):
            bounds = channels.get(ch_key)
            if isinstance(bounds, (list, tuple)) and len(bounds) == 2:
                lo = max(0, min(255, int(bounds[0])))
                hi = max(0, min(255, int(bounds[1])))
                if lo > hi:
                    lo, hi = hi, lo
                parsed_ch[ch_key] = [lo, hi]
        if len(parsed_ch) == 3:
            out[str(color_name)] = parsed_ch
    return out


def load_fruit_lab_config(
    config_path: Path = DEFAULT_FRUIT_LAB_CONFIG_PATH,
) -> dict[str, dict[str, list[int]]]:
    """Đọc cấu hình ngưỡng CIE Lab từ JSON; fallback về mặc định và tuyệt đối không ghi đĩa."""
    defaults = _copy_lab_thresholds(DEFAULT_FRUIT_LAB_THRESHOLDS)
    path = Path(config_path)
    if not path.exists():
        return defaults

    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return defaults

    if not isinstance(raw, dict):
        return defaults
    src = raw.get("thresholds", raw) if isinstance(raw.get("thresholds"), dict) else raw
    parsed = _copy_lab_thresholds(src)
    if not parsed:
        return defaults

    merged = defaults
    for color_name, ch_map in parsed.items():
        merged[color_name] = ch_map
    return merged


def save_fruit_lab_config(
    thresholds: dict[str, dict[str, list[int]]],
    config_path: Path = DEFAULT_FRUIT_LAB_CONFIG_PATH,
) -> None:
    """Lưu cấu hình ngưỡng CIE Lab ra JSON local (đã được `.gitignore` bỏ qua khi sync GitHub)."""
    path = Path(config_path)
    clean = _copy_lab_thresholds(thresholds)
    payload = {
        "color_space": "CIE_Lab_OpenCV_uint8",
        "thresholds": clean,
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")


def pixel_depth_to_cam_mm(
    u_px: float,
    v_px: float,
    z_cam_mm: float,
    calib: CameraCalibration,
) -> np.ndarray:
    """Chiếu ngược 2D pixel (u, v) + chiều sâu Z_cam (mm) qua ma trận nội tham số K."""
    fx = float(calib.camera_matrix[0, 0])
    fy = float(calib.camera_matrix[1, 1])
    cx = float(calib.camera_matrix[0, 2])
    cy = float(calib.camera_matrix[1, 2])
    if fx <= 0.0 or fy <= 0.0:
        raise ValueError(f"Nội tham số tiêu cự không hợp lệ: fx={fx}, fy={fy}")
    z = float(z_cam_mm)
    x_cam = (float(u_px) - cx) * z / fx
    y_cam = (float(v_px) - cy) * z / fy
    return np.array([x_cam, y_cam, z], dtype=np.float64)


def build_cam_to_robot_matrix(
    cam_pos_robot_mm: tuple[float, float, float] = CAM_POS_ROBOT_MM,
    extra_rpy_deg: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> np.ndarray:
    """Tạo ma trận biến đổi đồng nhất 4x4 từ hệ Camera OpenCV -> hệ Robot Base.

    Quy ước mặc định khi ảnh đã dựng đứng (camera nhìn thẳng sang cây +X_robot):
      +X_cv (phải ảnh)  -> -Y_robot (về phía sau xe)
      +Y_cv (xuống ảnh) -> -Z_robot (hướng xuống sàn)
      +Z_cv (trước cam) -> +X_robot (hướng sang cây)

    `extra_rpy_deg = (roll, pitch, yaw)` tính theo độ dùng để tinh chỉnh góc nghiêng
    lắp đặt thực tế quanh trục Robot (hoặc sau khi calib Eye-to-Hand).
    """
    r_nominal = np.array(
        [
            [0.0, 0.0, 1.0],
            [-1.0, 0.0, 0.0],
            [0.0, -1.0, 0.0],
        ],
        dtype=np.float64,
    )

    roll, pitch, yaw = np.radians(extra_rpy_deg)
    rx = np.array([[1, 0, 0], [0, np.cos(roll), -np.sin(roll)], [0, np.sin(roll), np.cos(roll)]])
    ry = np.array([[np.cos(pitch), 0, np.sin(pitch)], [0, 1, 0], [-np.sin(pitch), 0, np.cos(pitch)]])
    rz = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
    r_corr = rz @ ry @ rx

    t_mat = np.eye(4, dtype=np.float64)
    t_mat[:3, :3] = r_corr @ r_nominal
    t_mat[:3, 3] = np.asarray(cam_pos_robot_mm, dtype=np.float64)
    return t_mat


def cam_point_to_robot_and_arm(
    p_cam_mm: tuple[float, float, float] | np.ndarray,
    t_cam_to_robot: Optional[np.ndarray] = None,
    arm_origin_robot_mm: tuple[float, float, float] = ARM_ORIGIN_ROBOT_MM,
) -> tuple[np.ndarray, np.ndarray]:
    """Chuyển điểm 3D (mm) từ hệ Camera OpenCV sang hệ Robot Base và hệ Arm Base.

    Returns:
        (p_robot_mm, p_arm_mm) dạng numpy array shape (3,).
    """
    if t_cam_to_robot is None:
        t_cam_to_robot = build_cam_to_robot_matrix()

    p_h = np.ones(4, dtype=np.float64)
    p_h[:3] = np.asarray(p_cam_mm, dtype=np.float64).ravel()[:3]
    p_robot = (t_cam_to_robot @ p_h)[:3]
    p_arm = p_robot - np.asarray(arm_origin_robot_mm, dtype=np.float64)
    return p_robot, p_arm


def classify_fruit_origin(
    tag_id: int,
    home_ids: Optional[Collection[int]] = HOME_TAG_IDS,
    opponent_ids: Optional[Collection[int]] = OPPONENT_TAG_IDS,
) -> str:
    """Phân loại xuất xứ trái theo `tag_id` ('home' | 'opponent' | 'unknown')."""
    if home_ids is not None and tag_id in home_ids:
        return "home"
    if opponent_ids is not None and tag_id in opponent_ids:
        return "opponent"
    return "unknown"


@dataclass(frozen=True)
class ArmIKSolution:
    """Kết quả giải động học ngược 3-DoF cho EEZYbotARM MK2 v2 trong hệ Robot Base."""

    reachable: bool
    theta_base_deg: float
    theta_shoulder_deg: float
    theta_forearm_deg: float
    elbow_interior_deg: float
    r_tip_xy_mm: float
    d_wrist_mm: float
    reason: str = "OK"


def solve_arm_ik_mk2(
    p_robot_mm: tuple[float, float, float] | np.ndarray,
    arm_origin_robot_mm: tuple[float, float, float] = ARM_ORIGIN_ROBOT_MM,
) -> ArmIKSolution:
    """Giải động học ngược EEZYbotARM MK2 v2 và kiểm tra Soft Limits theo CAD v2."""
    px, py, pz = [float(v) for v in np.asarray(p_robot_mm, dtype=np.float64).ravel()[:3]]
    ox, oy, oz = arm_origin_robot_mm
    dx = px - ox
    dy = py - oy
    dz = pz - oz

    tb = math.degrees(math.atan2(dy, dx))
    r_tip = math.hypot(dx, dy)
    r_w = r_tip - ARM_L_GRIP_MM
    d_w = math.hypot(r_w, dz)
    d_min = abs(ARM_L1_MM - ARM_L2_MM)

    if r_tip < ARM_RW_MIN_MM or r_w <= 0.0:
        return ArmIKSolution(False, tb, 0.0, 0.0, 180.0, r_tip, d_w, "TOO_CLOSE")
    if d_w > ARM_RW_MAX_MM or d_w < d_min + 1e-6:
        return ArmIKSolution(False, tb, 0.0, 0.0, 180.0, r_tip, d_w, "OUT_OF_SPHERE")

    phi = math.atan2(dz, r_w)
    cos_psi = max(-1.0, min(1.0, (ARM_L1_MM**2 + d_w**2 - ARM_L2_MM**2) / (2.0 * ARM_L1_MM * d_w)))
    psi = math.acos(cos_psi)

    candidates: list[tuple[bool, float, float, float]] = []
    for sign in (+1.0, -1.0):
        ts = math.degrees(phi + sign * psi)
        re = ARM_L1_MM * math.cos(math.radians(ts))
        ze = ARM_L1_MM * math.sin(math.radians(ts))
        tf = math.degrees(math.atan2(dz - ze, r_w - re))
        diff = abs(((tf - ts + 180.0) % 360.0) - 180.0)
        el_inter = 180.0 - diff

        ok_lim = (
            ARM_THETA_BASE_LIM[0] <= tb <= ARM_THETA_BASE_LIM[1]
            and ARM_THETA_SH_LIM[0] <= ts <= ARM_THETA_SH_LIM[1]
            and ARM_THETA_FA_LIM[0] <= tf <= ARM_THETA_FA_LIM[1]
            and ARM_ELBOW_INTERIOR_LIM[0] <= el_inter <= ARM_ELBOW_INTERIOR_LIM[1]
        )
        candidates.append((ok_lim, ts, tf, el_inter))

    chosen = next((c for c in candidates if c[0]), candidates[0])
    ok_lim, ts, tf, el_inter = chosen
    return ArmIKSolution(
        reachable=ok_lim,
        theta_base_deg=tb,
        theta_shoulder_deg=ts,
        theta_forearm_deg=tf,
        elbow_interior_deg=el_inter,
        r_tip_xy_mm=r_tip,
        d_wrist_mm=d_w,
        reason="OK" if ok_lim else "SOFT_LIMIT",
    )


def check_arm_workspace(
    p_robot_mm: tuple[float, float, float] | np.ndarray,
    arm_origin_robot_mm: tuple[float, float, float] = ARM_ORIGIN_ROBOT_MM,
    check_z_lift: bool = True,
) -> tuple[bool, float]:
    """Kiểm tra điểm mục tiêu có nằm trong vùng làm việc 3D + nhấc Z +25mm của MK2 v2.

    Returns:
        (in_workspace, radial_dist_xy_mm)
    """
    pt = np.asarray(p_robot_mm, dtype=np.float64).ravel()[:3]
    px, py, pz = float(pt[0]), float(pt[1]), float(pt[2])
    ox, oy, _ = arm_origin_robot_mm
    dx = px - ox
    dy = py - oy
    r_xy = float(math.hypot(dx, dy))

    in_halfspace = dx > 50.0
    in_z = ARM_Z_MIN_ROBOT_MM <= pz <= ARM_Z_MAX_ROBOT_MM
    if not (in_halfspace and in_z):
        return False, r_xy

    ik_pick = solve_arm_ik_mk2(pt, arm_origin_robot_mm=arm_origin_robot_mm)
    if not ik_pick.reachable:
        return False, r_xy

    if check_z_lift:
        pt_lift = np.array([px, py, pz + ARM_LIFT_Z_MM], dtype=np.float64)
        ik_lift = solve_arm_ik_mk2(pt_lift, arm_origin_robot_mm=arm_origin_robot_mm)
        if not ik_lift.reachable:
            return False, r_xy

    return True, r_xy
