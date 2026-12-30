"""Cấu hình tập trung cho hệ thống thị giác máy & định vị 3D thuần ArUco (Raspberry Pi 4B).

Tất cả thông số vật lý được đồng bộ từ `PROJECT_CONTEXT.md`, `docs/arena_specs.md`,
`docs/vision_aruco_specs.md` và mô hình CAD v2 (`cad/scripts/inv_build_assembly_v2.py`,
`simulate_arm_inventor_v2.py`). Bộ thông số ArUco 2 camera mặc định khớp 100% file PDF
`ArUco_A4_T1-T6_Qua10-99_Tieng_Viet.pdf` (`DICT_4X4_100`: cây `75x75 mm` ID `1..6`,
trái `15x15 mm` ID `10..99`) và có thể chỉnh sửa trực tiếp từ Web Dashboard
(`vision_rpi/aruco_config.json`, đã nằm trong `.gitignore`).

Module chỉ dùng Python stdlib + NumPy để kiểm thử được cả khi chưa cài OpenCV.
"""

from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Collection, Optional

import numpy as np

# Đường dẫn file cấu hình & hiệu chuẩn local (đều nằm trong .gitignore)
VISION_DIR: Path = Path(__file__).resolve().parent
DEFAULT_CALIB_PATH: Path = VISION_DIR / "calib_c930e.json"
DEFAULT_FRUIT_LAB_CONFIG_PATH: Path = VISION_DIR / "fruit_lab_config.json"
DEFAULT_ARUCO_CONFIG_PATH: Path = VISION_DIR / "aruco_config.json"
DEFAULT_CAMERA_POSE_CONFIG_PATH: Path = VISION_DIR / "camera_pose_config.json"

# ==============================================================================
# 1. THÔNG SỐ THUẦN ARUCO 2 CAMERA (CHUẨN PDF `DICT_4X4_100`)
# ==============================================================================
SUPPORTED_ARUCO_DICTS: tuple[str, ...] = (
    "DICT_4X4_50",
    "DICT_4X4_100",
    "DICT_4X4_250",
    "DICT_4X4_1000",
    "DICT_5X5_50",
    "DICT_5X5_100",
    "DICT_5X5_250",
    "DICT_5X5_1000",
    "DICT_6X6_50",
    "DICT_6X6_100",
    "DICT_6X6_250",
    "DICT_6X6_1000",
    "DICT_7X7_50",
    "DICT_7X7_100",
    "DICT_7X7_250",
    "DICT_7X7_1000",
)

# Họ mã chung mặc định theo PDF
ARUCO_DICT_NAME: str = "DICT_4X4_100"

# Camera 1 (Logitech C930e/C930c USB — Kiểm chéo & xuất xứ trái mẫu 30–40 mm; mẫu cuối 28/12/2026)
# Ô vuông đen hiện tại 14.0 mm (dao động thực tế 14.0–16.0 mm), viền nhựa trắng phủ bì 16.0 mm.
FRUIT_ARUCO_DICT_NAME: str = ARUCO_DICT_NAME
FRUIT_ARUCO_SIZE_MM: float = 14.0
FRUIT_ARUCO_SIZE_MIN_MM: float = 14.0
FRUIT_ARUCO_SIZE_MAX_MM: float = 16.0
FRUIT_ARUCO_PLAQUE_OUTER_MM: float = 16.0
FRUIT_MARKER_ID_MIN: int = 10
FRUIT_MARKER_ID_MAX: int = 99
FRUIT_MARKER_IDS: frozenset[int] = frozenset(range(FRUIT_MARKER_ID_MIN, FRUIT_MARKER_ID_MAX + 1))

# Camera 2 (RPi V1.3 OV5647 CSI — Định danh cây T1..T6; chưa chốt vị trí dán cụ thể)
TREE_ARUCO_DICT_NAME: str = ARUCO_DICT_NAME
TREE_ARUCO_SIZE_MM: float = 75.0
TREE_MARKER_ID_MIN: int = 1
TREE_MARKER_ID_MAX: int = 6
TREE_MARKER_IDS: frozenset[int] = frozenset(range(TREE_MARKER_ID_MIN, TREE_MARKER_ID_MAX + 1))

# Tham số mặc định OpenCV DetectorParameters tối ưu cho ArUco (mẫu nhựa trắng bóng 16 mm)
ARUCO_CORNER_WIN_SIZE: int = 3
ARUCO_ADAPTIVE_THRESH_MAX: int = 43
ARUCO_MIN_MARKER_PERIMETER_RATE: float = 0.01
ARUCO_ERROR_CORRECTION_RATE: float = 0.4
ARUCO_STEREO_DEPTH_VERIFY_TOL_MM: float = 90.0
TREE_ARUCO_MIN_PERIMETER_RATE: float = 0.02
TREE_CONFIRM_CONSECUTIVE_FRAMES: int = 2

# Ngưỡng lọc độ tin cậy solvePnP ArUco trái (Cam 1)
MAX_REPROJ_ERROR_PX: float = 5.0
MIN_MARKER_Z_MM: float = 120.0
MAX_MARKER_Z_MM: float = 2000.0
STILL_STABILIZE_FRAMES: int = 5

# Đường kính trái mẫu (mm) — giữ hằng gốc cho tương thích ngược bộ test cũ
FRUIT_DIAMETER_MM: float = 80.0

# Thông số trái mẫu thực tế 30–40 mm (gộp 4 loại: bí ngô, hồng, xoài, ớt chuông vàng -> 1 class `fruit`)
FRUIT_SAMPLE_CLASSES: tuple[str, ...] = ("fruit",)
FRUIT_CLASS_SPECS: dict[str, dict[str, float]] = {
    "fruit": {
        "width_mm": 35.0,
        "height_mm": 35.0,
        "stem_top_offset_mm": 17.5,
        "z_aim_offset_mm": -3.0,
    },
    # Giữ thông số chi tiết từng loài để tương thích ngược bộ test & cấu hình cũ
    "pumpkin": {
        "width_mm": 38.0,
        "height_mm": 25.0,
        "stem_top_offset_mm": 13.0,
        "z_aim_offset_mm": -4.0,
    },
    "persimmon": {
        "width_mm": 35.0,
        "height_mm": 34.0,
        "stem_top_offset_mm": 17.0,
        "z_aim_offset_mm": -3.0,
    },
    "mango": {
        "width_mm": 28.0,
        "height_mm": 42.0,
        "stem_top_offset_mm": 21.0,
        "z_aim_offset_mm": -3.0,
    },
    "bell_pepper": {
        "width_mm": 32.0,
        "height_mm": 40.0,
        "stem_top_offset_mm": 20.0,
        "z_aim_offset_mm": -3.0,
    },
}

# Tham số mặc định cho cấu hình độ cao/góc đặt camera & Motion-Stereo (Ý tưởng 1 v2)
# Camera 1 đặt cao +1000 mm so với khớp đế theta1 (Z_theta1 = 209 mm -> Z_cam = 1209 mm).
CAM_HEIGHT_ABOVE_THETA1_MM: float = 1000.0
CAM_DEFAULT_POS_ROBOT_MM: tuple[float, float, float] = (0.0, 155.0, 1209.0)
CAM_DEFAULT_RPY_DEG: tuple[float, float, float] = (0.0, 18.0, 0.0)
CAM_DEFAULT_PORTRAIT_ROTATION: str = "90_cw"
STEREO_DEFAULT_STEP_MM: float = 150.0
STEREO_DEFAULT_NUM_STOPS: int = 3
BURST_DEFAULT_FRAMES: int = 2
BURST_DEFAULT_INTERVAL_MS: int = 350
YOLO_DEFAULT_CONF: float = 0.45

# Tham số FSM Look-then-Move, tư thế an toàn & ngàm Clamshell
# Homing đế xoay KW12-3 ở phía ngoài xe (-90°); quay +90° CCW chỉ thẳng vào phía cây (0°, +X).
HOME_BASE_DEG: float = -90.0
SAFE_FOLD_BASE_DEG: float = -85.0  # Lùi +5° CCW khỏi công tắc -90° để nhả KW12-3 về LOW
SAFE_FOLD_SHLD_DEG: float = 100.0
SAFE_FOLD_ELBW_DEG: float = -40.0
SCAN_PARK_POSE_DEG: tuple[float, float, float] = (SAFE_FOLD_BASE_DEG, SAFE_FOLD_SHLD_DEG, SAFE_FOLD_ELBW_DEG)
TRANSIT_RETRACT_SHLD_DEG: float = 95.0
TRANSIT_RETRACT_ELBW_DEG: float = -35.0

GRIP_APPROACH_DEG: int = 60         # Khe mở hẹp Clamshell 65-75 mm tránh gạt lá thông
GRIP_DROP_OPEN_DEG: int = 25        # Mở rộng thả trái 105-115 mm
GRIP_CLOSE_CLAMSHELL_DEG: int = 105 # Đóng kẹp trái 30-40 mm

# Căn chỉnh điểm dừng Stereo: ARM_ORIGIN_ROBOT_MM[1]=+125 nên Y_car_cuối=-125 đưa vai ngang tâm cây
# Vị trí dán thẻ cây 75x75 mm (ID 1..6) chưa chốt cụ thể -> chỉnh nóng trên Dashboard `/api/camera/pose`.
TREE_STOP_FINAL_OFFSET_MM: float = -125.0
TREE_TAG_TO_STOP1_MM: float = 0.0
TREE_REVISIT_COOLDOWN_MM: float = 500.0
TREE_MARKER_TO_INDEX: dict[int, int] = {1: 1, 2: 2, 3: 3, 4: 1, 5: 2, 6: 3}

# Giới hạn thời gian trận đấu 2 tầng & an toàn
MATCH_SOFT_CUTOFF_SEC: int = 220
GRACE_FINISH_PICK_S: float = 6.0
MAX_TIME_PER_TREE_S: float = 60.0
MATCH_HARD_FINISH_SEC: int = 297
ARM_MAX_X_ROBOT_MM: float = 780.0

# Chiến lược tách trái & điểm giao thùng (giữ tham số hóa trong dải Base [-92°, +200°])
DETACH_MODE: str = "clamshell_oblique"  # "clamshell_oblique" | "hook_lift_z"
DEPOSIT_POSE_DEG: tuple[float, float, float] = (135.0, 75.0, -25.0)
BIN_PICK_POSES_DEG: tuple[tuple[float, float, float], ...] = ((135.0, 65.0, -35.0),)
TUBE_DROP_POSE_DEG: tuple[float, float, float] = (-85.0, 70.0, -15.0)

# Tham số kéo xiên xuống-lùi tách khớp nam châm (giữ `Base` đứng yên)
FRUIT_DETACH_DELTA_R_MM: float = -30.0
FRUIT_DETACH_DELTA_Z_MM: float = -55.0
FRUIT_DETACH_LOW_Z_THRESH_MM: float = 320.0
FRUIT_DETACH_LOW_DELTA_R_MM: float = -40.0
FRUIT_DETACH_LOW_DELTA_Z_MM: float = -25.0

# Hình trụ lọc nhiễu vùng tán cây (tâm X=630 mm tính từ tâm ray)
TREE_CENTER_X_ROBOT_MM: float = 630.0
TREE_CANOPY_RADIUS_MM: float = 380.0

# 3 hệ bù lệch tâm từ mặt mã ArUco tới tâm trái Ø80mm (mm):
# - ARUCO_TO_FRUIT_OFFSET_MARKER_MM: theo hệ trục mặt mã (+X phải, +Y lên, +Z ra ngoài mặt mã)
# - ARUCO_TO_FRUIT_OFFSET_CAM_MM   : theo hệ trục Camera OpenCV
# - ARUCO_TO_FRUIT_OFFSET_ROBOT_MM : theo hệ trục Robot Base (+Z hướng lên; mẫu cuối 28/12/2026: trái treo dưới mã ~45-68 mm -> mặc định -55 mm)
ARUCO_TO_FRUIT_OFFSET_MARKER_MM: tuple[float, float, float] = (0.0, 0.0, 0.0)
ARUCO_TO_FRUIT_OFFSET_CAM_MM: tuple[float, float, float] = (0.0, 0.0, 0.0)
ARUCO_TO_FRUIT_OFFSET_ROBOT_MM: tuple[float, float, float] = (0.0, 0.0, -55.0)

# Phân loại ID theo xuất xứ (None = chưa khóa dải ID sân nhà/đối phương từ BTC)
HOME_MARKER_IDS: Optional[frozenset[int]] = None
OPPONENT_MARKER_IDS: Optional[frozenset[int]] = None

# Ngưỡng màu CIE Lab (OpenCV uint8 0..255; kênh a, b dịch +128) cho trái Đỏ / Vàng (tùy chọn dự phòng)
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
FRUIT_ARUCO_ASSOC_RADIUS_FACTOR: float = 2.2
FRUIT_MAX_REFINE_SHIFT_MM: float = 75.0

# Xác nhận hình tròn ROI quanh ArUco (tùy chọn dự phòng --enable-circle-verify)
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
# 2. THÔNG SỐ 2 CAMERA, SỨC KHỎE & SA BÀN
# ==============================================================================
PREVIEW_RESOLUTION: tuple[int, int] = (640, 480)
STILL_RESOLUTION: tuple[int, int] = (1920, 1080)

# Hướng xoay chuẩn khi gắn camera dọc Portrait trên khung CAD v2 (`inv_build_assembly_v2.py`)
CAD_V2_PORTRAIT_ROTATION: str = "90_ccw"
# Giá trị đang kích hoạt: "none" khi test camera đặt ngang trên bàn; đổi sang "90_ccw" khi lắp lên robot v2.
CAM_PORTRAIT_ROTATION: str = "none"
VALID_ROTATIONS: tuple[str, ...] = ("none", "90_cw", "90_ccw", "180")

# Khóa nét & phơi sáng UVC cho Logitech C930e/C930c
DISABLE_AUTOFOCUS: bool = True
FIXED_FOCUS_VALUE: int = 30
DISABLE_AUTO_EXPOSURE: bool = False
FIXED_EXPOSURE_VALUE: int = 150

# Thông số Camera 2 định danh cây bằng ArUco trong khe ray 200mm (RPi V1.3 OV5647 CSI-2)
TREE_CAMERA_RESOLUTION: tuple[int, int] = (640, 480)
TREE_CAMERA_FPS: int = 30
TREE_CAMERA_AUTO_EXPOSURE: bool = True
TREE_CAMERA_EXPOSURE_US: int = 16000
TREE_CAMERA_ANALOGUE_GAIN: float = 4.0
TREE_CAMERA_EV: float = 0.7
TREE_CAMERA_BRIGHTNESS: float = 0.05
TREE_CAMERA_CONTRAST: float = 1.15

# Ngưỡng đánh giá ổn định 2 camera & chu kỳ tự phục hồi (SSOT docs/uart_protocol.md)
CAM_MAIN_MIN_STABLE_FPS: float = 10.0
CAM_TREE_MIN_STABLE_FPS: float = 15.0
CAM_MAX_CONSECUTIVE_FAILS: int = 10
CAM_RECONNECT_INTERVAL_S: float = 3.0

# Thông số sa bàn & thi đấu (SSOT: AGENTS.md, docs/arena_specs.md, firmware_esp32/include/pinout.h)
NUM_TREES: int = 3
L_STRAIGHT_MM: float = 2400.0
MATCH_CUTOFF_SEC: int = 230
MATCH_DURATION_SEC: int = 300
Z_DECK_MM: float = 150.0

# Thông số UART1 phần cứng RPi 4B <-> ESP32-S3
UART_DEFAULT_PORT: str = "/dev/serial0"
UART_BAUDRATE: int = 115200
UART_HEALTH_INTERVAL_S: float = 1.0

# ==============================================================================
# 3. HÌNH HỌC EYE-TO-HAND & ĐỘNG HỌC D-H MỚI (30/12/2026, MM)
# ==============================================================================
ARM_ORIGIN_ROBOT_MM: tuple[float, float, float] = (0.0, 125.0, 209.0)  # Tâm khớp đế theta1 trên sàn tầng 2
CAM_POS_ROBOT_MM: tuple[float, float, float] = (0.0, 155.0, 1209.0)    # +1000 mm phía trên khớp theta1

ARM_DH_L1_MM: float = 70.0    # D-H l1
ARM_DH_L2_MM: float = 85.0    # D-H l2 (theta1 -> shoulder theta2)
ARM_L1_MM: float = 350.0      # D-H l3 upper arm
ARM_L2_MM: float = 300.0      # D-H l4 forearm
ARM_DH_L5_MM: float = 100.0   # D-H l5 lateral offset
ARM_L_GRIP_MM: float = 0.0    # Đã gộp vào bảng D-H (l1, l5)
ARM_RW_MAX_MM: float = 604.5  # 0.93 * (350 + 300)
ARM_DW_MIN_MM: float = 51.0   # |350 - 300| + 1
ARM_RW_MIN_MM: float = 105.0  # > l5 = 100 mm
ARM_LIFT_Z_MM: float = 25.0
ARM_Z_MIN_ROBOT_MM: float = 180.0
ARM_Z_MAX_ROBOT_MM: float = 1250.0

ARM_THETA_BASE_LIM: tuple[float, float] = (-92.0, 200.0)
ARM_THETA_SH_LIM: tuple[float, float] = (-36.0, 140.0)
ARM_THETA_FA_LIM: tuple[float, float] = (-115.0, 70.0)
ARM_ELBOW_INTERIOR_LIM: tuple[float, float] = (28.0, 155.0)


# ==============================================================================
# 4. QUẢN LÝ & VALIDATE CẤU HÌNH ĐỘNG ARUCO 2 CAMERA (`aruco_config.json`)
# ==============================================================================
_DICT_CAPACITY_RE = re.compile(r"_(\d+)$")


def aruco_dict_capacity(dict_name: str) -> int:
    """Trích xuất số lượng ID tối đa của một họ mã ArUco (50/100/250/1000)."""
    name = str(dict_name).strip()
    if name not in SUPPORTED_ARUCO_DICTS:
        raise ValueError(
            f"Họ mã ArUco '{name}' không được hỗ trợ. Chọn một trong: {', '.join(SUPPORTED_ARUCO_DICTS)}."
        )
    match = _DICT_CAPACITY_RE.search(name)
    if not match:
        raise ValueError(f"Không xác định được sức chứa ID của họ mã '{name}'.")
    return int(match.group(1))


def default_aruco_config() -> dict[str, dict[str, Any]]:
    """Trả về bản sao cấu hình ArUco 2 camera mặc định khớp PDF chuẩn."""
    return {
        "cam1_fruit": {
            "dict_name": FRUIT_ARUCO_DICT_NAME,
            "marker_size_mm": float(FRUIT_ARUCO_SIZE_MM),
            "id_min": int(FRUIT_MARKER_ID_MIN),
            "id_max": int(FRUIT_MARKER_ID_MAX),
            "corner_win_size": int(ARUCO_CORNER_WIN_SIZE),
            "min_marker_perimeter_rate": float(ARUCO_MIN_MARKER_PERIMETER_RATE),
            "error_correction_rate": float(ARUCO_ERROR_CORRECTION_RATE),
            "max_reproj_error_px": float(MAX_REPROJ_ERROR_PX),
        },
        "cam2_tree": {
            "dict_name": TREE_ARUCO_DICT_NAME,
            "marker_size_mm": float(TREE_ARUCO_SIZE_MM),
            "id_min": int(TREE_MARKER_ID_MIN),
            "id_max": int(TREE_MARKER_ID_MAX),
            "confirm_frames": int(TREE_CONFIRM_CONSECUTIVE_FRAMES),
            "corner_win_size": int(ARUCO_CORNER_WIN_SIZE),
            "min_marker_perimeter_rate": float(TREE_ARUCO_MIN_PERIMETER_RATE),
            "error_correction_rate": float(ARUCO_ERROR_CORRECTION_RATE),
        },
    }


def _parse_number(val: Any, label: str, *, as_int: bool = False) -> int | float:
    if isinstance(val, bool) or val is None:
        raise ValueError(f"Tham số '{label}' phải là số hợp lệ.")
    try:
        num = float(val)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"Tham số '{label}' phải là số hợp lệ.") from exc
    if not math.isfinite(num):
        raise ValueError(f"Tham số '{label}' phải là số hữu hạn.")
    if as_int:
        if abs(num - round(num)) > 1e-9:
            raise ValueError(f"Tham số '{label}' phải là số nguyên.")
        return int(round(num))
    return float(num)


def _validate_common_aruco_fields(merged: dict[str, Any], prefix: str) -> dict[str, Any]:
    dict_name = str(merged.get("dict_name", "")).strip()
    capacity = aruco_dict_capacity(dict_name)

    marker_size_mm = float(_parse_number(merged.get("marker_size_mm"), f"{prefix}.marker_size_mm"))
    if not (5.0 <= marker_size_mm <= 300.0):
        raise ValueError(f"{prefix}.marker_size_mm phải nằm trong [5.0, 300.0] mm.")

    id_min = int(_parse_number(merged.get("id_min"), f"{prefix}.id_min", as_int=True))
    id_max = int(_parse_number(merged.get("id_max"), f"{prefix}.id_max", as_int=True))
    if id_min < 0:
        raise ValueError(f"{prefix}.id_min phải >= 0.")
    if id_min > id_max:
        raise ValueError(f"{prefix}.id_min ({id_min}) phải <= id_max ({id_max}).")
    if id_max >= capacity:
        raise ValueError(
            f"{prefix}.id_max ({id_max}) vượt giới hạn họ mã {dict_name} (tối đa {capacity - 1})."
        )

    corner_win_size = int(
        _parse_number(merged.get("corner_win_size"), f"{prefix}.corner_win_size", as_int=True)
    )
    if not (2 <= corner_win_size <= 15):
        raise ValueError(f"{prefix}.corner_win_size phải nằm trong [2, 15].")

    min_perim = float(
        _parse_number(
            merged.get("min_marker_perimeter_rate"), f"{prefix}.min_marker_perimeter_rate"
        )
    )
    if not (0.005 <= min_perim <= 0.5):
        raise ValueError(f"{prefix}.min_marker_perimeter_rate phải nằm trong [0.005, 0.5].")

    err_corr = float(
        _parse_number(merged.get("error_correction_rate"), f"{prefix}.error_correction_rate")
    )
    if not (0.0 <= err_corr <= 1.0):
        raise ValueError(f"{prefix}.error_correction_rate phải nằm trong [0.0, 1.0].")

    return {
        "dict_name": dict_name,
        "marker_size_mm": round(marker_size_mm, 3),
        "id_min": id_min,
        "id_max": id_max,
        "corner_win_size": corner_win_size,
        "min_marker_perimeter_rate": round(min_perim, 4),
        "error_correction_rate": round(err_corr, 4),
    }


def validate_cam1_aruco_config(
    data: dict[str, Any],
    base: Optional[dict[str, Any]] = None,
) -> dict[str, Any]:
    """Kiểm tra hợp lệ & chuẩn hóa cấu hình ArUco Camera 1 (trái cây)."""
    if not isinstance(data, dict):
        raise ValueError("Cấu hình cam1_fruit phải là object JSON.")
    defaults = default_aruco_config()["cam1_fruit"]
    merged = dict(base) if isinstance(base, dict) else dict(defaults)
    for k, v in data.items():
        if v is not None:
            merged[k] = v

    clean = _validate_common_aruco_fields(merged, "cam1_fruit")
    max_reproj = float(
        _parse_number(merged.get("max_reproj_error_px"), "cam1_fruit.max_reproj_error_px")
    )
    if not (0.5 <= max_reproj <= 25.0):
        raise ValueError("cam1_fruit.max_reproj_error_px phải nằm trong [0.5, 25.0] px.")
    clean["max_reproj_error_px"] = round(max_reproj, 3)
    return clean


def validate_cam2_aruco_config(
    data: dict[str, Any],
    base: Optional[dict[str, Any]] = None,
) -> dict[str, Any]:
    """Kiểm tra hợp lệ & chuẩn hóa cấu hình ArUco Camera 2 (định danh cây)."""
    if not isinstance(data, dict):
        raise ValueError("Cấu hình cam2_tree phải là object JSON.")
    defaults = default_aruco_config()["cam2_tree"]
    merged = dict(base) if isinstance(base, dict) else dict(defaults)
    for k, v in data.items():
        if v is not None:
            merged[k] = v

    clean = _validate_common_aruco_fields(merged, "cam2_tree")
    confirm_frames = int(
        _parse_number(merged.get("confirm_frames"), "cam2_tree.confirm_frames", as_int=True)
    )
    if not (1 <= confirm_frames <= 10):
        raise ValueError("cam2_tree.confirm_frames phải nằm trong [1, 10].")
    clean["confirm_frames"] = confirm_frames
    return clean


def validate_aruco_config(
    data: dict[str, Any],
    base: Optional[dict[str, dict[str, Any]]] = None,
) -> dict[str, dict[str, Any]]:
    """Kiểm tra hợp lệ & merge từng phần/toàn bộ cấu hình ArUco 2 camera."""
    if not isinstance(data, dict):
        raise ValueError("Payload cấu hình ArUco phải là object JSON.")
    base_cfg = default_aruco_config()
    if isinstance(base, dict):
        if isinstance(base.get("cam1_fruit"), dict):
            base_cfg["cam1_fruit"] = validate_cam1_aruco_config(base["cam1_fruit"])
        if isinstance(base.get("cam2_tree"), dict):
            base_cfg["cam2_tree"] = validate_cam2_aruco_config(base["cam2_tree"])

    cam1_patch = data.get("cam1_fruit")
    cam2_patch = data.get("cam2_tree")
    if cam1_patch is not None and not isinstance(cam1_patch, dict):
        raise ValueError("Trường 'cam1_fruit' phải là object JSON.")
    if cam2_patch is not None and not isinstance(cam2_patch, dict):
        raise ValueError("Trường 'cam2_tree' phải là object JSON.")

    return {
        "cam1_fruit": validate_cam1_aruco_config(cam1_patch or {}, base=base_cfg["cam1_fruit"]),
        "cam2_tree": validate_cam2_aruco_config(cam2_patch or {}, base=base_cfg["cam2_tree"]),
    }


def load_aruco_config(config_path: Path = DEFAULT_ARUCO_CONFIG_PATH) -> dict[str, dict[str, Any]]:
    """Đọc cấu hình ArUco 2 camera từ JSON; fallback về chuẩn PDF và tuyệt đối không ghi đĩa."""
    defaults = default_aruco_config()
    path = Path(config_path)
    if not path.exists():
        return defaults
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return defaults
    if not isinstance(raw, dict):
        return defaults

    result = default_aruco_config()
    for key, validator in (
        ("cam1_fruit", validate_cam1_aruco_config),
        ("cam2_tree", validate_cam2_aruco_config),
    ):
        section = raw.get(key)
        if isinstance(section, dict):
            try:
                result[key] = validator(section, base=defaults[key])
            except ValueError:
                result[key] = dict(defaults[key])
    return result


def save_aruco_config(
    config: dict[str, dict[str, Any]],
    config_path: Path = DEFAULT_ARUCO_CONFIG_PATH,
) -> dict[str, dict[str, Any]]:
    """Validate và lưu cấu hình ArUco 2 camera ra JSON local (đã được `.gitignore` bỏ qua)."""
    clean = validate_aruco_config(config)
    path = Path(config_path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(clean, indent=2, ensure_ascii=False), encoding="utf-8")
    return clean


# ==============================================================================
# 4A. QUẢN LÝ & VALIDATE CẤU HÌNH VỊ TRÍ CAMERA ĐỘNG (`camera_pose_config.json`)
# ==============================================================================
def parse_tree_marker_to_index(raw: Any) -> dict[int, int]:
    """Chuyển chuỗi `'1:1,2:2,3:3,4:1,5:2,6:3'` hoặc dict JSON thành `{marker_id: tree_idx}`."""
    parsed: dict[int, int] = {}
    if isinstance(raw, dict):
        items = list(raw.items())
    elif isinstance(raw, str):
        text = raw.strip()
        if not text:
            raise ValueError("tree_marker_to_index không được để trống.")
        items = []
        for token in text.split(","):
            tok = token.strip()
            if not tok:
                continue
            if ":" not in tok:
                raise ValueError(
                    f"Mục '{tok}' trong tree_marker_to_index phải có dạng '<marker_id>:<tree_idx>'."
                )
            k_str, v_str = tok.split(":", 1)
            items.append((k_str.strip(), v_str.strip()))
    else:
        raise ValueError("tree_marker_to_index phải là object JSON hoặc chuỗi 'id:tree,...'.")

    if not items:
        raise ValueError("tree_marker_to_index không được để trống.")

    for k_raw, v_raw in items:
        marker_id = int(_parse_number(k_raw, "tree_marker_to_index.key", as_int=True))
        tree_idx = int(_parse_number(v_raw, "tree_marker_to_index.value", as_int=True))
        if marker_id < 0:
            raise ValueError(f"tree_marker_to_index marker_id ({marker_id}) phải >= 0.")
        if not (1 <= tree_idx <= 12):
            raise ValueError(f"tree_marker_to_index tree_idx ({tree_idx}) phải nằm trong [1, 12].")
        parsed[marker_id] = tree_idx
    return dict(sorted(parsed.items()))


def compute_elbow_interior_deg(sh_deg: float, el_deg: float) -> float:
    """Tính góc trong khuỷu tay (độ, [0, 180]) khớp 100% với `arm_actuators.cpp`."""
    diff = abs(((float(el_deg) - float(sh_deg) + 180.0) % 360.0) - 180.0)
    return 180.0 - diff


def validate_arm_joint_angles(
    base_deg: float,
    sh_deg: float,
    el_deg: float,
) -> tuple[bool, float, str]:
    """Kiểm tra 3 góc khớp (Base, Shoulder, Elbow) theo Soft Limit MK2 v2 & góc khuỷu trong."""
    try:
        b = float(base_deg)
        s = float(sh_deg)
        e = float(el_deg)
    except (TypeError, ValueError):
        return False, 0.0, "Góc khớp phải là số hợp lệ."
    if not (math.isfinite(b) and math.isfinite(s) and math.isfinite(e)):
        return False, 0.0, "Góc khớp phải là số hữu hạn."

    el_inter = compute_elbow_interior_deg(s, e)
    if not (ARM_THETA_BASE_LIM[0] <= b <= ARM_THETA_BASE_LIM[1]):
        return (
            False,
            round(el_inter, 2),
            f"Góc Base ({b:.1f}°) ngoài Soft Limit [{ARM_THETA_BASE_LIM[0]:.0f}°, {ARM_THETA_BASE_LIM[1]:.0f}°].",
        )
    if not (ARM_THETA_SH_LIM[0] <= s <= ARM_THETA_SH_LIM[1]):
        return (
            False,
            round(el_inter, 2),
            f"Góc Shoulder ({s:.1f}°) ngoài Soft Limit [{ARM_THETA_SH_LIM[0]:.0f}°, {ARM_THETA_SH_LIM[1]:.0f}°].",
        )
    if not (ARM_THETA_FA_LIM[0] <= e <= ARM_THETA_FA_LIM[1]):
        return (
            False,
            round(el_inter, 2),
            f"Góc Elbow ({e:.1f}°) ngoài Soft Limit [{ARM_THETA_FA_LIM[0]:.0f}°, {ARM_THETA_FA_LIM[1]:.0f}°].",
        )
    if not (ARM_ELBOW_INTERIOR_LIM[0] <= el_inter <= ARM_ELBOW_INTERIOR_LIM[1]):
        return (
            False,
            round(el_inter, 2),
            f"Góc khuỷu trong ({el_inter:.1f}°) ngoài giới hạn an toàn "
            f"[{ARM_ELBOW_INTERIOR_LIM[0]:.0f}°, {ARM_ELBOW_INTERIOR_LIM[1]:.0f}°].",
        )
    return True, round(el_inter, 2), "OK"


def default_camera_pose_config() -> dict[str, Any]:
    """Cấu hình mặc định độ cao/góc đặt Logitech C930e, Motion-Stereo & căn mã cây động."""
    return {
        "x_mm": float(CAM_DEFAULT_POS_ROBOT_MM[0]),
        "y_mm": float(CAM_DEFAULT_POS_ROBOT_MM[1]),
        "z_mm": float(CAM_DEFAULT_POS_ROBOT_MM[2]),
        "roll_deg": float(CAM_DEFAULT_RPY_DEG[0]),
        "pitch_deg": float(CAM_DEFAULT_RPY_DEG[1]),
        "yaw_deg": float(CAM_DEFAULT_RPY_DEG[2]),
        "portrait_rotation": str(CAM_DEFAULT_PORTRAIT_ROTATION),
        "stereo_step_mm": float(STEREO_DEFAULT_STEP_MM),
        "stereo_num_stops": int(STEREO_DEFAULT_NUM_STOPS),
        "burst_frames": int(BURST_DEFAULT_FRAMES),
        "burst_interval_ms": int(BURST_DEFAULT_INTERVAL_MS),
        "yolo_conf": float(YOLO_DEFAULT_CONF),
        "yolo_model_path": "",
        "tree_tag_to_stop1_mm": float(TREE_TAG_TO_STOP1_MM),
        "tree_stop_final_offset_mm": float(TREE_STOP_FINAL_OFFSET_MM),
        "tree_marker_to_index": {str(k): int(v) for k, v in sorted(TREE_MARKER_TO_INDEX.items())},
        "scan_park_base_deg": float(SAFE_FOLD_BASE_DEG),
        "scan_park_shld_deg": float(SAFE_FOLD_SHLD_DEG),
        "scan_park_elbw_deg": float(SAFE_FOLD_ELBW_DEG),
    }


def validate_camera_pose_config(
    data: dict[str, Any],
    base: Optional[dict[str, Any]] = None,
) -> dict[str, Any]:
    """Kiểm tra hợp lệ & chuẩn hóa cấu hình vị trí camera động từ Web Dashboard."""
    if not isinstance(data, dict):
        raise ValueError("Payload cấu hình camera pose phải là object JSON.")
    defaults = default_camera_pose_config()
    merged = dict(base) if isinstance(base, dict) else dict(defaults)
    for k, v in data.items():
        if v is not None:
            merged[k] = v

    x_mm = float(_parse_number(merged.get("x_mm"), "x_mm"))
    if not (-250.0 <= x_mm <= 250.0):
        raise ValueError("x_mm phải nằm trong [-250.0, 250.0] mm.")

    y_mm = float(_parse_number(merged.get("y_mm"), "y_mm"))
    if not (-250.0 <= y_mm <= 300.0):
        raise ValueError("y_mm phải nằm trong [-250.0, 300.0] mm.")

    z_mm = float(_parse_number(merged.get("z_mm"), "z_mm"))
    if not (150.0 <= z_mm <= 1600.0):
        raise ValueError("z_mm phải nằm trong [150.0, 1600.0] mm.")

    roll_deg = float(_parse_number(merged.get("roll_deg"), "roll_deg"))
    if not (-30.0 <= roll_deg <= 30.0):
        raise ValueError("roll_deg phải nằm trong [-30.0, 30.0] độ.")

    pitch_deg = float(_parse_number(merged.get("pitch_deg"), "pitch_deg"))
    if not (-30.0 <= pitch_deg <= 60.0):
        raise ValueError("pitch_deg phải nằm trong [-30.0, 60.0] độ.")

    yaw_deg = float(_parse_number(merged.get("yaw_deg"), "yaw_deg"))
    if not (-30.0 <= yaw_deg <= 30.0):
        raise ValueError("yaw_deg phải nằm trong [-30.0, 30.0] độ.")

    portrait_rotation = str(merged.get("portrait_rotation", "none")).strip()
    if portrait_rotation not in VALID_ROTATIONS:
        raise ValueError(
            f"portrait_rotation '{portrait_rotation}' không hợp lệ. Chọn: {', '.join(VALID_ROTATIONS)}."
        )

    stereo_step_mm = float(_parse_number(merged.get("stereo_step_mm"), "stereo_step_mm"))
    if not (80.0 <= stereo_step_mm <= 220.0):
        raise ValueError("stereo_step_mm phải nằm trong [80.0, 220.0] mm.")

    stereo_num_stops = int(_parse_number(merged.get("stereo_num_stops"), "stereo_num_stops", as_int=True))
    if stereo_num_stops not in (2, 3):
        raise ValueError("stereo_num_stops chỉ hỗ trợ 2 hoặc 3 điểm dừng.")

    burst_frames = int(_parse_number(merged.get("burst_frames"), "burst_frames", as_int=True))
    if not (1 <= burst_frames <= 5):
        raise ValueError("burst_frames phải nằm trong [1, 5].")

    burst_interval_ms = int(
        _parse_number(merged.get("burst_interval_ms"), "burst_interval_ms", as_int=True)
    )
    if not (100 <= burst_interval_ms <= 600):
        raise ValueError("burst_interval_ms phải nằm trong [100, 600] ms.")

    yolo_conf = float(_parse_number(merged.get("yolo_conf"), "yolo_conf"))
    if not (0.15 <= yolo_conf <= 0.95):
        raise ValueError("yolo_conf phải nằm trong [0.15, 0.95].")

    yolo_model_path = str(merged.get("yolo_model_path", "")).strip()

    tree_tag_to_stop1_mm = float(
        _parse_number(merged.get("tree_tag_to_stop1_mm", TREE_TAG_TO_STOP1_MM), "tree_tag_to_stop1_mm")
    )
    if not (-400.0 <= tree_tag_to_stop1_mm <= 600.0):
        raise ValueError("tree_tag_to_stop1_mm phải nằm trong [-400.0, 600.0] mm.")

    tree_stop_final_offset_mm = float(
        _parse_number(
            merged.get("tree_stop_final_offset_mm", TREE_STOP_FINAL_OFFSET_MM),
            "tree_stop_final_offset_mm",
        )
    )
    if not (-300.0 <= tree_stop_final_offset_mm <= 300.0):
        raise ValueError("tree_stop_final_offset_mm phải nằm trong [-300.0, 300.0] mm.")

    raw_tree_map = merged.get("tree_marker_to_index", TREE_MARKER_TO_INDEX)
    parsed_tree_map = parse_tree_marker_to_index(raw_tree_map)

    scan_park_base_deg = float(
        _parse_number(merged.get("scan_park_base_deg", SAFE_FOLD_BASE_DEG), "scan_park_base_deg")
    )
    scan_park_shld_deg = float(
        _parse_number(merged.get("scan_park_shld_deg", SAFE_FOLD_SHLD_DEG), "scan_park_shld_deg")
    )
    scan_park_elbw_deg = float(
        _parse_number(merged.get("scan_park_elbw_deg", SAFE_FOLD_ELBW_DEG), "scan_park_elbw_deg")
    )
    ok_park, _park_inter, park_reason = validate_arm_joint_angles(
        scan_park_base_deg, scan_park_shld_deg, scan_park_elbw_deg
    )
    if not ok_park:
        raise ValueError(f"Tư thế chờ quét Camera 1 không hợp lệ: {park_reason}")

    return {
        "x_mm": round(x_mm, 2),
        "y_mm": round(y_mm, 2),
        "z_mm": round(z_mm, 2),
        "roll_deg": round(roll_deg, 2),
        "pitch_deg": round(pitch_deg, 2),
        "yaw_deg": round(yaw_deg, 2),
        "portrait_rotation": portrait_rotation,
        "stereo_step_mm": round(stereo_step_mm, 1),
        "stereo_num_stops": stereo_num_stops,
        "burst_frames": burst_frames,
        "burst_interval_ms": burst_interval_ms,
        "yolo_conf": round(yolo_conf, 3),
        "yolo_model_path": yolo_model_path,
        "tree_tag_to_stop1_mm": round(tree_tag_to_stop1_mm, 1),
        "tree_stop_final_offset_mm": round(tree_stop_final_offset_mm, 1),
        "tree_marker_to_index": {str(k): int(v) for k, v in sorted(parsed_tree_map.items())},
        "scan_park_base_deg": round(scan_park_base_deg, 1),
        "scan_park_shld_deg": round(scan_park_shld_deg, 1),
        "scan_park_elbw_deg": round(scan_park_elbw_deg, 1),
    }


def load_camera_pose_config(
    config_path: Path = DEFAULT_CAMERA_POSE_CONFIG_PATH,
) -> dict[str, Any]:
    """Đọc cấu hình vị trí camera động từ JSON local; fallback mặc định và không ghi đĩa."""
    defaults = default_camera_pose_config()
    path = Path(config_path)
    if not path.exists():
        return defaults
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return defaults
    if not isinstance(raw, dict):
        return defaults
    try:
        return validate_camera_pose_config(raw, base=defaults)
    except ValueError:
        return defaults


def save_camera_pose_config(
    config: dict[str, Any],
    config_path: Path = DEFAULT_CAMERA_POSE_CONFIG_PATH,
) -> dict[str, Any]:
    """Validate và lưu cấu hình vị trí camera động ra JSON local."""
    clean = validate_camera_pose_config(config)
    path = Path(config_path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(clean, indent=2, ensure_ascii=False), encoding="utf-8")
    return clean


def camera_pose_to_matrix(pose_cfg: dict[str, Any]) -> np.ndarray:
    """Chuyển cấu hình vị trí camera (mm & độ) thành ma trận đồng nhất 4x4 Camera -> Robot Base."""
    return build_cam_to_robot_matrix(
        cam_pos_robot_mm=(
            float(pose_cfg["x_mm"]),
            float(pose_cfg["y_mm"]),
            float(pose_cfg["z_mm"]),
        ),
        extra_rpy_deg=(
            float(pose_cfg["roll_deg"]),
            float(pose_cfg["pitch_deg"]),
            float(pose_cfg["yaw_deg"]),
        ),
    )


# ==============================================================================
# 5. HIỆU CHUẨN CAMERA, PHÉP BIẾN ĐỔI EYE-TO-HAND & IK MK2 v2
# ==============================================================================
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
    camera_matrix: np.ndarray
    dist_coeffs: np.ndarray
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
        else:
            new_w, new_h = self.width, self.height
            new_fx, new_fy = fx, fy
            new_cx, new_cy = (w - 1.0) - cx, (h - 1.0) - cy
            new_p1, new_p2 = -p1, -p2

        k_rot = np.array(
            [[new_fx, 0.0, new_cx], [0.0, new_fy, new_cy], [0.0, 0.0, 1.0]],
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
    """Tạo nội tham số ước lượng cho Logitech C930e (~90° DFOV) khi chưa calib bàn cờ."""
    short_side = float(min(width, height))
    fx_base = 736.0 * (short_side / 720.0)
    cx = (width - 1.0) / 2.0
    cy = (height - 1.0) / 2.0
    k = np.array([[fx_base, 0.0, cx], [0.0, fx_base, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
    return CameraCalibration(
        width=int(width),
        height=int(height),
        camera_matrix=k,
        dist_coeffs=np.zeros(5, dtype=np.float64),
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
        return _calib_from_entry(profiles[swapped_key]).rotate(rot_to_apply)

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
    """Lưu hoặc cập nhật profile hiệu chuẩn vào file JSON local."""
    data: dict[str, Any] = {"camera_model": "Logitech C930e/C930c", "profiles": {}}
    if calib_path.exists():
        try:
            loaded = json.loads(calib_path.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                data.update(loaded)
                data.setdefault("profiles", {})
        except (OSError, json.JSONDecodeError):
            pass

    entry: dict[str, Any] = {
        "width": int(calib.width),
        "height": int(calib.height),
        "camera_matrix": calib.camera_matrix.tolist(),
        "dist_coeffs": calib.dist_coeffs.tolist(),
        "portrait_rotation": calib.portrait_rotation,
    }
    if calib.rms_px is not None:
        entry["rms_px"] = round(float(calib.rms_px), 6)

    data["profiles"][f"{calib.width}x{calib.height}"] = entry
    calib_path.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")


def _copy_lab_thresholds(
    thresholds: dict[str, dict[str, list[int]]],
) -> dict[str, dict[str, list[int]]]:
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
    """Đọc cấu hình ngưỡng CIE Lab từ JSON; fallback về mặc định và không ghi đĩa."""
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
    for color_name, ch_map in parsed.items():
        defaults[color_name] = ch_map
    return defaults


def save_fruit_lab_config(
    thresholds: dict[str, dict[str, list[int]]],
    config_path: Path = DEFAULT_FRUIT_LAB_CONFIG_PATH,
) -> None:
    """Lưu cấu hình ngưỡng CIE Lab ra JSON local."""
    path = Path(config_path)
    payload = {
        "color_space": "CIE_Lab_OpenCV_uint8",
        "thresholds": _copy_lab_thresholds(thresholds),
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
    return np.array([(float(u_px) - cx) * z / fx, (float(v_px) - cy) * z / fy, z], dtype=np.float64)


def build_cam_to_robot_matrix(
    cam_pos_robot_mm: tuple[float, float, float] = CAM_POS_ROBOT_MM,
    extra_rpy_deg: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> np.ndarray:
    """Tạo ma trận biến đổi đồng nhất 4x4 từ hệ Camera OpenCV -> hệ Robot Base."""
    r_nominal = np.array(
        [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]],
        dtype=np.float64,
    )
    roll, pitch, yaw = np.radians(extra_rpy_deg)
    rx = np.array([[1, 0, 0], [0, np.cos(roll), -np.sin(roll)], [0, np.sin(roll), np.cos(roll)]])
    ry = np.array([[np.cos(pitch), 0, np.sin(pitch)], [0, 1, 0], [-np.sin(pitch), 0, np.cos(pitch)]])
    rz = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
    t_mat = np.eye(4, dtype=np.float64)
    t_mat[:3, :3] = (rz @ ry @ rx) @ r_nominal
    t_mat[:3, 3] = np.asarray(cam_pos_robot_mm, dtype=np.float64)
    return t_mat


def cam_point_to_robot_and_arm(
    p_cam_mm: tuple[float, float, float] | np.ndarray,
    t_cam_to_robot: Optional[np.ndarray] = None,
    arm_origin_robot_mm: tuple[float, float, float] = ARM_ORIGIN_ROBOT_MM,
) -> tuple[np.ndarray, np.ndarray]:
    """Chuyển điểm 3D (mm) từ hệ Camera OpenCV sang hệ Robot Base và hệ Arm Base."""
    if t_cam_to_robot is None:
        t_cam_to_robot = build_cam_to_robot_matrix()
    p_h = np.ones(4, dtype=np.float64)
    p_h[:3] = np.asarray(p_cam_mm, dtype=np.float64).ravel()[:3]
    p_robot = (t_cam_to_robot @ p_h)[:3]
    p_arm = p_robot - np.asarray(arm_origin_robot_mm, dtype=np.float64)
    return p_robot, p_arm


def classify_fruit_origin(
    marker_id: int,
    home_ids: Optional[Collection[int]] = HOME_MARKER_IDS,
    opponent_ids: Optional[Collection[int]] = OPPONENT_MARKER_IDS,
) -> str:
    """Phân loại xuất xứ trái theo `marker_id` ('home' | 'opponent' | 'unknown')."""
    if home_ids is not None and marker_id in home_ids:
        return "home"
    if opponent_ids is not None and marker_id in opponent_ids:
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


def solve_arm_fk_mk2(
    theta_base_deg: float,
    theta_shoulder_deg: float,
    theta_forearm_deg: float,
    arm_origin_robot_mm: tuple[float, float, float] = ARM_ORIGIN_ROBOT_MM,
) -> np.ndarray:
    """Giải động học thuận D-H mới (30/12/2026) từ góc khớp MK2 sang hệ Robot Base (mm).

    Ánh xạ thuận tay phải (det = +1):
      x_arm = -P_x^DH = l1 + c1*A + l5*s1
      y_arm = -P_z^DH = s1*A - l5*c1
      z_arm = -P_y^DH = l2 + B
    với A = l3*cos(theta_sh) + l4*cos(theta_fa), B = l3*sin(theta_sh) + l4*sin(theta_fa),
    trong đó theta_fa = theta_2 + theta_3 là góc tuyệt đối cẳng tay MK2.
    """
    ox, oy, oz = [float(v) for v in arm_origin_robot_mm]
    t1 = math.radians(float(theta_base_deg))
    t2 = math.radians(float(theta_shoulder_deg))
    tf = math.radians(float(theta_forearm_deg))
    a_val = ARM_L1_MM * math.cos(t2) + ARM_L2_MM * math.cos(tf)
    b_val = ARM_L1_MM * math.sin(t2) + ARM_L2_MM * math.sin(tf)
    c1, s1 = math.cos(t1), math.sin(t1)
    x_arm = ARM_DH_L1_MM + c1 * a_val + ARM_DH_L5_MM * s1
    y_arm = s1 * a_val - ARM_DH_L5_MM * c1
    z_arm = ARM_DH_L2_MM + b_val
    return np.array([ox + x_arm, oy + y_arm, oz + z_arm], dtype=np.float64)


def solve_arm_ik_mk2(
    p_robot_mm: tuple[float, float, float] | np.ndarray,
    arm_origin_robot_mm: tuple[float, float, float] = ARM_ORIGIN_ROBOT_MM,
) -> ArmIKSolution:
    """Giải động học ngược dạng đóng theo bảng D-H mới (l1=70, l2=85, l3=350, l4=300, l5=100 mm).

    - Góc đế `theta_base_deg`: 0° hướng vào cây (+X), dương quay CCW nhìn từ trên xuống,
      Home KW12-3 tại -90° (hướng ra phía ngoài xe; quay +90° CCW -> 0°).
    - Quy đổi góc khuỷu MK2: trả về góc tuyệt đối cẳng tay `theta_forearm_deg = theta_2 + theta_3`
      chuẩn hóa về `(-180°, +180°]`.
    """
    px, py, pz = [float(v) for v in np.asarray(p_robot_mm, dtype=np.float64).ravel()[:3]]
    ox, oy, oz = [float(v) for v in arm_origin_robot_mm]
    dx_p = px - ox - ARM_DH_L1_MM
    dy_p = py - oy
    dz_p = pz - oz - ARM_DH_L2_MM

    r2 = dx_p * dx_p + dy_p * dy_p
    r_tip = math.sqrt(r2)
    if r_tip < ARM_RW_MIN_MM or r2 <= ARM_DH_L5_MM * ARM_DH_L5_MM + 1e-6:
        tb_fb = math.degrees(math.atan2(dy_p, dx_p))
        return ArmIKSolution(False, tb_fb, 0.0, 0.0, 180.0, r_tip, abs(dz_p), "TOO_CLOSE")

    # Nhánh thuận (sigma_1 = +1)
    a_val = math.sqrt(r2 - ARM_DH_L5_MM * ARM_DH_L5_MM)
    tb = math.degrees(
        math.atan2(
            a_val * dy_p + ARM_DH_L5_MM * dx_p,
            a_val * dx_p - ARM_DH_L5_MM * dy_p,
        )
    )
    # Hỗ trợ dải quay liên tục CCW [-92°, +200°] (tránh vùng công tắc -90°)
    if tb < ARM_THETA_BASE_LIM[0] and (tb + 360.0) <= ARM_THETA_BASE_LIM[1]:
        tb += 360.0

    b_val = dz_p
    d_w = math.hypot(a_val, b_val)
    if d_w > ARM_RW_MAX_MM or d_w < ARM_DW_MIN_MM:
        return ArmIKSolution(False, tb, 0.0, 0.0, 180.0, r_tip, d_w, "OUT_OF_SPHERE")

    c3 = (a_val * a_val + b_val * b_val - ARM_L1_MM**2 - ARM_L2_MM**2) / (2.0 * ARM_L1_MM * ARM_L2_MM)
    if abs(c3) > 1.0 + 1e-9:
        return ArmIKSolution(False, tb, 0.0, 0.0, 180.0, r_tip, d_w, "OUT_OF_SPHERE")
    c3 = max(-1.0, min(1.0, c3))

    candidates: list[tuple[bool, float, float, float]] = []
    # Ưu tiên nhánh khuỷu trên (sigma_3 = -1 -> theta_3 < 0)
    for sigma3 in (-1.0, +1.0):
        s3 = sigma3 * math.sqrt(max(0.0, 1.0 - c3 * c3))
        t3 = math.atan2(s3, c3)
        k1 = ARM_L1_MM + ARM_L2_MM * c3
        k2 = ARM_L2_MM * s3
        t2 = math.atan2(k1 * b_val - k2 * a_val, k1 * a_val + k2 * b_val)

        ts = math.degrees(t2)
        tf = ((math.degrees(t2 + t3) + 180.0) % 360.0) - 180.0
        el_inter = 180.0 - abs(math.degrees(t3))
        ok_lim = (
            ARM_THETA_BASE_LIM[0] <= tb <= ARM_THETA_BASE_LIM[1]
            and ARM_THETA_SH_LIM[0] <= ts <= ARM_THETA_SH_LIM[1]
            and ARM_THETA_FA_LIM[0] <= tf <= ARM_THETA_FA_LIM[1]
            and ARM_ELBOW_INTERIOR_LIM[0] <= el_inter <= ARM_ELBOW_INTERIOR_LIM[1]
        )
        candidates.append((ok_lim, ts, tf, el_inter))

    ok_lim, ts, tf, el_inter = next((c for c in candidates if c[0]), candidates[0])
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
    """Kiểm tra điểm mục tiêu có nằm trong vùng làm việc 3D + nhấc Z +25mm của MK2 v2."""
    pt = np.asarray(p_robot_mm, dtype=np.float64).ravel()[:3]
    px, py, pz = float(pt[0]), float(pt[1]), float(pt[2])
    ox, oy, _ = arm_origin_robot_mm
    r_xy = float(math.hypot(px - ox, py - oy))

    if not ((px - ox) > 50.0 and ARM_Z_MIN_ROBOT_MM <= pz <= ARM_Z_MAX_ROBOT_MM):
        return False, r_xy
    if not solve_arm_ik_mk2(pt, arm_origin_robot_mm=arm_origin_robot_mm).reachable:
        return False, r_xy
    if check_z_lift:
        pt_lift = np.array([px, py, pz + ARM_LIFT_Z_MM], dtype=np.float64)
        if not solve_arm_ik_mk2(pt_lift, arm_origin_robot_mm=arm_origin_robot_mm).reachable:
            return False, r_xy
    return True, r_xy


def check_clamshell_detach_workspace(
    p_robot_mm: tuple[float, float, float] | np.ndarray,
    delta_r_mm: float = FRUIT_DETACH_DELTA_R_MM,
    delta_z_mm: float = FRUIT_DETACH_DELTA_Z_MM,
    arm_origin_robot_mm: tuple[float, float, float] = ARM_ORIGIN_ROBOT_MM,
) -> tuple[bool, float, tuple[float, float]]:
    """Kiểm tra điểm kẹp và điểm cuối quỹ đạo kéo xiên xuống-lùi tách khớp nam châm.

    Trả về `(reachable, r_tip_xy_mm, (used_delta_r_mm, used_delta_z_mm))`.
    Nếu trái nằm thấp (`pz < FRUIT_DETACH_LOW_Z_THRESH_MM`), tự rút giảm hạ `Z`
    sang `(-40, -25 mm)` để không chạm sàn/tán dưới.
    """
    pt = np.asarray(p_robot_mm, dtype=np.float64).ravel()[:3]
    px, py, pz = float(pt[0]), float(pt[1]), float(pt[2])
    ox, oy, _ = arm_origin_robot_mm
    dx, dy = px - ox, py - oy
    r_xy = float(math.hypot(dx, dy))

    if pz < FRUIT_DETACH_LOW_Z_THRESH_MM and delta_z_mm < FRUIT_DETACH_LOW_DELTA_Z_MM:
        use_dr = float(FRUIT_DETACH_LOW_DELTA_R_MM)
        use_dz = float(FRUIT_DETACH_LOW_DELTA_Z_MM)
    else:
        use_dr = float(delta_r_mm)
        use_dz = float(delta_z_mm)

    if not (dx > 50.0 and ARM_Z_MIN_ROBOT_MM <= pz <= ARM_Z_MAX_ROBOT_MM):
        return False, r_xy, (use_dr, use_dz)
    ik_pick = solve_arm_ik_mk2(pt, arm_origin_robot_mm=arm_origin_robot_mm)
    if not ik_pick.reachable:
        return False, r_xy, (use_dr, use_dz)

    # Kéo xiên giữ nguyên góc Base (khớp 0x44 CMD_ARM_LINEAR kể cả khi có lệch ngang l5 = 100 mm)
    tb_rad = math.radians(ik_pick.theta_base_deg)
    p_end = np.array(
        [px + math.cos(tb_rad) * use_dr, py + math.sin(tb_rad) * use_dr, pz + use_dz],
        dtype=np.float64,
    )
    if (p_end[0] - ox) <= 50.0 or p_end[2] < ARM_Z_MIN_ROBOT_MM:
        return False, r_xy, (use_dr, use_dz)
    ok_end = solve_arm_ik_mk2(p_end, arm_origin_robot_mm=arm_origin_robot_mm).reachable
    return bool(ok_end), r_xy, (use_dr, use_dz)
