"""Module nhận diện trái Ø80 mm bằng không gian màu CIE Lab & đánh giá chất lượng ảnh.

Thiết kế tối ưu CPU cho Raspberry Pi 4B (hỗ trợ downscale preview 0.5x, CLAHE kênh L*,
tách nền lá thông xanh, lọc hình thái học + độ tròn/đặc, ước lượng chiều sâu Pinhole theo kích thước trái Ø80 mm)
và không ghi file khi chạy để bảo vệ thẻ MicroSD.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Sequence

import cv2
import numpy as np

from vision_config import (
    ARM_LIFT_Z_MM,
    ARM_ORIGIN_ROBOT_MM,
    CAD_V2_PORTRAIT_ROTATION,
    CAM_PORTRAIT_ROTATION,
    DARK_MAX_RATIO,
    DEFAULT_CALIB_PATH,
    DEFAULT_FRUIT_LAB_CONFIG_PATH,
    FRUIT_CLASS_SPECS,
    FRUIT_DIAMETER_MM,
    FRUIT_MAX_ASPECT_RATIO,
    FRUIT_MAX_RADIUS_PX,
    FRUIT_MIN_AREA_PX,
    FRUIT_MIN_CIRCULARITY,
    FRUIT_MIN_RADIUS_PX,
    FRUIT_MIN_SOLIDITY,
    FRUIT_SAMPLE_CLASSES,
    GLARE_MAX_RATIO,
    LUMA_MAX_MEAN,
    LUMA_MIN_MEAN,
    MAX_MARKER_Z_MM,
    MIN_MARKER_Z_MM,
    SHARPNESS_MIN_VAR,
    CameraCalibration,
    build_cam_to_robot_matrix,
    cam_point_to_robot_and_arm,
    check_arm_workspace,
    load_calibration,
    load_fruit_lab_config,
    pixel_depth_to_cam_mm,
    rotate_frame,
    solve_arm_ik_mk2,
)


@dataclass(frozen=True)
class FrameQuality:
    """Chỉ số đánh giá độ nét & ánh sáng khung hình thời gian thực."""

    laplacian_var: float
    mean_luma: float
    overexposed_ratio: float
    underexposed_ratio: float
    status: str  # "OK" | "BLUR" | "DARK" | "GLARE"
    is_usable: bool


def analyze_frame_quality(frame: Optional[np.ndarray]) -> FrameQuality:
    """Đánh giá nhanh độ nét (Laplacian) và ánh sáng trên ảnh thu nhỏ ~320px (< 1.5 ms)."""
    if frame is None or frame.size == 0:
        return FrameQuality(
            laplacian_var=0.0,
            mean_luma=0.0,
            overexposed_ratio=0.0,
            underexposed_ratio=1.0,
            status="DARK",
            is_usable=False,
        )

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    h, w = gray.shape[:2]
    if w > 320:
        new_h = max(1, int(round(h * (320.0 / float(w)))))
        gray = cv2.resize(gray, (320, new_h), interpolation=cv2.INTER_AREA)

    mean_luma = float(np.mean(gray))
    over_ratio = float(np.mean(gray >= 245))
    under_ratio = float(np.mean(gray <= 25))
    lap_var = float(cv2.Laplacian(gray, cv2.CV_64F).var())

    # Kiểm tra DARK / GLARE trước BLUR vì ảnh tối đen hoặc cháy trắng hoàn toàn cũng có lap_var ~ 0
    if mean_luma < LUMA_MIN_MEAN or under_ratio > DARK_MAX_RATIO:
        status = "DARK"
    elif mean_luma > LUMA_MAX_MEAN or over_ratio > GLARE_MAX_RATIO:
        status = "GLARE"
    elif lap_var < SHARPNESS_MIN_VAR:
        status = "BLUR"
    else:
        status = "OK"

    return FrameQuality(
        laplacian_var=lap_var,
        mean_luma=mean_luma,
        overexposed_ratio=over_ratio,
        underexposed_ratio=under_ratio,
        status=status,
        is_usable=(status == "OK"),
    )


@dataclass(frozen=True)
class FruitDetection:
    """Kết quả nhận diện & định vị 3D sơ bộ một trái đỏ/vàng Ø80 mm."""

    fruit_color: str  # "red" | "yellow"
    center_px: tuple[float, float]
    radius_px: float
    bbox_xywh: tuple[int, int, int, int]
    area_px: float
    circularity: float
    solidity: float
    confidence: float
    est_z_apparent_mm: float
    fruit_cam_mm: np.ndarray
    fruit_robot_mm: np.ndarray
    fruit_arm_mm: np.ndarray
    in_workspace: bool
    lift_reachable: bool
    ik_angles_deg: Optional[tuple[float, float, float]]
    depth_source: str  # "apparent_size" | "tag_depth"


class FruitDetector:
    """Bộ phân đoạn trái đỏ/vàng bằng không gian màu CIE Lab + kiểm tra hình học & IK."""

    def __init__(
        self,
        calibration: Optional[CameraCalibration] = None,
        portrait_rotation: str = CAM_PORTRAIT_ROTATION,
        t_cam_to_robot: Optional[np.ndarray] = None,
        calib_path: Path = DEFAULT_CALIB_PATH,
        lab_thresholds: Optional[dict[str, dict[str, list[int]]]] = None,
        enable_clahe: bool = True,
        preview_scale: float = 1.0,
        *,
        arm_origin_robot_mm: tuple[float, float, float] = ARM_ORIGIN_ROBOT_MM,
        fruit_diameter_mm: float = FRUIT_DIAMETER_MM,
        min_z_mm: float = MIN_MARKER_Z_MM,
        max_z_mm: float = MAX_MARKER_Z_MM,
        lab_config_path: Path = DEFAULT_FRUIT_LAB_CONFIG_PATH,
    ) -> None:
        self.calibration = calibration
        self._calib_cache: dict[tuple[int, int], CameraCalibration] = {}
        self.calib_path = Path(calib_path)
        self.portrait_rotation = portrait_rotation
        self.t_cam_to_robot = (
            t_cam_to_robot if t_cam_to_robot is not None else build_cam_to_robot_matrix()
        )
        self.arm_origin_robot_mm = arm_origin_robot_mm
        self.lab_thresholds = (
            {k: {c: list(v) for c, v in ch.items()} for k, ch in lab_thresholds.items()}
            if lab_thresholds is not None
            else load_fruit_lab_config(lab_config_path)
        )
        self.enable_clahe = bool(enable_clahe)
        self.preview_scale = max(0.1, min(1.0, float(preview_scale)))
        self.fruit_diameter_mm = float(fruit_diameter_mm)
        self.min_z_mm = float(min_z_mm)
        self.max_z_mm = float(max_z_mm)
        self._clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        self._kernel_small = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        self._kernel_full = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

    def update_extrinsics(
        self,
        t_cam_to_robot: np.ndarray,
        portrait_rotation: Optional[str] = None,
    ) -> None:
        """Cập nhật nóng ma trận ngoại tham số Camera -> Robot Base và góc xoay Portrait."""
        self.t_cam_to_robot = np.asarray(t_cam_to_robot, dtype=np.float64).reshape(4, 4).copy()
        if portrait_rotation is not None:
            self.portrait_rotation = str(portrait_rotation)
        self._calib_cache.clear()

    def _get_calib_for_shape(self, width: int, height: int) -> CameraCalibration:
        if self.calibration is not None:
            if self.calibration.width == width and self.calibration.height == height:
                return self.calibration
            rot_flag = (
                self.portrait_rotation
                if self.portrait_rotation in ("90_cw", "90_ccw")
                else CAD_V2_PORTRAIT_ROTATION
            )
            base = self.calibration
            if (base.width >= base.height) != (width >= height):
                base = base.rotate(rot_flag)
            return base.scale_to(width, height)

        key = (width, height)
        if key not in self._calib_cache:
            self._calib_cache[key] = load_calibration(
                width,
                height,
                calib_path=self.calib_path,
                rotation=self.portrait_rotation,
            )
        return self._calib_cache[key]

    def _build_detection(
        self,
        fruit_color: str,
        center_px: tuple[float, float],
        radius_px: float,
        bbox_xywh: tuple[int, int, int, int],
        area_px: float,
        circularity: float,
        solidity: float,
        confidence: float,
        calib: CameraCalibration,
        fruit_diameter_mm: Optional[float] = None,
    ) -> Optional[FruitDetection]:
        fx = float(calib.camera_matrix[0, 0])
        if fruit_diameter_mm is not None:
            diam_mm = float(fruit_diameter_mm)
        elif fruit_color in FRUIT_CLASS_SPECS:
            spec = FRUIT_CLASS_SPECS[fruit_color]
            diam_mm = 0.5 * (float(spec["width_mm"]) + float(spec["height_mm"]))
        else:
            diam_mm = self.fruit_diameter_mm
        est_z_apparent = fx * diam_mm / max(1e-6, 2.0 * float(radius_px))
        if est_z_apparent < self.min_z_mm or est_z_apparent > self.max_z_mm:
            return None
        z_cam = est_z_apparent
        depth_source = "apparent_size"

        fruit_cam = pixel_depth_to_cam_mm(center_px[0], center_px[1], z_cam, calib)
        fruit_robot, fruit_arm = cam_point_to_robot_and_arm(
            fruit_cam,
            t_cam_to_robot=self.t_cam_to_robot,
            arm_origin_robot_mm=self.arm_origin_robot_mm,
        )
        ik_pick = solve_arm_ik_mk2(fruit_robot, arm_origin_robot_mm=self.arm_origin_robot_mm)
        ik_lift = solve_arm_ik_mk2(
            fruit_robot + np.array([0.0, 0.0, ARM_LIFT_Z_MM], dtype=np.float64),
            arm_origin_robot_mm=self.arm_origin_robot_mm,
        )
        in_ws, _ = check_arm_workspace(
            fruit_robot, arm_origin_robot_mm=self.arm_origin_robot_mm, check_z_lift=True
        )
        ik_angles = (
            (ik_pick.theta_base_deg, ik_pick.theta_shoulder_deg, ik_pick.theta_forearm_deg)
            if ik_pick.reachable
            else None
        )

        return FruitDetection(
            fruit_color=fruit_color,
            center_px=center_px,
            radius_px=float(radius_px),
            bbox_xywh=bbox_xywh,
            area_px=float(area_px),
            circularity=float(circularity),
            solidity=float(solidity),
            confidence=float(confidence),
            est_z_apparent_mm=float(est_z_apparent),
            fruit_cam_mm=fruit_cam,
            fruit_robot_mm=fruit_robot,
            fruit_arm_mm=fruit_arm,
            in_workspace=bool(in_ws),
            lift_reachable=bool(ik_lift.reachable),
            ik_angles_deg=ik_angles,
            depth_source=depth_source,
        )

    def detect(
        self,
        frame: np.ndarray,
        apply_portrait_rotation: bool = True,
        depth_scale: Optional[float] = None,
    ) -> list[FruitDetection]:
        """Phân đoạn trái đỏ/vàng CIE Lab và quy đổi ngược tọa độ về khung pixel gốc."""
        if frame is None or frame.size == 0 or frame.ndim != 3:
            return []

        work = rotate_frame(frame, self.portrait_rotation) if apply_portrait_rotation else frame
        orig_h, orig_w = work.shape[:2]
        calib = self._get_calib_for_shape(orig_w, orig_h)

        scale = self.preview_scale if depth_scale is None else max(0.1, min(1.0, float(depth_scale)))
        if scale < 0.999:
            scaled_w = max(16, int(round(orig_w * scale)))
            scaled_h = max(16, int(round(orig_h * scale)))
            proc = cv2.resize(work, (scaled_w, scaled_h), interpolation=cv2.INTER_AREA)
            scale_x = float(orig_w) / float(scaled_w)
            scale_y = float(orig_h) / float(scaled_h)
            kernel = self._kernel_small
        else:
            proc = work
            scale_x = 1.0
            scale_y = 1.0
            kernel = self._kernel_full

        radius_scale = 0.5 * (scale_x + scale_y)
        area_scale = scale_x * scale_y

        lab = cv2.cvtColor(proc, cv2.COLOR_BGR2Lab)
        if self.enable_clahe:
            l_ch, a_ch, b_ch = cv2.split(lab)
            l_ch = self._clahe.apply(l_ch)
            lab = cv2.merge((l_ch, a_ch, b_ch))

        raw_candidates: list[dict] = []
        for color_name in ("red", "yellow"):
            bounds = self.lab_thresholds.get(color_name)
            if not bounds:
                continue
            lower = np.array([bounds["L"][0], bounds["a"][0], bounds["b"][0]], dtype=np.uint8)
            upper = np.array([bounds["L"][1], bounds["a"][1], bounds["b"][1]], dtype=np.uint8)
            mask = cv2.inRange(lab, lower, upper)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                area_s = float(cv2.contourArea(cnt))
                area_orig = area_s * area_scale
                if area_orig < FRUIT_MIN_AREA_PX:
                    continue

                perim_s = float(cv2.arcLength(cnt, True))
                if perim_s <= 1e-6:
                    continue
                circularity = (4.0 * math.pi * area_s) / (perim_s * perim_s)
                if circularity < FRUIT_MIN_CIRCULARITY:
                    continue

                hull = cv2.convexHull(cnt)
                hull_area = float(cv2.contourArea(hull))
                if hull_area <= 1e-6:
                    continue
                solidity = area_s / hull_area
                if solidity < FRUIT_MIN_SOLIDITY:
                    continue

                bx_s, by_s, bw_s, bh_s = cv2.boundingRect(cnt)
                if bw_s <= 0 or bh_s <= 0:
                    continue
                aspect_ratio = max(bw_s, bh_s) / float(min(bw_s, bh_s))
                if aspect_ratio > FRUIT_MAX_ASPECT_RATIO:
                    continue

                (cx_s, cy_s), r_s = cv2.minEnclosingCircle(cnt)
                r_orig = float(r_s) * radius_scale
                if not (FRUIT_MIN_RADIUS_PX <= r_orig <= FRUIT_MAX_RADIUS_PX):
                    continue

                cx_orig = float(cx_s) * scale_x
                cy_orig = float(cy_s) * scale_y
                fill_ratio = min(1.0, area_s / max(1e-6, math.pi * float(r_s) * float(r_s)))
                conf = min(
                    1.0,
                    max(
                        0.0,
                        0.40 * min(1.0, circularity)
                        + 0.35 * min(1.0, solidity)
                        + 0.25 * fill_ratio,
                    ),
                )
                bbox_orig = (
                    int(round(bx_s * scale_x)),
                    int(round(by_s * scale_y)),
                    max(1, int(round(bw_s * scale_x))),
                    max(1, int(round(bh_s * scale_y))),
                )
                raw_candidates.append(
                    {
                        "fruit_color": color_name,
                        "center_px": (cx_orig, cy_orig),
                        "radius_px": r_orig,
                        "bbox_xywh": bbox_orig,
                        "area_px": area_orig,
                        "circularity": circularity,
                        "solidity": solidity,
                        "confidence": conf,
                    }
                )

        # Loại trùng lắp giữa 2 lớp nếu tâm gần nhau hơn 0.6 * min(r1, r2) (giữ confidence cao hơn)
        raw_candidates.sort(key=lambda item: item["confidence"], reverse=True)
        kept: list[dict] = []
        for cand in raw_candidates:
            cx1, cy1 = cand["center_px"]
            r1 = cand["radius_px"]
            overlaps = False
            for prev in kept:
                cx2, cy2 = prev["center_px"]
                r2 = prev["radius_px"]
                if math.hypot(cx1 - cx2, cy1 - cy2) < 0.6 * min(r1, r2):
                    overlaps = True
                    break
            if not overlaps:
                kept.append(cand)

        detections: list[FruitDetection] = []
        for c in kept:
            det = self._build_detection(
                fruit_color=c["fruit_color"],
                center_px=c["center_px"],
                radius_px=c["radius_px"],
                bbox_xywh=c["bbox_xywh"],
                area_px=c["area_px"],
                circularity=c["circularity"],
                solidity=c["solidity"],
                confidence=c["confidence"],
                calib=calib,
            )
            if det is not None:
                detections.append(det)
        detections.sort(key=lambda d: (not d.in_workspace, -d.confidence))
        return detections


def draw_fruits(frame: np.ndarray, detections: Sequence[FruitDetection]) -> np.ndarray:
    """Vẽ vòng tròn bao trái và nhãn ASCII thuần (`RED 0.85`, `YEL 0.82`) lên frame BGR."""
    if frame is None or frame.size == 0 or not detections:
        return frame

    h, w = frame.shape[:2]
    for det in detections:
        cx, cy = int(round(det.center_px[0])), int(round(det.center_px[1]))
        radius = max(4, int(round(det.radius_px)))
        is_red = det.fruit_color == "red"
        color_bgr = (0, 60, 255) if is_red else (0, 220, 255)
        short_name = "RED" if is_red else "YEL"

        cv2.circle(frame, (cx, cy), radius, color_bgr, 2, cv2.LINE_AA)
        cv2.circle(frame, (cx, cy), 3, color_bgr, -1, cv2.LINE_AA)

        label = f"{short_name} {det.confidence:.2f}"
        tx = max(6, min(max(6, w - 110), cx - radius))
        ty = max(18, cy - radius - 6)
        cv2.putText(frame, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(frame, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.48, color_bgr, 1, cv2.LINE_AA)

    return frame


def refine_fruit_centroid_opencv(
    frame: np.ndarray,
    bbox_xywh: tuple[int, int, int, int],
    fruit_class: str = "fruit",
) -> tuple[tuple[float, float], float, bool]:
    """Tinh chỉnh tâm 2D & bán kính trái trong bbox YOLO bằng OpenCV (khử lóa bóng & lá xanh).

    Trả về `((u_px, v_px), radius_px, refined_flag)`. Nếu mask quá nhỏ sẽ fallback về tâm bbox.
    """
    bx, by, bw, bh = [int(v) for v in bbox_xywh]
    fallback_cx = bx + bw * 0.5
    fallback_cy = by + bh * 0.5
    fallback_r = 0.25 * (bw + bh)
    if frame is None or frame.size == 0 or frame.ndim != 3 or bw < 6 or bh < 6:
        return (fallback_cx, fallback_cy), float(fallback_r), False

    h, w = frame.shape[:2]
    x0, y0 = max(0, bx), max(0, by)
    x1, y1 = min(w, bx + bw), min(h, by + bh)
    if (x1 - x0) < 6 or (y1 - y0) < 6:
        return (fallback_cx, fallback_cy), float(fallback_r), False

    roi = frame[y0:y1, x0:x1]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    h_ch, s_ch, v_ch = cv2.split(hsv)

    # Loại bỏ nền xanh lá thông (H 35..95), dây treo xanh dương, nắp nam châm xám/trắng và vùng chói/tối
    green_mask = (h_ch >= 35) & (h_ch <= 95) & (s_ch > 45)
    blue_wire_mask = (h_ch >= 96) & (h_ch <= 135) & (s_ch > 70) & (v_ch > 45)
    neutral_cap_mask = (s_ch < 38) & (v_ch > 150)
    glare_mask = (v_ch > 240) & (s_ch < 45)
    dark_mask = v_ch < 30
    fg = (~(green_mask | blue_wire_mask | neutral_cap_mask | glare_mask | dark_mask)).astype(np.uint8) * 255

    # Lọc nhẹ giữ vùng màu nóng đặc trưng cho trái mẫu (bí ngô/hồng/xoài/ớt chuông) nếu có đủ pixel màu
    cls_lower = str(fruit_class).lower()
    if cls_lower in ("fruit", "pumpkin", "persimmon", "mango", "bell_pepper", "red", "yellow"):
        warm = (((h_ch <= 38) | (h_ch >= 165)) & (s_ch >= 60) & (v_ch >= 40)).astype(np.uint8) * 255
        warm_fg = cv2.bitwise_and(fg, warm)
        if int(cv2.countNonZero(warm_fg)) >= int(0.12 * roi.shape[0] * roi.shape[1]):
            fg = warm_fg

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, kernel)
    fg = cv2.morphologyEx(fg, cv2.MORPH_CLOSE, kernel)

    contours, _ = cv2.findContours(fg, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return (fallback_cx, fallback_cy), float(fallback_r), False

    largest = max(contours, key=cv2.contourArea)
    area = float(cv2.contourArea(largest))
    if area < 0.15 * float((x1 - x0) * (y1 - y0)):
        return (fallback_cx, fallback_cy), float(fallback_r), False

    moments = cv2.moments(largest)
    if moments["m00"] <= 1e-6:
        return (fallback_cx, fallback_cy), float(fallback_r), False

    cx = float(x0) + float(moments["m10"] / moments["m00"])
    cy = float(y0) + float(moments["m01"] / moments["m00"])
    eq_radius = math.sqrt(area / math.pi)
    # Kẹp tâm tinh chỉnh không lệch quá xa khỏi bbox gốc
    cx = max(float(x0), min(float(x1), cx))
    cy = max(float(y0), min(float(y1), cy))
    return (cx, cy), float(max(3.0, eq_radius)), True


def _run_nms_detections(
    boxes_xywh: list[list[int]],
    scores: list[float],
    class_ids: list[int],
    conf_threshold: float,
    nms_threshold: float,
) -> list[int]:
    if not boxes_xywh:
        return []
    indices = cv2.dnn.NMSBoxes(boxes_xywh, scores, float(conf_threshold), float(nms_threshold))
    if indices is None or len(indices) == 0:
        return []
    return [int(v) for v in np.asarray(indices).ravel()]


def letterbox_square(
    image: np.ndarray,
    new_shape: tuple[int, int] = (640, 640),
    color: tuple[int, int, int] = (114, 114, 114),
) -> tuple[np.ndarray, float, float, float]:
    """Ultralytics square letterbox giữ nguyên tỷ lệ khung hình; trả `(padded, gain, pad_x, pad_y)`."""
    h, w = image.shape[:2]
    dst_w, dst_h = int(new_shape[0]), int(new_shape[1])
    gain = min(float(dst_w) / float(w), float(dst_h) / float(h))
    new_w = max(1, int(round(w * gain)))
    new_h = max(1, int(round(h * gain)))
    pad_x = 0.5 * float(dst_w - new_w)
    pad_y = 0.5 * float(dst_h - new_h)

    if (w, h) != (new_w, new_h):
        resized = cv2.resize(image, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    else:
        resized = image

    top = int(round(pad_y - 0.1))
    bottom = int(round(pad_y + 0.1))
    left = int(round(pad_x - 0.1))
    right = int(round(pad_x + 0.1))
    padded = cv2.copyMakeBorder(resized, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color)
    if padded.shape[0] != dst_h or padded.shape[1] != dst_w:
        padded = cv2.resize(padded, (dst_w, dst_h), interpolation=cv2.INTER_LINEAR)
    return padded, gain, float(left), float(top)


class OnnxYoloFruitDetector:
    """Adapter YOLO hỗ trợ đa backend (`ncnn` -> `onnxruntime` -> `cv2.dnn`) + 2-Crop ROI.

    Mặc định dùng `onnxruntime` FP32 (`intra_op_num_threads=4`, `imgsz=640`, letterbox `114`)
    và class chuẩn `FRUIT_SAMPLE_CLASSES = ("fruit",)`.
    Chỉ nạp mạng khi truyền đường dẫn file `.onnx` / `.param` tồn tại hợp lệ trên đĩa;
    không tự tạo hoặc ghi file khi vận hành để bảo vệ thẻ MicroSD.
    """

    def __init__(
        self,
        model_path: Optional[str | Path] = None,
        *,
        calibration: Optional[CameraCalibration] = None,
        portrait_rotation: str = CAM_PORTRAIT_ROTATION,
        t_cam_to_robot: Optional[np.ndarray] = None,
        arm_origin_robot_mm: tuple[float, float, float] = ARM_ORIGIN_ROBOT_MM,
        calib_path: Path = DEFAULT_CALIB_PATH,
        input_size: tuple[int, int] = (640, 640),
        conf_threshold: float = 0.45,
        nms_threshold: float = 0.45,
        class_names: tuple[str, ...] = FRUIT_SAMPLE_CLASSES,
    ) -> None:
        self.model_path = Path(model_path) if model_path is not None else None
        self.input_size = (int(input_size[0]), int(input_size[1]))
        self.conf_threshold = float(conf_threshold)
        self.nms_threshold = float(nms_threshold)
        self.class_names = tuple(class_names)
        self.net = None
        self._ort_session = None
        self._ncnn_net = None
        self._ncnn_in_name: str = "in0"
        self._ncnn_out_name: str = "out0"
        self.backend_name: str = "none"
        self.is_loaded = False
        self._last_letterbox: tuple[float, float, float] = (1.0, 0.0, 0.0)

        # Nới max_z_mm lên 3000 mm cho lọc sơ bộ YOLO để không bao giờ loại nhầm trái nhỏ 30-40 mm.
        self._geom_helper = FruitDetector(
            calibration=calibration,
            portrait_rotation=portrait_rotation,
            t_cam_to_robot=t_cam_to_robot,
            calib_path=calib_path,
            arm_origin_robot_mm=arm_origin_robot_mm,
            min_z_mm=80.0,
            max_z_mm=3000.0,
        )

        if self.model_path is not None:
            self.load_model(self.model_path)

    def update_extrinsics(
        self,
        t_cam_to_robot: np.ndarray,
        portrait_rotation: Optional[str] = None,
    ) -> None:
        """Cập nhật nóng ngoại tham số Camera -> Robot Base và góc xoay Portrait."""
        self._geom_helper.update_extrinsics(t_cam_to_robot, portrait_rotation=portrait_rotation)

    def load_model(self, model_path: str | Path) -> bool:
        """Tự chọn backend nhanh nhất (`ncnn` -> `onnxruntime` -> `cv2.dnn`)."""
        path = Path(model_path)
        self.net = None
        self._ort_session = None
        self._ncnn_net = None
        self.backend_name = "none"
        self.is_loaded = False

        if not str(model_path).strip():
            return False

        suffix = path.suffix.lower()
        # 1. NCNN (.param + .bin) — ARM NEON FP16 tối ưu cho Cortex-A72 (threads=2 nhanh nhất khi chạy kèm 2 camera)
        if suffix == ".param" and path.is_file():
            bin_path = path.with_suffix(".bin")
            if bin_path.is_file():
                try:
                    import ncnn  # type: ignore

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
                    if net.load_param(str(path)) == 0 and net.load_model(str(bin_path)) == 0:
                        in_names = list(net.input_names()) if hasattr(net, "input_names") else []
                        out_names = list(net.output_names()) if hasattr(net, "output_names") else []
                        self._ncnn_in_name = "in0" if "in0" in in_names else (in_names[0] if in_names else "in0")
                        self._ncnn_out_name = "out0" if "out0" in out_names else (out_names[-1] if out_names else "out0")
                        self._ncnn_net = net
                        self.model_path = path
                        self.backend_name = "ncnn"
                        self.is_loaded = True
                        return True
                except Exception:
                    pass
            return False

        if suffix != ".onnx" or not path.is_file():
            return False

        # 2. ONNX Runtime (threads=2 + tắt busy-spin giảm tranh chấp CPU với 2 camera trên RPi 4B)
        try:
            import onnxruntime as ort  # type: ignore

            opts = ort.SessionOptions()
            opts.intra_op_num_threads = 2
            opts.inter_op_num_threads = 1
            opts.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
            opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
            opts.add_session_config_entry("session.intra_op.allow_spinning", "0")
            sess = ort.InferenceSession(
                str(path), sess_options=opts, providers=["CPUExecutionProvider"]
            )
            self._ort_session = sess
            self.model_path = path
            self.backend_name = "onnxruntime"
            self.is_loaded = True
            return True
        except Exception:
            pass

        # 3. OpenCV DNN fallback
        try:
            self.net = cv2.dnn.readNetFromONNX(str(path))
            self.model_path = path
            self.backend_name = "opencv_dnn"
            self.is_loaded = True
            return True
        except Exception:
            self.net = None
            self.is_loaded = False
            return False

    def _infer_raw(self, image: np.ndarray) -> Optional[np.ndarray]:
        in_w, in_h = self.input_size
        padded, gain, pad_x, pad_y = letterbox_square(image, (in_w, in_h))
        self._last_letterbox = (gain, pad_x, pad_y)
        if self.backend_name == "onnxruntime" and self._ort_session is not None:
            blob = cv2.dnn.blobFromImage(
                padded, scalefactor=1.0 / 255.0, size=(in_w, in_h), swapRB=True, crop=False
            )
            inp_name = self._ort_session.get_inputs()[0].name
            out = self._ort_session.run(None, {inp_name: blob})[0]
            return np.asarray(out)
        if self.backend_name == "ncnn" and self._ncnn_net is not None:
            import ncnn  # type: ignore

            padded_c = np.ascontiguousarray(padded)
            mat_in = ncnn.Mat.from_pixels(
                padded_c, ncnn.Mat.PixelType.PIXEL_BGR2RGB, in_w, in_h
            )
            mat_in.substract_mean_normalize([], [1.0 / 255.0, 1.0 / 255.0, 1.0 / 255.0])
            ex = self._ncnn_net.create_extractor()
            ex.input(self._ncnn_in_name, mat_in)
            ret, mat_out = ex.extract(self._ncnn_out_name)
            if ret != 0:
                return None
            return np.array(mat_out)
        if self.net is not None:
            blob = cv2.dnn.blobFromImage(
                padded, scalefactor=1.0 / 255.0, size=(in_w, in_h), swapRB=True, crop=False
            )
            self.net.setInput(blob)
            return np.asarray(self.net.forward())
        return None

    def _decode_preds_to_boxes(
        self,
        out: Optional[np.ndarray],
        orig_w: int,
        orig_h: int,
        offset_x: int = 0,
        offset_y: int = 0,
        letterbox: Optional[tuple[float, float, float]] = None,
    ) -> tuple[list[list[int]], list[float], list[int]]:
        if out is None:
            return [], [], []
        preds = np.squeeze(out)
        if preds.ndim != 2:
            return [], [], []
        if preds.shape[0] < preds.shape[1] and preds.shape[0] <= (4 + len(self.class_names) + 16):
            preds = preds.T
        if preds.shape[1] < 5:
            return [], [], []

        in_w, in_h = self.input_size
        if letterbox is None:
            gain, pad_x, pad_y = self._last_letterbox
        else:
            gain, pad_x, pad_y = letterbox
        if gain <= 1e-6:
            gain = min(float(in_w) / max(1.0, float(orig_w)), float(in_h) / max(1.0, float(orig_h)))
            pad_x = 0.5 * (float(in_w) - float(orig_w) * gain)
            pad_y = 0.5 * (float(in_h) - float(orig_h) * gain)

        boxes: list[list[int]] = []
        scores: list[float] = []
        class_ids: list[int] = []

        for row in preds:
            cls_scores = row[4:]
            cls_id = int(np.argmax(cls_scores))
            conf = float(cls_scores[cls_id])
            if conf < self.conf_threshold or cls_id >= len(self.class_names):
                continue
            cx = (float(row[0]) - pad_x) / gain + float(offset_x)
            cy = (float(row[1]) - pad_y) / gain + float(offset_y)
            bw = float(row[2]) / gain
            bh = float(row[3]) / gain
            x = int(round(cx - bw / 2.0))
            y = int(round(cy - bh / 2.0))
            boxes.append([x, y, max(1, int(round(bw))), max(1, int(round(bh)))])
            scores.append(conf)
            class_ids.append(cls_id)
        return boxes, scores, class_ids

    def _boxes_to_detections(
        self,
        boxes: list[list[int]],
        scores: list[float],
        class_ids: list[int],
        calib: CameraCalibration,
    ) -> list[FruitDetection]:
        kept = _run_nms_detections(boxes, scores, class_ids, self.conf_threshold, self.nms_threshold)
        results: list[FruitDetection] = []
        for idx in kept:
            bx, by, bw, bh = boxes[idx]
            radius = 0.25 * (bw + bh)
            cx = bx + bw / 2.0
            cy = by + bh / 2.0
            color_name = self.class_names[class_ids[idx]]
            area = float(math.pi * radius * radius)
            det = self._geom_helper._build_detection(
                fruit_color=color_name,
                center_px=(cx, cy),
                radius_px=radius,
                bbox_xywh=(bx, by, bw, bh),
                area_px=area,
                circularity=1.0,
                solidity=1.0,
                confidence=scores[idx],
                calib=calib,
            )
            if det is not None:
                results.append(det)
        return results

    def detect_2crop_roi(
        self,
        frame: np.ndarray,
        apply_portrait_rotation: bool = True,
        overlap_ratio: float = 0.18,
    ) -> list[FruitDetection]:
        """Chia khung ảnh độ phân giải cao thành 2 crop chồng lấn (trên/dưới hoặc trái/phải) + NMS.

        Giúp giữ nguyên độ chi tiết pixel của trái nhỏ 30–40 mm khi suy luận YOLO 640×640.
        """
        if not self.is_loaded or frame is None or frame.size == 0:
            return []

        work = (
            rotate_frame(frame, self._geom_helper.portrait_rotation)
            if apply_portrait_rotation
            else frame
        )
        orig_h, orig_w = work.shape[:2]
        calib = self._geom_helper._get_calib_for_shape(orig_w, orig_h)
        ov = max(0.05, min(0.40, float(overlap_ratio)))

        if orig_h >= orig_w:
            crop_h = int(round(orig_h * (0.5 + ov * 0.5)))
            crops = [
                (0, 0, orig_w, crop_h),
                (0, max(0, orig_h - crop_h), orig_w, orig_h),
            ]
        else:
            crop_w = int(round(orig_w * (0.5 + ov * 0.5)))
            crops = [
                (0, 0, crop_w, orig_h),
                (max(0, orig_w - crop_w), 0, orig_w, orig_h),
            ]

        all_boxes: list[list[int]] = []
        all_scores: list[float] = []
        all_cls: list[int] = []
        for x0, y0, x1, y1 in crops:
            sub = work[y0:y1, x0:x1]
            if sub.size == 0:
                continue
            out = self._infer_raw(sub)
            b, s, c = self._decode_preds_to_boxes(out, sub.shape[1], sub.shape[0], offset_x=x0, offset_y=y0)
            all_boxes.extend(b)
            all_scores.extend(s)
            all_cls.extend(c)

        return self._boxes_to_detections(all_boxes, all_scores, all_cls, calib)

    def detect(
        self,
        frame: np.ndarray,
        apply_portrait_rotation: bool = True,
    ) -> list[FruitDetection]:
        """Chạy suy luận YOLO nếu đã nạp model, ngược lại trả danh sách rỗng."""
        if not self.is_loaded or frame is None or frame.size == 0:
            return []

        work = (
            rotate_frame(frame, self._geom_helper.portrait_rotation)
            if apply_portrait_rotation
            else frame
        )
        orig_h, orig_w = work.shape[:2]
        calib = self._geom_helper._get_calib_for_shape(orig_w, orig_h)
        out = self._infer_raw(work)
        boxes, scores, class_ids = self._decode_preds_to_boxes(out, orig_w, orig_h)
        return self._boxes_to_detections(boxes, scores, class_ids, calib)


def track_fruits_opencv_roi(
    frame: np.ndarray,
    prev_items: Sequence[tuple[str, tuple[int, int, int, int], float]],
    roi_scale: float = 1.6,
) -> list[tuple[str, tuple[float, float], tuple[int, int, int, int], float, float]]:
    """Smart Burst frame 2+: bám nhanh tâm trái bằng OpenCV ROI (< 15 ms, không chạy lại YOLO).

    Nhận danh sách `(fruit_class, bbox_xywh, confidence)` từ frame 1; trả danh sách
    `(fruit_class, center_px, bbox_xywh, radius_px, confidence)`.
    """
    if frame is None or frame.size == 0 or not prev_items:
        return []
    h, w = frame.shape[:2]
    results: list[tuple[str, tuple[float, float], tuple[int, int, int, int], float, float]] = []
    for fclass, bbox, conf in prev_items:
        bx, by, bw, bh = [int(v) for v in bbox]
        cx0 = bx + bw * 0.5
        cy0 = by + bh * 0.5
        half_w = max(16.0, bw * float(roi_scale) * 0.5)
        half_h = max(16.0, bh * float(roi_scale) * 0.5)
        x0 = max(0, int(round(cx0 - half_w)))
        y0 = max(0, int(round(cy0 - half_h)))
        x1 = min(w, int(round(cx0 + half_w)))
        y1 = min(h, int(round(cy0 + half_h)))
        if (x1 - x0) < 8 or (y1 - y0) < 8:
            continue
        (cx, cy), rad_refined, ok = refine_fruit_centroid_opencv(
            frame, (x0, y0, x1 - x0, y1 - y0), fruit_class=fclass
        )
        if not ok:
            cx, cy = cx0, cy0
            radius = max(4.0, 0.25 * (bw + bh))
        else:
            radius = max(4.0, float(rad_refined))
        new_bx = max(0, min(w - 1, int(round(cx - bw * 0.5))))
        new_by = max(0, min(h - 1, int(round(cy - bh * 0.5))))
        results.append((fclass, (cx, cy), (new_bx, new_by, bw, bh), radius, float(conf)))
    return results
