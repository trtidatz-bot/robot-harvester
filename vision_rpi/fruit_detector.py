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
    FRUIT_DIAMETER_MM,
    FRUIT_MAX_ASPECT_RATIO,
    FRUIT_MAX_RADIUS_PX,
    FRUIT_MIN_AREA_PX,
    FRUIT_MIN_CIRCULARITY,
    FRUIT_MIN_RADIUS_PX,
    FRUIT_MIN_SOLIDITY,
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
    ) -> Optional[FruitDetection]:
        fx = float(calib.camera_matrix[0, 0])
        est_z_apparent = fx * self.fruit_diameter_mm / max(1e-6, 2.0 * float(radius_px))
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


class OnnxYoloFruitDetector:
    """Adapter dự phòng cho mô hình YOLOv8n ONNX (`cv2.dnn.readNetFromONNX`).

    Chỉ nạp mạng khi truyền đường dẫn file `.onnx` tồn tại hợp lệ trên đĩa; không tự tạo
    hoặc ghi file khi vận hành để bảo vệ thẻ MicroSD.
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
        class_names: tuple[str, ...] = ("red", "yellow"),
    ) -> None:
        self.model_path = Path(model_path) if model_path is not None else None
        self.input_size = (int(input_size[0]), int(input_size[1]))
        self.conf_threshold = float(conf_threshold)
        self.nms_threshold = float(nms_threshold)
        self.class_names = tuple(class_names)
        self.net = None
        self.is_loaded = False

        # Tái sử dụng logic quy đổi 3D & IK từ FruitDetector
        self._geom_helper = FruitDetector(
            calibration=calibration,
            portrait_rotation=portrait_rotation,
            t_cam_to_robot=t_cam_to_robot,
            calib_path=calib_path,
            arm_origin_robot_mm=arm_origin_robot_mm,
        )

        if self.model_path is not None:
            self.load_model(self.model_path)

    def load_model(self, model_path: str | Path) -> bool:
        """Kiểm tra an toàn và nạp file `.onnx` vào OpenCV DNN."""
        path = Path(model_path)
        if path.suffix.lower() != ".onnx" or not path.is_file():
            self.net = None
            self.is_loaded = False
            return False
        try:
            self.net = cv2.dnn.readNetFromONNX(str(path))
            self.model_path = path
            self.is_loaded = True
            return True
        except Exception:
            self.net = None
            self.is_loaded = False
            return False

    def detect(
        self,
        frame: np.ndarray,
        apply_portrait_rotation: bool = True,
    ) -> list[FruitDetection]:
        """Chạy suy luận YOLOv8n ONNX nếu đã nạp model, ngược lại trả danh sách rỗng."""
        if not self.is_loaded or self.net is None or frame is None or frame.size == 0:
            return []

        work = (
            rotate_frame(frame, self._geom_helper.portrait_rotation)
            if apply_portrait_rotation
            else frame
        )
        orig_h, orig_w = work.shape[:2]
        calib = self._geom_helper._get_calib_for_shape(orig_w, orig_h)
        in_w, in_h = self.input_size

        blob = cv2.dnn.blobFromImage(
            work, scalefactor=1.0 / 255.0, size=(in_w, in_h), swapRB=True, crop=False
        )
        self.net.setInput(blob)
        out = self.net.forward()
        preds = np.squeeze(out)
        if preds.ndim != 2:
            return []
        if preds.shape[0] < preds.shape[1] and preds.shape[0] <= (4 + len(self.class_names) + 16):
            preds = preds.T

        if preds.shape[1] < 5:
            return []

        sx = float(orig_w) / float(in_w)
        sy = float(orig_h) / float(in_h)
        boxes: list[list[int]] = []
        scores: list[float] = []
        class_ids: list[int] = []

        for row in preds:
            cls_scores = row[4:]
            cls_id = int(np.argmax(cls_scores))
            conf = float(cls_scores[cls_id])
            if conf < self.conf_threshold or cls_id >= len(self.class_names):
                continue
            cx, cy, bw, bh = float(row[0]) * sx, float(row[1]) * sy, float(row[2]) * sx, float(row[3]) * sy
            x = int(round(cx - bw / 2.0))
            y = int(round(cy - bh / 2.0))
            boxes.append([x, y, max(1, int(round(bw))), max(1, int(round(bh)))])
            scores.append(conf)
            class_ids.append(cls_id)

        if not boxes:
            return []

        indices = cv2.dnn.NMSBoxes(boxes, scores, self.conf_threshold, self.nms_threshold)
        results: list[FruitDetection] = []
        for raw_idx in np.asarray(indices).ravel():
            idx = int(raw_idx)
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
