"""Module hợp nhất AprilTag 35x35 mm và phân đoạn trái CIE Lab (Vision Fusion).

Cung cấp `VisionFusionEngine` kết hợp `AprilTagDetector` + `FruitDetector` thành danh sách
mục tiêu hái `HarvestTarget` đã xác thực (`fused` / `tag_only` / `fruit_only`), tự động
tinh chỉnh tâm 3D theo tâm quả, lọc ổn định đa khung hình và xếp hạng thứ tự ưu tiên hái.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Optional, Sequence

import cv2
import numpy as np

from apriltag_detector import AprilTagDetection, AprilTagDetector
from fruit_detector import FrameQuality, FruitDetection, FruitDetector, analyze_frame_quality, draw_fruits
from vision_config import (
    ARM_LIFT_Z_MM,
    CIRCLE_VERIFY_HOUGH_DP,
    CIRCLE_VERIFY_PARAM1,
    CIRCLE_VERIFY_PARAM2,
    CIRCLE_VERIFY_RADIUS_TOL,
    CIRCLE_VERIFY_ROI_SCALE,
    FRUIT_DIAMETER_MM,
    FRUIT_MAX_REFINE_SHIFT_MM,
    FRUIT_TAG_ASSOC_RADIUS_FACTOR,
    CameraCalibration,
    cam_point_to_robot_and_arm,
    check_arm_workspace,
    pixel_depth_to_cam_mm,
    rotate_frame,
    solve_arm_ik_mk2,
)

_SOURCE_RANK: dict[str, int] = {
    "fused": 0,
    "tag_only": 1,
    "fruit_only": 2,
}


@dataclass(frozen=True)
class HarvestTarget:
    """Mục tiêu hái hợp nhất sẵn sàng xếp hạng và giao cho bộ giải IK / FSM."""

    target_id: str
    source: str  # "fused" | "tag_only" | "fruit_only"
    tag_id: Optional[int]
    fruit_origin: str
    fruit_color: str
    fruit_verified: bool
    auto_offset_refined: bool
    confidence: float
    fruit_cam_mm: np.ndarray
    fruit_robot_mm: np.ndarray
    fruit_arm_mm: np.ndarray
    distance_cam_mm: float
    radial_arm_xy_mm: float
    in_workspace: bool
    lift_reachable: bool
    ik_angles_deg: Optional[tuple[float, float, float]]
    reproj_error_px: Optional[float]
    pose_jitter_mm: float = 0.0
    samples_used: int = 1
    tag_center_px: Optional[tuple[float, float]] = None
    fruit_center_px: Optional[tuple[float, float]] = None
    fruit_radius_px: Optional[float] = None


@dataclass(frozen=True)
class CircleVerification:
    """Kết quả xác nhận hình tròn quả châu Ø80 mm trên ROI cục bộ quanh AprilTag."""

    verified: bool
    center_px: tuple[float, float]
    radius_px: float
    expected_radius_px: float
    confidence: float


def _project_expected_fruit_px(
    tag: AprilTagDetection,
    calib: CameraCalibration,
) -> tuple[float, float]:
    """Chiếu tâm trái dự kiến (3D trong hệ Camera) lên tọa độ ảnh 2D."""
    try:
        proj, _ = cv2.projectPoints(
            np.asarray(tag.fruit_cam_mm, dtype=np.float64).reshape(1, 1, 3),
            np.zeros((3, 1), dtype=np.float64),
            np.zeros((3, 1), dtype=np.float64),
            calib.camera_matrix,
            calib.dist_coeffs,
        )
        pt = proj.reshape(2)
        if np.all(np.isfinite(pt)):
            return float(pt[0]), float(pt[1])
    except Exception:
        pass
    return float(tag.center_px[0]), float(tag.center_px[1])


def _compute_arm_metrics_for_point(
    fruit_cam: np.ndarray,
    t_cam_to_robot: np.ndarray,
    arm_origin_robot_mm: tuple[float, float, float],
    fruit_robot: Optional[np.ndarray] = None,
) -> tuple[np.ndarray, np.ndarray, float, float, bool, bool, Optional[tuple[float, float, float]]]:
    """Tính tọa độ Robot/Arm, tầm với và nghiệm IK cho một điểm mục tiêu 3D."""
    if fruit_robot is None:
        p_robot, p_arm = cam_point_to_robot_and_arm(
            fruit_cam,
            t_cam_to_robot=t_cam_to_robot,
            arm_origin_robot_mm=arm_origin_robot_mm,
        )
    else:
        p_robot = np.asarray(fruit_robot, dtype=np.float64).reshape(3)
        p_arm = p_robot - np.asarray(arm_origin_robot_mm, dtype=np.float64)

    ik_pick = solve_arm_ik_mk2(p_robot, arm_origin_robot_mm=arm_origin_robot_mm)
    ik_lift = solve_arm_ik_mk2(
        p_robot + np.array([0.0, 0.0, ARM_LIFT_Z_MM], dtype=np.float64),
        arm_origin_robot_mm=arm_origin_robot_mm,
    )
    in_ws, radial_xy = check_arm_workspace(
        p_robot, arm_origin_robot_mm=arm_origin_robot_mm, check_z_lift=True
    )
    ik_angles = (
        (ik_pick.theta_base_deg, ik_pick.theta_shoulder_deg, ik_pick.theta_forearm_deg)
        if ik_pick.reachable
        else None
    )
    dist_cam = float(np.linalg.norm(fruit_cam))
    return p_robot, p_arm, dist_cam, radial_xy, bool(in_ws), bool(ik_lift.reachable), ik_angles


def verify_circle_near_tag(
    frame: np.ndarray,
    tag: AprilTagDetection,
    calib: CameraCalibration,
    *,
    radius_tol: float = CIRCLE_VERIFY_RADIUS_TOL,
    roi_scale: float = CIRCLE_VERIFY_ROI_SCALE,
    dp: float = CIRCLE_VERIFY_HOUGH_DP,
    param1: float = CIRCLE_VERIFY_PARAM1,
    param2: float = CIRCLE_VERIFY_PARAM2,
) -> Optional[CircleVerification]:
    """Xác nhận hình tròn quả châu Ø80 mm trên ROI nhỏ cạnh AprilTag (không phụ thuộc màu)."""
    if frame is None or frame.size == 0:
        return None

    h, w = frame.shape[:2]
    z_cam = max(1.0, float(tag.fruit_cam_mm[2]))
    fx = float(calib.camera_matrix[0, 0])
    r_exp = fx * (FRUIT_DIAMETER_MM / 2.0) / z_cam
    if r_exp < 6.0:
        return None

    exp_u, exp_v = _project_expected_fruit_px(tag, calib)
    roi_half = max(36, int(round(roi_scale * r_exp)))
    x0 = max(0, int(round(exp_u)) - roi_half)
    y0 = max(0, int(round(exp_v)) - roi_half)
    x1 = min(w, int(round(exp_u)) + roi_half)
    y1 = min(h, int(round(exp_v)) + roi_half)
    if (x1 - x0) < 24 or (y1 - y0) < 24:
        return None

    roi = frame[y0:y1, x0:x1]
    roi_gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY) if roi.ndim == 3 else roi
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(4, 4))
    roi_enh = clahe.apply(roi_gray)
    roi_blur = cv2.GaussianBlur(roi_enh, (5, 5), 1.2)

    min_r = max(8, int(round(r_exp * max(0.2, 1.0 - float(radius_tol)))))
    max_r = min(min(roi_blur.shape[:2]) // 2, int(round(r_exp * (1.0 + float(radius_tol)))))
    if max_r <= min_r + 1:
        return None

    circles = cv2.HoughCircles(
        roi_blur,
        cv2.HOUGH_GRADIENT,
        dp=float(dp),
        minDist=max(20, int(round(r_exp * 0.8))),
        param1=float(param1),
        param2=float(param2),
        minRadius=min_r,
        maxRadius=max_r,
    )
    if circles is None or circles.size == 0:
        return None

    max_dist_px = max(70.0, 2.5 * r_exp)
    best: Optional[tuple[float, CircleVerification]] = None
    for rank_idx, c_item in enumerate(circles[0]):
        cx = float(x0) + float(c_item[0])
        cy = float(y0) + float(c_item[1])
        rad = float(c_item[2])
        dist_px = math.hypot(cx - exp_u, cy - exp_v)
        if dist_px > max_dist_px:
            continue
        rad_err = abs(rad - r_exp) / max(1.0, r_exp)
        dist_norm = dist_px / max_dist_px
        # HoughCircles đã sắp theo vote giảm dần -> ưu tiên ứng viên đầu bảng có bán kính khớp r_exp
        score = 0.25 * float(rank_idx) + rad_err + 0.30 * dist_norm
        conf = max(0.50, min(0.99, 1.0 - 0.5 * rad_err - 0.3 * dist_norm))
        cand = CircleVerification(
            verified=True,
            center_px=(cx, cy),
            radius_px=rad,
            expected_radius_px=float(r_exp),
            confidence=conf,
        )
        if best is None or score < best[0]:
            best = (score, cand)

    return best[1] if best is not None else None


def build_targets_from_tags_with_circle_verify(
    frame: np.ndarray,
    tag_detections: Sequence[AprilTagDetection],
    tag_detector: AprilTagDetector,
    *,
    enable_circle_verify: bool = True,
    refine_center: bool = True,
    max_refine_shift_mm: float = FRUIT_MAX_REFINE_SHIFT_MM,
) -> list[HarvestTarget]:
    """Tạo danh sách HarvestTarget theo chiến lược AprilTag-First + Circle ROI Verification."""
    if not tag_detections:
        return []

    h, w = frame.shape[:2]
    calib = tag_detector._get_calib_for_shape(w, h)
    offsets_zero = (
        float(np.linalg.norm(tag_detector.tag_to_fruit_offset_tag_mm)) < 1e-3
        and float(np.linalg.norm(tag_detector.tag_to_fruit_offset_cam_mm)) < 1e-3
        and float(np.linalg.norm(tag_detector.tag_to_fruit_offset_robot_mm)) < 1e-3
    )

    targets: list[HarvestTarget] = []
    for tag in tag_detections:
        circle = verify_circle_near_tag(frame, tag, calib) if enable_circle_verify else None
        if circle is not None:
            fruit_cam = tag.fruit_cam_mm.copy()
            fruit_robot = tag.fruit_robot_mm.copy()
            fruit_arm = tag.fruit_arm_mm.copy()
            dist_cam = float(tag.distance_cam_mm)
            radial_xy = float(tag.radial_arm_xy_mm)
            in_ws = bool(tag.in_workspace)
            lift_ok = bool(tag.lift_reachable)
            ik_angles = tag.ik_angles_deg
            auto_refined = False

            if refine_center:
                z_ref = float(tag.tvec_mm[2]) if offsets_zero else float(tag.fruit_cam_mm[2])
                refined_cam = pixel_depth_to_cam_mm(
                    circle.center_px[0], circle.center_px[1], z_ref, calib
                )
                shift_mm = float(np.linalg.norm(refined_cam - tag.fruit_cam_mm))
                if shift_mm <= float(max_refine_shift_mm):
                    fruit_cam = refined_cam
                    (
                        fruit_robot,
                        fruit_arm,
                        dist_cam,
                        radial_xy,
                        in_ws,
                        lift_ok,
                        ik_angles,
                    ) = _compute_arm_metrics_for_point(
                        fruit_cam,
                        tag_detector.t_cam_to_robot,
                        tag_detector.arm_origin_robot_mm,
                    )
                    auto_refined = True

            conf = min(
                1.0,
                max(0.55, 0.62 + 0.33 * circle.confidence - 0.03 * float(tag.reproj_error_px)),
            )
            targets.append(
                HarvestTarget(
                    target_id=f"tag_{tag.tag_id}",
                    source="fused",
                    tag_id=int(tag.tag_id),
                    fruit_origin=tag.fruit_origin,
                    fruit_color="circle",
                    fruit_verified=True,
                    auto_offset_refined=auto_refined,
                    confidence=conf,
                    fruit_cam_mm=fruit_cam,
                    fruit_robot_mm=fruit_robot,
                    fruit_arm_mm=fruit_arm,
                    distance_cam_mm=dist_cam,
                    radial_arm_xy_mm=radial_xy,
                    in_workspace=in_ws,
                    lift_reachable=lift_ok,
                    ik_angles_deg=ik_angles,
                    reproj_error_px=float(tag.reproj_error_px),
                    pose_jitter_mm=0.0,
                    samples_used=int(tag.samples_used),
                    tag_center_px=tag.center_px,
                    fruit_center_px=circle.center_px,
                    fruit_radius_px=circle.radius_px,
                )
            )
        else:
            conf = min(0.90, max(0.25, 0.82 - 0.07 * float(tag.reproj_error_px)))
            targets.append(
                HarvestTarget(
                    target_id=f"tag_{tag.tag_id}",
                    source="tag_only",
                    tag_id=int(tag.tag_id),
                    fruit_origin=tag.fruit_origin,
                    fruit_color="unknown",
                    fruit_verified=False,
                    auto_offset_refined=False,
                    confidence=conf,
                    fruit_cam_mm=tag.fruit_cam_mm.copy(),
                    fruit_robot_mm=tag.fruit_robot_mm.copy(),
                    fruit_arm_mm=tag.fruit_arm_mm.copy(),
                    distance_cam_mm=float(tag.distance_cam_mm),
                    radial_arm_xy_mm=float(tag.radial_arm_xy_mm),
                    in_workspace=bool(tag.in_workspace),
                    lift_reachable=bool(tag.lift_reachable),
                    ik_angles_deg=tag.ik_angles_deg,
                    reproj_error_px=float(tag.reproj_error_px),
                    pose_jitter_mm=0.0,
                    samples_used=int(tag.samples_used),
                    tag_center_px=tag.center_px,
                    fruit_center_px=None,
                    fruit_radius_px=None,
                )
            )

    return rank_harvest_targets(targets)


def draw_tag_circle_overlay(
    frame: np.ndarray,
    targets: Sequence[HarvestTarget],
    tag_detections: Optional[Sequence[AprilTagDetection]] = None,
    tag_detector: Optional[AprilTagDetector] = None,
) -> np.ndarray:
    """Vẽ khung AprilTag + vòng tròn xác nhận (không vẽ chữ QUALITY/Targets lên ảnh)."""
    if frame is None or frame.size == 0:
        return frame

    if tag_detections and tag_detector is not None:
        tag_detector.draw_detections(frame, tag_detections, draw_axes=True)

    for idx, t in enumerate(targets, start=1):
        if t.fruit_center_px is not None and t.fruit_radius_px is not None:
            cx = int(round(t.fruit_center_px[0]))
            cy = int(round(t.fruit_center_px[1]))
            rad = max(4, int(round(t.fruit_radius_px)))
            cv2.circle(frame, (cx, cy), rad, (0, 255, 255), 2, cv2.LINE_AA)
            cv2.circle(frame, (cx, cy), 4, (0, 255, 0), -1, cv2.LINE_AA)
            if t.tag_center_px is not None:
                p_tag = (int(round(t.tag_center_px[0])), int(round(t.tag_center_px[1])))
                cv2.line(frame, p_tag, (cx, cy), (255, 255, 0), 2, cv2.LINE_AA)
            badge = f"#{idx} CIRCLE"
            cv2.putText(
                frame, badge, (max(6, cx - 28), max(18, cy - rad - 8)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.44, (0, 0, 0), 3, cv2.LINE_AA,
            )
            cv2.putText(
                frame, badge, (max(6, cx - 28), max(18, cy - rad - 8)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.44, (0, 255, 255), 1, cv2.LINE_AA,
            )

    return frame


def frame_quality_to_dict(q: FrameQuality) -> dict[str, Any]:
    """Chuyển FrameQuality thành dict tuần tự hóa JSON."""
    return {
        "laplacian_var": round(float(q.laplacian_var), 2),
        "mean_luma": round(float(q.mean_luma), 2),
        "overexposed_ratio": round(float(q.overexposed_ratio), 4),
        "underexposed_ratio": round(float(q.underexposed_ratio), 4),
        "status": q.status,
        "is_usable": bool(q.is_usable),
    }


def harvest_target_to_dict(t: HarvestTarget) -> dict[str, Any]:
    """Chuyển HarvestTarget thành dict tuần tự hóa JSON."""
    return {
        "target_id": t.target_id,
        "source": t.source,
        "tag_id": int(t.tag_id) if t.tag_id is not None else None,
        "fruit_origin": t.fruit_origin,
        "fruit_color": t.fruit_color,
        "fruit_verified": bool(t.fruit_verified),
        "auto_offset_refined": bool(t.auto_offset_refined),
        "confidence": round(float(t.confidence), 3),
        "fruit_cam_mm": [round(float(v), 2) for v in t.fruit_cam_mm],
        "fruit_robot_mm": [round(float(v), 2) for v in t.fruit_robot_mm],
        "fruit_arm_mm": [round(float(v), 2) for v in t.fruit_arm_mm],
        "distance_cam_mm": round(float(t.distance_cam_mm), 2),
        "radial_arm_xy_mm": round(float(t.radial_arm_xy_mm), 2),
        "in_workspace": bool(t.in_workspace),
        "lift_reachable": bool(t.lift_reachable),
        "ik_angles_deg": (
            [round(float(v), 2) for v in t.ik_angles_deg]
            if t.ik_angles_deg is not None
            else None
        ),
        "reproj_error_px": round(float(t.reproj_error_px), 3) if t.reproj_error_px is not None else None,
        "pose_jitter_mm": round(float(t.pose_jitter_mm), 2),
        "samples_used": int(t.samples_used),
        "tag_center_px": (
            [round(float(t.tag_center_px[0]), 1), round(float(t.tag_center_px[1]), 1)]
            if t.tag_center_px is not None
            else None
        ),
        "fruit_center_px": (
            [round(float(t.fruit_center_px[0]), 1), round(float(t.fruit_center_px[1]), 1)]
            if t.fruit_center_px is not None
            else None
        ),
        "fruit_radius_px": round(float(t.fruit_radius_px), 1) if t.fruit_radius_px is not None else None,
    }


def rank_harvest_targets(targets: Sequence[HarvestTarget]) -> list[HarvestTarget]:
    """Xếp hạng mục tiêu hái: trong vùng với -> sân nhà -> độ tin cậy -> gần theo XY -> cao theo Z."""
    return sorted(
        targets,
        key=lambda t: (
            not t.in_workspace,
            t.fruit_origin == "opponent",
            _SOURCE_RANK.get(t.source, 99),
            round(float(t.radial_arm_xy_mm), 1),
            -float(t.fruit_robot_mm[2]),
        ),
    )


class VisionFusionEngine:
    """Bộ hợp nhất AprilTag 35x35 mm và phân đoạn trái CIE Lab theo khung hình đơn hoặc đa khung."""

    def __init__(
        self,
        tag_detector: Optional[AprilTagDetector] = None,
        fruit_detector: Optional[FruitDetector] = None,
        *,
        refine_center_with_fruit: bool = True,
        max_refine_shift_mm: float = FRUIT_MAX_REFINE_SHIFT_MM,
        tag_assoc_radius_factor: float = FRUIT_TAG_ASSOC_RADIUS_FACTOR,
    ) -> None:
        self.tag_detector = tag_detector if tag_detector is not None else AprilTagDetector()
        self.fruit_detector = (
            fruit_detector
            if fruit_detector is not None
            else FruitDetector(
                calibration=self.tag_detector.calibration,
                portrait_rotation=self.tag_detector.portrait_rotation,
                t_cam_to_robot=self.tag_detector.t_cam_to_robot,
                calib_path=self.tag_detector.calib_path,
                arm_origin_robot_mm=self.tag_detector.arm_origin_robot_mm,
            )
        )
        self.refine_center_with_fruit = bool(refine_center_with_fruit)
        self.max_refine_shift_mm = float(max_refine_shift_mm)
        self.tag_assoc_radius_factor = float(tag_assoc_radius_factor)

    def _offsets_near_zero(self) -> bool:
        return (
            float(np.linalg.norm(self.tag_detector.tag_to_fruit_offset_tag_mm)) < 1e-3
            and float(np.linalg.norm(self.tag_detector.tag_to_fruit_offset_cam_mm)) < 1e-3
            and float(np.linalg.norm(self.tag_detector.tag_to_fruit_offset_robot_mm)) < 1e-3
        )

    def _compute_arm_metrics(
        self,
        fruit_cam: np.ndarray,
        fruit_robot: Optional[np.ndarray] = None,
    ) -> tuple[np.ndarray, np.ndarray, float, float, bool, bool, Optional[tuple[float, float, float]]]:
        return _compute_arm_metrics_for_point(
            fruit_cam,
            self.tag_detector.t_cam_to_robot,
            self.tag_detector.arm_origin_robot_mm,
            fruit_robot=fruit_robot,
        )

    def _project_expected_fruit_px(
        self,
        tag: AprilTagDetection,
        calib,
    ) -> tuple[float, float]:
        return _project_expected_fruit_px(tag, calib)

    def detect_and_fuse(
        self,
        frame: np.ndarray,
        allowed_ids: Optional[Sequence[int]] = None,
        apply_portrait_rotation: bool = True,
        enable_fruit_fallback: bool = True,
        fruit_scale: Optional[float] = None,
    ) -> tuple[list[HarvestTarget], list[AprilTagDetection], list[FruitDetection], FrameQuality]:
        """Quay ảnh 1 lần, chạy AprilTag + CIE Lab song song và ghép cặp 1-1 thành HarvestTarget."""
        if frame is None or frame.size == 0:
            return [], [], [], analyze_frame_quality(frame)

        rot = self.tag_detector.portrait_rotation
        work = rotate_frame(frame, rot) if apply_portrait_rotation else frame
        frame_quality = analyze_frame_quality(work)

        tag_detections = self.tag_detector.detect(
            work,
            allowed_ids=allowed_ids,
            apply_portrait_rotation=False,
        )
        fruit_detections = self.fruit_detector.detect(
            work,
            apply_portrait_rotation=False,
            depth_scale=fruit_scale,
        )

        h, w = work.shape[:2]
        calib = self.tag_detector._get_calib_for_shape(w, h)
        fx = float(calib.camera_matrix[0, 0])

        # Ghép cặp 1-1 Tag <-> Fruit tối ưu theo khoảng cách 2D
        candidate_pairs: list[tuple[float, int, int]] = []
        for t_idx, tag in enumerate(tag_detections):
            exp_u, exp_v = self._project_expected_fruit_px(tag, calib)
            exp_r_px = fx * (FRUIT_DIAMETER_MM / 2.0) / max(1.0, float(tag.tvec_mm[2]))
            for f_idx, fruit in enumerate(fruit_detections):
                dist_px = math.hypot(exp_u - fruit.center_px[0], exp_v - fruit.center_px[1])
                thresh_px = max(
                    55.0,
                    self.tag_assoc_radius_factor * fruit.radius_px,
                    70.0,
                    2.5 * exp_r_px,
                )
                if dist_px <= thresh_px:
                    candidate_pairs.append((dist_px, t_idx, f_idx))

        candidate_pairs.sort(key=lambda item: item[0])
        matched_tags: dict[int, int] = {}
        matched_fruits: set[int] = set()
        for _dist, t_idx, f_idx in candidate_pairs:
            if t_idx in matched_tags or f_idx in matched_fruits:
                continue
            matched_tags[t_idx] = f_idx
            matched_fruits.add(f_idx)

        targets: list[HarvestTarget] = []
        offsets_zero = self._offsets_near_zero()

        for t_idx, tag in enumerate(tag_detections):
            if t_idx in matched_tags:
                fruit = fruit_detections[matched_tags[t_idx]]
                fruit_cam = tag.fruit_cam_mm.copy()
                fruit_robot = tag.fruit_robot_mm.copy()
                fruit_arm = tag.fruit_arm_mm.copy()
                dist_cam = float(tag.distance_cam_mm)
                radial_xy = float(tag.radial_arm_xy_mm)
                in_ws = bool(tag.in_workspace)
                lift_ok = bool(tag.lift_reachable)
                ik_angles = tag.ik_angles_deg
                auto_refined = False

                if self.refine_center_with_fruit:
                    z_ref = float(tag.tvec_mm[2]) if offsets_zero else float(tag.fruit_cam_mm[2])
                    refined_cam = pixel_depth_to_cam_mm(
                        fruit.center_px[0], fruit.center_px[1], z_ref, calib
                    )
                    shift_mm = float(np.linalg.norm(refined_cam - tag.fruit_cam_mm))
                    if offsets_zero or shift_mm <= self.max_refine_shift_mm:
                        if shift_mm <= self.max_refine_shift_mm:
                            fruit_cam = refined_cam
                            (
                                fruit_robot,
                                fruit_arm,
                                dist_cam,
                                radial_xy,
                                in_ws,
                                lift_ok,
                                ik_angles,
                            ) = self._compute_arm_metrics(fruit_cam)
                            auto_refined = True

                conf = min(
                    1.0,
                    max(0.5, 0.60 + 0.35 * fruit.confidence - 0.03 * float(tag.reproj_error_px)),
                )
                targets.append(
                    HarvestTarget(
                        target_id=f"tag_{tag.tag_id}",
                        source="fused",
                        tag_id=int(tag.tag_id),
                        fruit_origin=tag.fruit_origin,
                        fruit_color=fruit.fruit_color,
                        fruit_verified=True,
                        auto_offset_refined=auto_refined,
                        confidence=conf,
                        fruit_cam_mm=fruit_cam,
                        fruit_robot_mm=fruit_robot,
                        fruit_arm_mm=fruit_arm,
                        distance_cam_mm=dist_cam,
                        radial_arm_xy_mm=radial_xy,
                        in_workspace=in_ws,
                        lift_reachable=lift_ok,
                        ik_angles_deg=ik_angles,
                        reproj_error_px=float(tag.reproj_error_px),
                        pose_jitter_mm=0.0,
                        samples_used=int(tag.samples_used),
                        tag_center_px=tag.center_px,
                        fruit_center_px=fruit.center_px,
                        fruit_radius_px=fruit.radius_px,
                    )
                )
            else:
                conf = min(0.90, max(0.25, 0.82 - 0.07 * float(tag.reproj_error_px)))
                targets.append(
                    HarvestTarget(
                        target_id=f"tag_{tag.tag_id}",
                        source="tag_only",
                        tag_id=int(tag.tag_id),
                        fruit_origin=tag.fruit_origin,
                        fruit_color="unknown",
                        fruit_verified=False,
                        auto_offset_refined=False,
                        confidence=conf,
                        fruit_cam_mm=tag.fruit_cam_mm.copy(),
                        fruit_robot_mm=tag.fruit_robot_mm.copy(),
                        fruit_arm_mm=tag.fruit_arm_mm.copy(),
                        distance_cam_mm=float(tag.distance_cam_mm),
                        radial_arm_xy_mm=float(tag.radial_arm_xy_mm),
                        in_workspace=bool(tag.in_workspace),
                        lift_reachable=bool(tag.lift_reachable),
                        ik_angles_deg=tag.ik_angles_deg,
                        reproj_error_px=float(tag.reproj_error_px),
                        pose_jitter_mm=0.0,
                        samples_used=int(tag.samples_used),
                        tag_center_px=tag.center_px,
                        fruit_center_px=None,
                        fruit_radius_px=None,
                    )
                )

        if enable_fruit_fallback:
            for f_idx, fruit in enumerate(fruit_detections):
                if f_idx in matched_fruits:
                    continue
                _, _, dist_cam, radial_xy, in_ws, lift_ok, ik_angles = self._compute_arm_metrics(
                    fruit.fruit_cam_mm, fruit.fruit_robot_mm
                )
                targets.append(
                    HarvestTarget(
                        target_id=f"fruit_{fruit.fruit_color}_{f_idx}",
                        source="fruit_only",
                        tag_id=None,
                        fruit_origin="unknown",
                        fruit_color=fruit.fruit_color,
                        fruit_verified=True,
                        auto_offset_refined=False,
                        confidence=min(0.85, float(fruit.confidence) * 0.85),
                        fruit_cam_mm=fruit.fruit_cam_mm.copy(),
                        fruit_robot_mm=fruit.fruit_robot_mm.copy(),
                        fruit_arm_mm=fruit.fruit_arm_mm.copy(),
                        distance_cam_mm=dist_cam,
                        radial_arm_xy_mm=radial_xy,
                        in_workspace=in_ws,
                        lift_reachable=lift_ok,
                        ik_angles_deg=ik_angles,
                        reproj_error_px=None,
                        pose_jitter_mm=0.0,
                        samples_used=1,
                        tag_center_px=None,
                        fruit_center_px=fruit.center_px,
                        fruit_radius_px=fruit.radius_px,
                    )
                )

        return rank_harvest_targets(targets), tag_detections, fruit_detections, frame_quality

    def detect_and_fuse_multi_frame(
        self,
        frames: Sequence[np.ndarray],
        allowed_ids: Optional[Sequence[int]] = None,
        apply_portrait_rotation: bool = True,
        enable_fruit_fallback: bool = True,
        min_hits: Optional[int] = None,
        fruit_scale: Optional[float] = None,
    ) -> tuple[list[HarvestTarget], list[AprilTagDetection], list[FruitDetection], FrameQuality]:
        """Lọc ổn định đa khung hình tĩnh (trung vị 3D + độ rung `pose_jitter_mm`)."""
        valid_frames = [f for f in frames if f is not None and f.size > 0]
        if not valid_frames:
            return [], [], [], analyze_frame_quality(None)

        rot = self.tag_detector.portrait_rotation
        rotated_frames = [
            rotate_frame(f, rot) if apply_portrait_rotation else f for f in valid_frames
        ]
        required_hits = min_hits if min_hits is not None else max(1, (len(rotated_frames) + 1) // 2)

        tag_groups: dict[int, list[HarvestTarget]] = {}
        fruit_only_samples: list[HarvestTarget] = []
        raw_tag_groups: dict[int, list[AprilTagDetection]] = {}
        last_fruits: list[FruitDetection] = []
        last_quality = analyze_frame_quality(rotated_frames[-1])

        for wframe in rotated_frames:
            targets, tags, fruits, fq = self.detect_and_fuse(
                wframe,
                allowed_ids=allowed_ids,
                apply_portrait_rotation=False,
                enable_fruit_fallback=enable_fruit_fallback,
                fruit_scale=fruit_scale,
            )
            last_fruits = fruits
            last_quality = fq
            for tag in tags:
                raw_tag_groups.setdefault(tag.tag_id, []).append(tag)
            for t in targets:
                if t.tag_id is not None:
                    tag_groups.setdefault(t.tag_id, []).append(t)
                elif t.source == "fruit_only":
                    fruit_only_samples.append(t)

        # Tổng hợp danh sách AprilTagDetection ổn định cho vẽ overlay
        stabilized_tags: list[AprilTagDetection] = []
        for tid, grp in raw_tag_groups.items():
            if len(grp) < required_hits:
                continue
            med_corners = np.median(np.stack([d.corners_px for d in grp], axis=0), axis=0)
            med_tvec = np.median(np.stack([d.tvec_mm for d in grp], axis=0), axis=0)
            best_pose = min(grp, key=lambda d: d.reproj_error_px)
            med_err = float(np.median([d.reproj_error_px for d in grp]))
            stabilized_tags.append(
                self.tag_detector._build_detection(
                    tag_id=tid,
                    pts=med_corners,
                    rvec=best_pose.rvec,
                    tvec_mm=med_tvec,
                    reproj_err=med_err,
                    samples_used=len(grp),
                )
            )
        stabilized_tags = self.tag_detector._sort_detections(stabilized_tags)

        aggregated_targets: list[HarvestTarget] = []
        for tid, group in tag_groups.items():
            if len(group) < required_hits:
                continue
            fused_sub = [g for g in group if g.source == "fused"]
            use_fused = len(fused_sub) >= max(1, (len(group) + 1) // 2)
            active_group = fused_sub if use_fused else group

            cam_pts = np.stack([g.fruit_cam_mm for g in active_group], axis=0)
            robot_pts = np.stack([g.fruit_robot_mm for g in active_group], axis=0)
            med_cam = np.median(cam_pts, axis=0)
            med_robot = np.median(robot_pts, axis=0)
            jitter_mm = float(np.linalg.norm(np.std(robot_pts, axis=0))) if len(active_group) > 1 else 0.0

            _, p_arm, dist_cam, radial_xy, in_ws, lift_ok, ik_angles = self._compute_arm_metrics(
                med_cam, med_robot
            )

            ref = active_group[0]
            tag_centers = [g.tag_center_px for g in active_group if g.tag_center_px is not None]
            med_tag_px = (
                (
                    float(np.median([c[0] for c in tag_centers])),
                    float(np.median([c[1] for c in tag_centers])),
                )
                if tag_centers
                else None
            )
            fruit_centers = [g.fruit_center_px for g in active_group if g.fruit_center_px is not None]
            med_fruit_px = (
                (
                    float(np.median([c[0] for c in fruit_centers])),
                    float(np.median([c[1] for c in fruit_centers])),
                )
                if fruit_centers
                else None
            )
            fruit_radii = [g.fruit_radius_px for g in active_group if g.fruit_radius_px is not None]
            med_radius = float(np.median(fruit_radii)) if fruit_radii else None
            reproj_vals = [g.reproj_error_px for g in active_group if g.reproj_error_px is not None]
            med_reproj = float(np.median(reproj_vals)) if reproj_vals else None

            aggregated_targets.append(
                HarvestTarget(
                    target_id=f"tag_{tid}",
                    source="fused" if use_fused else "tag_only",
                    tag_id=int(tid),
                    fruit_origin=ref.fruit_origin,
                    fruit_color=ref.fruit_color if use_fused else "unknown",
                    fruit_verified=use_fused,
                    auto_offset_refined=any(g.auto_offset_refined for g in active_group),
                    confidence=float(np.median([g.confidence for g in active_group])),
                    fruit_cam_mm=med_cam,
                    fruit_robot_mm=med_robot,
                    fruit_arm_mm=p_arm,
                    distance_cam_mm=dist_cam,
                    radial_arm_xy_mm=radial_xy,
                    in_workspace=in_ws,
                    lift_reachable=lift_ok,
                    ik_angles_deg=ik_angles,
                    reproj_error_px=med_reproj,
                    pose_jitter_mm=jitter_mm,
                    samples_used=len(group),
                    tag_center_px=med_tag_px,
                    fruit_center_px=med_fruit_px,
                    fruit_radius_px=med_radius,
                )
            )

        # Gom cụm các fruit_only ổn định theo tâm 2D (<= 30 px)
        clusters: list[list[HarvestTarget]] = []
        for item in fruit_only_samples:
            if item.fruit_center_px is None:
                continue
            placed = False
            for cluster in clusters:
                cx_ref, cy_ref = cluster[0].fruit_center_px  # type: ignore[misc]
                if (
                    item.fruit_color == cluster[0].fruit_color
                    and math.hypot(item.fruit_center_px[0] - cx_ref, item.fruit_center_px[1] - cy_ref) <= 30.0
                ):
                    cluster.append(item)
                    placed = True
                    break
            if not placed:
                clusters.append([item])

        for c_idx, cluster in enumerate(clusters):
            if len(cluster) < required_hits:
                continue
            cam_pts = np.stack([g.fruit_cam_mm for g in cluster], axis=0)
            robot_pts = np.stack([g.fruit_robot_mm for g in cluster], axis=0)
            med_cam = np.median(cam_pts, axis=0)
            med_robot = np.median(robot_pts, axis=0)
            jitter_mm = float(np.linalg.norm(np.std(robot_pts, axis=0))) if len(cluster) > 1 else 0.0
            _, p_arm, dist_cam, radial_xy, in_ws, lift_ok, ik_angles = self._compute_arm_metrics(
                med_cam, med_robot
            )
            med_fruit_px = (
                float(np.median([g.fruit_center_px[0] for g in cluster if g.fruit_center_px is not None])),
                float(np.median([g.fruit_center_px[1] for g in cluster if g.fruit_center_px is not None])),
            )
            med_radius = float(
                np.median([g.fruit_radius_px for g in cluster if g.fruit_radius_px is not None])
            )
            color_name = cluster[0].fruit_color
            aggregated_targets.append(
                HarvestTarget(
                    target_id=f"fruit_{color_name}_{c_idx}",
                    source="fruit_only",
                    tag_id=None,
                    fruit_origin="unknown",
                    fruit_color=color_name,
                    fruit_verified=True,
                    auto_offset_refined=False,
                    confidence=float(np.median([g.confidence for g in cluster])),
                    fruit_cam_mm=med_cam,
                    fruit_robot_mm=med_robot,
                    fruit_arm_mm=p_arm,
                    distance_cam_mm=dist_cam,
                    radial_arm_xy_mm=radial_xy,
                    in_workspace=in_ws,
                    lift_reachable=lift_ok,
                    ik_angles_deg=ik_angles,
                    reproj_error_px=None,
                    pose_jitter_mm=jitter_mm,
                    samples_used=len(cluster),
                    tag_center_px=None,
                    fruit_center_px=med_fruit_px,
                    fruit_radius_px=med_radius,
                )
            )

        return rank_harvest_targets(aggregated_targets), stabilized_tags, last_fruits, last_quality

    def draw_fused_overlay(
        self,
        frame: np.ndarray,
        targets: Sequence[HarvestTarget],
        tag_detections: Optional[Sequence[AprilTagDetection]] = None,
        fruit_detections: Optional[Sequence[FruitDetection]] = None,
        frame_quality: Optional[FrameQuality] = None,
        draw_quality_hud: bool = False,
    ) -> np.ndarray:
        """Vẽ overlay hợp nhất (vòng trái, khung tag, đường nối tag->trái)."""
        if frame is None or frame.size == 0:
            return frame

        if fruit_detections:
            draw_fruits(frame, fruit_detections)
        if tag_detections:
            self.tag_detector.draw_detections(frame, tag_detections, draw_axes=True)

        for idx, t in enumerate(targets, start=1):
            if t.tag_center_px is not None and t.fruit_center_px is not None:
                p_tag = (int(round(t.tag_center_px[0])), int(round(t.tag_center_px[1])))
                p_fruit = (int(round(t.fruit_center_px[0])), int(round(t.fruit_center_px[1])))
                cv2.line(frame, p_tag, p_fruit, (255, 255, 0), 2, cv2.LINE_AA)
                cv2.circle(frame, p_fruit, 5, (0, 255, 255), -1, cv2.LINE_AA)
            anchor = t.fruit_center_px or t.tag_center_px
            if anchor is not None:
                ax_px = int(round(anchor[0]))
                ay_px = int(round(anchor[1]))
                badge = f"#{idx} {t.source.upper()}"
                cv2.putText(
                    frame,
                    badge,
                    (max(6, ax_px - 28), max(18, ay_px + 20)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.42,
                    (0, 0, 0),
                    3,
                    cv2.LINE_AA,
                )
                cv2.putText(
                    frame,
                    badge,
                    (max(6, ax_px - 28), max(18, ay_px + 20)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.42,
                    (0, 255, 255) if t.source == "fused" else (200, 200, 200),
                    1,
                    cv2.LINE_AA,
                )

        if draw_quality_hud and frame_quality is not None:
            q_color = (0, 255, 0) if frame_quality.is_usable else (0, 140, 255)
            hud_txt = (
                f"QUALITY: {frame_quality.status} "
                f"(Sharp:{frame_quality.laplacian_var:.0f} Luma:{frame_quality.mean_luma:.0f}) "
                f"| Targets:{len(targets)}"
            )
            cv2.putText(
                frame, hud_txt, (12, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 0, 0), 3, cv2.LINE_AA
            )
            cv2.putText(
                frame, hud_txt, (12, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.48, q_color, 1, cv2.LINE_AA
            )

        return frame
