"""Module nhận diện AprilTag 35x35 mm & định vị 3D Eye-to-Hand cho Raspberry Pi 4B.

Tối ưu cho OpenCV 4.10.0 (`cv2.aruco`) trên Raspberry Pi OS Lite 64-bit (không ghi file
xuống đĩa khi chạy để bảo vệ thẻ MicroSD), hỗ trợ thêm lọc đa khung hình,
kiểm tra chirality + tầm với MK2 v2 (kèm nhấc Z +25mm) và tùy chọn `pupil_apriltags`.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Collection, Optional, Sequence

import cv2
import numpy as np

from vision_config import (
    APRILTAG_DICT_NAME,
    APRILTAG_QUAD_DECIMATE,
    APRILTAG_SIZE_MM,
    ARM_LIFT_Z_MM,
    ARM_ORIGIN_ROBOT_MM,
    CAD_V2_PORTRAIT_ROTATION,
    CAM_PORTRAIT_ROTATION,
    DEFAULT_CALIB_PATH,
    HOME_TAG_IDS,
    MAX_REPROJ_ERROR_PX,
    MAX_TAG_Z_MM,
    MIN_TAG_Z_MM,
    OPPONENT_TAG_IDS,
    SUPPORTED_APRILTAG_DICTS,
    TAG_TO_FRUIT_OFFSET_CAM_MM,
    TAG_TO_FRUIT_OFFSET_ROBOT_MM,
    TAG_TO_FRUIT_OFFSET_TAG_MM,
    CameraCalibration,
    build_cam_to_robot_matrix,
    cam_point_to_robot_and_arm,
    check_arm_workspace,
    classify_fruit_origin,
    load_calibration,
    rotate_frame,
    solve_arm_ik_mk2,
)

_PUPIL_FAMILY_MAP: dict[str, str] = {
    "DICT_APRILTAG_36h11": "tag36h11",
    "DICT_APRILTAG_25h9": "tag25h9",
    "DICT_APRILTAG_16h5": "tag16h5",
}


def _get_aruco_dictionary(dict_name: str):
    """Lấy đối tượng Dictionary của OpenCV ArUco/AprilTag theo tên."""
    if not hasattr(cv2.aruco, dict_name):
        raise ValueError(
            f"Họ mã '{dict_name}' không được hỗ trợ trong cv2.aruco. "
            f"Kiểm tra lại tên chuẩn như 'DICT_APRILTAG_36h11'."
        )
    dict_id = getattr(cv2.aruco, dict_name)
    return cv2.aruco.getPredefinedDictionary(dict_id)


def _compute_reprojection_error(
    obj_pts: np.ndarray,
    img_pts: np.ndarray,
    rvec: np.ndarray,
    tvec: np.ndarray,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
) -> float:
    """Tính sai số chiếu ngược trung bình (pixel RMSE) của nghiệm solvePnP."""
    proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, camera_matrix, dist_coeffs)
    proj = proj.reshape(-1, 2)
    target = img_pts.reshape(-1, 2)
    return float(np.sqrt(np.mean(np.sum((proj - target) ** 2, axis=1))))


def _is_tag_facing_camera(rvec: np.ndarray, tvec_3: np.ndarray) -> bool:
    """Kiểm tra chirality: trục +Z của tag phải hướng ngược về phía camera."""
    rot_mat, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64).reshape(3, 1))
    tag_z_cam = rot_mat[:, 2]
    to_cam = -np.asarray(tvec_3, dtype=np.float64).reshape(3)
    return float(np.dot(tag_z_cam, to_cam)) > 0.0


@dataclass(frozen=True)
class AprilTagDetection:
    """Kết quả định vị 3D cho một AprilTag & trái Ø80 mm gắn kèm."""

    tag_id: int
    dict_name: str
    corners_px: np.ndarray               # shape (4, 2)
    center_px: tuple[float, float]
    rvec: np.ndarray                     # shape (3, 1)
    tvec_mm: np.ndarray                  # shape (3,) trong hệ Camera OpenCV
    fruit_cam_mm: np.ndarray             # shape (3,) sau cộng offset Tag & Cam
    fruit_robot_mm: np.ndarray           # shape (3,) trong hệ Robot Base
    fruit_arm_mm: np.ndarray             # shape (3,) so với gốc khớp vai cánh tay
    distance_cam_mm: float
    radial_arm_xy_mm: float
    in_workspace: bool
    reproj_error_px: float
    fruit_origin: str = "unknown"
    ik_angles_deg: Optional[tuple[float, float, float]] = None
    lift_reachable: bool = False
    samples_used: int = 1


class AprilTagDetector:
    """Bộ giải mã AprilTag 35x35mm và ước lượng tư thế 3D `solvePnP`."""

    def __init__(
        self,
        dict_name: str = APRILTAG_DICT_NAME,
        tag_size_mm: float = APRILTAG_SIZE_MM,
        calibration: Optional[CameraCalibration] = None,
        tag_to_fruit_offset_cam_mm: tuple[float, float, float] = TAG_TO_FRUIT_OFFSET_CAM_MM,
        portrait_rotation: str = CAM_PORTRAIT_ROTATION,
        t_cam_to_robot: Optional[np.ndarray] = None,
        *,
        tag_to_fruit_offset_tag_mm: tuple[float, float, float] = TAG_TO_FRUIT_OFFSET_TAG_MM,
        tag_to_fruit_offset_robot_mm: tuple[float, float, float] = TAG_TO_FRUIT_OFFSET_ROBOT_MM,
        arm_origin_robot_mm: tuple[float, float, float] = ARM_ORIGIN_ROBOT_MM,
        calib_path: Path = DEFAULT_CALIB_PATH,
        max_reproj_error_px: float = MAX_REPROJ_ERROR_PX,
        min_z_mm: float = MIN_TAG_Z_MM,
        max_z_mm: float = MAX_TAG_Z_MM,
        home_tag_ids: Optional[Collection[int]] = HOME_TAG_IDS,
        opponent_tag_ids: Optional[Collection[int]] = OPPONENT_TAG_IDS,
        backend: str = "aruco",
        corner_refine: str = "apriltag_subpix",
        quad_decimate: float = APRILTAG_QUAD_DECIMATE,
    ) -> None:
        self.dict_name = dict_name
        self.tag_size_mm = float(tag_size_mm)
        self.calibration = calibration
        self._calib_cache: dict[tuple[int, int], CameraCalibration] = {}
        self.calib_path = Path(calib_path)
        self.tag_to_fruit_offset_tag_mm = np.asarray(tag_to_fruit_offset_tag_mm, dtype=np.float64)
        self.tag_to_fruit_offset_cam_mm = np.asarray(tag_to_fruit_offset_cam_mm, dtype=np.float64)
        self.tag_to_fruit_offset_robot_mm = np.asarray(tag_to_fruit_offset_robot_mm, dtype=np.float64)
        self.arm_origin_robot_mm = arm_origin_robot_mm
        self.portrait_rotation = portrait_rotation
        self.t_cam_to_robot = (
            t_cam_to_robot if t_cam_to_robot is not None else build_cam_to_robot_matrix()
        )
        self.max_reproj_error_px = float(max_reproj_error_px)
        self.min_z_mm = float(min_z_mm)
        self.max_z_mm = float(max_z_mm)
        self.home_tag_ids = frozenset(home_tag_ids) if home_tag_ids is not None else None
        self.opponent_tag_ids = frozenset(opponent_tag_ids) if opponent_tag_ids is not None else None
        self.backend = backend
        self.corner_refine = corner_refine
        self.quad_decimate = float(quad_decimate)
        self._subpix_criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)

        self._pupil_detector = None
        if backend in ("pupil_apriltags", "auto"):
            self._pupil_detector = self._init_pupil_detector(dict_name, required=(backend == "pupil_apriltags"))

        self._dictionary = _get_aruco_dictionary(self.dict_name)
        self._params = cv2.aruco.DetectorParameters()
        if corner_refine == "subpix":
            self._params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        elif hasattr(cv2.aruco, "CORNER_REFINE_APRILTAG"):
            self._params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
        else:
            self._params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self._params.cornerRefinementWinSize = 5
        self._params.minMarkerPerimeterRate = 0.02
        if (
            self._params.cornerRefinementMethod == getattr(cv2.aruco, "CORNER_REFINE_APRILTAG", -1)
            and self.quad_decimate > 0.0
            and hasattr(self._params, "aprilTagQuadDecimate")
        ):
            self._params.aprilTagQuadDecimate = self.quad_decimate

        self._detector = (
            cv2.aruco.ArucoDetector(self._dictionary, self._params)
            if hasattr(cv2.aruco, "ArucoDetector")
            else None
        )

        # 4 góc chuẩn theo thứ tự OpenCV: Top-Left, Top-Right, Bottom-Right, Bottom-Left
        half = self.tag_size_mm / 2.0
        self._obj_points = np.array(
            [
                [-half, half, 0.0],
                [half, half, 0.0],
                [half, -half, 0.0],
                [-half, -half, 0.0],
            ],
            dtype=np.float64,
        )

    @staticmethod
    def _init_pupil_detector(dict_name: str, required: bool):
        family = _PUPIL_FAMILY_MAP.get(dict_name)
        if family is None:
            if required:
                raise ValueError(f"pupil_apriltags không hỗ trợ họ mã '{dict_name}'.")
            return None
        try:
            from pupil_apriltags import Detector  # type: ignore[import-not-found]
        except ImportError as exc:
            if required:
                raise ImportError("Chưa cài 'pupil-apriltags' trong môi trường Python.") from exc
            return None
        return Detector(families=family, nthreads=2, quad_decimate=1.0, refine_edges=1)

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

    def _extract_markers(self, gray: np.ndarray) -> list[tuple[int, np.ndarray]]:
        """Trích xuất danh sách (tag_id, corners_4x2) từ ảnh xám theo backend đã chọn."""
        if self._pupil_detector is not None:
            raw = self._pupil_detector.detect(gray)
            markers: list[tuple[int, np.ndarray]] = []
            for item in raw:
                # pupil_apriltags trả góc CCW từ Bottom-Left [BL, BR, TR, TL] -> đảo về [TL, TR, BR, BL]
                c = np.asarray(item.corners, dtype=np.float64).reshape(4, 2)[[3, 2, 1, 0]]
                markers.append((int(item.tag_id), c))
            return markers

        if self._detector is not None:
            corners_list, ids, _ = self._detector.detectMarkers(gray)
        else:
            corners_list, ids, _ = cv2.aruco.detectMarkers(
                gray, self._dictionary, parameters=self._params
            )

        if ids is None or len(ids) == 0:
            return []
        h, w = gray.shape[:2]
        markers: list[tuple[int, np.ndarray]] = []
        for marker_corners, raw_id in zip(corners_list, ids.ravel()):
            pts = np.asarray(marker_corners, dtype=np.float64).reshape(4, 2)
            if self.corner_refine == "apriltag_subpix" and h >= 10 and w >= 10:
                refined = cv2.cornerSubPix(
                    gray,
                    pts.reshape(-1, 1, 2).astype(np.float32),
                    (3, 3),
                    (-1, -1),
                    self._subpix_criteria,
                )
                pts = refined.reshape(4, 2).astype(np.float64)
            markers.append((int(raw_id), pts))
        return markers

    def _solve_tag_pose(
        self,
        corners_4x2: np.ndarray,
        calib: CameraCalibration,
    ) -> Optional[tuple[np.ndarray, np.ndarray, float]]:
        """Giải PnP vuông phẳng với SOLVEPNP_IPPE_SQUARE, kiểm tra Z, chirality và sai số."""
        img_pts = corners_4x2.astype(np.float64).reshape(-1, 1, 2)

        def _validate(rvec_raw: np.ndarray, tvec_raw: np.ndarray) -> Optional[tuple[np.ndarray, np.ndarray, float]]:
            rv = np.asarray(rvec_raw, dtype=np.float64).reshape(3, 1)
            tv = np.asarray(tvec_raw, dtype=np.float64).reshape(3)
            if not (self.min_z_mm <= tv[2] <= self.max_z_mm):
                return None
            if not _is_tag_facing_camera(rv, tv):
                return None
            err = _compute_reprojection_error(
                self._obj_points,
                corners_4x2,
                rv,
                tv,
                calib.camera_matrix,
                calib.dist_coeffs,
            )
            if err > self.max_reproj_error_px:
                return None
            return rv, tv, err

        if hasattr(cv2, "solvePnPGeneric") and hasattr(cv2, "SOLVEPNP_IPPE_SQUARE"):
            ok, rvecs, tvecs, _ = cv2.solvePnPGeneric(
                self._obj_points,
                img_pts,
                calib.camera_matrix,
                calib.dist_coeffs,
                flags=cv2.SOLVEPNP_IPPE_SQUARE,
            )
            if ok and len(rvecs) > 0:
                best: Optional[tuple[np.ndarray, np.ndarray, float]] = None
                for rvec, tvec in zip(rvecs, tvecs):
                    cand = _validate(rvec, tvec)
                    if cand is None:
                        continue
                    if best is None or cand[2] < best[2]:
                        best = cand
                if best is not None:
                    return best

        ok, rvec, tvec = cv2.solvePnP(
            self._obj_points,
            img_pts,
            calib.camera_matrix,
            calib.dist_coeffs,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )
        if not ok:
            return None
        return _validate(rvec, tvec)

    def _build_detection(
        self,
        tag_id: int,
        pts: np.ndarray,
        rvec: np.ndarray,
        tvec_mm: np.ndarray,
        reproj_err: float,
        samples_used: int = 1,
    ) -> AprilTagDetection:
        rot_mat, _ = cv2.Rodrigues(rvec)
        offset_tag_in_cam = rot_mat @ self.tag_to_fruit_offset_tag_mm
        fruit_cam = tvec_mm + offset_tag_in_cam + self.tag_to_fruit_offset_cam_mm
        fruit_robot, _ = cam_point_to_robot_and_arm(
            fruit_cam,
            t_cam_to_robot=self.t_cam_to_robot,
            arm_origin_robot_mm=self.arm_origin_robot_mm,
        )
        fruit_robot = fruit_robot + self.tag_to_fruit_offset_robot_mm
        fruit_arm = fruit_robot - np.asarray(self.arm_origin_robot_mm, dtype=np.float64)

        ik_pick = solve_arm_ik_mk2(fruit_robot, arm_origin_robot_mm=self.arm_origin_robot_mm)
        ik_lift = solve_arm_ik_mk2(
            fruit_robot + np.array([0.0, 0.0, ARM_LIFT_Z_MM], dtype=np.float64),
            arm_origin_robot_mm=self.arm_origin_robot_mm,
        )
        in_ws, radial_xy = check_arm_workspace(
            fruit_robot, arm_origin_robot_mm=self.arm_origin_robot_mm, check_z_lift=True
        )
        dist_cam = float(np.linalg.norm(fruit_cam))

        origin = classify_fruit_origin(tag_id, self.home_tag_ids, self.opponent_tag_ids)
        center = (float(np.mean(pts[:, 0])), float(np.mean(pts[:, 1])))
        ik_angles = (
            (ik_pick.theta_base_deg, ik_pick.theta_shoulder_deg, ik_pick.theta_forearm_deg)
            if ik_pick.reachable
            else None
        )

        return AprilTagDetection(
            tag_id=tag_id,
            dict_name=self.dict_name,
            corners_px=pts,
            center_px=center,
            rvec=rvec,
            tvec_mm=tvec_mm,
            fruit_cam_mm=fruit_cam,
            fruit_robot_mm=fruit_robot,
            fruit_arm_mm=fruit_arm,
            distance_cam_mm=dist_cam,
            radial_arm_xy_mm=radial_xy,
            in_workspace=in_ws,
            reproj_error_px=reproj_err,
            fruit_origin=origin,
            ik_angles_deg=ik_angles,
            lift_reachable=ik_lift.reachable,
            samples_used=samples_used,
        )

    @staticmethod
    def _sort_detections(results: list[AprilTagDetection]) -> list[AprilTagDetection]:
        results.sort(key=lambda d: (not d.in_workspace, d.fruit_origin == "opponent", d.distance_cam_mm))
        return results

    def detect(
        self,
        frame: np.ndarray,
        allowed_ids: Optional[Sequence[int]] = None,
        apply_portrait_rotation: bool = True,
    ) -> list[AprilTagDetection]:
        """Phát hiện toàn bộ AprilTag trong 1 khung hình và trả về danh sách tọa độ 3D."""
        if frame is None or frame.size == 0:
            return []

        work = rotate_frame(frame, self.portrait_rotation) if apply_portrait_rotation else frame
        h, w = work.shape[:2]
        calib = self._get_calib_for_shape(w, h)
        gray = cv2.cvtColor(work, cv2.COLOR_BGR2GRAY) if work.ndim == 3 else work

        markers = self._extract_markers(gray)
        if not markers:
            return []

        allowed_set = set(allowed_ids) if allowed_ids is not None else None
        results: list[AprilTagDetection] = []

        for tag_id, pts in markers:
            if allowed_set is not None and tag_id not in allowed_set:
                continue
            pose = self._solve_tag_pose(pts, calib)
            if pose is None:
                continue
            rvec, tvec_mm, reproj_err = pose
            results.append(
                self._build_detection(tag_id, pts, rvec, tvec_mm, reproj_err)
            )

        return self._sort_detections(results)

    def detect_multi_frame(
        self,
        frames: Sequence[np.ndarray],
        allowed_ids: Optional[Sequence[int]] = None,
        apply_portrait_rotation: bool = True,
        min_hits: Optional[int] = None,
    ) -> list[AprilTagDetection]:
        """Lọc ổn định tọa độ 3D bằng trung vị qua nhiều khung hình tĩnh liên tiếp."""
        valid_frames = [f for f in frames if f is not None and f.size > 0]
        if not valid_frames:
            return []

        required_hits = min_hits if min_hits is not None else max(1, (len(valid_frames) + 1) // 2)
        grouped: dict[int, list[AprilTagDetection]] = {}

        for frame in valid_frames:
            for det in self.detect(
                frame,
                allowed_ids=allowed_ids,
                apply_portrait_rotation=apply_portrait_rotation,
            ):
                grouped.setdefault(det.tag_id, []).append(det)

        stabilized: list[AprilTagDetection] = []
        for tag_id, group in grouped.items():
            if len(group) < required_hits:
                continue
            med_corners = np.median(np.stack([d.corners_px for d in group], axis=0), axis=0)
            med_tvec = np.median(np.stack([d.tvec_mm for d in group], axis=0), axis=0)
            best_pose = min(group, key=lambda d: d.reproj_error_px)
            med_err = float(np.median([d.reproj_error_px for d in group]))

            stabilized.append(
                self._build_detection(
                    tag_id=tag_id,
                    pts=med_corners,
                    rvec=best_pose.rvec,
                    tvec_mm=med_tvec,
                    reproj_err=med_err,
                    samples_used=len(group),
                )
            )

        return self._sort_detections(stabilized)

    def draw_detections(
        self,
        frame: np.ndarray,
        detections: Sequence[AprilTagDetection],
        draw_axes: bool = True,
    ) -> np.ndarray:
        """Vẽ khung AprilTag, trục tọa độ 3D và thông tin tọa độ Arm/IK lên frame BGR."""
        if not detections:
            return frame

        h, w = frame.shape[:2]
        calib = self._get_calib_for_shape(w, h)

        for det in detections:
            pts_int = det.corners_px.astype(np.int32).reshape((-1, 1, 2))
            if det.fruit_origin == "opponent":
                color = (0, 0, 255)
            elif det.in_workspace:
                color = (0, 255, 0)
            else:
                color = (0, 140, 255)
            cv2.polylines(frame, [pts_int], True, color, 2, cv2.LINE_AA)

            if draw_axes:
                cv2.drawFrameAxes(
                    frame,
                    calib.camera_matrix,
                    calib.dist_coeffs,
                    det.rvec,
                    det.tvec_mm.reshape(3, 1),
                    self.tag_size_mm * 0.6,
                    2,
                )

            cx, cy = int(det.center_px[0]), int(det.center_px[1])
            cv2.circle(frame, (cx, cy), 4, color, -1, cv2.LINE_AA)

            ax, ay, az = det.fruit_arm_mm
            coord_txt = f"ID:{det.tag_id} XYZ({ax:+.0f},{ay:+.0f},{az:+.0f})mm"
            if det.ik_angles_deg is not None:
                ik_txt = (
                    f"B:{det.ik_angles_deg[0]:+.1f} "
                    f"S:{det.ik_angles_deg[1]:+.1f} "
                    f"E:{det.ik_angles_deg[2]:+.1f} deg"
                )
                ik_color = (120, 240, 255)
            else:
                ik_txt = "Joint: OUT OF RANGE"
                ik_color = (0, 140, 255)

            min_x = int(np.min(det.corners_px[:, 0]))
            max_y = int(np.max(det.corners_px[:, 1]))
            tx = max(8, min(max(8, w - 255), min_x))
            base_y = min(max(24, h - 24), max_y + 18)

            for idx, (txt, col, scale) in enumerate(
                ((coord_txt, (255, 255, 255), 0.46), (ik_txt, ik_color, 0.44))
            ):
                yy = base_y + idx * 18
                cv2.putText(frame, txt, (tx, yy), cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
                cv2.putText(frame, txt, (tx, yy), cv2.FONT_HERSHEY_SIMPLEX, scale, col, 1, cv2.LINE_AA)

        return frame


def auto_detect_dictionary(
    frame: np.ndarray,
    portrait_rotation: str = CAM_PORTRAIT_ROTATION,
    dicts: Sequence[str] = SUPPORTED_APRILTAG_DICTS,
) -> dict[str, list[int]]:
    """Thử giải mã toàn bộ họ mã AprilTag hỗ trợ để nhận biết họ mã thực tế."""
    if frame is None or frame.size == 0:
        return {}

    work = rotate_frame(frame, portrait_rotation)
    gray = cv2.cvtColor(work, cv2.COLOR_BGR2GRAY) if work.ndim == 3 else work
    params = cv2.aruco.DetectorParameters()
    if hasattr(cv2.aruco, "CORNER_REFINE_APRILTAG"):
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG

    found: dict[str, list[int]] = {}
    for dict_name in dicts:
        if not hasattr(cv2.aruco, dict_name):
            continue
        dictionary = _get_aruco_dictionary(dict_name)
        if hasattr(cv2.aruco, "ArucoDetector"):
            _, ids, _ = cv2.aruco.ArucoDetector(dictionary, params).detectMarkers(gray)
        else:
            _, ids, _ = cv2.aruco.detectMarkers(gray, dictionary, parameters=params)
        if ids is not None and len(ids) > 0:
            found[dict_name] = sorted(int(v) for v in ids.ravel())
    return found


def verify_eye_to_hand(
    detection: AprilTagDetection,
    expected_robot_mm: tuple[float, float, float] | np.ndarray,
) -> tuple[np.ndarray, float]:
    """Tính vector sai số (dx, dy, dz) và sai số 3D (mm) giữa tọa độ quét và thước đo thực tế."""
    measured = np.asarray(detection.fruit_robot_mm, dtype=np.float64).reshape(3)
    expected = np.asarray(expected_robot_mm, dtype=np.float64).ravel()[:3]
    diff = measured - expected
    return diff, float(np.linalg.norm(diff))
