"""Module nhận diện thuần ArUco (Camera 1 trái cây, mặc định `DICT_4X4_100` 15x15 mm ID 10-99)
& định vị 3D Eye-to-Hand trên Raspberry Pi 4B.

Tối ưu cho OpenCV 4.10.0 (`cv2.aruco`, `CORNER_REFINE_SUBPIX`), không ghi đĩa khi chạy,
hỗ trợ cập nhật nóng cấu hình (`update_config()`) an toàn đa luồng từ Web Dashboard.
"""

from __future__ import annotations

import threading
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Collection, Optional, Sequence

import cv2
import numpy as np

from vision_config import (
    ARM_LIFT_Z_MM,
    ARM_ORIGIN_ROBOT_MM,
    ARUCO_ADAPTIVE_THRESH_MAX,
    ARUCO_CORNER_WIN_SIZE,
    ARUCO_ERROR_CORRECTION_RATE,
    ARUCO_MIN_MARKER_PERIMETER_RATE,
    ARUCO_TO_FRUIT_OFFSET_CAM_MM,
    ARUCO_TO_FRUIT_OFFSET_MARKER_MM,
    ARUCO_TO_FRUIT_OFFSET_ROBOT_MM,
    CAD_V2_PORTRAIT_ROTATION,
    CAM_PORTRAIT_ROTATION,
    DEFAULT_CALIB_PATH,
    FRUIT_ARUCO_DICT_NAME,
    FRUIT_ARUCO_SIZE_MM,
    FRUIT_MARKER_ID_MAX,
    FRUIT_MARKER_ID_MIN,
    HOME_MARKER_IDS,
    MAX_MARKER_Z_MM,
    MAX_REPROJ_ERROR_PX,
    MIN_MARKER_Z_MM,
    OPPONENT_MARKER_IDS,
    SUPPORTED_ARUCO_DICTS,
    CameraCalibration,
    build_cam_to_robot_matrix,
    cam_point_to_robot_and_arm,
    check_arm_workspace,
    classify_fruit_origin,
    load_calibration,
    rotate_frame,
    solve_arm_ik_mk2,
    validate_cam1_aruco_config,
)


def _get_aruco_dictionary(dict_name: str):
    """Lấy đối tượng Dictionary của OpenCV `cv2.aruco` theo tên."""
    if not hasattr(cv2, "aruco"):
        raise RuntimeError("OpenCV hiện tại thiếu module cv2.aruco.")
    if not hasattr(cv2.aruco, dict_name):
        raise ValueError(
            f"Họ mã ArUco '{dict_name}' không được hỗ trợ trong cv2.aruco. "
            f"Kiểm tra lại tên chuẩn như 'DICT_4X4_100'."
        )
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))


def build_aruco_detector_params(
    *,
    corner_win_size: int = ARUCO_CORNER_WIN_SIZE,
    min_marker_perimeter_rate: float = ARUCO_MIN_MARKER_PERIMETER_RATE,
    error_correction_rate: float = ARUCO_ERROR_CORRECTION_RATE,
):
    """Khởi tạo `cv2.aruco.DetectorParameters` tối ưu cho mã ArUco với tinh chỉnh góc SUBPIX."""
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    params.cornerRefinementWinSize = int(corner_win_size)
    params.cornerRefinementMaxIterations = 30
    params.cornerRefinementMinAccuracy = 0.01
    params.minMarkerPerimeterRate = float(min_marker_perimeter_rate)
    params.errorCorrectionRate = float(error_correction_rate)
    params.adaptiveThreshWinSizeMin = 3
    params.adaptiveThreshWinSizeMax = int(ARUCO_ADAPTIVE_THRESH_MAX)
    params.adaptiveThreshWinSizeStep = 4
    return params


def _build_marker_object_points(marker_size_mm: float) -> np.ndarray:
    """4 góc chuẩn theo thứ tự OpenCV: Top-Left, Top-Right, Bottom-Right, Bottom-Left."""
    half = float(marker_size_mm) / 2.0
    return np.array(
        [
            [-half, half, 0.0],
            [half, half, 0.0],
            [half, -half, 0.0],
            [-half, -half, 0.0],
        ],
        dtype=np.float64,
    )


def _compute_reprojection_error(
    obj_pts: np.ndarray,
    img_pts: np.ndarray,
    rvec: np.ndarray,
    tvec: np.ndarray,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
) -> float:
    proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, camera_matrix, dist_coeffs)
    proj = proj.reshape(-1, 2)
    target = img_pts.reshape(-1, 2)
    return float(np.sqrt(np.mean(np.sum((proj - target) ** 2, axis=1))))


def _is_marker_facing_camera(rvec: np.ndarray, tvec_3: np.ndarray) -> bool:
    """Kiểm tra chirality: trục +Z của mã phải hướng ngược về phía camera."""
    rot_mat, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64).reshape(3, 1))
    marker_z_cam = rot_mat[:, 2]
    to_cam = -np.asarray(tvec_3, dtype=np.float64).reshape(3)
    return float(np.dot(marker_z_cam, to_cam)) > 0.0


@dataclass(frozen=True)
class ArucoDetection:
    """Kết quả định vị 3D cho một mã ArUco & trái Ø80 mm gắn kèm."""

    marker_id: int
    dict_name: str
    corners_px: np.ndarray               # shape (4, 2)
    center_px: tuple[float, float]
    rvec: np.ndarray                     # shape (3, 1)
    tvec_mm: np.ndarray                  # shape (3,) trong hệ Camera OpenCV
    fruit_cam_mm: np.ndarray             # shape (3,) sau cộng offset Marker & Cam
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


class ArucoDetector:
    """Bộ giải mã thuần ArUco (Camera 1 trái cây) & ước lượng tư thế 3D `solvePnP`."""

    def __init__(
        self,
        dict_name: str = FRUIT_ARUCO_DICT_NAME,
        marker_size_mm: float = FRUIT_ARUCO_SIZE_MM,
        calibration: Optional[CameraCalibration] = None,
        aruco_to_fruit_offset_cam_mm: tuple[float, float, float] = ARUCO_TO_FRUIT_OFFSET_CAM_MM,
        portrait_rotation: str = CAM_PORTRAIT_ROTATION,
        t_cam_to_robot: Optional[np.ndarray] = None,
        *,
        aruco_to_fruit_offset_marker_mm: tuple[float, float, float] = ARUCO_TO_FRUIT_OFFSET_MARKER_MM,
        aruco_to_fruit_offset_robot_mm: tuple[float, float, float] = ARUCO_TO_FRUIT_OFFSET_ROBOT_MM,
        arm_origin_robot_mm: tuple[float, float, float] = ARM_ORIGIN_ROBOT_MM,
        calib_path: Path = DEFAULT_CALIB_PATH,
        max_reproj_error_px: float = MAX_REPROJ_ERROR_PX,
        min_z_mm: float = MIN_MARKER_Z_MM,
        max_z_mm: float = MAX_MARKER_Z_MM,
        home_marker_ids: Optional[Collection[int]] = HOME_MARKER_IDS,
        opponent_marker_ids: Optional[Collection[int]] = OPPONENT_MARKER_IDS,
        id_min: int = FRUIT_MARKER_ID_MIN,
        id_max: int = FRUIT_MARKER_ID_MAX,
        allowed_ids: Optional[Collection[int]] = None,
        corner_win_size: int = ARUCO_CORNER_WIN_SIZE,
        min_marker_perimeter_rate: float = ARUCO_MIN_MARKER_PERIMETER_RATE,
        error_correction_rate: float = ARUCO_ERROR_CORRECTION_RATE,
    ) -> None:
        self._lock = threading.RLock()
        self.calibration = calibration
        self._calib_cache: dict[tuple[int, int], CameraCalibration] = {}
        self.calib_path = Path(calib_path)
        self.aruco_to_fruit_offset_marker_mm = np.asarray(aruco_to_fruit_offset_marker_mm, dtype=np.float64)
        self.aruco_to_fruit_offset_cam_mm = np.asarray(aruco_to_fruit_offset_cam_mm, dtype=np.float64)
        self.aruco_to_fruit_offset_robot_mm = np.asarray(aruco_to_fruit_offset_robot_mm, dtype=np.float64)
        self.arm_origin_robot_mm = arm_origin_robot_mm
        self.portrait_rotation = portrait_rotation
        self.t_cam_to_robot = (
            t_cam_to_robot if t_cam_to_robot is not None else build_cam_to_robot_matrix()
        )
        self.min_z_mm = float(min_z_mm)
        self.max_z_mm = float(max_z_mm)
        self.home_marker_ids = frozenset(home_marker_ids) if home_marker_ids is not None else None
        self.opponent_marker_ids = (
            frozenset(opponent_marker_ids) if opponent_marker_ids is not None else None
        )
        self._explicit_allowed_ids: Optional[frozenset[int]] = (
            frozenset(int(v) for v in allowed_ids) if allowed_ids is not None else None
        )

        validated = validate_cam1_aruco_config(
            {
                "dict_name": dict_name,
                "marker_size_mm": marker_size_mm,
                "id_min": id_min,
                "id_max": id_max,
                "corner_win_size": corner_win_size,
                "min_marker_perimeter_rate": min_marker_perimeter_rate,
                "error_correction_rate": error_correction_rate,
                "max_reproj_error_px": max_reproj_error_px,
            }
        )
        self._apply_validated_config(validated)

    def _apply_validated_config(self, cfg: dict[str, Any]) -> None:
        dictionary = _get_aruco_dictionary(cfg["dict_name"])
        params = build_aruco_detector_params(
            corner_win_size=cfg["corner_win_size"],
            min_marker_perimeter_rate=cfg["min_marker_perimeter_rate"],
            error_correction_rate=cfg["error_correction_rate"],
        )
        detector = (
            cv2.aruco.ArucoDetector(dictionary, params)
            if hasattr(cv2.aruco, "ArucoDetector")
            else None
        )
        self.dict_name: str = str(cfg["dict_name"])
        self.marker_size_mm: float = float(cfg["marker_size_mm"])
        self.id_min: int = int(cfg["id_min"])
        self.id_max: int = int(cfg["id_max"])
        self.corner_win_size: int = int(cfg["corner_win_size"])
        self.min_marker_perimeter_rate: float = float(cfg["min_marker_perimeter_rate"])
        self.error_correction_rate: float = float(cfg["error_correction_rate"])
        self.max_reproj_error_px: float = float(cfg["max_reproj_error_px"])
        self.allowed_ids: frozenset[int] = (
            self._explicit_allowed_ids
            if self._explicit_allowed_ids is not None
            else frozenset(range(self.id_min, self.id_max + 1))
        )
        self._dictionary = dictionary
        self._params = params
        self._detector = detector
        self._obj_points = _build_marker_object_points(self.marker_size_mm)

    def get_config(self) -> dict[str, Any]:
        """Trả về bản sao cấu hình ArUco hiện hành của Camera 1."""
        with self._lock:
            return {
                "dict_name": self.dict_name,
                "marker_size_mm": self.marker_size_mm,
                "id_min": self.id_min,
                "id_max": self.id_max,
                "corner_win_size": self.corner_win_size,
                "min_marker_perimeter_rate": self.min_marker_perimeter_rate,
                "error_correction_rate": self.error_correction_rate,
                "max_reproj_error_px": self.max_reproj_error_px,
            }

    def update_config(self, cfg: dict[str, Any]) -> dict[str, Any]:
        """Validate & cập nhật nóng thông số ArUco Camera 1 (an toàn đa luồng)."""
        with self._lock:
            validated = validate_cam1_aruco_config(cfg, base=self.get_config())
            # Khi user chủ động đổi dải ID từ Dashboard, bỏ ghim explicit allowed_ids cũ
            if "id_min" in cfg or "id_max" in cfg:
                self._explicit_allowed_ids = None
            self._apply_validated_config(validated)
            return dict(validated)

    def update_extrinsics(
        self,
        t_cam_to_robot: np.ndarray,
        portrait_rotation: Optional[str] = None,
    ) -> None:
        """Cập nhật nóng ma trận ngoại tham số Camera -> Robot Base và góc xoay Portrait."""
        with self._lock:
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

    def _extract_markers_unlocked(self, gray: np.ndarray) -> list[tuple[int, np.ndarray]]:
        if self._detector is not None:
            corners_list, ids, _ = self._detector.detectMarkers(gray)
        else:
            corners_list, ids, _ = cv2.aruco.detectMarkers(
                gray, self._dictionary, parameters=self._params
            )
        if ids is None or len(ids) == 0:
            return []
        return [
            (int(raw_id), np.asarray(marker_corners, dtype=np.float64).reshape(4, 2))
            for marker_corners, raw_id in zip(corners_list, ids.ravel())
        ]

    def _extract_markers(self, gray: np.ndarray) -> list[tuple[int, np.ndarray]]:
        with self._lock:
            return self._extract_markers_unlocked(gray)

    def _solve_marker_pose_unlocked(
        self,
        corners_4x2: np.ndarray,
        calib: CameraCalibration,
        obj_points: np.ndarray,
        max_reproj_error_px: float,
    ) -> Optional[tuple[np.ndarray, np.ndarray, float]]:
        img_pts = corners_4x2.astype(np.float64).reshape(-1, 1, 2)

        def _validate(
            rvec_raw: np.ndarray, tvec_raw: np.ndarray
        ) -> Optional[tuple[np.ndarray, np.ndarray, float]]:
            rv = np.asarray(rvec_raw, dtype=np.float64).reshape(3, 1)
            tv = np.asarray(tvec_raw, dtype=np.float64).reshape(3)
            if not (self.min_z_mm <= tv[2] <= self.max_z_mm):
                return None
            if not _is_marker_facing_camera(rv, tv):
                return None
            err = _compute_reprojection_error(
                obj_points, corners_4x2, rv, tv, calib.camera_matrix, calib.dist_coeffs
            )
            if err > max_reproj_error_px:
                return None
            return rv, tv, err

        if hasattr(cv2, "solvePnPGeneric") and hasattr(cv2, "SOLVEPNP_IPPE_SQUARE"):
            ok, rvecs, tvecs, _ = cv2.solvePnPGeneric(
                obj_points,
                img_pts,
                calib.camera_matrix,
                calib.dist_coeffs,
                flags=cv2.SOLVEPNP_IPPE_SQUARE,
            )
            if ok and len(rvecs) > 0:
                best: Optional[tuple[np.ndarray, np.ndarray, float]] = None
                for rvec, tvec in zip(rvecs, tvecs):
                    cand = _validate(rvec, tvec)
                    if cand is not None and (best is None or cand[2] < best[2]):
                        best = cand
                if best is not None:
                    return best

        ok, rvec, tvec = cv2.solvePnP(
            obj_points,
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
        marker_id: int,
        pts: np.ndarray,
        rvec: np.ndarray,
        tvec_mm: np.ndarray,
        reproj_err: float,
        samples_used: int = 1,
        dict_name: Optional[str] = None,
    ) -> ArucoDetection:
        rot_mat, _ = cv2.Rodrigues(rvec)
        offset_marker_in_cam = rot_mat @ self.aruco_to_fruit_offset_marker_mm
        fruit_cam = tvec_mm + offset_marker_in_cam + self.aruco_to_fruit_offset_cam_mm
        fruit_robot, _ = cam_point_to_robot_and_arm(
            fruit_cam,
            t_cam_to_robot=self.t_cam_to_robot,
            arm_origin_robot_mm=self.arm_origin_robot_mm,
        )
        fruit_robot = fruit_robot + self.aruco_to_fruit_offset_robot_mm
        fruit_arm = fruit_robot - np.asarray(self.arm_origin_robot_mm, dtype=np.float64)

        ik_pick = solve_arm_ik_mk2(fruit_robot, arm_origin_robot_mm=self.arm_origin_robot_mm)
        ik_lift = solve_arm_ik_mk2(
            fruit_robot + np.array([0.0, 0.0, ARM_LIFT_Z_MM], dtype=np.float64),
            arm_origin_robot_mm=self.arm_origin_robot_mm,
        )
        in_ws, radial_xy = check_arm_workspace(
            fruit_robot, arm_origin_robot_mm=self.arm_origin_robot_mm, check_z_lift=True
        )
        ik_angles = (
            (ik_pick.theta_base_deg, ik_pick.theta_shoulder_deg, ik_pick.theta_forearm_deg)
            if ik_pick.reachable
            else None
        )
        return ArucoDetection(
            marker_id=int(marker_id),
            dict_name=dict_name or self.dict_name,
            corners_px=pts,
            center_px=(float(np.mean(pts[:, 0])), float(np.mean(pts[:, 1]))),
            rvec=rvec,
            tvec_mm=tvec_mm,
            fruit_cam_mm=fruit_cam,
            fruit_robot_mm=fruit_robot,
            fruit_arm_mm=fruit_arm,
            distance_cam_mm=float(np.linalg.norm(fruit_cam)),
            radial_arm_xy_mm=radial_xy,
            in_workspace=bool(in_ws),
            reproj_error_px=float(reproj_err),
            fruit_origin=classify_fruit_origin(marker_id, self.home_marker_ids, self.opponent_marker_ids),
            ik_angles_deg=ik_angles,
            lift_reachable=bool(ik_lift.reachable),
            samples_used=int(samples_used),
        )

    @staticmethod
    def _sort_detections(results: list[ArucoDetection]) -> list[ArucoDetection]:
        results.sort(key=lambda d: (not d.in_workspace, d.fruit_origin == "opponent", d.distance_cam_mm))
        return results

    def detect(
        self,
        frame: np.ndarray,
        allowed_ids: Optional[Sequence[int]] = None,
        apply_portrait_rotation: bool = True,
    ) -> list[ArucoDetection]:
        """Phát hiện toàn bộ mã ArUco trong 1 khung hình và trả về tọa độ 3D + góc IK."""
        if frame is None or frame.size == 0:
            return []

        work = rotate_frame(frame, self.portrait_rotation) if apply_portrait_rotation else frame
        h, w = work.shape[:2]
        calib = self._get_calib_for_shape(w, h)
        gray = cv2.cvtColor(work, cv2.COLOR_BGR2GRAY) if work.ndim == 3 else work

        with self._lock:
            markers = self._extract_markers_unlocked(gray)
            if not markers:
                return []
            allowed_set = set(allowed_ids) if allowed_ids is not None else self.allowed_ids
            obj_points = self._obj_points.copy()
            max_reproj = self.max_reproj_error_px
            active_dict = self.dict_name

        results: list[ArucoDetection] = []
        for marker_id, pts in markers:
            if allowed_set is not None and marker_id not in allowed_set:
                continue
            pose = self._solve_marker_pose_unlocked(pts, calib, obj_points, max_reproj)
            if pose is None:
                continue
            rvec, tvec_mm, reproj_err = pose
            results.append(
                self._build_detection(marker_id, pts, rvec, tvec_mm, reproj_err, dict_name=active_dict)
            )
        return self._sort_detections(results)

    def detect_multi_frame(
        self,
        frames: Sequence[np.ndarray],
        allowed_ids: Optional[Sequence[int]] = None,
        apply_portrait_rotation: bool = True,
        min_hits: Optional[int] = None,
    ) -> list[ArucoDetection]:
        """Lọc ổn định tọa độ 3D bằng trung vị qua nhiều khung hình tĩnh liên tiếp."""
        valid_frames = [f for f in frames if f is not None and f.size > 0]
        if not valid_frames:
            return []

        required_hits = min_hits if min_hits is not None else max(1, (len(valid_frames) + 1) // 2)
        grouped: dict[int, list[ArucoDetection]] = {}
        for frame in valid_frames:
            for det in self.detect(
                frame, allowed_ids=allowed_ids, apply_portrait_rotation=apply_portrait_rotation
            ):
                grouped.setdefault(det.marker_id, []).append(det)

        stabilized: list[ArucoDetection] = []
        for marker_id, group in grouped.items():
            if len(group) < required_hits:
                continue
            med_corners = np.median(np.stack([d.corners_px for d in group], axis=0), axis=0)
            med_tvec = np.median(np.stack([d.tvec_mm for d in group], axis=0), axis=0)
            best_pose = min(group, key=lambda d: d.reproj_error_px)
            med_err = float(np.median([d.reproj_error_px for d in group]))
            stabilized.append(
                self._build_detection(
                    marker_id=marker_id,
                    pts=med_corners,
                    rvec=best_pose.rvec,
                    tvec_mm=med_tvec,
                    reproj_err=med_err,
                    samples_used=len(group),
                    dict_name=best_pose.dict_name,
                )
            )
        return self._sort_detections(stabilized)

    def draw_detections(
        self,
        frame: np.ndarray,
        detections: Sequence[ArucoDetection],
        draw_axes: bool = True,
    ) -> np.ndarray:
        """Vẽ khung ArUco, trục 3D và tọa độ Arm/IK ngay dưới mã."""
        if not detections:
            return frame

        h, w = frame.shape[:2]
        calib = self._get_calib_for_shape(w, h)
        with self._lock:
            axis_len = self.marker_size_mm * 0.6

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
                    axis_len,
                    2,
                )

            cx, cy = int(det.center_px[0]), int(det.center_px[1])
            cv2.circle(frame, (cx, cy), 4, color, -1, cv2.LINE_AA)

            ax, ay, az = det.fruit_arm_mm
            coord_txt = f"ID:{det.marker_id} XYZ({ax:+.0f},{ay:+.0f},{az:+.0f})mm"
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

            tx = max(8, min(max(8, w - 255), int(np.min(det.corners_px[:, 0]))))
            base_y = min(max(24, h - 24), int(np.max(det.corners_px[:, 1])) + 18)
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
    dicts: Sequence[str] = SUPPORTED_ARUCO_DICTS,
) -> dict[str, list[int]]:
    """Thử giải mã toàn bộ họ mã ArUco hỗ trợ để nhận biết họ mã thực tế."""
    if frame is None or frame.size == 0:
        return {}

    work = rotate_frame(frame, portrait_rotation)
    gray = cv2.cvtColor(work, cv2.COLOR_BGR2GRAY) if work.ndim == 3 else work
    params = build_aruco_detector_params()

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
    detection: ArucoDetection,
    expected_robot_mm: tuple[float, float, float] | np.ndarray,
) -> tuple[np.ndarray, float]:
    """Tính vector sai số (dx, dy, dz) và sai số 3D (mm) giữa tọa độ quét và thước đo thực tế."""
    measured = np.asarray(detection.fruit_robot_mm, dtype=np.float64).reshape(3)
    expected = np.asarray(expected_robot_mm, dtype=np.float64).ravel()[:3]
    diff = measured - expected
    return diff, float(np.linalg.norm(diff))
