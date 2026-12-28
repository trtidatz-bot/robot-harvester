"""Pipeline quét trái cốt lõi Ý tưởng 1 v2 (YOLO + OpenCV + 3-Point Motion-Stereo).

Kiến trúc:
1. YOLO Smart 2-Crop ROI (`ncnn` -> `onnxruntime` -> `cv2.dnn`) giữ chi tiết trái 30–40 mm.
2. OpenCV tinh chỉnh tâm trong bbox (khử điểm lóa bóng & lá thông) + ROI ArUco kiểm chéo.
3. Half-Period Burst (`2–3` khung cách `~350 ms`) lấy trung vị tâm `(u, v)` khử đung đưa dây treo.
4. 3-Point Forward-Only Motion-Stereo (`-150 -> 0 -> +150 mm`) + IMU Short-Window Zero-Bias
   Derotation từ gói `0x24 MSG_STEP_DONE` (`ΔY 0.1 mm`, `Δyaw 0.01°`, `Δpitch/Δroll 0.1°`).
5. Ghép cặp Hungarian (thuần NumPy, không cần SciPy) + cổng lọc Epipolar + Hình trụ tán cây +
   kích thước biểu kiến class trái + giải DLT SVD đa góc (`stereo_3v` / `stereo_2v`).
6. Điểm ngắm Class-Aware (mặc định `fruit`, tương thích ngược `pumpkin`/`persimmon`/`mango`/`bell_pepper`) + kiểm tra kéo xiên tách nam châm
   + xếp hạng thứ tự hái cứng: `in_workspace -> DƯỚI -> TRÊN (Z tăng) -> NGOÀI -> TRONG (X tăng)`.
"""

from __future__ import annotations

import math
import threading
import time
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Optional, Sequence

import cv2
import numpy as np

from aruco_detector import ArucoDetector
from fruit_detector import (
    FruitDetection,
    FruitDetector,
    OnnxYoloFruitDetector,
    refine_fruit_centroid_opencv,
    track_fruits_opencv_roi,
)
from uart_health import StepDoneFlags, StepDonePayload
from vision_config import (
    ARM_ORIGIN_ROBOT_MM,
    ARM_Z_MAX_ROBOT_MM,
    ARM_Z_MIN_ROBOT_MM,
    ARUCO_STEREO_DEPTH_VERIFY_TOL_MM,
    DEFAULT_CALIB_PATH,
    FRUIT_CLASS_SPECS,
    FRUIT_DETACH_DELTA_R_MM,
    FRUIT_DETACH_DELTA_Z_MM,
    FRUIT_SAMPLE_CLASSES,
    TREE_CANOPY_RADIUS_MM,
    TREE_CENTER_X_ROBOT_MM,
    CameraCalibration,
    camera_pose_to_matrix,
    check_clamshell_detach_workspace,
    load_calibration,
    load_camera_pose_config,
    rotate_frame,
    solve_arm_ik_mk2,
)

_DEFAULT_CLASS_SPEC: dict[str, float] = {
    "width_mm": 35.0,
    "height_mm": 35.0,
    "stem_top_offset_mm": 17.5,
    "z_aim_offset_mm": -3.0,
}

_COLOR_CLASS_ALIASES: dict[str, str] = {
    "red": "persimmon",
    "yellow": "mango",
    "orange": "pumpkin",
}


def normalize_fruit_class(raw_name: str) -> str:
    """Chuẩn hóa tên lớp trái (mặc định `fruit`, tương thích ngược `red`/`yellow`/`orange`)."""
    key = str(raw_name).strip().lower()
    return _COLOR_CLASS_ALIASES.get(key, key)


def get_fruit_class_spec(fruit_class: str) -> dict[str, float]:
    norm = normalize_fruit_class(fruit_class)
    return dict(FRUIT_CLASS_SPECS.get(norm, _DEFAULT_CLASS_SPEC))


@dataclass(frozen=True)
class Fruit2DObservation:
    """Quan sát 2D của một trái sau bước YOLO + tinh chỉnh tâm OpenCV + kiểm chéo ArUco ROI."""

    fruit_class: str
    confidence: float
    center_px: tuple[float, float]
    bbox_xywh: tuple[int, int, int, int]
    radius_px: float
    refined_by_opencv: bool = False
    aruco_id: Optional[int] = None
    aruco_depth_mm: Optional[float] = None


@dataclass(frozen=True)
class StereoViewSnapshot:
    """Dữ liệu tổng hợp của 1 vị trí dừng chụp (sau khi gộp Half-Period Burst)."""

    view_idx: int
    frame_shape: tuple[int, int]  # (height, width)
    detections_2d: tuple[Fruit2DObservation, ...]
    step_from_prev: Optional[StepDonePayload] = None
    timestamp: float = 0.0


@dataclass(frozen=True)
class ScannedFruit3D:
    """Mục tiêu trái 3D hoàn chỉnh đầu ra của pipeline quét trái."""

    target_id: str
    fruit_class: str
    confidence: float
    marker_id: Optional[int]
    depth_source: str  # "stereo_3v" | "stereo_2v" | "aruco_roi" | "apparent_size"
    views_used: int
    reproj_error_px: float
    aruco_verified: bool
    fruit_cam_mm: np.ndarray
    fruit_robot_mm: np.ndarray
    fruit_arm_mm: np.ndarray
    aim_robot_mm: np.ndarray
    aim_arm_mm: np.ndarray
    distance_cam_mm: float
    radial_arm_xy_mm: float
    in_workspace: bool
    detach_reachable: bool
    detach_vector_rz_mm: tuple[float, float]
    ik_angles_deg: Optional[tuple[float, float, float]]
    center_px_last_view: tuple[float, float]
    bbox_last_view: tuple[int, int, int, int]
    pick_order: int = 0


def scanned_fruit_to_dict(t: ScannedFruit3D) -> dict[str, Any]:
    """Chuyển `ScannedFruit3D` thành dictionary JSON cho API Web Dashboard / FSM."""
    return {
        "target_id": t.target_id,
        "pick_order": int(t.pick_order),
        "fruit_class": t.fruit_class,
        "confidence": round(float(t.confidence), 3),
        "marker_id": int(t.marker_id) if t.marker_id is not None else None,
        "depth_source": t.depth_source,
        "views_used": int(t.views_used),
        "reproj_error_px": round(float(t.reproj_error_px), 3),
        "aruco_verified": bool(t.aruco_verified),
        "fruit_cam_mm": [round(float(v), 2) for v in t.fruit_cam_mm],
        "fruit_robot_mm": [round(float(v), 2) for v in t.fruit_robot_mm],
        "fruit_arm_mm": [round(float(v), 2) for v in t.fruit_arm_mm],
        "aim_robot_mm": [round(float(v), 2) for v in t.aim_robot_mm],
        "aim_arm_mm": [round(float(v), 2) for v in t.aim_arm_mm],
        "distance_cam_mm": round(float(t.distance_cam_mm), 2),
        "radial_arm_xy_mm": round(float(t.radial_arm_xy_mm), 2),
        "in_workspace": bool(t.in_workspace),
        "detach_reachable": bool(t.detach_reachable),
        "detach_vector_rz_mm": [round(float(t.detach_vector_rz_mm[0]), 1), round(float(t.detach_vector_rz_mm[1]), 1)],
        "ik_angles_deg": (
            [round(float(v), 2) for v in t.ik_angles_deg] if t.ik_angles_deg is not None else None
        ),
        "center_px": [round(float(t.center_px_last_view[0]), 1), round(float(t.center_px_last_view[1]), 1)],
        "bbox_xywh": [int(v) for v in t.bbox_last_view],
    }


def _rot_zyx(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    r, p, y = np.radians([float(roll_deg), float(pitch_deg), float(yaw_deg)])
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return rz @ ry @ rx


def _step_to_robot_prev_from_curr(step_done: StepDonePayload) -> np.ndarray:
    """Ma trận T_{R_{k-1} <- R_k} đưa điểm từ hệ Robot vị trí k về vị trí k-1.

    Khi xe tiến dọc ray `+ΔY`, gốc mới `O_k` nằm tại `(0, +ΔY, 0)` trong hệ `R_{k-1}`.
    """
    dy_mm = float(step_done.delta_y_mm_x10) / 10.0
    d_yaw = float(step_done.delta_yaw_deg_x100) / 100.0
    d_pitch = float(step_done.delta_pitch_deg_x10) / 10.0
    d_roll = float(step_done.delta_roll_deg_x10) / 10.0

    t_mat = np.eye(4, dtype=np.float64)
    t_mat[:3, :3] = _rot_zyx(d_roll, d_pitch, d_yaw)
    t_mat[:3, 3] = np.array([0.0, dy_mm, 0.0], dtype=np.float64)
    return t_mat


def build_cam_relative_pose(
    step_done: StepDonePayload,
    t_cam_to_robot: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """Dựng phép biến đổi (R, t) sao cho `P_{C_k} = R @ P_{C_{k-1}} + t`."""
    t_rc = np.asarray(t_cam_to_robot, dtype=np.float64).reshape(4, 4)
    t_cr = np.linalg.inv(t_rc)
    t_rprev_rcurr = _step_to_robot_prev_from_curr(step_done)
    t_rcurr_rprev = np.linalg.inv(t_rprev_rcurr)
    t_cc = t_cr @ t_rcurr_rprev @ t_rc
    return t_cc[:3, :3].copy(), t_cc[:3, 3].copy()


def compose_view_poses(
    steps: Sequence[Optional[StepDonePayload]],
    t_cam_to_robot: np.ndarray,
) -> list[np.ndarray]:
    """Chuỗi hóa danh sách `T_{C_i <- W}` với thế giới `W` là hệ Robot ở vị trí DỪNG CUỐI CÙNG."""
    n = len(steps)
    if n == 0:
        return []
    t_rc = np.asarray(t_cam_to_robot, dtype=np.float64).reshape(4, 4)
    t_cr = np.linalg.inv(t_rc)

    # Tính T_{R_i <- R_{n-1}} ngược từ vị trí cuối về đầu
    t_ri_from_last: list[np.ndarray] = [np.eye(4, dtype=np.float64) for _ in range(n)]
    for i in range(n - 2, -1, -1):
        step_next = steps[i + 1]
        if step_next is None:
            t_ri_from_last[i] = t_ri_from_last[i + 1].copy()
        else:
            t_rprev_rcurr = _step_to_robot_prev_from_curr(step_next)
            # P_{R_i} = T_{R_i <- R_{i+1}} @ P_{R_{i+1}}
            t_ri_from_last[i] = t_rprev_rcurr @ t_ri_from_last[i + 1]

    return [t_cr @ t_ri_from_last[i] for i in range(n)]


def _undistort_to_norm_xy(u_px: float, v_px: float, calib: CameraCalibration) -> np.ndarray:
    dist = np.asarray(calib.dist_coeffs, dtype=np.float64).ravel()
    if dist.size == 0 or not np.any(np.abs(dist) > 1e-12):
        fx = float(calib.camera_matrix[0, 0])
        fy = float(calib.camera_matrix[1, 1])
        cx = float(calib.camera_matrix[0, 2])
        cy = float(calib.camera_matrix[1, 2])
        return np.array([(float(u_px) - cx) / fx, (float(v_px) - cy) / fy], dtype=np.float64)

    pts = np.array([[[float(u_px), float(v_px)]]], dtype=np.float64)
    undist = cv2.undistortPoints(pts, calib.camera_matrix, dist)
    xy = undist.reshape(2)
    return np.array([float(xy[0]), float(xy[1])], dtype=np.float64)


def _skew(v: np.ndarray) -> np.ndarray:
    x, y, z = float(v[0]), float(v[1]), float(v[2])
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]], dtype=np.float64)


def symmetric_epipolar_distance_px(
    uv_i: tuple[float, float],
    uv_j: tuple[float, float],
    t_ci_from_w: np.ndarray,
    t_cj_from_w: np.ndarray,
    calib: CameraCalibration,
) -> float:
    """Tính khoảng cách epipolar đối xứng (px) giữa 2 quan sát trên 2 góc nhìn."""
    t_ji = t_cj_from_w @ np.linalg.inv(t_ci_from_w)
    r_ji = t_ji[:3, :3]
    t_vec = t_ji[:3, 3]
    t_norm = float(np.linalg.norm(t_vec))
    if t_norm < 1e-3:
        return 1e9

    e_mat = _skew(t_vec) @ r_ji
    k_inv = np.linalg.inv(calib.camera_matrix)
    f_mat = k_inv.T @ e_mat @ k_inv

    ni = _undistort_to_norm_xy(uv_i[0], uv_i[1], calib)
    nj = _undistort_to_norm_xy(uv_j[0], uv_j[1], calib)
    xi = calib.camera_matrix @ np.array([ni[0], ni[1], 1.0], dtype=np.float64)
    xj = calib.camera_matrix @ np.array([nj[0], nj[1], 1.0], dtype=np.float64)

    lj = f_mat @ xi
    li = f_mat.T @ xj
    dj = abs(float(np.dot(lj, xj))) / max(1e-9, math.hypot(float(lj[0]), float(lj[1])))
    di = abs(float(np.dot(li, xi))) / max(1e-9, math.hypot(float(li[0]), float(li[1])))
    return 0.5 * (di + dj)


def triangulate_multi_view_dlt(
    obs_uv_list: Sequence[tuple[float, float]],
    t_ci_from_w_list: Sequence[np.ndarray],
    calib: CameraCalibration,
) -> tuple[Optional[np.ndarray], float]:
    """Giải tam giác tuyến tính DLT SVD cho >= 2 góc nhìn, trả về `(P_world_3d, mean_reproj_px)`."""
    if len(obs_uv_list) < 2 or len(obs_uv_list) != len(t_ci_from_w_list):
        return None, 1e9

    rows: list[np.ndarray] = []
    norm_pts: list[np.ndarray] = []
    for (u, v), t_cw in zip(obs_uv_list, t_ci_from_w_list):
        nx, ny = _undistort_to_norm_xy(u, v, calib)
        norm_pts.append(np.array([nx, ny], dtype=np.float64))
        p_mat = t_cw[:3, :]  # Normalized projection matrix [R | t]
        rows.append(nx * p_mat[2, :] - p_mat[0, :])
        rows.append(ny * p_mat[2, :] - p_mat[1, :])

    a_mat = np.vstack(rows)
    _, _, vt = np.linalg.svd(a_mat)
    x_h = vt[-1]
    if abs(float(x_h[3])) < 1e-9:
        return None, 1e9
    p_world = x_h[:3] / float(x_h[3])
    if not np.all(np.isfinite(p_world)):
        return None, 1e9

    # Kiểm tra chirality (Z_cam > 0 ở tất cả góc nhìn) và tính sai số chiếu ngược
    fx = float(calib.camera_matrix[0, 0])
    fy = float(calib.camera_matrix[1, 1])
    errs: list[float] = []
    for (nx, ny), t_cw in zip(norm_pts, t_ci_from_w_list):
        p_cam = t_cw[:3, :3] @ p_world + t_cw[:3, 3]
        if float(p_cam[2]) <= 10.0:
            return None, 1e9
        px_u = float(p_cam[0] / p_cam[2])
        px_v = float(p_cam[1] / p_cam[2])
        errs.append(math.hypot((px_u - nx) * fx, (px_v - ny) * fy))

    return p_world, float(np.mean(errs))


def solve_linear_assignment_min_cost(cost_matrix: np.ndarray, max_cost: float = 1e6) -> list[tuple[int, int]]:
    """Thuật toán Hungarian (Kuhn-Munkres) thuần NumPy cho ma trận chi phí chữ nhật nhỏ."""
    c_in = np.asarray(cost_matrix, dtype=np.float64)
    if c_in.ndim != 2 or c_in.size == 0:
        return []
    n_rows, n_cols = c_in.shape
    transposed = False
    mat = c_in.copy()
    if n_rows > n_cols:
        mat = mat.T
        n_rows, n_cols = mat.shape
        transposed = True

    u = np.zeros(n_rows + 1, dtype=np.float64)
    v = np.zeros(n_cols + 1, dtype=np.float64)
    p = np.zeros(n_cols + 1, dtype=np.int32)
    way = np.zeros(n_cols + 1, dtype=np.int32)

    for i in range(1, n_rows + 1):
        p[0] = i
        j0 = 0
        minv = np.full(n_cols + 1, np.inf, dtype=np.float64)
        used = np.zeros(n_cols + 1, dtype=bool)
        while True:
            used[j0] = True
            i0 = int(p[j0])
            delta = np.inf
            j1 = 0
            for j in range(1, n_cols + 1):
                if not used[j]:
                    cur = float(mat[i0 - 1, j - 1]) - float(u[i0]) - float(v[j])
                    if cur < float(minv[j]):
                        minv[j] = cur
                        way[j] = j0
                    if float(minv[j]) < delta:
                        delta = float(minv[j])
                        j1 = j
            for j in range(0, n_cols + 1):
                if used[j]:
                    u[int(p[j])] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if int(p[j0]) == 0:
                break
        while True:
            j1 = int(way[j0])
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break

    pairs: list[tuple[int, int]] = []
    for j in range(1, n_cols + 1):
        i = int(p[j])
        if i <= 0:
            continue
        row_idx, col_idx = (j - 1, i - 1) if transposed else (i - 1, j - 1)
        if float(c_in[row_idx, col_idx]) < float(max_cost):
            pairs.append((row_idx, col_idx))
    pairs.sort()
    return pairs


def fuse_burst_detections(
    burst_obs_lists: Sequence[Sequence[Fruit2DObservation]],
    max_match_px: float = 35.0,
) -> list[Fruit2DObservation]:
    """Gộp `2–3` khung Half-Period Burst bằng trung vị tâm `(u, v)` để khử đung đưa dây treo."""
    non_empty = [list(obs) for obs in burst_obs_lists if obs]
    if not non_empty:
        return []
    if len(non_empty) == 1:
        return list(non_empty[0])

    clusters: list[list[Fruit2DObservation]] = [[obs] for obs in non_empty[0]]
    for obs_list in non_empty[1:]:
        used_clusters: set[int] = set()
        for obs in obs_list:
            best_idx = -1
            best_dist = float(max_match_px)
            for c_idx, cl in enumerate(clusters):
                if c_idx in used_clusters:
                    continue
                if cl[0].fruit_class != obs.fruit_class:
                    continue
                med_u = float(np.median([x.center_px[0] for x in cl]))
                med_v = float(np.median([x.center_px[1] for x in cl]))
                dist = math.hypot(obs.center_px[0] - med_u, obs.center_px[1] - med_v)
                if dist <= best_dist:
                    best_dist = dist
                    best_idx = c_idx
            if best_idx >= 0:
                clusters[best_idx].append(obs)
                used_clusters.add(best_idx)
            else:
                clusters.append([obs])

    fused: list[Fruit2DObservation] = []
    min_hits = max(1, (len(burst_obs_lists) + 1) // 2)
    for cl in clusters:
        if len(cl) < min_hits and len(burst_obs_lists) >= 2:
            continue
        med_u = float(np.median([x.center_px[0] for x in cl]))
        med_v = float(np.median([x.center_px[1] for x in cl]))
        med_r = float(np.median([x.radius_px for x in cl]))
        med_conf = float(np.median([x.confidence for x in cl]))
        med_bbox = tuple(int(round(float(np.median([x.bbox_xywh[k] for x in cl])))) for k in range(4))
        aruco_ids = [x.aruco_id for x in cl if x.aruco_id is not None]
        aruco_depths = [x.aruco_depth_mm for x in cl if x.aruco_depth_mm is not None]
        best_id = max(set(aruco_ids), key=aruco_ids.count) if aruco_ids else None
        med_aruco_z = float(np.median(aruco_depths)) if aruco_depths else None
        fused.append(
            Fruit2DObservation(
                fruit_class=cl[0].fruit_class,
                confidence=med_conf,
                center_px=(med_u, med_v),
                bbox_xywh=(med_bbox[0], med_bbox[1], med_bbox[2], med_bbox[3]),
                radius_px=med_r,
                refined_by_opencv=any(x.refined_by_opencv for x in cl),
                aruco_id=best_id,
                aruco_depth_mm=med_aruco_z,
            )
        )
    return fused


def detect_aruco_in_fruit_roi(
    frame: np.ndarray,
    bbox_xywh: tuple[int, int, int, int],
    aruco_detector: Optional[ArucoDetector],
    roi_scale: float = 1.8,
) -> tuple[Optional[int], Optional[float]]:
    """Quét `cv2.aruco` chỉ trên vùng ROI mở rộng quanh bbox trái YOLO (nhanh & tránh nhiễu tuyết)."""
    if aruco_detector is None or frame is None or frame.size == 0:
        return None, None
    h, w = frame.shape[:2]
    bx, by, bw, bh = [int(v) for v in bbox_xywh]
    cx, cy = bx + bw * 0.5, by + bh * 0.5
    half_w = max(56.0, bw * float(roi_scale) * 0.75)
    half_h = max(80.0, bh * float(roi_scale) * 1.0)
    # Ưu tiên mở rộng mạnh lên phía trên (~3.15*bh) vì thẻ nằm trên dây xanh 30-50 mm + khớp nam châm
    x0 = max(0, int(round(cx - half_w)))
    x1 = min(w, int(round(cx + half_w)))
    y0 = max(0, int(round(cy - half_h * 1.75)))
    y1 = min(h, int(round(cy + half_h * 0.65)))
    if (x1 - x0) < 24 or (y1 - y0) < 24:
        return None, None

    roi = frame[y0:y1, x0:x1]
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY) if roi.ndim == 3 else roi
    markers = aruco_detector._extract_markers(gray)
    if not markers:
        return None, None

    calib = aruco_detector._get_calib_for_shape(w, h)
    best: Optional[tuple[float, int, float]] = None
    for mid, pts_roi in markers:
        if aruco_detector.allowed_ids is not None and mid not in aruco_detector.allowed_ids:
            continue
        pts_full = pts_roi + np.array([float(x0), float(y0)], dtype=np.float64)
        pose = aruco_detector._solve_marker_pose_unlocked(
            pts_full, calib, aruco_detector._obj_points, aruco_detector.max_reproj_error_px
        )
        if pose is None:
            continue
        _rvec, tvec_mm, reproj_err = pose
        if best is None or reproj_err < best[0]:
            best = (float(reproj_err), int(mid), float(tvec_mm[2]))
    if best is None:
        return None, None
    return best[1], best[2]


def _check_point_in_tree_cylinder(
    p_robot: np.ndarray,
    tree_center_xy_mm: tuple[float, float] = (TREE_CENTER_X_ROBOT_MM, 0.0),
    canopy_radius_mm: float = TREE_CANOPY_RADIUS_MM,
) -> bool:
    px, py, pz = float(p_robot[0]), float(p_robot[1]), float(p_robot[2])
    if px <= 150.0 or not (ARM_Z_MIN_ROBOT_MM - 40.0 <= pz <= ARM_Z_MAX_ROBOT_MM + 40.0):
        return False
    dist_tree = math.hypot(px - float(tree_center_xy_mm[0]), py - float(tree_center_xy_mm[1]))
    return dist_tree <= float(canopy_radius_mm)


def _check_apparent_size(
    radius_px: float,
    z_cam_mm: float,
    calib: CameraCalibration,
    fruit_class: str,
    tol_ratio: float = 0.55,
) -> bool:
    spec = get_fruit_class_spec(fruit_class)
    fx = float(calib.camera_matrix[0, 0])
    est_diam_mm = (2.0 * float(radius_px) * float(z_cam_mm)) / max(1e-6, fx)
    lo = min(spec["width_mm"], spec["height_mm"]) * (1.0 - tol_ratio)
    hi = max(spec["width_mm"], spec["height_mm"]) * (1.0 + tol_ratio)
    return lo <= est_diam_mm <= hi


def _build_scanned_target(
    target_id: str,
    fruit_class: str,
    confidence: float,
    marker_id: Optional[int],
    depth_source: str,
    views_used: int,
    reproj_error_px: float,
    aruco_verified: bool,
    p_robot: np.ndarray,
    t_cam_to_robot: np.ndarray,
    center_px: tuple[float, float],
    bbox_xywh: tuple[int, int, int, int],
    arm_origin_robot_mm: tuple[float, float, float] = ARM_ORIGIN_ROBOT_MM,
) -> ScannedFruit3D:
    t_cr = np.linalg.inv(np.asarray(t_cam_to_robot, dtype=np.float64).reshape(4, 4))
    p_h = np.array([float(p_robot[0]), float(p_robot[1]), float(p_robot[2]), 1.0], dtype=np.float64)
    p_cam = (t_cr @ p_h)[:3]
    p_arm = np.asarray(p_robot, dtype=np.float64) - np.asarray(arm_origin_robot_mm, dtype=np.float64)

    spec = get_fruit_class_spec(fruit_class)
    aim_robot = np.array(
        [float(p_robot[0]), float(p_robot[1]), float(p_robot[2]) + float(spec["z_aim_offset_mm"])],
        dtype=np.float64,
    )
    aim_arm = aim_robot - np.asarray(arm_origin_robot_mm, dtype=np.float64)

    ik_sol = solve_arm_ik_mk2(aim_robot, arm_origin_robot_mm=arm_origin_robot_mm)
    detach_ok, radial_xy, detach_rz = check_clamshell_detach_workspace(
        aim_robot,
        delta_r_mm=FRUIT_DETACH_DELTA_R_MM,
        delta_z_mm=FRUIT_DETACH_DELTA_Z_MM,
        arm_origin_robot_mm=arm_origin_robot_mm,
    )
    ik_angles = (
        (ik_sol.theta_base_deg, ik_sol.theta_shoulder_deg, ik_sol.theta_forearm_deg)
        if ik_sol.reachable
        else None
    )
    return ScannedFruit3D(
        target_id=target_id,
        fruit_class=normalize_fruit_class(fruit_class),
        confidence=float(confidence),
        marker_id=marker_id,
        depth_source=depth_source,
        views_used=int(views_used),
        reproj_error_px=float(reproj_error_px),
        aruco_verified=bool(aruco_verified),
        fruit_cam_mm=p_cam,
        fruit_robot_mm=np.asarray(p_robot, dtype=np.float64),
        fruit_arm_mm=p_arm,
        aim_robot_mm=aim_robot,
        aim_arm_mm=aim_arm,
        distance_cam_mm=float(np.linalg.norm(p_cam)),
        radial_arm_xy_mm=float(radial_xy),
        in_workspace=bool(ik_sol.reachable),
        detach_reachable=bool(detach_ok),
        detach_vector_rz_mm=detach_rz,
        ik_angles_deg=ik_angles,
        center_px_last_view=center_px,
        bbox_last_view=bbox_xywh,
        pick_order=0,
    )


def rank_scanned_fruits(targets: Sequence[ScannedFruit3D]) -> list[ScannedFruit3D]:
    """Xếp hạng thứ tự hái cứng: `in_workspace -> DƯỚI -> TRÊN (Z tăng) -> NGOÀI -> TRONG (X tăng)`."""
    ordered = sorted(
        targets,
        key=lambda t: (
            not (t.in_workspace and t.detach_reachable),
            not t.in_workspace,
            round(float(t.aim_robot_mm[2]), 1),
            round(float(t.aim_robot_mm[0]), 1),
            -float(t.confidence),
        ),
    )
    result: list[ScannedFruit3D] = []
    for idx, item in enumerate(ordered, start=1):
        result.append(
            ScannedFruit3D(
                **{**item.__dict__, "pick_order": idx}
            )
        )
    return result


def triangulate_stereo_views(
    views: Sequence[StereoViewSnapshot],
    calib: CameraCalibration,
    t_cam_to_robot: np.ndarray,
    *,
    max_epipolar_px: float = 22.0,
    max_reproj_px: float = 12.0,
    tree_center_xy_mm: tuple[float, float] = (TREE_CENTER_X_ROBOT_MM, 0.0),
    canopy_radius_mm: float = TREE_CANOPY_RADIUS_MM,
    enforce_tree_cylinder: bool = True,
    arm_origin_robot_mm: tuple[float, float, float] = ARM_ORIGIN_ROBOT_MM,
) -> list[ScannedFruit3D]:
    """Ghép cặp Hungarian đa góc (`2` hoặc `3` điểm chỉ tiến) & giải DLT SVD 3D."""
    n_views = len(views)
    if n_views < 2:
        return []

    steps = [v.step_from_prev for v in views]
    t_cw_list = compose_view_poses(steps, t_cam_to_robot)

    # Bỏ qua bước có cờ SLIP_SKEW_WARN để tránh làm hỏng chuỗi ghép cặp
    valid_pairs: list[tuple[int, int]] = []
    for i in range(n_views - 1):
        step_next = steps[i + 1]
        if step_next is None:
            continue
        if int(step_next.status_flags) & int(StepDoneFlags.SLIP_SKEW_WARN):
            continue
        valid_pairs.append((i, i + 1))

    # Nếu cặp kề bị skip nhưng có >= 3 góc và có thể nối trực tiếp (0, 2) bằng tổng quãng sạch -> không nối bước trượt
    if not valid_pairs:
        return []

    def _pair_cost(view_a_idx: int, view_b_idx: int, obs_a: Fruit2DObservation, obs_b: Fruit2DObservation) -> float:
        if normalize_fruit_class(obs_a.fruit_class) != normalize_fruit_class(obs_b.fruit_class):
            return 1e9
        d_epi = symmetric_epipolar_distance_px(
            obs_a.center_px, obs_b.center_px, t_cw_list[view_a_idx], t_cw_list[view_b_idx], calib
        )
        if d_epi > float(max_epipolar_px):
            return 1e9
        p_w, reproj = triangulate_multi_view_dlt(
            [obs_a.center_px, obs_b.center_px],
            [t_cw_list[view_a_idx], t_cw_list[view_b_idx]],
            calib,
        )
        if p_w is None or reproj > float(max_reproj_px):
            return 1e9
        if enforce_tree_cylinder and not _check_point_in_tree_cylinder(p_w, tree_center_xy_mm, canopy_radius_mm):
            return 1e9

        p_cam_b = t_cw_list[view_b_idx][:3, :3] @ p_w + t_cw_list[view_b_idx][:3, 3]
        if not _check_apparent_size(obs_b.radius_px, float(p_cam_b[2]), calib, obs_b.fruit_class):
            return 1e9

        if obs_a.aruco_id is not None and obs_b.aruco_id is not None and obs_a.aruco_id != obs_b.aruco_id:
            return 1e9

        size_pen = abs(obs_a.radius_px - obs_b.radius_px) / max(1.0, max(obs_a.radius_px, obs_b.radius_px))
        return d_epi + 1.5 * reproj + 10.0 * size_pen

    # Xây track nối qua các cặp hợp lệ
    node_to_track: dict[tuple[int, int], int] = {}
    tracks: list[dict[int, int]] = []  # list of {view_idx: obs_idx}

    for i, j in valid_pairs:
        obs_i = views[i].detections_2d
        obs_j = views[j].detections_2d
        if not obs_i or not obs_j:
            continue
        cost = np.full((len(obs_i), len(obs_j)), 1e9, dtype=np.float64)
        for a, oa in enumerate(obs_i):
            for b, ob in enumerate(obs_j):
                cost[a, b] = _pair_cost(i, j, oa, ob)
        matches = solve_linear_assignment_min_cost(cost, max_cost=1e6)
        for a, b in matches:
            key_a = (i, a)
            key_b = (j, b)
            if key_a in node_to_track:
                tid = node_to_track[key_a]
                if j not in tracks[tid]:
                    tracks[tid][j] = b
                    node_to_track[key_b] = tid
            else:
                tid = len(tracks)
                tracks.append({i: a, j: b})
                node_to_track[key_a] = tid
                node_to_track[key_b] = tid

    # Giải lại DLT SVD đa góc cho mỗi track
    results: list[ScannedFruit3D] = []
    for idx, tr in enumerate(tracks):
        v_indices = sorted(tr.keys())
        if len(v_indices) < 2:
            continue
        uv_list = [views[vi].detections_2d[tr[vi]].center_px for vi in v_indices]
        pose_list = [t_cw_list[vi] for vi in v_indices]
        p_robot, reproj_px = triangulate_multi_view_dlt(uv_list, pose_list, calib)
        if p_robot is None or reproj_px > float(max_reproj_px):
            continue
        if enforce_tree_cylinder and not _check_point_in_tree_cylinder(p_robot, tree_center_xy_mm, canopy_radius_mm):
            continue

        obs_seq = [views[vi].detections_2d[tr[vi]] for vi in v_indices]
        last_obs = obs_seq[-1]
        fruit_class = normalize_fruit_class(last_obs.fruit_class)
        avg_conf = float(np.mean([o.confidence for o in obs_seq]))

        aruco_ids = [o.aruco_id for o in obs_seq if o.aruco_id is not None]
        marker_id = max(set(aruco_ids), key=aruco_ids.count) if aruco_ids else None
        aruco_verified = False
        if marker_id is not None:
            for vi, o in zip(v_indices, obs_seq):
                if o.aruco_depth_mm is not None:
                    p_cam_vi = t_cw_list[vi][:3, :3] @ p_robot + t_cw_list[vi][:3, 3]
                    if abs(float(p_cam_vi[2]) - float(o.aruco_depth_mm)) < float(ARUCO_STEREO_DEPTH_VERIFY_TOL_MM):
                        aruco_verified = True
                        break

        depth_src = "stereo_3v" if len(v_indices) >= 3 else "stereo_2v"
        target_id = f"{fruit_class}_{marker_id}" if marker_id is not None else f"{fruit_class}_st{idx + 1}"
        results.append(
            _build_scanned_target(
                target_id=target_id,
                fruit_class=fruit_class,
                confidence=avg_conf,
                marker_id=marker_id,
                depth_source=depth_src,
                views_used=len(v_indices),
                reproj_error_px=reproj_px,
                aruco_verified=aruco_verified,
                p_robot=p_robot,
                t_cam_to_robot=t_cam_to_robot,
                center_px=last_obs.center_px,
                bbox_xywh=last_obs.bbox_xywh,
                arm_origin_robot_mm=arm_origin_robot_mm,
            )
        )
    return rank_scanned_fruits(results)


def draw_scan_overlay(frame: np.ndarray, targets: Sequence[ScannedFruit3D]) -> np.ndarray:
    """Vẽ kết quả quét trái 3D (thứ tự hái #1..#N, loại trái, nguồn độ sâu) lên ảnh."""
    if frame is None or frame.size == 0 or not targets:
        return frame
    h, w = frame.shape[:2]
    for t in targets:
        bx, by, bw, bh = t.bbox_last_view
        color = (0, 255, 0) if (t.in_workspace and t.detach_reachable) else (0, 165, 255)
        cv2.rectangle(frame, (bx, by), (bx + bw, by + bh), color, 2, cv2.LINE_AA)
        cx, cy = int(round(t.center_px_last_view[0])), int(round(t.center_px_last_view[1]))
        cv2.circle(frame, (cx, cy), 4, color, -1, cv2.LINE_AA)
        lbl = f"#{t.pick_order} {t.fruit_class} [{t.depth_source}]"
        if t.marker_id is not None:
            lbl += f" ID:{t.marker_id}"
        tx = max(6, min(max(6, w - 210), bx))
        ty = max(18, by - 6)
        cv2.putText(frame, lbl, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(frame, lbl, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)
    return frame


def quick_verify_fruit_present(
    frame: Optional[np.ndarray],
    bbox_xywh: tuple[int, int, int, int],
    fruit_class: str = "",
    *,
    roi_scale: float = 1.5,
    min_warm_ratio: float = 0.08,
) -> tuple[bool, float]:
    """Kiểm tra nhanh (`< 20 ms`) sau khi thả trái xem trái còn treo trong ROI bbox cũ hay không.

    Dùng mặt nạ màu nóng (cam/vàng/đỏ không lóa trắng, loại nền lá thông xanh lục) trong ROI `1.5×`.
    """
    if frame is None or frame.size == 0 or frame.ndim != 3:
        return False, 0.0
    h, w = frame.shape[:2]
    bx, by, bw, bh = [int(v) for v in bbox_xywh]
    if bw <= 0 or bh <= 0:
        return False, 0.0
    cx = bx + bw * 0.5
    cy = by + bh * 0.5
    hw = max(12.0, bw * float(roi_scale) * 0.5)
    hh = max(12.0, bh * float(roi_scale) * 0.5)
    x0 = max(0, int(round(cx - hw)))
    y0 = max(0, int(round(cy - hh)))
    x1 = min(w, int(round(cx + hw)))
    y1 = min(h, int(round(cy + hh)))
    roi = frame[y0:y1, x0:x1]
    if roi.size == 0:
        return False, 0.0

    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    hue = hsv[:, :, 0]
    sat = hsv[:, :, 1]
    val = hsv[:, :, 2]
    # Màu nóng quả bí ngô/hồng/xoài: H ∈ [0..34] hoặc [168..180], bão hòa đủ lớn, không cháy trắng
    warm = (((hue <= 34) | (hue >= 168)) & (sat >= 65) & (val >= 50) & ~((val > 240) & (sat < 45)))
    # Loại thêm nền xanh lá thông nếu có
    not_pine = ~((hue >= 35) & (hue <= 95) & (sat >= 40))
    ratio = float(np.mean(warm & not_pine))
    _ = fruit_class
    return (ratio >= float(min_warm_ratio)), ratio


class FruitScanPipeline:
    """Điều phối pipeline quét trái cốt lõi Ý tưởng 1 v2 (an toàn đa luồng khi hot-reload pose)."""

    def __init__(
        self,
        camera_pose_config: Optional[dict[str, Any]] = None,
        *,
        aruco_detector: Optional[ArucoDetector] = None,
        yolo_detector: Optional[OnnxYoloFruitDetector] = None,
        fallback_fruit_detector: Optional[FruitDetector] = None,
        calib_path: Path = DEFAULT_CALIB_PATH,
        arm_origin_robot_mm: tuple[float, float, float] = ARM_ORIGIN_ROBOT_MM,
    ) -> None:
        self._lock = threading.RLock()
        self.calib_path = Path(calib_path)
        self.arm_origin_robot_mm = arm_origin_robot_mm
        self.pose_config = dict(camera_pose_config) if camera_pose_config is not None else load_camera_pose_config()
        self.t_cam_to_robot = camera_pose_to_matrix(self.pose_config)

        self.aruco_detector = aruco_detector
        self.fallback_fruit_detector = (
            fallback_fruit_detector
            if fallback_fruit_detector is not None
            else FruitDetector(
                portrait_rotation=self.pose_config["portrait_rotation"],
                t_cam_to_robot=self.t_cam_to_robot,
                calib_path=self.calib_path,
                arm_origin_robot_mm=self.arm_origin_robot_mm,
            )
        )
        model_path = self.pose_config.get("yolo_model_path") or None
        self.yolo_detector = (
            yolo_detector
            if yolo_detector is not None
            else OnnxYoloFruitDetector(
                model_path=model_path,
                portrait_rotation=self.pose_config["portrait_rotation"],
                t_cam_to_robot=self.t_cam_to_robot,
                calib_path=self.calib_path,
                arm_origin_robot_mm=self.arm_origin_robot_mm,
                conf_threshold=float(self.pose_config.get("yolo_conf", 0.45)),
                class_names=FRUIT_SAMPLE_CLASSES,
            )
        )

    def get_camera_pose(self) -> dict[str, Any]:
        with self._lock:
            return dict(self.pose_config)

    def update_camera_pose(self, pose_cfg: dict[str, Any]) -> None:
        """Cập nhật nóng vị trí/góc đặt camera & ngưỡng YOLO cho toàn bộ detector."""
        with self._lock:
            self.pose_config = dict(pose_cfg)
            self.t_cam_to_robot = camera_pose_to_matrix(pose_cfg)
            rot = str(pose_cfg["portrait_rotation"])
            if self.aruco_detector is not None:
                self.aruco_detector.update_extrinsics(self.t_cam_to_robot, portrait_rotation=rot)
            self.fallback_fruit_detector.update_extrinsics(self.t_cam_to_robot, portrait_rotation=rot)
            self.yolo_detector.update_extrinsics(self.t_cam_to_robot, portrait_rotation=rot)
            self.yolo_detector.conf_threshold = float(pose_cfg.get("yolo_conf", 0.45))
            model_path = str(pose_cfg.get("yolo_model_path", "")).strip()
            if model_path and (
                self.yolo_detector.model_path is None or str(self.yolo_detector.model_path) != model_path
            ):
                self.yolo_detector.load_model(model_path)

    def detect_view_2d(self, frame: np.ndarray, apply_rotation: bool = True) -> list[Fruit2DObservation]:
        """Chạy YOLO Smart 2-Crop (hoặc fallback CIE Lab nếu chưa có model) + OpenCV + ROI ArUco."""
        if frame is None or frame.size == 0:
            return []
        with self._lock:
            rot = str(self.pose_config["portrait_rotation"])
            yolo_det = self.yolo_detector
            fb_det = self.fallback_fruit_detector
            ar_det = self.aruco_detector

        work = rotate_frame(frame, rot) if apply_rotation else frame
        raw_dets: list[FruitDetection]
        if yolo_det.is_loaded:
            raw_dets = yolo_det.detect_2crop_roi(work, apply_portrait_rotation=False)
        else:
            raw_dets = fb_det.detect(work, apply_portrait_rotation=False, depth_scale=1.0)

        observations: list[Fruit2DObservation] = []
        for d in raw_dets:
            f_class = normalize_fruit_class(d.fruit_color)
            (cu, cv_y), rad, refined = refine_fruit_centroid_opencv(work, d.bbox_xywh, fruit_class=f_class)
            mid, mz = detect_aruco_in_fruit_roi(work, d.bbox_xywh, ar_det)
            observations.append(
                Fruit2DObservation(
                    fruit_class=f_class,
                    confidence=float(d.confidence),
                    center_px=(cu, cv_y),
                    bbox_xywh=d.bbox_xywh,
                    radius_px=rad,
                    refined_by_opencv=refined,
                    aruco_id=mid,
                    aruco_depth_mm=mz,
                )
            )
        return observations

    def scan_single_view(
        self,
        frames: Sequence[np.ndarray],
        apply_rotation: bool = True,
    ) -> tuple[list[ScannedFruit3D], list[Fruit2DObservation]]:
        """Quét 1 vị trí dừng (có gộp Half-Period Burst) — dùng ArUco ROI depth nếu có."""
        valid = [f for f in frames if f is not None and f.size > 0]
        if not valid:
            return [], []

        burst_lists = [self.detect_view_2d(f, apply_rotation=apply_rotation) for f in valid]
        fused_2d = fuse_burst_detections(burst_lists)
        with self._lock:
            rot = str(self.pose_config["portrait_rotation"])
            t_cam = self.t_cam_to_robot.copy()

        sample_work = rotate_frame(valid[-1], rot) if apply_rotation else valid[-1]
        h, w = sample_work.shape[:2]
        calib = load_calibration(w, h, calib_path=self.calib_path, rotation=rot)
        fx = float(calib.camera_matrix[0, 0])
        cx0, cy0 = float(calib.camera_matrix[0, 2]), float(calib.camera_matrix[1, 2])

        targets: list[ScannedFruit3D] = []
        for idx, obs in enumerate(fused_2d):
            if obs.aruco_depth_mm is not None:
                z_cam = float(obs.aruco_depth_mm)
                depth_src = "aruco_roi"
                ar_ver = True
            else:
                spec = get_fruit_class_spec(obs.fruit_class)
                diam_mm = 0.5 * (spec["width_mm"] + spec["height_mm"])
                z_cam = fx * diam_mm / max(1e-6, 2.0 * float(obs.radius_px))
                depth_src = "apparent_size"
                ar_ver = False

            p_cam = np.array(
                [
                    (obs.center_px[0] - cx0) * z_cam / fx,
                    (obs.center_px[1] - cy0) * z_cam / float(calib.camera_matrix[1, 1]),
                    z_cam,
                ],
                dtype=np.float64,
            )
            p_robot = (t_cam @ np.append(p_cam, 1.0))[:3]
            tid = f"{obs.fruit_class}_{obs.aruco_id}" if obs.aruco_id is not None else f"{obs.fruit_class}_s{idx + 1}"
            targets.append(
                _build_scanned_target(
                    target_id=tid,
                    fruit_class=obs.fruit_class,
                    confidence=obs.confidence,
                    marker_id=obs.aruco_id,
                    depth_source=depth_src,
                    views_used=1,
                    reproj_error_px=0.0,
                    aruco_verified=ar_ver,
                    p_robot=p_robot,
                    t_cam_to_robot=t_cam,
                    center_px=obs.center_px,
                    bbox_xywh=obs.bbox_xywh,
                    arm_origin_robot_mm=self.arm_origin_robot_mm,
                )
            )
        return rank_scanned_fruits(targets), fused_2d

    def _detect_burst_smart(
        self,
        frames: Sequence[np.ndarray],
        *,
        apply_rotation: bool = True,
        smart_burst: bool = True,
    ) -> list[Fruit2DObservation]:
        """Smart Burst: Frame 1 chạy YOLO 2-Crop `640×640`; Frame 2+ chỉ bám OpenCV ROI (< 15 ms)."""
        valid = [f for f in frames if f is not None and f.size > 0]
        if not valid:
            return []

        obs_first = self.detect_view_2d(valid[0], apply_rotation=apply_rotation)
        burst_obs: list[list[Fruit2DObservation]] = [obs_first]
        if len(valid) == 1:
            return fuse_burst_detections(burst_obs)

        if not smart_burst or not obs_first:
            for f in valid[1:]:
                burst_obs.append(self.detect_view_2d(f, apply_rotation=apply_rotation))
            return fuse_burst_detections(burst_obs)

        with self._lock:
            rot = str(self.pose_config["portrait_rotation"])
            ar_det = self.aruco_detector

        prev_items = [(o.fruit_class, o.bbox_xywh, o.confidence) for o in obs_first]
        for f in valid[1:]:
            work = rotate_frame(f, rot) if apply_rotation else f
            tracked = track_fruits_opencv_roi(work, prev_items, roi_scale=1.6)
            obs_next: list[Fruit2DObservation] = []
            for fclass, (cx, cy), bbox, rad, conf in tracked:
                mid, mz = detect_aruco_in_fruit_roi(work, bbox, ar_det)
                obs_next.append(
                    Fruit2DObservation(
                        fruit_class=fclass,
                        confidence=conf,
                        center_px=(cx, cy),
                        bbox_xywh=bbox,
                        radius_px=rad,
                        refined_by_opencv=True,
                        aruco_id=mid,
                        aruco_depth_mm=mz,
                    )
                )
            burst_obs.append(obs_next)
            prev_items = [(o.fruit_class, o.bbox_xywh, o.confidence) for o in obs_next]
        return fuse_burst_detections(burst_obs)

    def scan_three_point_stereo(
        self,
        capture_burst_fn: Callable[[int, float], list[np.ndarray]],
        step_fn: Callable[[int], Optional[StepDonePayload]],
        *,
        apply_rotation: bool = True,
        smart_burst: bool = True,
        pipeline_inference: bool = True,
    ) -> dict[str, Any]:
        """Điều phối quét 2–3 điểm CHỈ NHÍCH TIẾN + Smart Burst + Pipelining nền song song ESP32."""
        with self._lock:
            pose = dict(self.pose_config)
            t_cam = self.t_cam_to_robot.copy()

        num_stops = int(pose.get("stereo_num_stops", 3))
        step_mm = int(round(float(pose.get("stereo_step_mm", 150.0))))
        burst_frames = int(pose.get("burst_frames", 2))
        interval_s = float(pose.get("burst_interval_ms", 350)) / 1000.0
        rot = str(pose["portrait_rotation"])

        raw_stops: list[tuple[int, list[np.ndarray], Optional[StepDonePayload], tuple[int, int]]] = []
        steps_log: list[dict[str, Any]] = []
        calib: Optional[CameraCalibration] = None
        futures: list[tuple[int, Future[list[Fruit2DObservation]]]] = []

        def _submit_and_collect(executor: Optional[ThreadPoolExecutor]) -> list[StereoViewSnapshot]:
            results_by_idx: dict[int, list[Fruit2DObservation]] = {}
            for f_idx, fut in futures:
                results_by_idx[f_idx] = fut.result()
            views_out: list[StereoViewSnapshot] = []
            for s_idx, valid_frames, step_pl, shape in raw_stops:
                fused_obs = (
                    results_by_idx[s_idx]
                    if s_idx in results_by_idx
                    else self._detect_burst_smart(
                        valid_frames, apply_rotation=apply_rotation, smart_burst=smart_burst
                    )
                )
                views_out.append(
                    StereoViewSnapshot(
                        view_idx=s_idx,
                        frame_shape=shape,
                        detections_2d=tuple(fused_obs),
                        step_from_prev=step_pl,
                        timestamp=time.time(),
                    )
                )
            return views_out

        def _run_with_executor(executor: Optional[ThreadPoolExecutor]) -> Optional[dict[str, Any]]:
            nonlocal calib
            for idx in range(num_stops):
                step_payload: Optional[StepDonePayload] = None
                if idx > 0:
                    step_payload = step_fn(step_mm)
                    if step_payload is None:
                        return {
                            "ok": False,
                            "error": f"Bước nhích Motion-Stereo thứ {idx} thất bại/timeout.",
                            "views_captured": len(raw_stops),
                            "steps": steps_log,
                            "targets": [],
                        }
                    steps_log.append(
                        {
                            "step_idx": idx,
                            "delta_y_mm": round(float(step_payload.delta_y_mm_x10) / 10.0, 1),
                            "delta_yaw_deg": round(float(step_payload.delta_yaw_deg_x100) / 100.0, 2),
                            "slip_skew_warn": bool(int(step_payload.status_flags) & int(StepDoneFlags.SLIP_SKEW_WARN)),
                        }
                    )

                frames = capture_burst_fn(burst_frames, interval_s)
                valid = [f for f in frames if f is not None and f.size > 0]
                if not valid:
                    return {
                        "ok": False,
                        "error": f"Không chụp được khung hình ở điểm dừng {idx}.",
                        "views_captured": len(raw_stops),
                        "steps": steps_log,
                        "targets": [],
                    }
                work_sample = rotate_frame(valid[-1], rot) if apply_rotation else valid[-1]
                frame_shape = (int(work_sample.shape[0]), int(work_sample.shape[1]))
                if calib is None:
                    calib = load_calibration(
                        frame_shape[1],
                        frame_shape[0],
                        calib_path=self.calib_path,
                        rotation=rot,
                    )
                raw_stops.append((idx, valid, step_payload, frame_shape))
                # Pipelining: gửi ngay việc chạy YOLO điểm `idx` sang thread nền trong lúc xe nhích sang điểm `idx+1`
                if executor is not None:
                    fut = executor.submit(
                        self._detect_burst_smart,
                        valid,
                        apply_rotation=apply_rotation,
                        smart_burst=smart_burst,
                    )
                    futures.append((idx, fut))
            return None

        if pipeline_inference and num_stops > 1:
            with ThreadPoolExecutor(max_workers=1, thread_name_prefix="stereo-infer") as executor:
                err_resp = _run_with_executor(executor)
                if err_resp is not None:
                    return err_resp
                views = _submit_and_collect(executor)
        else:
            err_resp = _run_with_executor(None)
            if err_resp is not None:
                return err_resp
            views = _submit_and_collect(None)

        assert calib is not None
        targets = triangulate_stereo_views(
            views,
            calib,
            t_cam,
            arm_origin_robot_mm=self.arm_origin_robot_mm,
        )
        return {
            "ok": True,
            "mode": f"stereo_{num_stops}pt",
            "views_captured": len(views),
            "steps": steps_log,
            "targets": targets,
            "targets_count": len(targets),
            "camera_pose": pose,
            "timestamp": time.time(),
            "last_frame_rotated": rotate_frame(raw_stops[-1][1][-1], rot) if apply_rotation else raw_stops[-1][1][-1],
        }
