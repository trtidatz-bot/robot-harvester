"""Unit test cho cụm nhận diện & định vị 3D thuần ArUco + cấu hình động `aruco_config.json`.

Chạy bằng:
  python -m unittest discover -s vision_rpi/tests -v
"""

from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path

VISION_DIR = Path(__file__).resolve().parents[1]
if str(VISION_DIR) not in sys.path:
    sys.path.insert(0, str(VISION_DIR))

try:
    import numpy as np
except ImportError:
    np = None

try:
    import cv2
except ImportError:
    cv2 = None


@unittest.skipIf(np is None, "Thiếu numpy trong môi trường hiện tại")
class TestVisionConfig(unittest.TestCase):
    """Kiểm tra phép biến đổi Eye-to-Hand, xoay/scale K, workspace, IK MK2 v2 & aruco_config."""

    def test_cam_to_robot_and_arm_transform(self) -> None:
        from vision_config import (
            ARM_ORIGIN_ROBOT_MM,
            CAM_POS_ROBOT_MM,
            cam_point_to_robot_and_arm,
            check_arm_workspace,
        )

        p_robot, p_arm = cam_point_to_robot_and_arm((0.0, 650.0, 500.0))
        expected_robot = np.array(
            [CAM_POS_ROBOT_MM[0] + 500.0, CAM_POS_ROBOT_MM[1], CAM_POS_ROBOT_MM[2] - 650.0]
        )
        np.testing.assert_allclose(p_robot, expected_robot, atol=1e-6)
        np.testing.assert_allclose(p_arm, expected_robot - np.asarray(ARM_ORIGIN_ROBOT_MM), atol=1e-6)
        in_ws, r_xy = check_arm_workspace(p_robot)
        self.assertTrue(in_ws)
        self.assertAlmostEqual(r_xy, float(np.hypot(p_arm[0], p_arm[1])), places=5)

    def test_workspace_rejects_backside_sphere_and_z_lift(self) -> None:
        from vision_config import check_arm_workspace, solve_arm_fk_mk2, solve_arm_ik_mk2

        self.assertFalse(check_arm_workspace((-200.0, 125.0, 600.0))[0])
        self.assertFalse(check_arm_workspace((1050.0, 125.0, 600.0))[0])
        self.assertFalse(check_arm_workspace((700.0, 125.0, 1150.0))[0])
        edge_pt = (550.0, 125.0, 665.0)
        self.assertTrue(check_arm_workspace(edge_pt, check_z_lift=False)[0])
        self.assertFalse(check_arm_workspace(edge_pt, check_z_lift=True)[0])
        self.assertTrue(check_arm_workspace((500.0, 125.0, 600.0), check_z_lift=True)[0])
        self.assertTrue(check_arm_workspace((550.0, 125.0, 500.0), check_z_lift=True)[0])
        for target in ((500.0, 125.0, 600.0), (450.0, 125.0, 500.0), (520.0, 200.0, 580.0)):
            ik = solve_arm_ik_mk2(target)
            self.assertTrue(ik.reachable, f"Failed for {target}: {ik}")
            self.assertEqual(ik.reason, "OK")
            p_rec = solve_arm_fk_mk2(ik.theta_base_deg, ik.theta_shoulder_deg, ik.theta_forearm_deg)
            np.testing.assert_allclose(p_rec, np.asarray(target), atol=1e-9)

    def test_calibration_rotate_roundtrip_and_save_load(self) -> None:
        from vision_config import (
            CameraCalibration,
            default_c930e_calibration,
            load_calibration,
            save_calibration,
        )

        k = np.array([[800.0, 0.0, 620.0], [0.0, 802.0, 350.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        dist = np.array([0.05, -0.1, 0.002, -0.003, 0.01], dtype=np.float64)
        cal = CameraCalibration(1280, 720, k, dist, is_default_estimate=False)
        back = cal.rotate("90_cw").rotate("90_ccw")
        np.testing.assert_allclose(back.camera_matrix, cal.camera_matrix, atol=1e-6)
        np.testing.assert_allclose(back.dist_coeffs, cal.dist_coeffs, atol=1e-9)

        calib = default_c930e_calibration(1280, 720)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "calib.json"
            save_calibration(calib, path)
            loaded = load_calibration(1280, 720, path)
            self.assertFalse(loaded.is_default_estimate)
            scaled = load_calibration(640, 480, path)
            self.assertAlmostEqual(scaled.camera_matrix[0, 0], calib.camera_matrix[0, 0] * (480.0 / 720.0), places=4)
            portrait = load_calibration(720, 1280, path, rotation="90_ccw")
            self.assertEqual((portrait.width, portrait.height), (720, 1280))

    def test_aruco_config_defaults_roundtrip_and_validation(self) -> None:
        from vision_config import (
            ARUCO_ADAPTIVE_THRESH_MAX,
            FRUIT_ARUCO_SIZE_MAX_MM,
            FRUIT_ARUCO_SIZE_MIN_MM,
            default_aruco_config,
            load_aruco_config,
            save_aruco_config,
            validate_aruco_config,
        )

        d = default_aruco_config()
        self.assertEqual(d["cam1_fruit"]["dict_name"], "DICT_4X4_100")
        self.assertEqual(d["cam1_fruit"]["marker_size_mm"], 14.0)
        self.assertLessEqual(FRUIT_ARUCO_SIZE_MIN_MM, d["cam1_fruit"]["marker_size_mm"])
        self.assertLessEqual(d["cam1_fruit"]["marker_size_mm"], FRUIT_ARUCO_SIZE_MAX_MM)
        self.assertGreaterEqual(ARUCO_ADAPTIVE_THRESH_MAX, 43)
        self.assertEqual((d["cam1_fruit"]["id_min"], d["cam1_fruit"]["id_max"]), (10, 99))
        self.assertEqual(d["cam2_tree"]["dict_name"], "DICT_4X4_100")
        self.assertEqual(d["cam2_tree"]["marker_size_mm"], 75.0)
        self.assertEqual((d["cam2_tree"]["id_min"], d["cam2_tree"]["id_max"]), (1, 6))
        self.assertEqual(d["cam2_tree"]["confirm_frames"], 2)

        with tempfile.TemporaryDirectory() as tmp:
            missing = Path(tmp) / "aruco_config.json"
            loaded_def = load_aruco_config(missing)
            self.assertEqual(loaded_def, d)
            self.assertFalse(missing.exists())  # Không ghi đĩa khi fallback

            custom = {
                "cam1_fruit": {"dict_name": "DICT_5X5_100", "marker_size_mm": 25.0, "id_min": 5, "id_max": 40},
                "cam2_tree": {"dict_name": "DICT_6X6_50", "marker_size_mm": 80.0, "id_min": 0, "id_max": 9, "confirm_frames": 3},
            }
            saved = save_aruco_config(custom, missing)
            self.assertTrue(missing.exists())
            reloaded = load_aruco_config(missing)
            self.assertEqual(reloaded, saved)
            self.assertEqual(reloaded["cam1_fruit"]["dict_name"], "DICT_5X5_100")
            self.assertEqual(reloaded["cam2_tree"]["confirm_frames"], 3)

        # Kiểm tra từ chối dữ liệu sai
        with self.assertRaises(ValueError):
            validate_aruco_config({"cam1_fruit": {"dict_name": "DICT_BAD"}})
        with self.assertRaises(ValueError):
            validate_aruco_config({"cam1_fruit": {"id_min": 50, "id_max": 10}})
        with self.assertRaises(ValueError):
            validate_aruco_config({"cam1_fruit": {"dict_name": "DICT_4X4_50", "id_max": 50}})
        with self.assertRaises(ValueError):
            validate_aruco_config({"cam2_tree": {"marker_size_mm": 2.0}})
        with self.assertRaises(ValueError):
            validate_aruco_config({"cam2_tree": {"confirm_frames": 0}})


@unittest.skipIf(cv2 is None or np is None or not hasattr(cv2, "aruco"), "Cần OpenCV có cv2.aruco")
class TestArucoDetector(unittest.TestCase):
    """Kiểm tra giải mã thuần ArUco, solvePnP 3D và hot-reload `update_config()`."""

    @staticmethod
    def _render_synthetic_marker(
        dict_name: str,
        marker_id: int,
        marker_size_mm: float,
        tvec_mm: tuple[float, float, float],
        rvec_rad: tuple[float, float, float] = (0.0, 0.0, 0.0),
        width: int = 1920,
        height: int = 1080,
    ):
        from vision_config import default_c930e_calibration

        calib = default_c930e_calibration(width, height)
        ss = 4
        k_ss = calib.camera_matrix.copy()
        k_ss[0, 0] *= ss
        k_ss[1, 1] *= ss
        k_ss[0, 2] = (calib.camera_matrix[0, 2] + 0.5) * ss - 0.5
        k_ss[1, 2] = (calib.camera_matrix[1, 2] + 0.5) * ss - 0.5
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
        marker_px, border_px = 400, 80
        patch = np.full((marker_px + 2 * border_px, marker_px + 2 * border_px), 255, dtype=np.uint8)
        patch[border_px : border_px + marker_px, border_px : border_px + marker_px] = cv2.aruco.generateImageMarker(
            dictionary, marker_id, marker_px
        )
        half = marker_size_mm / 2.0
        obj = np.array([[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]], dtype=np.float64)
        r_delta, _ = cv2.Rodrigues(np.array(rvec_rad, dtype=np.float64).reshape(3, 1))
        rvec, _ = cv2.Rodrigues(r_delta @ np.diag([1.0, -1.0, -1.0]))
        tvec = np.array(tvec_mm, dtype=np.float64).reshape(3, 1)
        dst_pts = cv2.projectPoints(obj, rvec, tvec, k_ss, calib.dist_coeffs)[0].reshape(4, 2).astype(np.float32)
        b0, b1 = border_px - 0.5, border_px + marker_px - 0.5
        src_pts = np.array([[b0, b0], [b1, b0], [b1, b1], [b0, b1]], dtype=np.float32)
        canvas = np.full((height * ss, width * ss), 180, dtype=np.uint8)
        cv2.warpPerspective(patch, cv2.getPerspectiveTransform(src_pts, dst_pts), (width * ss, height * ss), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_TRANSPARENT, dst=canvas)
        return cv2.cvtColor(cv2.resize(canvas, (width, height), interpolation=cv2.INTER_AREA), cv2.COLOR_GRAY2BGR), calib

    def test_detect_and_solve_pnp_multiple_aruco_dicts(self) -> None:
        from aruco_detector import ArucoDetector
        from vision_config import build_cam_to_robot_matrix

        gt_tvec = (25.0, -35.0, 500.0)
        t_cam_test = build_cam_to_robot_matrix((0.0, 155.0, 700.0))
        for dict_name in ("DICT_4X4_100", "DICT_5X5_100", "DICT_6X6_100"):
            frame, calib = self._render_synthetic_marker(dict_name, 12, 15.0, gt_tvec, (0.08, -0.12, 0.05))
            det_obj = ArucoDetector(
                dict_name=dict_name,
                marker_size_mm=15.0,
                calibration=calib,
                t_cam_to_robot=t_cam_test,
                aruco_to_fruit_offset_cam_mm=(0.0, 15.0, 0.0),
            )
            dets = det_obj.detect(frame)
            self.assertEqual(len(dets), 1, msg=f"Thất bại với {dict_name}")
            self.assertEqual(dets[0].marker_id, 12)
            max_err_mm = 5.0 if dict_name.startswith("DICT_4X4_") else 10.0
            self.assertLess(float(np.linalg.norm(dets[0].tvec_mm - np.array(gt_tvec))), max_err_mm)
            self.assertTrue(dets[0].in_workspace)
            self.assertIsNotNone(dets[0].ik_angles_deg)
            self.assertEqual(det_obj.draw_detections(frame.copy(), dets).shape, frame.shape)

    def test_default_filter_and_live_update_config_hot_reload(self) -> None:
        from aruco_detector import ArucoDetector

        frame_tree, calib = self._render_synthetic_marker("DICT_4X4_100", 3, 14.0, (0.0, 0.0, 500.0))
        frame_fruit, _ = self._render_synthetic_marker("DICT_4X4_100", 42, 14.0, (0.0, 0.0, 500.0))
        frame_5x5, _ = self._render_synthetic_marker("DICT_5X5_100", 25, 25.0, (0.0, 0.0, 500.0))

        det = ArucoDetector(calibration=calib)
        self.assertEqual(det.detect(frame_tree), [])
        self.assertEqual(len(det.detect(frame_fruit)), 1)

        # Hot-reload sang DICT_5X5_100, 25mm, ID 20..30 -> đọc ngay được frame_5x5 và từ chối frame_fruit
        det.update_config({"dict_name": "DICT_5X5_100", "marker_size_mm": 25.0, "id_min": 20, "id_max": 30})
        self.assertEqual(det.detect(frame_fruit), [])
        res_5x5 = det.detect(frame_5x5)
        self.assertEqual(len(res_5x5), 1)
        self.assertEqual(res_5x5[0].marker_id, 25)
        self.assertAlmostEqual(float(res_5x5[0].tvec_mm[2]), 500.0, delta=6.0)

    def test_portrait_rotation_offsets_and_multi_frame(self) -> None:
        from aruco_detector import ArucoDetector, auto_detect_dictionary, verify_eye_to_hand
        from vision_config import rotate_frame

        gt_tvec = (10.0, -40.0, 520.0)
        upright, calib_port = self._render_synthetic_marker("DICT_4X4_100", 15, 15.0, gt_tvec, (0.05, 0.06, 0.0), width=1080, height=1920)
        raw = rotate_frame(upright, "90_cw")
        det = ArucoDetector(
            marker_size_mm=15.0,
            calibration=calib_port,
            portrait_rotation="90_ccw",
            aruco_to_fruit_offset_marker_mm=(0.0, 0.0, -40.0),
            aruco_to_fruit_offset_robot_mm=(0.0, 0.0, 0.0),
            home_marker_ids={15},
        )
        res = det.detect_multi_frame([raw, raw, np.zeros_like(raw)], min_hits=2)
        self.assertEqual(len(res), 1)
        self.assertEqual(res[0].marker_id, 15)
        self.assertEqual(res[0].fruit_origin, "home")
        self.assertEqual(res[0].samples_used, 2)
        self.assertAlmostEqual(float(res[0].fruit_cam_mm[2]), 560.0, delta=10.0)
        self.assertEqual(auto_detect_dictionary(upright).get("DICT_4X4_100"), [15])
        diff, norm = verify_eye_to_hand(res[0], res[0].fruit_robot_mm)
        np.testing.assert_allclose(diff, np.zeros(3), atol=1e-6)
        self.assertAlmostEqual(norm, 0.0, places=6)

    def test_generate_aruco_sheet_image(self) -> None:
        from aruco_cli import generate_aruco_sheet_image
        from aruco_detector import ArucoDetector

        sheet = generate_aruco_sheet_image(dict_name="DICT_4X4_100", marker_ids=(10, 11, 12), marker_size_mm=15.0, dpi=300)
        self.assertEqual(sheet.shape, (3508, 2480, 3))
        det_obj = ArucoDetector(dict_name="DICT_4X4_100")
        markers = det_obj._extract_markers(cv2.cvtColor(sheet, cv2.COLOR_BGR2GRAY))
        self.assertEqual(sorted(m[0] for m in markers), [10, 11, 12])


if __name__ == "__main__":
    unittest.main()
