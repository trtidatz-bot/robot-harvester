"""Unit test cho cụm nhận diện & định vị 3D AprilTag (vision_rpi).

Chạy trên Raspberry Pi (`~/robot_venv/bin/python -m unittest discover -s vision_rpi/tests`)
hoặc trên máy dev có OpenCV + NumPy. Nhóm `TestVisionConfig` chỉ cần NumPy.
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
    """Kiểm tra phép biến đổi Eye-to-Hand, xoay/scale K, workspace và IK MK2 v2."""

    def test_cam_to_robot_and_arm_transform(self) -> None:
        from vision_config import (
            ARM_ORIGIN_ROBOT_MM,
            CAM_POS_ROBOT_MM,
            cam_point_to_robot_and_arm,
            check_arm_workspace,
        )

        # Điểm nằm trước camera 500mm (+Z_cv) -> tiến về +X_robot 500mm
        p_robot, p_arm = cam_point_to_robot_and_arm((0.0, 0.0, 500.0))
        expected_robot = np.array([
            CAM_POS_ROBOT_MM[0] + 500.0,
            CAM_POS_ROBOT_MM[1],
            CAM_POS_ROBOT_MM[2],
        ])
        np.testing.assert_allclose(p_robot, expected_robot, atol=1e-6)
        np.testing.assert_allclose(
            p_arm, expected_robot - np.asarray(ARM_ORIGIN_ROBOT_MM), atol=1e-6
        )

        in_ws, r_xy = check_arm_workspace(p_robot)
        self.assertTrue(in_ws)
        self.assertAlmostEqual(r_xy, float(np.hypot(p_arm[0], p_arm[1])), places=5)

    def test_workspace_rejects_backside_sphere_and_z_lift(self) -> None:
        from vision_config import check_arm_workspace, solve_arm_ik_mk2

        # Phía sau thùng chứa (-X) hoặc quá xa (> tầm với) phải bị loại
        self.assertFalse(check_arm_workspace((-200.0, 125.0, 600.0))[0])
        self.assertFalse(check_arm_workspace((900.0, 125.0, 600.0))[0])
        # Điểm vừa cao vừa xa (r_xy=600, Z=1150 -> d_w=686 > 609.15) phải bị loại
        self.assertFalse(check_arm_workspace((600.0, 125.0, 1150.0))[0])

        # Điểm sát trần: lúc kẹp Z=1165 đạt (d_w=599.3), nhưng nhấc +25mm -> d_w=619.9 > 609.15
        edge_pt = (450.0, 125.0, 1165.0)
        self.assertTrue(check_arm_workspace(edge_pt, check_z_lift=False)[0])
        self.assertFalse(check_arm_workspace(edge_pt, check_z_lift=True)[0])

        # Kiểm tra cây H=1200mm và H=900mm nằm gọn trong tầm với kể cả bước nhấc +25mm
        self.assertTrue(check_arm_workspace((390.0, 125.0, 1150.0), check_z_lift=True)[0])
        self.assertTrue(check_arm_workspace((390.0, 125.0, 500.0), check_z_lift=True)[0])
        ik = solve_arm_ik_mk2((390.0, 125.0, 725.0))
        self.assertTrue(ik.reachable)
        self.assertEqual(ik.reason, "OK")

    def test_default_calibration_aspect_and_portrait(self) -> None:
        from vision_config import default_c930e_calibration

        c_land = default_c930e_calibration(1280, 720)
        c_port = default_c930e_calibration(720, 1280)
        c_vga = default_c930e_calibration(640, 480)

        self.assertAlmostEqual(c_land.camera_matrix[0, 0], 736.0, places=4)
        self.assertAlmostEqual(c_port.camera_matrix[0, 0], 736.0, places=4)
        self.assertAlmostEqual(c_port.camera_matrix[1, 1], 736.0, places=4)
        self.assertAlmostEqual(c_vga.camera_matrix[0, 0], c_vga.camera_matrix[1, 1], places=4)
        self.assertAlmostEqual(c_vga.camera_matrix[0, 0], 736.0 * (480.0 / 720.0), places=4)

    def test_calibration_rotate_roundtrip_and_involution(self) -> None:
        from vision_config import CameraCalibration

        k = np.array([[800.0, 0.0, 620.0], [0.0, 802.0, 350.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        dist = np.array([0.05, -0.1, 0.002, -0.003, 0.01], dtype=np.float64)
        cal = CameraCalibration(1280, 720, k, dist, is_default_estimate=False)

        back = cal.rotate("90_cw").rotate("90_ccw")
        self.assertEqual((back.width, back.height), (1280, 720))
        np.testing.assert_allclose(back.camera_matrix, cal.camera_matrix, atol=1e-6)
        np.testing.assert_allclose(back.dist_coeffs, cal.dist_coeffs, atol=1e-9)

        c4 = cal.rotate("90_cw").rotate("90_cw").rotate("90_cw").rotate("90_cw")
        np.testing.assert_allclose(c4.camera_matrix, cal.camera_matrix, atol=1e-6)
        np.testing.assert_allclose(c4.dist_coeffs, cal.dist_coeffs, atol=1e-9)

        c180 = cal.rotate("180")
        c2 = cal.rotate("90_cw").rotate("90_cw")
        np.testing.assert_allclose(c2.camera_matrix, c180.camera_matrix, atol=1e-6)
        np.testing.assert_allclose(c2.dist_coeffs, c180.dist_coeffs, atol=1e-9)

    def test_save_and_load_calibration_roundtrip_and_auto_rotate(self) -> None:
        from vision_config import default_c930e_calibration, load_calibration, save_calibration

        calib = default_c930e_calibration(1280, 720)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "calib.json"
            save_calibration(calib, path)
            loaded = load_calibration(1280, 720, path)
            self.assertFalse(loaded.is_default_estimate)
            np.testing.assert_allclose(loaded.camera_matrix, calib.camera_matrix, atol=1e-6)
            np.testing.assert_allclose(loaded.dist_coeffs, calib.dist_coeffs, atol=1e-6)

            # Quy đổi sang 640x480 phải giữ pixel vuông (scale theo cạnh ngắn 480/720)
            scaled = load_calibration(640, 480, path)
            self.assertEqual((scaled.width, scaled.height), (640, 480))
            self.assertAlmostEqual(scaled.camera_matrix[0, 0], calib.camera_matrix[0, 0] * (480.0 / 720.0), places=4)
            self.assertAlmostEqual(scaled.camera_matrix[0, 0], scaled.camera_matrix[1, 1], places=4)

            # Yêu cầu 720x1280 khi file chỉ có 1280x720 -> tự xoay Portrait giữ nguyên tiêu cự
            portrait = load_calibration(720, 1280, path, rotation="90_ccw")
            self.assertEqual((portrait.width, portrait.height), (720, 1280))
            self.assertAlmostEqual(portrait.camera_matrix[0, 0], calib.camera_matrix[1, 1], places=4)

    def test_classify_fruit_origin(self) -> None:
        from vision_config import classify_fruit_origin

        self.assertEqual(classify_fruit_origin(3, {1, 2, 3}, {10, 11}), "home")
        self.assertEqual(classify_fruit_origin(10, {1, 2, 3}, {10, 11}), "opponent")
        self.assertEqual(classify_fruit_origin(99, {1, 2, 3}, {10, 11}), "unknown")


@unittest.skipIf(cv2 is None or np is None or not hasattr(cv2, "aruco"), "Cần OpenCV có cv2.aruco")
class TestAprilTagDetector(unittest.TestCase):
    """Kiểm tra giải mã AprilTag & solvePnP 3D trên ảnh tổng hợp."""

    @staticmethod
    def _render_synthetic_tag_scene(
        dict_name: str,
        tag_id: int,
        tag_size_mm: float,
        tvec_mm: tuple[float, float, float],
        rvec_rad: tuple[float, float, float],
        width: int = 1280,
        height: int = 720,
    ):
        from vision_config import default_c930e_calibration

        calib = default_c930e_calibration(width, height)
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))

        marker_px = 400
        border_px = 80
        marker = cv2.aruco.generateImageMarker(dictionary, tag_id, marker_px)
        patch = np.full((marker_px + 2 * border_px, marker_px + 2 * border_px), 255, dtype=np.uint8)
        patch[border_px : border_px + marker_px, border_px : border_px + marker_px] = marker

        half_tag = tag_size_mm / 2.0
        obj_tag = np.array(
            [
                [-half_tag, half_tag, 0.0],
                [half_tag, half_tag, 0.0],
                [half_tag, -half_tag, 0.0],
                [-half_tag, -half_tag, 0.0],
            ],
            dtype=np.float64,
        )
        # Đặt mặt tag hướng về camera: (+X_tag->+X_cam, +Y_tag->-Y_cam, +Z_tag->-Z_cam), det=+1
        r_face = np.diag([1.0, -1.0, -1.0])
        r_delta, _ = cv2.Rodrigues(np.array(rvec_rad, dtype=np.float64).reshape(3, 1))
        r_total = r_delta @ r_face
        rvec, _ = cv2.Rodrigues(r_total)
        tvec = np.array(tvec_mm, dtype=np.float64).reshape(3, 1)

        proj_tag, _ = cv2.projectPoints(
            obj_tag, rvec, tvec, calib.camera_matrix, calib.dist_coeffs
        )
        dst_pts = proj_tag.reshape(4, 2).astype(np.float32)
        b0 = border_px - 0.5
        b1 = border_px + marker_px - 0.5
        src_pts = np.array(
            [
                [b0, b0],
                [b1, b0],
                [b1, b1],
                [b0, b1],
            ],
            dtype=np.float32,
        )
        homography = cv2.getPerspectiveTransform(src_pts, dst_pts)
        canvas = np.full((height, width), 180, dtype=np.uint8)
        warped = cv2.warpPerspective(
            patch,
            homography,
            (width, height),
            flags=cv2.INTER_AREA,
            borderMode=cv2.BORDER_TRANSPARENT,
            dst=canvas,
        )
        return cv2.cvtColor(warped, cv2.COLOR_GRAY2BGR), calib

    def test_detect_and_solve_pnp_all_supported_dicts(self) -> None:
        from apriltag_detector import AprilTagDetector
        from vision_config import SUPPORTED_APRILTAG_DICTS

        gt_tvec = (25.0, -35.0, 500.0)
        for dict_name in SUPPORTED_APRILTAG_DICTS:
            frame, calib = self._render_synthetic_tag_scene(
                dict_name=dict_name,
                tag_id=3,
                tag_size_mm=35.0,
                tvec_mm=gt_tvec,
                rvec_rad=(0.08, -0.12, 0.05),
            )
            detector = AprilTagDetector(
                dict_name=dict_name,
                tag_size_mm=35.0,
                calibration=calib,
                tag_to_fruit_offset_cam_mm=(0.0, 15.0, 0.0),
            )
            dets = detector.detect(frame)
            self.assertEqual(len(dets), 1, msg=f"Thất bại với họ mã {dict_name}")
            det = dets[0]
            self.assertEqual(det.tag_id, 3)
            self.assertLess(float(np.linalg.norm(det.tvec_mm - np.array(gt_tvec))), 3.0)
            self.assertTrue(det.in_workspace)
            self.assertTrue(det.lift_reachable)
            self.assertIsNotNone(det.ik_angles_deg)
            self.assertLess(det.reproj_error_px, 1.5)

            annotated = detector.draw_detections(frame.copy(), dets)
            self.assertEqual(annotated.shape, frame.shape)

    def test_portrait_rotation_end_to_end(self) -> None:
        from apriltag_detector import AprilTagDetector
        from vision_config import rotate_frame

        gt_tvec = (10.0, -40.0, 520.0)
        upright_frame, calib_port = self._render_synthetic_tag_scene(
            dict_name="DICT_APRILTAG_36h11",
            tag_id=5,
            tag_size_mm=35.0,
            tvec_mm=gt_tvec,
            rvec_rad=(0.05, 0.06, 0.0),
            width=720,
            height=1280,
        )
        # Giả lập frame thô chưa xoay trước khi qua rotate("90_ccw") -> xoay ngược 90_cw
        raw_frame = rotate_frame(upright_frame, "90_cw")
        detector = AprilTagDetector(
            dict_name="DICT_APRILTAG_36h11",
            calibration=calib_port,
            portrait_rotation="90_ccw",
        )
        dets = detector.detect(raw_frame, apply_portrait_rotation=True)
        self.assertEqual(len(dets), 1)
        np.testing.assert_allclose(dets[0].tvec_mm, np.array(gt_tvec), atol=3.0)

    def test_three_offset_frames_and_origin(self) -> None:
        from apriltag_detector import AprilTagDetector

        frame, calib = self._render_synthetic_tag_scene(
            dict_name="DICT_APRILTAG_36h11",
            tag_id=2,
            tag_size_mm=35.0,
            tvec_mm=(0.0, 0.0, 500.0),
            rvec_rad=(0.0, 0.0, 0.0),
        )
        detector = AprilTagDetector(
            calibration=calib,
            tag_to_fruit_offset_tag_mm=(0.0, 0.0, -40.0),  # đi vào tâm quả sau tag 40mm (+Z_cv)
            tag_to_fruit_offset_robot_mm=(0.0, 0.0, -20.0),
            home_tag_ids={1, 2, 3},
            opponent_tag_ids={10, 11},
        )
        dets = detector.detect(frame)
        self.assertEqual(len(dets), 1)
        det = dets[0]
        self.assertEqual(det.fruit_origin, "home")
        # +Z_tag hướng về -Z_cv, nên -40mm theo Z_tag -> +40mm theo Z_cv -> Z_cam ~ 540mm
        self.assertAlmostEqual(float(det.fruit_cam_mm[2]), 540.0, delta=3.0)

    def test_detect_multi_frame_and_auto_dict_and_verify(self) -> None:
        from apriltag_detector import (
            AprilTagDetector,
            auto_detect_dictionary,
            verify_eye_to_hand,
        )

        f1, calib = self._render_synthetic_tag_scene(
            dict_name="DICT_APRILTAG_25h9",
            tag_id=4,
            tag_size_mm=35.0,
            tvec_mm=(0.0, 0.0, 480.0),
            rvec_rad=(0.0, 0.0, 0.0),
        )
        f2, _ = self._render_synthetic_tag_scene(
            dict_name="DICT_APRILTAG_25h9",
            tag_id=4,
            tag_size_mm=35.0,
            tvec_mm=(1.0, -1.0, 482.0),
            rvec_rad=(0.0, 0.0, 0.0),
        )
        blank = np.zeros_like(f1)

        hits = auto_detect_dictionary(f1)
        self.assertEqual(hits.get("DICT_APRILTAG_25h9"), [4])

        det_obj = AprilTagDetector(dict_name="DICT_APRILTAG_25h9", calibration=calib)
        res = det_obj.detect_multi_frame([f1, f2, f1, blank], min_hits=2)
        self.assertEqual(len(res), 1)
        self.assertEqual(res[0].samples_used, 3)

        diff, norm = verify_eye_to_hand(res[0], res[0].fruit_robot_mm)
        np.testing.assert_allclose(diff, np.zeros(3), atol=1e-6)
        self.assertAlmostEqual(norm, 0.0, places=6)

    def test_multi_resolution_calib_cache(self) -> None:
        from apriltag_detector import AprilTagDetector
        from vision_config import CameraCalibration, save_calibration

        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "calib.json"
            k_vga = np.array([[500.0, 0.0, 319.5], [0.0, 500.0, 239.5], [0.0, 0.0, 1.0]])
            k_hd = np.array([[850.0, 0.0, 639.5], [0.0, 850.0, 359.5], [0.0, 0.0, 1.0]])
            save_calibration(CameraCalibration(640, 480, k_vga, np.zeros(5), False), path)
            save_calibration(CameraCalibration(1280, 720, k_hd, np.zeros(5), False), path)

            det_obj = AprilTagDetector(calib_path=path)
            c1 = det_obj._get_calib_for_shape(640, 480)
            c2 = det_obj._get_calib_for_shape(1280, 720)
            self.assertAlmostEqual(c1.camera_matrix[0, 0], 500.0, places=4)
            self.assertAlmostEqual(c2.camera_matrix[0, 0], 850.0, places=4)

    def test_generate_apriltag_sheet_image(self) -> None:
        from apriltag_cli import generate_apriltag_sheet_image
        from apriltag_detector import AprilTagDetector

        sheet = generate_apriltag_sheet_image(dict_name="DICT_APRILTAG_36h11", tag_ids=(0, 1, 2), dpi=300)
        self.assertEqual(sheet.shape, (3508, 2480, 3))
        det_obj = AprilTagDetector(dict_name="DICT_APRILTAG_36h11")
        gray = cv2.cvtColor(sheet, cv2.COLOR_BGR2GRAY)
        markers = det_obj._extract_markers(gray)
        self.assertEqual(sorted(m[0] for m in markers), [0, 1, 2])


if __name__ == "__main__":
    unittest.main()
