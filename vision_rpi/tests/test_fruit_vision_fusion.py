"""Unit test cho tầng thị giác bổ trợ (fruit_detector, vision_fusion, CLI, HTTP).

Chạy độc lập bằng ảnh tổng hợp OpenCV:
  python -m unittest discover -s vision_rpi/tests -v
"""

from __future__ import annotations

import contextlib
import io
import json
import sys
import tempfile
import unittest
import urllib.request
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


def _draw_aruco_at(
    canvas: np.ndarray,
    calib,
    dict_name: str,
    marker_id: int,
    marker_size_mm: float,
    tvec_mm: tuple[float, float, float],
    rvec_rad: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> tuple[float, float]:
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    marker_px, border_px = 360, 70
    patch = np.full((marker_px + 2 * border_px, marker_px + 2 * border_px), 255, dtype=np.uint8)
    patch[border_px : border_px + marker_px, border_px : border_px + marker_px] = cv2.aruco.generateImageMarker(
        dictionary, marker_id, marker_px
    )
    half = marker_size_mm / 2.0
    obj = np.array([[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]], dtype=np.float64)
    r_delta, _ = cv2.Rodrigues(np.array(rvec_rad, dtype=np.float64).reshape(3, 1))
    rvec, _ = cv2.Rodrigues(r_delta @ np.diag([1.0, -1.0, -1.0]))
    dst_pts = cv2.projectPoints(obj, rvec, np.array(tvec_mm, dtype=np.float64).reshape(3, 1), calib.camera_matrix, calib.dist_coeffs)[0].reshape(4, 2).astype(np.float32)
    b0, b1 = border_px - 0.5, border_px + marker_px - 0.5
    src_pts = np.array([[b0, b0], [b1, b0], [b1, b1], [b0, b1]], dtype=np.float32)
    cv2.warpPerspective(cv2.cvtColor(patch, cv2.COLOR_GRAY2BGR), cv2.getPerspectiveTransform(src_pts, dst_pts), (canvas.shape[1], canvas.shape[0]), flags=cv2.INTER_AREA, borderMode=cv2.BORDER_TRANSPARENT, dst=canvas)
    return tuple(float(v) for v in np.mean(dst_pts, axis=0))


@unittest.skipIf(cv2 is None or np is None or not hasattr(cv2, "aruco"), "Cần OpenCV có cv2.aruco")
class TestFruitVisionFusion(unittest.TestCase):
    def test_lab_config_and_out_of_range_depth_does_not_crash(self) -> None:
        from fruit_detector import FruitDetector
        from vision_config import DEFAULT_FRUIT_LAB_THRESHOLDS, default_c930e_calibration, load_fruit_lab_config, save_fruit_lab_config

        with tempfile.TemporaryDirectory() as tmp:
            missing = Path(tmp) / "none.json"
            self.assertEqual(load_fruit_lab_config(missing), DEFAULT_FRUIT_LAB_THRESHOLDS)
            cfg = load_fruit_lab_config(missing)
            cfg["red"]["a"] = [155, 250]
            saved = Path(tmp) / "lab.json"
            save_fruit_lab_config(cfg, saved)
            self.assertEqual(load_fruit_lab_config(saved)["red"]["a"], [155, 250])

        # Trái rất nhỏ (chiều sâu ước lượng > max_z_mm) -> bỏ qua an toàn, không trả phần tử None
        calib = default_c930e_calibration(1280, 720)
        frame = np.full((720, 1280, 3), (32, 125, 34), dtype=np.uint8)
        cv2.circle(frame, (640, 360), 10, (28, 32, 215), -1, cv2.LINE_AA)
        dets = FruitDetector(calibration=calib, max_z_mm=1000.0).detect(frame, depth_scale=1.0)
        self.assertEqual(dets, [])

    def test_analyze_frame_quality_statuses(self) -> None:
        from fruit_detector import analyze_frame_quality

        ok_img = np.full((480, 640, 3), 120, dtype=np.uint8)
        for x in range(40, 600, 40):
            cv2.line(ok_img, (x, 30), (x, 450), (20, 20, 20), 3)
            cv2.line(ok_img, (x + 15, 30), (x + 15, 450), (210, 210, 210), 3)
        self.assertEqual(analyze_frame_quality(ok_img).status, "OK")
        self.assertEqual(analyze_frame_quality(cv2.GaussianBlur(ok_img, (35, 35), 12.0)).status, "BLUR")
        self.assertEqual(analyze_frame_quality(np.full((480, 640, 3), 12, dtype=np.uint8)).status, "DARK")
        self.assertEqual(analyze_frame_quality(np.full((480, 640, 3), 250, dtype=np.uint8)).status, "GLARE")

    def test_vision_fusion_fused_aruco_only_and_fruit_only(self) -> None:
        from aruco_detector import ArucoDetector
        from fruit_detector import FruitDetector
        from vision_config import default_c930e_calibration
        from vision_fusion import VisionFusionEngine

        calib = default_c930e_calibration(1920, 1080)
        frame = np.full((1080, 1920, 3), (32, 125, 34), dtype=np.uint8)
        fx, cx0, cy0 = float(calib.camera_matrix[0, 0]), float(calib.camera_matrix[0, 2]), float(calib.camera_matrix[1, 2])
        cv2.circle(frame, (int(round(cx0 + (-120.0) * fx / 500.0)), int(round(cy0 + (-15.0) * fx / 500.0))), int(round(fx * 40.0 / 500.0)), (25, 35, 220), -1, cv2.LINE_AA)
        _draw_aruco_at(frame, calib, "DICT_4X4_100", 11, 14.0, (-120.0, -55.0, 500.0))
        _draw_aruco_at(frame, calib, "DICT_4X4_100", 12, 14.0, (160.0, -30.0, 520.0))
        cv2.circle(frame, (int(round(cx0)), int(round(cy0 + 90))), 78, (20, 210, 235), -1, cv2.LINE_AA)

        engine = VisionFusionEngine(
            aruco_detector=ArucoDetector(
                calibration=calib,
                home_marker_ids={11, 12},
                aruco_to_fruit_offset_robot_mm=(0.0, 0.0, 0.0),
            ),
            fruit_detector=FruitDetector(calibration=calib),
        )
        targets, markers, fruits, fq = engine.detect_and_fuse(frame)
        self.assertTrue(fq.is_usable)
        self.assertEqual(len(markers), 2)
        by_id = {t.target_id: t for t in targets}
        self.assertEqual(by_id["aruco_11"].source, "fused")
        self.assertAlmostEqual(float(by_id["aruco_11"].fruit_cam_mm[1]), -15.0, delta=6.0)
        self.assertEqual(by_id["aruco_12"].source, "aruco_only")
        self.assertEqual(len([t for t in targets if t.source == "fruit_only"]), 1)
        self.assertEqual(engine.draw_fused_overlay(frame.copy(), targets, markers, fruits, fq).shape, frame.shape)

    def test_circle_roi_verification(self) -> None:
        from aruco_detector import ArucoDetector
        from vision_config import default_c930e_calibration
        from vision_fusion import build_targets_from_markers_with_circle_verify, draw_aruco_circle_overlay, verify_circle_near_marker

        calib = default_c930e_calibration(1920, 1080)
        fx, cx0, cy0 = float(calib.camera_matrix[0, 0]), float(calib.camera_matrix[0, 2]), float(calib.camera_matrix[1, 2])
        frame = np.full((1080, 1920, 3), (28, 60, 28), dtype=np.uint8)
        u_ball, v_ball, r_ball = int(round(cx0 - 100.0 * fx / 500.0)), int(round(cy0 + 5.0 * fx / 500.0)), int(round(fx * 40.0 / 500.0))
        cv2.circle(frame, (u_ball, v_ball), r_ball, (185, 185, 190), -1, cv2.LINE_AA)
        _draw_aruco_at(frame, calib, "DICT_4X4_100", 13, 14.0, (-100.0, -50.0, 500.0))
        _draw_aruco_at(frame, calib, "DICT_4X4_100", 14, 14.0, (190.0, -20.0, 520.0))

        det = ArucoDetector(calibration=calib, aruco_to_fruit_offset_robot_mm=(0.0, 0.0, 0.0))
        markers = det.detect(frame)
        m13 = next(m for m in markers if m.marker_id == 13)
        self.assertIsNotNone(verify_circle_near_marker(frame, m13, calib))
        targets = build_targets_from_markers_with_circle_verify(frame, markers, det, enable_circle_verify=True)
        by_id = {t.target_id: t for t in targets}
        self.assertEqual(by_id["aruco_13"].source, "fused")
        self.assertEqual(by_id["aruco_14"].source, "aruco_only")
        self.assertEqual(draw_aruco_circle_overlay(frame.copy(), targets, markers, det).shape, frame.shape)

    def test_http_targets_and_cli(self) -> None:
        from aruco_cli import main as cli_main
        from camera_stream import MJPEGStreamServer, process_frame

        frame = np.full((480, 640, 3), (32, 125, 34), dtype=np.uint8)
        cv2.circle(frame, (320, 240), 42, (25, 35, 220), -1, cv2.LINE_AA)
        self.assertEqual(process_frame(frame, fps=25.0, portrait_rotation="none", enable_aruco=True, enable_fruit=True).shape, (480, 640, 3))

        class _MockCap:
            def __init__(self, img):
                self._img = img

            def get(self, prop_id):
                return 640.0 if prop_id == cv2.CAP_PROP_FRAME_WIDTH else (480.0 if prop_id == cv2.CAP_PROP_FRAME_HEIGHT else 0.0)

            def set(self, _prop_id, _val):
                return True

            def read(self):
                return True, self._img.copy()

        still_img = np.full((1080, 1920, 3), (32, 125, 34), dtype=np.uint8)
        cv2.circle(still_img, (960, 540), 82, (20, 210, 235), -1, cv2.LINE_AA)
        server = MJPEGStreamServer(host="127.0.0.1", port=0, cap=_MockCap(still_img))
        server.start()
        base = f"http://127.0.0.1:{server.port}"
        try:
            with urllib.request.urlopen(f"{base}/snapshot_targets?frames=2", timeout=2.0) as r:
                snap = json.loads(r.read().decode("utf-8"))
                self.assertEqual(snap["count"], 1)
                self.assertEqual(snap["targets"][0]["fruit_color"], "yellow")
        finally:
            server.stop()

        with tempfile.TemporaryDirectory() as tmp:
            img_path = Path(tmp) / "fruit.png"
            cfg_path = Path(tmp) / "lab.json"
            cv2.imwrite(str(img_path), frame)
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(cli_main(["tune-lab", "--image", str(img_path), "--color", "red", "--roi-size", "40", "--save", "--config", str(cfg_path)]), 0)
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                self.assertEqual(cli_main(["fuse-scan", "--image", str(img_path), "--json"]), 0)
            self.assertEqual(json.loads(buf.getvalue())["count"], 1)


if __name__ == "__main__":
    unittest.main()
