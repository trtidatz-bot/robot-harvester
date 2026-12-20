"""Unit test cho tầng thị giác máy bổ trợ AprilTag (fruit_detector, vision_fusion, CLI, HTTP).

Chạy hoàn toàn độc lập bằng ảnh tổng hợp OpenCV, không cần phần cứng camera hay file .onnx thật:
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


def _draw_apriltag_at(
    canvas: np.ndarray,
    calib,
    dict_name: str,
    tag_id: int,
    tag_size_mm: float,
    tvec_mm: tuple[float, float, float],
    rvec_rad: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> tuple[float, float]:
    """Vẽ một AprilTag 3D lên ảnh BGR sẵn có và trả về tâm pixel chiếu."""
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    marker_px = 360
    border_px = 70
    marker = cv2.aruco.generateImageMarker(dictionary, tag_id, marker_px)
    patch = np.full((marker_px + 2 * border_px, marker_px + 2 * border_px), 255, dtype=np.uint8)
    patch[border_px : border_px + marker_px, border_px : border_px + marker_px] = marker
    patch_bgr = cv2.cvtColor(patch, cv2.COLOR_GRAY2BGR)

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
    r_face = np.diag([1.0, -1.0, -1.0])
    r_delta, _ = cv2.Rodrigues(np.array(rvec_rad, dtype=np.float64).reshape(3, 1))
    rvec, _ = cv2.Rodrigues(r_delta @ r_face)
    tvec = np.array(tvec_mm, dtype=np.float64).reshape(3, 1)

    proj_tag, _ = cv2.projectPoints(
        obj_tag, rvec, tvec, calib.camera_matrix, calib.dist_coeffs
    )
    dst_pts = proj_tag.reshape(4, 2).astype(np.float32)
    b0 = border_px - 0.5
    b1 = border_px + marker_px - 0.5
    src_pts = np.array([[b0, b0], [b1, b0], [b1, b1], [b0, b1]], dtype=np.float32)
    homography = cv2.getPerspectiveTransform(src_pts, dst_pts)

    h, w = canvas.shape[:2]
    cv2.warpPerspective(
        patch_bgr,
        homography,
        (w, h),
        flags=cv2.INTER_AREA,
        borderMode=cv2.BORDER_TRANSPARENT,
        dst=canvas,
    )
    center_px = tuple(float(v) for v in np.mean(dst_pts, axis=0))
    return center_px


@unittest.skipIf(cv2 is None or np is None or not hasattr(cv2, "aruco"), "Cần OpenCV có cv2.aruco")
class TestFruitVisionFusion(unittest.TestCase):
    """Kiểm tra CIE Lab FruitDetector, FrameQuality, VisionFusionEngine và endpoints."""

    def test_lab_config_load_fallback_and_save_roundtrip(self) -> None:
        from vision_config import (
            DEFAULT_FRUIT_LAB_THRESHOLDS,
            default_c930e_calibration,
            load_fruit_lab_config,
            pixel_depth_to_cam_mm,
            save_fruit_lab_config,
        )

        with tempfile.TemporaryDirectory() as tmp:
            missing = Path(tmp) / "nonexistent_lab.json"
            cfg = load_fruit_lab_config(missing)
            self.assertEqual(cfg, DEFAULT_FRUIT_LAB_THRESHOLDS)
            self.assertFalse(missing.exists())  # Không ghi đĩa khi load fallback

            cfg["red"]["a"] = [155, 250]
            saved_path = Path(tmp) / "fruit_lab_config.json"
            save_fruit_lab_config(cfg, saved_path)
            loaded = load_fruit_lab_config(saved_path)
            self.assertEqual(loaded["red"]["a"], [155, 250])

        calib = default_c930e_calibration(1280, 720)
        p_cam = pixel_depth_to_cam_mm(639.5 + 73.6, 359.5 - 36.8, 500.0, calib)
        np.testing.assert_allclose(p_cam, np.array([50.0, -25.0, 500.0]), atol=1e-4)

    def test_fruit_detector_red_yellow_and_rejects_rectangle_noise(self) -> None:
        from fruit_detector import FruitDetector, draw_fruits
        from vision_config import default_c930e_calibration

        calib = default_c930e_calibration(1280, 720)
        # Nền lá thông xanh (a* < 110 trong CIE Lab)
        frame = np.full((720, 1280, 3), (32, 125, 34), dtype=np.uint8)

        # Trái đỏ (BGR) bên trái
        cv2.circle(frame, (360, 360), 54, (28, 32, 215), -1, cv2.LINE_AA)
        # Trái vàng (BGR) gần tâm ảnh
        cv2.circle(frame, (640, 360), 52, (20, 205, 235), -1, cv2.LINE_AA)
        # Nhiễu hình chữ nhật dài màu đỏ (aspect ratio = 160/30 = 5.33 > 1.65) -> phải bị loại
        cv2.rectangle(frame, (900, 320), (1060, 350), (28, 32, 215), -1)

        detector = FruitDetector(calibration=calib, enable_clahe=True)
        dets_full = detector.detect(frame, depth_scale=1.0)
        dets_half = detector.detect(frame, depth_scale=0.5)

        for label, dets in (("full", dets_full), ("half", dets_half)):
            colors = {d.fruit_color: d for d in dets}
            self.assertEqual(len(dets), 2, msg=f"Số trái không khớp ở chế độ {label}: {dets}")
            self.assertIn("red", colors)
            self.assertIn("yellow", colors)

            red_d = colors["red"]
            yel_d = colors["yellow"]
            self.assertLess(abs(red_d.center_px[0] - 360.0), 4.0)
            self.assertLess(abs(red_d.center_px[1] - 360.0), 4.0)
            self.assertLess(abs(red_d.radius_px - 54.0), 4.0)

            self.assertLess(abs(yel_d.center_px[0] - 640.0), 4.0)
            self.assertEqual(yel_d.depth_source, "apparent_size")
            self.assertAlmostEqual(float(yel_d.fruit_cam_mm[2]), float(yel_d.est_z_apparent_mm), delta=1.0)
            self.assertGreater(red_d.circularity, 0.75)
            self.assertGreater(red_d.solidity, 0.85)

        annotated = draw_fruits(frame.copy(), dets_full)
        self.assertEqual(annotated.shape, frame.shape)

    def test_analyze_frame_quality_statuses(self) -> None:
        from fruit_detector import analyze_frame_quality

        # OK: nền có độ tương phản và cạnh sắc nét, sáng vừa
        ok_img = np.full((480, 640, 3), 120, dtype=np.uint8)
        for x in range(40, 600, 40):
            cv2.line(ok_img, (x, 30), (x, 450), (20, 20, 20), 3)
            cv2.line(ok_img, (x + 15, 30), (x + 15, 450), (210, 210, 210), 3)
        q_ok = analyze_frame_quality(ok_img)
        self.assertEqual(q_ok.status, "OK")
        self.assertTrue(q_ok.is_usable)

        # BLUR: làm mờ mạnh khung cảnh có độ sáng trung bình
        blur_img = cv2.GaussianBlur(ok_img, (35, 35), 12.0)
        q_blur = analyze_frame_quality(blur_img)
        self.assertEqual(q_blur.status, "BLUR")
        self.assertFalse(q_blur.is_usable)

        # DARK: khung hình tối
        dark_img = np.full((480, 640, 3), 12, dtype=np.uint8)
        q_dark = analyze_frame_quality(dark_img)
        self.assertEqual(q_dark.status, "DARK")
        self.assertFalse(q_dark.is_usable)

        # GLARE: khung hình cháy sáng
        glare_img = np.full((480, 640, 3), 250, dtype=np.uint8)
        q_glare = analyze_frame_quality(glare_img)
        self.assertEqual(q_glare.status, "GLARE")
        self.assertFalse(q_glare.is_usable)

    def test_vision_fusion_fused_tag_only_and_fruit_only(self) -> None:
        from apriltag_detector import AprilTagDetector
        from fruit_detector import FruitDetector
        from vision_config import default_c930e_calibration
        from vision_fusion import VisionFusionEngine

        calib = default_c930e_calibration(1280, 720)
        frame = np.full((720, 1280, 3), (32, 125, 34), dtype=np.uint8)

        # 1) FUSED: Trái đỏ tâm tại (-120.0, -15.0, 500.0), Tag ID=1 gắn mép trên (-120.0, -55.0, 500.0)
        # (không cài TAG_TO_FRUIT_OFFSET -> tâm tag lệch 40mm khỏi tâm trái; vẽ trái trước để tag không bị che)
        fx = float(calib.camera_matrix[0, 0])
        cx0 = float(calib.camera_matrix[0, 2])
        cy0 = float(calib.camera_matrix[1, 2])
        fruit1_u = int(round(cx0 + (-120.0) * fx / 500.0))
        fruit1_v = int(round(cy0 + (-15.0) * fx / 500.0))
        fruit1_r = int(round(fx * 40.0 / 500.0))
        cv2.circle(frame, (fruit1_u, fruit1_v), fruit1_r, (25, 35, 220), -1, cv2.LINE_AA)
        _draw_apriltag_at(
            frame,
            calib,
            "DICT_APRILTAG_36h11",
            tag_id=1,
            tag_size_mm=35.0,
            tvec_mm=(-120.0, -55.0, 500.0),
        )

        # 2) TAG_ONLY: Tag ID=2 không có trái màu đi kèm
        _draw_apriltag_at(
            frame,
            calib,
            "DICT_APRILTAG_36h11",
            tag_id=2,
            tag_size_mm=35.0,
            tvec_mm=(160.0, -30.0, 520.0),
        )

        # 3) FRUIT_ONLY: Trái vàng gần tâm ảnh không gắn AprilTag
        cv2.circle(frame, (int(round(cx0)), int(round(cy0 + 60))), 52, (20, 210, 235), -1, cv2.LINE_AA)

        tag_det = AprilTagDetector(
            dict_name="DICT_APRILTAG_36h11",
            calibration=calib,
            home_tag_ids={1, 2},
        )
        fruit_det = FruitDetector(calibration=calib)
        engine = VisionFusionEngine(tag_detector=tag_det, fruit_detector=fruit_det)

        targets, tags, fruits, fq = engine.detect_and_fuse(frame)
        self.assertTrue(fq.is_usable)
        self.assertEqual(len(tags), 2)
        self.assertGreaterEqual(len(fruits), 2)

        by_id = {t.target_id: t for t in targets}
        self.assertIn("tag_1", by_id)
        t_fused = by_id["tag_1"]
        self.assertEqual(t_fused.source, "fused")
        self.assertTrue(t_fused.fruit_verified)
        self.assertTrue(t_fused.auto_offset_refined)
        self.assertEqual(t_fused.fruit_color, "red")
        # Tọa độ 3D phải bám tâm quả (-120, -15, 500) chứ không kẹt tại tâm tag (-120, -55, 500)
        self.assertAlmostEqual(float(t_fused.fruit_cam_mm[1]), -15.0, delta=6.0)

        self.assertIn("tag_2", by_id)
        t_tag_only = by_id["tag_2"]
        self.assertEqual(t_tag_only.source, "tag_only")
        self.assertFalse(t_tag_only.fruit_verified)

        fruit_only_list = [t for t in targets if t.source == "fruit_only"]
        self.assertEqual(len(fruit_only_list), 1)
        self.assertEqual(fruit_only_list[0].fruit_color, "yellow")
        self.assertTrue(fruit_only_list[0].fruit_verified)
        self.assertAlmostEqual(float(fruit_only_list[0].fruit_cam_mm[2]), float(fx * 40.0 / 52.0), delta=25.0)

        # Kiểm tra vẽ overlay không lỗi và giữ kích thước khung hình
        vis = engine.draw_fused_overlay(frame.copy(), targets, tags, fruits, fq)
        self.assertEqual(vis.shape, frame.shape)

    def test_circle_roi_verification_for_non_lab_ornament(self) -> None:
        from apriltag_detector import AprilTagDetector
        from vision_config import default_c930e_calibration
        from vision_fusion import (
            build_targets_from_tags_with_circle_verify,
            draw_tag_circle_overlay,
            verify_circle_near_tag,
        )

        calib = default_c930e_calibration(1280, 720)
        fx = float(calib.camera_matrix[0, 0])
        cx0 = float(calib.camera_matrix[0, 2])
        cy0 = float(calib.camera_matrix[1, 2])

        # Nền tối tương tự tán cây thông, quả châu xám bạc (không thuộc ngưỡng đỏ/vàng CIE Lab)
        frame = np.full((720, 1280, 3), (28, 60, 28), dtype=np.uint8)
        u_ball = int(round(cx0 + (-100.0) * fx / 500.0))
        v_ball = int(round(cy0 + 5.0 * fx / 500.0))
        r_ball = int(round(fx * 40.0 / 500.0))
        cv2.circle(frame, (u_ball, v_ball), r_ball, (185, 185, 190), -1, cv2.LINE_AA)
        cv2.circle(frame, (u_ball - r_ball // 3, v_ball - r_ball // 3), max(5, r_ball // 5), (245, 245, 248), -1, cv2.LINE_AA)

        # AprilTag #3 gắn sát mép trên quả châu (chồng/lệch nhẹ 50mm)
        _draw_apriltag_at(
            frame,
            calib,
            "DICT_APRILTAG_36h11",
            tag_id=3,
            tag_size_mm=35.0,
            tvec_mm=(-100.0, -50.0, 500.0),
        )
        # AprilTag #4 đứng riêng không có hình tròn đi kèm
        _draw_apriltag_at(
            frame,
            calib,
            "DICT_APRILTAG_36h11",
            tag_id=4,
            tag_size_mm=35.0,
            tvec_mm=(190.0, -20.0, 520.0),
        )

        det = AprilTagDetector(dict_name="DICT_APRILTAG_36h11", calibration=calib)
        tags = det.detect(frame)
        self.assertEqual(len(tags), 2)
        tag3 = next(t for t in tags if t.tag_id == 3)
        cv_res = verify_circle_near_tag(frame, tag3, calib)
        self.assertIsNotNone(cv_res)
        self.assertTrue(cv_res.verified)
        self.assertLess(abs(cv_res.center_px[0] - u_ball), 8.0)
        self.assertLess(abs(cv_res.center_px[1] - v_ball), 8.0)

        targets = build_targets_from_tags_with_circle_verify(frame, tags, det, enable_circle_verify=True)
        by_id = {t.target_id: t for t in targets}
        self.assertEqual(by_id["tag_3"].source, "fused")
        self.assertTrue(by_id["tag_3"].fruit_verified)
        self.assertEqual(by_id["tag_3"].fruit_color, "circle")
        self.assertTrue(by_id["tag_3"].auto_offset_refined)
        self.assertAlmostEqual(float(by_id["tag_3"].fruit_cam_mm[1]), 5.0, delta=10.0)

        self.assertEqual(by_id["tag_4"].source, "tag_only")
        self.assertFalse(by_id["tag_4"].fruit_verified)

        vis = draw_tag_circle_overlay(frame.copy(), targets, tags, det)
        self.assertEqual(vis.shape, frame.shape)

    def test_rank_harvest_targets_priority_order(self) -> None:
        from vision_fusion import HarvestTarget, rank_harvest_targets

        def _mk(tid: str, src: str, origin: str, ws: bool, r_xy: float, z_rob: float) -> HarvestTarget:
            return HarvestTarget(
                target_id=tid,
                source=src,
                tag_id=None,
                fruit_origin=origin,
                fruit_color="red",
                fruit_verified=(src != "tag_only"),
                auto_offset_refined=False,
                confidence=0.9,
                fruit_cam_mm=np.array([0.0, 0.0, 500.0]),
                fruit_robot_mm=np.array([r_xy, 125.0, z_rob]),
                fruit_arm_mm=np.array([r_xy, 0.0, z_rob - 675.0]),
                distance_cam_mm=500.0,
                radial_arm_xy_mm=r_xy,
                in_workspace=ws,
                lift_reachable=ws,
                ik_angles_deg=(0.0, 20.0, -30.0) if ws else None,
                reproj_error_px=0.5,
            )

        items = [
            _mk("out_ws", "fused", "home", False, 300.0, 700.0),
            _mk("opp_fused", "fused", "opponent", True, 250.0, 700.0),
            _mk("fruit_only", "fruit_only", "unknown", True, 260.0, 700.0),
            _mk("tag_only", "tag_only", "home", True, 260.0, 700.0),
            _mk("fused_far", "fused", "home", True, 420.0, 900.0),
            _mk("fused_near_low", "fused", "home", True, 320.0, 550.0),
            _mk("fused_near_high", "fused", "home", True, 320.0, 820.0),
        ]
        ranked = [t.target_id for t in rank_harvest_targets(items)]
        self.assertEqual(
            ranked,
            [
                "fused_near_high",
                "fused_near_low",
                "fused_far",
                "tag_only",
                "fruit_only",
                "opp_fused",
                "out_ws",
            ],
        )

    def test_multi_frame_jitter_and_samples_used(self) -> None:
        from apriltag_detector import AprilTagDetector
        from fruit_detector import FruitDetector
        from vision_config import default_c930e_calibration
        from vision_fusion import VisionFusionEngine

        calib = default_c930e_calibration(1280, 720)
        fx = float(calib.camera_matrix[0, 0])
        cx0 = float(calib.camera_matrix[0, 2])
        cy0 = float(calib.camera_matrix[1, 2])

        frames = []
        for dx_mm in (-2.0, 0.0, 3.0):
            f = np.full((720, 1280, 3), (32, 125, 34), dtype=np.uint8)
            fu = int(round(cx0 + dx_mm * fx / 500.0))
            fv = int(round(cy0 + 0.0 * fx / 500.0))
            fr = int(round(fx * 40.0 / 500.0))
            cv2.circle(f, (fu, fv), fr, (25, 35, 220), -1, cv2.LINE_AA)
            _draw_apriltag_at(
                f, calib, "DICT_APRILTAG_36h11", tag_id=7, tag_size_mm=35.0, tvec_mm=(dx_mm, -40.0, 500.0)
            )
            # Thêm 1 trái fruit_only ổn định
            cv2.circle(f, (int(round(cx0 + 220 + dx_mm)), int(round(cy0))), fr, (20, 210, 235), -1, cv2.LINE_AA)
            frames.append(f)

        engine = VisionFusionEngine(
            tag_detector=AprilTagDetector(calibration=calib),
            fruit_detector=FruitDetector(calibration=calib),
        )
        targets, _, _, fq = engine.detect_and_fuse_multi_frame(frames, min_hits=2)
        self.assertTrue(fq.is_usable)
        fused = [t for t in targets if t.source == "fused"]
        fruit_only = [t for t in targets if t.source == "fruit_only"]
        self.assertEqual(len(fused), 1)
        self.assertEqual(fused[0].samples_used, 3)
        self.assertGreater(fused[0].pose_jitter_mm, 0.5)
        self.assertEqual(len(fruit_only), 1)
        self.assertEqual(fruit_only[0].samples_used, 3)

    def test_onnx_adapter_safe_when_missing(self) -> None:
        from fruit_detector import OnnxYoloFruitDetector

        det = OnnxYoloFruitDetector("vision_rpi/models/nonexistent.onnx")
        self.assertFalse(det.is_loaded)
        dummy = np.zeros((480, 640, 3), dtype=np.uint8)
        self.assertEqual(det.detect(dummy), [])

    def test_http_endpoints_targets_and_status(self) -> None:
        from camera_stream import MJPEGStreamServer, process_frame

        frame = np.full((480, 640, 3), (32, 125, 34), dtype=np.uint8)
        cv2.circle(frame, (320, 240), 42, (25, 35, 220), -1, cv2.LINE_AA)
        processed = process_frame(frame, fps=25.0, portrait_rotation="none", enable_apriltag=True, enable_fruit=True)
        self.assertEqual(processed.shape, (480, 640, 3))

        class _MockCap:
            def __init__(self, img):
                self._img = img

            def get(self, prop_id):
                if prop_id == cv2.CAP_PROP_FRAME_WIDTH:
                    return 640.0
                if prop_id == cv2.CAP_PROP_FRAME_HEIGHT:
                    return 480.0
                return 0.0

            def set(self, _prop_id, _val):
                return True

            def read(self):
                return True, self._img.copy()

        still_img = np.full((720, 1280, 3), (32, 125, 34), dtype=np.uint8)
        cv2.circle(still_img, (640, 360), 55, (20, 210, 235), -1, cv2.LINE_AA)
        server = MJPEGStreamServer(host="127.0.0.1", port=0, cap=_MockCap(still_img))
        server.start()
        base = f"http://127.0.0.1:{server.port}"
        try:
            with urllib.request.urlopen(f"{base}/api/targets", timeout=2.0) as r:
                self.assertEqual(r.status, 200)
                tdata = json.loads(r.read().decode("utf-8"))
                self.assertGreaterEqual(tdata["count"], 1)
                self.assertIn("frame_quality", tdata)
                self.assertIn("targets", tdata)
                self.assertEqual(tdata["targets"][0]["fruit_color"], "red")

            with urllib.request.urlopen(f"{base}/api/status", timeout=2.0) as r:
                self.assertEqual(r.status, 200)
                sdata = json.loads(r.read().decode("utf-8"))
                self.assertIn("frame_quality", sdata)
                self.assertGreaterEqual(sdata["targets_count"], 1)
                self.assertIn("targets_count", sdata["cam_main"])
                self.assertIn("fused_count", sdata)
                self.assertIn("fruit_only_count", sdata)

            with urllib.request.urlopen(f"{base}/snapshot_targets?frames=2", timeout=2.0) as r:
                self.assertEqual(r.status, 200)
                snap = json.loads(r.read().decode("utf-8"))
                self.assertEqual(snap["count"], 1)
                self.assertEqual(snap["targets"][0]["fruit_color"], "yellow")
                self.assertGreater(snap["targets"][0]["fruit_cam_mm"][2], 450.0)
                self.assertLess(snap["targets"][0]["fruit_cam_mm"][2], 620.0)

            with urllib.request.urlopen(f"{base}/snapshot_targets?frames=2&format=jpg", timeout=2.0) as r:
                self.assertEqual(r.status, 200)
                self.assertEqual(r.headers.get("Content-Type"), "image/jpeg")
                jpg_bytes = r.read()
                self.assertTrue(jpg_bytes.startswith(b"\xff\xd8"))
        finally:
            server.stop()

    def test_cli_tune_lab_and_fuse_scan_with_image(self) -> None:
        from apriltag_cli import main as cli_main

        with tempfile.TemporaryDirectory() as tmp:
            img_path = Path(tmp) / "fruit_center.png"
            cfg_path = Path(tmp) / "lab.json"
            img = np.full((480, 640, 3), (32, 125, 34), dtype=np.uint8)
            cv2.circle(img, (320, 240), 70, (25, 35, 220), -1, cv2.LINE_AA)
            cv2.imwrite(str(img_path), img)

            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc_tune = cli_main(
                    [
                        "tune-lab",
                        "--image",
                        str(img_path),
                        "--color",
                        "red",
                        "--roi-size",
                        "40",
                        "--save",
                        "--config",
                        str(cfg_path),
                    ]
                )
            self.assertEqual(rc_tune, 0)
            self.assertTrue(cfg_path.exists())

            fuse_buf = io.StringIO()
            with contextlib.redirect_stdout(fuse_buf):
                rc_fuse = cli_main(["fuse-scan", "--image", str(img_path), "--json"])
            self.assertEqual(rc_fuse, 0)
            fuse_json = json.loads(fuse_buf.getvalue())
            self.assertEqual(fuse_json["count"], 1)
            self.assertEqual(fuse_json["targets"][0]["fruit_color"], "red")


if __name__ == "__main__":
    unittest.main()
