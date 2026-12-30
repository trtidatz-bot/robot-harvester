"""Unit tests cho Core Fruit-Scanning Pipeline (Ý tưởng 1 v2) & cấu hình độ cao camera động.

Chạy độc lập:
  python -m unittest discover -s vision_rpi/tests -v
"""

from __future__ import annotations

import json
import math
import sys
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request
from pathlib import Path

VISION_DIR = Path(__file__).resolve().parents[1]
if str(VISION_DIR) not in sys.path:
    sys.path.insert(0, str(VISION_DIR))

import numpy as np

try:
    import cv2
except ImportError:
    cv2 = None


def _project_world_to_uv(
    p_world_robot: np.ndarray,
    t_cam_from_world: np.ndarray,
    calib,
) -> tuple[float, float, float]:
    p_cam = t_cam_from_world[:3, :3] @ p_world_robot + t_cam_from_world[:3, 3]
    z = float(p_cam[2])
    fx = float(calib.camera_matrix[0, 0])
    fy = float(calib.camera_matrix[1, 1])
    cx = float(calib.camera_matrix[0, 2])
    cy = float(calib.camera_matrix[1, 2])
    return (cx + fx * float(p_cam[0]) / z, cy + fy * float(p_cam[1]) / z, z)


class TestCameraPoseAndStepProtocol(unittest.TestCase):
    def test_camera_pose_config_defaults_validation_and_roundtrip(self) -> None:
        from vision_config import (
            camera_pose_to_matrix,
            default_camera_pose_config,
            load_camera_pose_config,
            save_camera_pose_config,
            validate_camera_pose_config,
        )

        defaults = default_camera_pose_config()
        self.assertEqual(defaults["z_mm"], 1209.0)
        self.assertEqual(defaults["stereo_num_stops"], 3)
        self.assertEqual(defaults["stereo_step_mm"], 150.0)

        with tempfile.TemporaryDirectory() as tmp:
            missing = Path(tmp) / "missing_pose.json"
            self.assertEqual(load_camera_pose_config(missing)["z_mm"], 1209.0)
            self.assertFalse(missing.exists())

            cfg_path = Path(tmp) / "camera_pose_config.json"
            saved = save_camera_pose_config({"z_mm": 1209.0, "pitch_deg": 12.5, "portrait_rotation": "90_ccw"}, cfg_path)
            self.assertEqual(saved["z_mm"], 1209.0)
            loaded = load_camera_pose_config(cfg_path)
            self.assertEqual(loaded["z_mm"], 1209.0)
            self.assertEqual(loaded["pitch_deg"], 12.5)
            self.assertEqual(loaded["portrait_rotation"], "90_ccw")

            t_mat = camera_pose_to_matrix(loaded)
            self.assertEqual(t_mat.shape, (4, 4))
            self.assertAlmostEqual(float(t_mat[2, 3]), 1209.0, places=3)

        for bad in (
            {"z_mm": 100.0},
            {"z_mm": 1700.0},
            {"stereo_num_stops": 4},
            {"stereo_step_mm": 50.0},
            {"portrait_rotation": "45_deg"},
            {"yolo_conf": 1.2},
        ):
            with self.assertRaises(ValueError):
                validate_camera_pose_config(bad)

    def test_step_done_16_bytes_roundtrip_and_execute_step(self) -> None:
        from uart_health import (
            DriveMode,
            FrameParser,
            ImuOdomFlags,
            ImuOdomPayload,
            MsgType,
            StepDoneFlags,
            StepDonePayload,
            UartHealthReporter,
            imu_odom_to_dict,
            pack_frame,
            pack_step_done,
            step_done_to_dict,
            unpack_step_done,
        )

        sample = StepDonePayload(
            delta_y_mm_x10=1504,
            delta_lr_diff_mm_x10=-12,
            delta_yaw_deg_x100=152,
            delta_pitch_deg_x10=4,
            delta_roll_deg_x10=-2,
            settle_ms=180,
            cmd_seq=7,
            status_flags=int(StepDoneFlags.SETTLED | StepDoneFlags.GYRO_BIAS_OK),
        )
        raw = pack_step_done(sample)
        self.assertEqual(len(raw), 16)
        unpacked = unpack_step_done(raw)
        self.assertEqual(unpacked, sample)

        d = step_done_to_dict(unpacked)
        assert d is not None
        self.assertAlmostEqual(d["delta_y_mm"], 150.4, places=1)
        self.assertAlmostEqual(d["delta_yaw_deg"], 1.52, places=2)
        self.assertTrue(d["settled"])
        self.assertTrue(d["gyro_bias_ok"])
        self.assertFalse(d["slip_skew_warn"])

        odom_d = imu_odom_to_dict(
            ImuOdomPayload(flags=int(ImuOdomFlags.IMU_OK | ImuOdomFlags.DRIVE_SETTLED | ImuOdomFlags.SLIP_SKEW_WARN))
        )
        assert odom_d is not None
        self.assertTrue(odom_d["drive_settled"])
        self.assertTrue(odom_d["slip_skew_warn"])

        # Mock serial test for execute_motion_stereo_step()
        reporter = UartHealthReporter(port="MOCK")

        class _FakeSerial:
            def __init__(self, rep: UartHealthReporter) -> None:
                self._rep = rep
                self._parser = FrameParser()

            def write(self, data: bytes) -> int:
                for seq, mtype, payload in self._parser.feed(data):
                    if mtype == int(MsgType.CMD_DRIVE):
                        mode = payload[4]
                        assert mode == int(DriveMode.DRIVE_STEP_DIST)

                        def _reply(rx_seq: int) -> None:
                            ack = pack_frame(1, int(MsgType.MSG_ACK), bytes([rx_seq, mtype]))
                            done = pack_frame(
                                2,
                                int(MsgType.MSG_STEP_DONE),
                                pack_step_done(
                                    StepDonePayload(
                                        delta_y_mm_x10=1500,
                                        delta_yaw_deg_x100=125,
                                        cmd_seq=rx_seq,
                                        status_flags=int(StepDoneFlags.SETTLED | StepDoneFlags.GYRO_BIAS_OK),
                                    )
                                ),
                            )
                            time.sleep(0.02)
                            self._rep.process_rx_bytes(ack)
                            time.sleep(0.02)
                            self._rep.process_rx_bytes(done)

                        threading.Thread(target=_reply, args=(seq,), daemon=True).start()
                return len(data)

            def close(self) -> None:
                pass

        reporter._ser = _FakeSerial(reporter)
        res = reporter.execute_motion_stereo_step(dist_mm=150, speed_mm_s=100, timeout_s=1.0)
        self.assertTrue(res["ok"])
        self.assertEqual(res["step_done_dict"]["delta_y_mm"], 150.0)
        self.assertEqual(res["step_done_dict"]["delta_yaw_deg"], 1.25)

    def test_detach_workspace_high_and_low_fruit(self) -> None:
        from vision_config import check_clamshell_detach_workspace

        ok_hi, _, rz_hi = check_clamshell_detach_workspace((450.0, 125.0, 650.0))
        self.assertTrue(ok_hi)
        self.assertEqual(rz_hi, (-30.0, -55.0))

        ok_lo, _, rz_lo = check_clamshell_detach_workspace((650.0, 125.0, 290.0))
        self.assertTrue(ok_lo)
        self.assertEqual(rz_lo, (-40.0, -25.0))


@unittest.skipIf(cv2 is None, "Cần OpenCV")
class TestFruitScanPipeline(unittest.TestCase):
    def test_3pt_motion_stereo_with_yaw_pitch_noise_and_slip_skip(self) -> None:
        from fruit_scan_pipeline import (
            Fruit2DObservation,
            StereoViewSnapshot,
            compose_view_poses,
            triangulate_stereo_views,
        )
        from uart_health import StepDoneFlags, StepDonePayload
        from vision_config import camera_pose_to_matrix, default_c930e_calibration, validate_camera_pose_config

        # Cấu hình mặc định mới Z_cam=425 mm, Pitch=+18 deg, Portrait 1080x1920
        pose_cfg = validate_camera_pose_config(
            {"x_mm": 0.0, "y_mm": 155.0, "z_mm": 425.0, "pitch_deg": 18.0, "portrait_rotation": "90_ccw"}
        )
        t_cam = camera_pose_to_matrix(pose_cfg)
        calib = default_c930e_calibration(1080, 1920)
        fx = float(calib.camera_matrix[0, 0])

        # 3 trái mẫu ở hệ Robot cuối cùng (View 2) + 1 nhiễu berry ngoài hình trụ tán
        gt_fruits = [
            ("mango", 480.0, 140.0, 860.0, 35.0),
            ("pumpkin", 460.0, 165.0, 460.0, 32.0),
            ("persimmon", 520.0, 155.0, 640.0, 35.0),
        ]
        # Bước 0->1: +150 mm, lệch yaw +1.5°, pitch +0.4°
        step1 = StepDonePayload(
            delta_y_mm_x10=1500,
            delta_yaw_deg_x100=150,
            delta_pitch_deg_x10=4,
            delta_roll_deg_x10=0,
            status_flags=int(StepDoneFlags.SETTLED | StepDoneFlags.GYRO_BIAS_OK),
        )
        # Bước 1->2: +150 mm, lệch yaw -1.2°, pitch -0.3°
        step2 = StepDonePayload(
            delta_y_mm_x10=1500,
            delta_yaw_deg_x100=-120,
            delta_pitch_deg_x10=-3,
            delta_roll_deg_x10=0,
            status_flags=int(StepDoneFlags.SETTLED | StepDoneFlags.GYRO_BIAS_OK),
        )
        steps = [None, step1, step2]
        t_cw_list = compose_view_poses(steps, t_cam)

        views: list[StereoViewSnapshot] = []
        for vi in range(3):
            obs: list[Fruit2DObservation] = []
            for f_cls, gx, gy, gz, diam_mm in gt_fruits:
                u, v, zc = _project_world_to_uv(np.array([gx, gy, gz]), t_cw_list[vi], calib)
                rad_px = 0.5 * diam_mm * fx / zc
                obs.append(
                    Fruit2DObservation(
                        fruit_class=f_cls,
                        confidence=0.92,
                        center_px=(u, v),
                        bbox_xywh=(int(u - rad_px), int(v - rad_px), int(2 * rad_px), int(2 * rad_px)),
                        radius_px=rad_px,
                        refined_by_opencv=True,
                        aruco_id=None,
                        aruco_depth_mm=None,
                    )
                )
            # Thêm nhiễu quả berry ở xa ngoài tán (sẽ bị size/cylinder gate loại bỏ)
            obs.append(
                Fruit2DObservation(
                    fruit_class="persimmon",
                    confidence=0.55,
                    center_px=(100.0, 200.0),
                    bbox_xywh=(90, 190, 20, 20),
                    radius_px=5.0,
                )
            )
            views.append(
                StereoViewSnapshot(
                    view_idx=vi,
                    frame_shape=(1920, 1080),
                    detections_2d=tuple(obs),
                    step_from_prev=steps[vi],
                )
            )

        results = triangulate_stereo_views(views, calib, t_cam, tree_center_xy_mm=(500.0, 150.0))
        self.assertEqual(len(results), 3)
        # Kiểm tra xếp hạng DƯỚI -> TRÊN (pumpkin 460 -> persimmon 640 -> mango 860)
        self.assertEqual([t.fruit_class for t in results], ["pumpkin", "persimmon", "mango"])
        self.assertEqual([t.pick_order for t in results], [1, 2, 3])
        for target, (f_cls, gx, gy, gz, _) in zip(
            results, sorted(gt_fruits, key=lambda x: x[3])
        ):
            self.assertEqual(target.depth_source, "stereo_3v")
            err_mm = float(np.linalg.norm(target.fruit_robot_mm - np.array([gx, gy, gz])))
            self.assertLess(err_mm, 3.0, f"{f_cls} err={err_mm:.2f} mm")

        # Kiểm chứng bỏ qua bước có cờ SLIP_SKEW_WARN vẫn giải được từ cặp sạch còn lại
        step2_slip = StepDonePayload(
            delta_y_mm_x10=1500,
            delta_lr_diff_mm_x10=65,
            delta_yaw_deg_x100=-120,
            status_flags=int(StepDoneFlags.SETTLED | StepDoneFlags.SLIP_SKEW_WARN),
        )
        views_slip = [
            views[0],
            views[1],
            StereoViewSnapshot(
                view_idx=2,
                frame_shape=(1920, 1080),
                detections_2d=views[2].detections_2d,
                step_from_prev=step2_slip,
            ),
        ]
        res_slip = triangulate_stereo_views(views_slip, calib, t_cam, tree_center_xy_mm=(500.0, 150.0))
        self.assertEqual(len(res_slip), 3)
        self.assertTrue(all(t.depth_source == "stereo_2v" for t in res_slip))

    def test_burst_fusion_glare_refiner_and_2crop_nms(self) -> None:
        from fruit_detector import OnnxYoloFruitDetector, refine_fruit_centroid_opencv
        from fruit_scan_pipeline import Fruit2DObservation, fuse_burst_detections

        # Burst fusion eliminates pendulum sway
        b0 = [Fruit2DObservation("mango", 0.9, (500.0, 600.0), (480, 575, 40, 50), 22.0)]
        b1 = [Fruit2DObservation("mango", 0.92, (520.0, 602.0), (500, 577, 40, 50), 22.0)]
        fused = fuse_burst_detections([b0, b1])
        self.assertEqual(len(fused), 1)
        self.assertAlmostEqual(fused[0].center_px[0], 510.0, places=1)

        # OpenCV glare-masked centroid refiner
        img = np.full((240, 240, 3), (32, 120, 35), dtype=np.uint8)
        cv2.circle(img, (120, 120), 26, (0, 130, 250), -1, cv2.LINE_AA)
        cv2.circle(img, (132, 110), 6, (255, 255, 255), -1, cv2.LINE_AA)  # specular glare spot
        (cu, cv_y), rad, refined = refine_fruit_centroid_opencv(img, (90, 90, 62, 62), fruit_class="pumpkin")
        self.assertTrue(refined)
        self.assertLess(math.hypot(cu - 120.0, cv_y - 120.0), 4.0)
        self.assertGreater(rad, 15.0)

        # 2-Crop ROI + cross-crop NMS with stubbed _infer_raw
        det = OnnxYoloFruitDetector(class_names=("pumpkin", "persimmon", "mango"), conf_threshold=0.5)
        det.is_loaded = True
        calls = []

        def _fake_infer(crop_img):
            calls.append(crop_img.shape[:2])
            # Single fruit placed near center of each crop (overlapping region!)
            h_c, w_c = crop_img.shape[:2]
            cx_in = 320.0
            cy_in = 590.0 if len(calls) == 1 else 50.0
            arr = np.zeros((1, 7, 1), dtype=np.float32)
            arr[0, :, 0] = [cx_in, cy_in, 40.0, 40.0, 0.9, 0.01, 0.01]
            return arr

        det._infer_raw = _fake_infer
        portrait_img = np.zeros((1920, 1080, 3), dtype=np.uint8)
        dets = det.detect_2crop_roi(portrait_img, apply_portrait_rotation=False, overlap_ratio=0.2)
        self.assertEqual(len(calls), 2)
        self.assertLessEqual(len(dets), 2)

    def test_http_camera_pose_api_and_403_lockout(self) -> None:
        from aruco_detector import ArucoDetector
        from camera_stream import CameraPoseConfigController, MJPEGStreamServer
        from fruit_scan_pipeline import FruitScanPipeline

        match_state = {"active": False}
        with tempfile.TemporaryDirectory() as tmp:
            pose_path = Path(tmp) / "camera_pose_config.json"
            ar_det = ArucoDetector()
            pipe = FruitScanPipeline(aruco_detector=ar_det)
            pose_ctrl = CameraPoseConfigController(config_path=pose_path, scan_pipeline=pipe, aruco_detector=ar_det)

            server = MJPEGStreamServer(
                host="127.0.0.1",
                port=0,
                detector=ar_det,
                camera_pose_controller=pose_ctrl,
                scan_pipeline=pipe,
                sensors_provider=lambda: {"safety": {"match_active": match_state["active"]}},
            )
            server.start()
            base = f"http://127.0.0.1:{server.port}"
            try:
                with urllib.request.urlopen(f"{base}/api/camera/pose", timeout=2.0) as r:
                    data = json.loads(r.read().decode("utf-8"))
                    self.assertEqual(data["config"]["z_mm"], 1209.0)

                req = urllib.request.Request(
                    f"{base}/api/camera/pose",
                    data=json.dumps({"z_mm": 540.0, "pitch_deg": 14.0}).encode("utf-8"),
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with urllib.request.urlopen(req, timeout=2.0) as r:
                    upd = json.loads(r.read().decode("utf-8"))
                    self.assertEqual(upd["config"]["z_mm"], 540.0)
                    # Hot-reloaded straight into ArucoDetector extrinsics
                    self.assertAlmostEqual(float(ar_det.t_cam_to_robot[2, 3]), 540.0, places=2)

                with urllib.request.urlopen(f"{base}/api/scan/latest", timeout=2.0) as r:
                    self.assertIn("targets", json.loads(r.read().decode("utf-8")))

                # Lock HTTP 403 during active match
                match_state["active"] = True
                req_lock = urllib.request.Request(
                    f"{base}/api/camera/pose",
                    data=json.dumps({"z_mm": 400.0}).encode("utf-8"),
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with self.assertRaises(urllib.error.HTTPError) as ctx:
                    urllib.request.urlopen(req_lock, timeout=2.0)
                self.assertEqual(ctx.exception.code, 403)
            finally:
                server.stop()

    def test_live_yolo_overlay_and_scan_snapshot_api(self) -> None:
        import camera_stream as cs
        from aruco_detector import ArucoDetector
        from camera_stream import LiveYoloOverlayWorker, MJPEGStreamServer, render_scan_snapshot_jpeg
        from fruit_scan_pipeline import Fruit2DObservation, FruitScanPipeline

        match_state = {"active": False}
        ar_det = ArucoDetector()
        pipe = FruitScanPipeline(aruco_detector=ar_det)
        worker = LiveYoloOverlayWorker(
            scan_pipeline=pipe,
            match_locked_provider=lambda: match_state["active"],
            has_clients_provider=lambda: True,
            enabled=True,
        )

        # Draw overlay safe when empty and paused during match
        blank = np.zeros((480, 360, 3), dtype=np.uint8)
        info_empty = worker.draw_overlay(blank)
        self.assertEqual(info_empty["count"], 0)
        match_state["active"] = True
        info_paused = worker.draw_overlay(blank.copy())
        self.assertIn("PAUSED", info_paused["hud"])
        match_state["active"] = False

        # Snapshot rendering produces valid JPEG bytes
        obs = [Fruit2DObservation("fruit", 0.88, (180.0, 240.0), (150, 210, 60, 60), 30.0, True)]
        jpg = render_scan_snapshot_jpeg(blank, targets=[], observations=obs, aruco_detector=ar_det)
        self.assertGreater(len(jpg), 500)

        with cs._LATEST_SCAN_LOCK:
            cs._LATEST_SCAN_JPEG = b""

        server = MJPEGStreamServer(
            host="127.0.0.1",
            port=0,
            detector=ar_det,
            scan_pipeline=pipe,
            live_yolo_worker=worker,
            sensors_provider=lambda: {"safety": {"match_active": match_state["active"]}},
        )
        server.start()
        base = f"http://127.0.0.1:{server.port}"
        try:
            # GET /api/yolo/live
            with urllib.request.urlopen(f"{base}/api/yolo/live", timeout=2.0) as r:
                st = json.loads(r.read().decode("utf-8"))
                self.assertTrue(st["enabled"])

            # POST /api/yolo/live toggle OFF & ON
            for flag in (False, True):
                req = urllib.request.Request(
                    f"{base}/api/yolo/live",
                    data=json.dumps({"enabled": flag}).encode("utf-8"),
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with urllib.request.urlopen(req, timeout=2.0) as r:
                    self.assertEqual(json.loads(r.read().decode("utf-8"))["enabled"], flag)

            # GET /api/scan/snapshot -> 404 when empty, 200 JPEG when populated
            with self.assertRaises(urllib.error.HTTPError) as ctx404:
                urllib.request.urlopen(f"{base}/api/scan/snapshot", timeout=2.0)
            self.assertEqual(ctx404.exception.code, 404)

            with cs._LATEST_SCAN_LOCK:
                cs._LATEST_SCAN_JPEG = jpg
            with urllib.request.urlopen(f"{base}/api/scan/snapshot", timeout=2.0) as r:
                self.assertEqual(r.headers.get("Content-Type"), "image/jpeg")
                self.assertEqual(r.read(), jpg)

            # HTTP 403 lock on POST /api/yolo/live during match
            match_state["active"] = True
            req_lock = urllib.request.Request(
                f"{base}/api/yolo/live",
                data=json.dumps({"enabled": False}).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with self.assertRaises(urllib.error.HTTPError) as ctx403:
                urllib.request.urlopen(req_lock, timeout=2.0)
            self.assertEqual(ctx403.exception.code, 403)
        finally:
            server.stop()

    def test_roi_aruco_covers_high_marker_and_filters_blue_wire_cap(self) -> None:
        from aruco_detector import ArucoDetector
        from fruit_detector import refine_fruit_centroid_opencv
        from fruit_scan_pipeline import detect_aruco_in_fruit_roi
        from vision_config import default_c930e_calibration

        # Tái hiện mẫu treo cuối: thẻ ArUco 14 mm nằm cao ~2.3*bh phía trên tâm trái do dây xanh + nam châm
        calib = default_c930e_calibration(1080, 1920)
        canvas = np.full((1920, 1080, 3), (30, 80, 30), dtype=np.uint8)
        fx, cx0, cy0 = float(calib.camera_matrix[0, 0]), float(calib.camera_matrix[0, 2]), float(calib.camera_matrix[1, 2])
        # Vẽ thẻ DICT_4X4_100 ID 18 tại vị trí trên cao (cách tâm quả ~230 px -> ~2.3*bh khi bh=100)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
        m_px, b_px = 42, 6
        patch = np.full((m_px + 2 * b_px, m_px + 2 * b_px), 255, dtype=np.uint8)
        patch[b_px : b_px + m_px, b_px : b_px + m_px] = cv2.aruco.generateImageMarker(dictionary, 18, m_px)
        px0, py0 = 510, 620
        canvas[py0 : py0 + patch.shape[0], px0 : px0 + patch.shape[1]] = cv2.cvtColor(patch, cv2.COLOR_GRAY2BGR)
        # Bbox trái ở dưới thẻ: center=(537, 877), bh=100 -> đỉnh thẻ ở 620, lệch lên ~2.57*bh
        bbox = (487, 827, 100, 100)
        ar_det = ArucoDetector(calibration=calib)
        mid, depth_mm = detect_aruco_in_fruit_roi(canvas, bbox, ar_det, roi_scale=1.8)
        self.assertEqual(mid, 18)
        self.assertIsNotNone(depth_mm)
        self.assertGreater(float(depth_mm), 120.0)

        # Kiểm chứng bộ tinh chỉnh tâm OpenCV không bị dây xanh dương + nắp nam châm trắng/xám kéo lệch lên trên
        roi_img = np.full((260, 200, 3), (30, 105, 35), dtype=np.uint8)
        cv2.circle(roi_img, (100, 175), 30, (10, 130, 245), -1, cv2.LINE_AA)  # trái cam
        cv2.rectangle(roi_img, (95, 110), (105, 150), (220, 120, 20), -1)  # dây xanh dương
        cv2.rectangle(roi_img, (82, 85), (118, 112), (215, 215, 215), -1)  # nắp nam châm trắng/xám
        (cu, cv_y), _rad, refined = refine_fruit_centroid_opencv(roi_img, (60, 80, 80, 135), fruit_class="fruit")
        self.assertTrue(refined)
        self.assertLess(abs(cv_y - 175.0), 8.0)


if __name__ == "__main__":
    unittest.main()
