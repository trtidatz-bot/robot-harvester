"""Unit test cho UART1 Health Protocol, Camera 2 ArUco cây, Dashboard & API `/api/aruco/config`.

Chạy độc lập không cần phần cứng thật:
  python -m unittest discover -s vision_rpi/tests -v
"""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
import urllib.error
import urllib.request
from pathlib import Path

VISION_DIR = Path(__file__).resolve().parents[1]
if str(VISION_DIR) not in sys.path:
    sys.path.insert(0, str(VISION_DIR))

try:
    import cv2
except ImportError:
    cv2 = None


def _http_post_json(url: str, payload: dict) -> tuple[int, dict]:
    req = urllib.request.Request(
        url,
        data=json.dumps(payload).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=2.0) as resp:
            return resp.status, json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as err:
        return err.code, json.loads(err.read().decode("utf-8"))


class TestUartProtocolAndHealth(unittest.TestCase):
    def test_crc16_ccitt_standard_vector(self) -> None:
        from uart_health import crc16_ccitt

        self.assertEqual(crc16_ccitt(b"123456789"), 0x29B1)
        self.assertEqual(crc16_ccitt(b""), 0xFFFF)

    def test_pack_and_frame_parser_resilience(self) -> None:
        from uart_health import FrameParser, MsgType, pack_frame

        f1 = pack_frame(1, MsgType.MSG_HEARTBEAT, b"ping")
        f2 = pack_frame(2, MsgType.MSG_ACK, b"\x01\x11")
        parser = FrameParser()
        parsed = parser.feed(b"\x00\xFF\xAA\x12\x34" + f1 + f2)
        self.assertEqual(parsed, [(1, int(MsgType.MSG_HEARTBEAT), b"ping"), (2, int(MsgType.MSG_ACK), b"\x01\x11")])

        bad_crc = bytearray(f1)
        bad_crc[-1] ^= 0xFF
        parser.reset()
        self.assertEqual(parser.feed(bytes(bad_crc) + f2), [(2, int(MsgType.MSG_ACK), b"\x01\x11")])
        self.assertEqual(parser.crc_err_count, 1)

        with self.assertRaises(ValueError):
            pack_frame(3, MsgType.MSG_HEARTBEAT, b"A" * 65)

    def test_vision_health_and_esp_telemetry_structs(self) -> None:
        from uart_health import (
            CamStatus,
            DriveMode,
            EspTelemetryPayload,
            FsmState,
            VisionFlags,
            VisionHealthPayload,
            pack_esp_telemetry,
            pack_vision_health,
            unpack_esp_telemetry,
            unpack_vision_health,
        )

        self.assertEqual(int(DriveMode.SLOW_TREE), 2)
        health = VisionHealthPayload(
            cam_main_status=int(CamStatus.OK),
            cam_tree_status=int(CamStatus.UNSTABLE),
            cam_main_fps_x10=300,
            cam_tree_fps_x10=125,
            fruit_aruco_count=4,
            tree_aruco_id=2,
            fsm_state=int(FsmState.VISION_IK),
            vision_flags=int(VisionFlags.CAM_TREE_UNSTABLE | VisionFlags.STREAM_ACTIVE),
            uptime_s=1234,
        )
        raw_h = pack_vision_health(health)
        self.assertEqual(len(raw_h), 12)
        self.assertEqual(unpack_vision_health(raw_h), health)

        telem = EspTelemetryPayload(match_active=1, match_elapsed_s=230, hw_err_mask=0x02, arm_base_deg_x10=-450, arm_sh_deg_x10=625, arm_el_deg_x10=-1100)
        raw_t = pack_esp_telemetry(telem)
        self.assertEqual(len(raw_t), 10)
        self.assertEqual(unpack_esp_telemetry(raw_t), telem)

    def test_uart_reporter_rx_processing(self) -> None:
        from uart_health import EspTelemetryPayload, MsgType, UartHealthReporter, pack_esp_telemetry, pack_frame

        reporter = UartHealthReporter(port="COM_NONE")
        telem = EspTelemetryPayload(match_active=1, match_elapsed_s=42, hw_err_mask=0, arm_base_deg_x10=150, arm_sh_deg_x10=300, arm_el_deg_x10=-200)
        self.assertEqual(reporter.process_rx_bytes(pack_frame(7, MsgType.MSG_ESP_TELEMETRY, pack_esp_telemetry(telem))), 1)
        st = reporter.get_status()
        self.assertTrue(st["esp32_connected"])
        self.assertEqual(st["esp_telemetry"]["match_elapsed_s"], 42)


@unittest.skipIf(cv2 is None, "Thiếu OpenCV trong môi trường hiện tại")
class TestDualCameraAndServer(unittest.TestCase):
    def test_evaluate_camera_health_states(self) -> None:
        from camera_stream import evaluate_camera_health
        from uart_health import CamStatus

        t0 = 100.0
        self.assertEqual(evaluate_camera_health(False, 0, 0.0, 10.0, 10, t0, now=t0 + 1.0), CamStatus.INIT)
        self.assertEqual(evaluate_camera_health(True, 0, 29.5, 10.0, 10, t0, now=t0 + 5.0), CamStatus.OK)
        self.assertEqual(evaluate_camera_health(True, 0, 6.0, 10.0, 10, t0, now=t0 + 5.0), CamStatus.UNSTABLE)
        self.assertEqual(evaluate_camera_health(False, 1, 0.0, 10.0, 10, t0, now=t0 + 1.0), CamStatus.FAIL)
        self.assertEqual(evaluate_camera_health(True, 10, 30.0, 10.0, 10, t0, now=t0 + 5.0), CamStatus.FAIL)

    def test_select_csi_camera_num_and_usb_resolver(self) -> None:
        from unittest import mock

        import camera_stream
        from tree_aruco_camera import select_csi_camera_num

        self.assertIsNone(select_csi_camera_num([{"Model": "C93", "Id": "/usb@0,0-1.4", "Num": 0}]))
        self.assertEqual(
            select_csi_camera_num([
                {"Model": "C93", "Id": "/usb@0,0-1.4", "Num": 0},
                {"Model": "ov5647", "Id": "/soc/i2c@1/ov5647@36", "Num": 1},
            ]),
            1,
        )
        with mock.patch.object(camera_stream.sys, "platform", "linux"):
            with mock.patch.object(camera_stream, "_is_non_usb_v4l2_device", side_effect=lambda p: "video0" in p):
                with mock.patch.object(camera_stream.glob, "glob", side_effect=lambda pat: ["/dev/v4l/by-id/usb-046d_Logitech_C930-video-index0"] if "by-id" in pat else []):
                    self.assertEqual(camera_stream.resolve_usb_camera_source("auto"), "/dev/v4l/by-id/usb-046d_Logitech_C930-video-index0")

    def test_tree_worker_confirm_reset_and_hot_reload(self) -> None:
        if not hasattr(cv2, "aruco"):
            self.skipTest("OpenCV thiếu cv2.aruco")
        from aruco_cli import render_tree_aruco_card
        from tree_aruco_camera import TreeArucoCameraWorker, decode_tree_aruco_markers

        worker = TreeArucoCameraWorker(confirm_frames=2)
        self.assertEqual(worker.dict_name, "DICT_4X4_100")
        self.assertEqual(worker.marker_size_mm, 75.0)
        det_t3 = [{"text": "T3", "tree_id": 3, "marker_id": 3, "points": [], "center_px": [320.0, 240.0], "size_px": 150.0}]
        self.assertEqual(worker._update_confirmed_tree(det_t3, 1.0), 0)
        self.assertEqual(worker._update_confirmed_tree(det_t3, 1.1), 3)
        self.assertEqual(worker.get_status()["last_text"], "T3")
        worker.reset_tree()
        self.assertEqual(worker.get_status()["tree_id"], 0)

        # Kiểm tra thẻ PDF mặc định: nhận ID 2, từ chối ID 15
        self.assertEqual(len(decode_tree_aruco_markers(render_tree_aruco_card(2))), 1)
        self.assertEqual(decode_tree_aruco_markers(render_tree_aruco_card(15)), [])

        # Hot-reload sang DICT_5X5_100 ID 10..20
        updated = worker.update_aruco_config({"dict_name": "DICT_5X5_100", "marker_size_mm": 80.0, "id_min": 10, "id_max": 20, "confirm_frames": 3})
        self.assertEqual(updated["dict_name"], "DICT_5X5_100")
        card_5x5 = render_tree_aruco_card(12, dict_name="DICT_5X5_100")
        dets_5x5 = decode_tree_aruco_markers(card_5x5, dict_name=worker.dict_name, allowed_ids=worker.allowed_ids)
        self.assertEqual(len(dets_5x5), 1)
        self.assertEqual(dets_5x5[0]["tree_id"], 12)

    def test_dashboard_and_aruco_config_api_lifecycle_and_403_lock(self) -> None:
        if not hasattr(cv2, "aruco"):
            self.skipTest("OpenCV thiếu cv2.aruco")
        from aruco_detector import ArucoDetector
        from camera_stream import ArucoConfigController, MJPEGStreamServer
        from tree_aruco_camera import TreeArucoCameraWorker
        from uart_health import EspTelemetryPayload, MsgType, UartHealthReporter, pack_esp_telemetry, pack_frame

        with tempfile.TemporaryDirectory() as tmp:
            cfg_path = Path(tmp) / "aruco_config.json"
            cam1_det = ArucoDetector()
            cam2_wrk = TreeArucoCameraWorker()
            cfg_ctrl = ArucoConfigController(config_path=cfg_path, aruco_detector=cam1_det, tree_worker=cam2_wrk)
            reporter = UartHealthReporter(port="COM_NONE")
            reporter.process_rx_bytes(pack_frame(1, MsgType.MSG_ESP_TELEMETRY, pack_esp_telemetry(EspTelemetryPayload(match_active=0))))

            server = MJPEGStreamServer(host="127.0.0.1", port=0, detector=cam1_det, uart_reporter=reporter, aruco_config_controller=cfg_ctrl)
            server.start()
            base = f"http://127.0.0.1:{server.port}"
            try:
                with urllib.request.urlopen(f"{base}/", timeout=2.0) as r:
                    html = r.read().decode("utf-8")
                    self.assertIn("/video_feed", html)
                    self.assertIn("/video_feed_tree", html)
                    self.assertIn("/api/aruco/config", html)
                    self.assertIn("saveArucoConfig", html)
                    self.assertIn("resetArucoDefaults", html)
                    self.assertNotIn("video_feed_" + "qr", html)
                    self.assertNotIn("/api/" + "qr", html)

                for ep in ("/api/status", "/api/tree", "/api/aruco", "/api/aruco/config"):
                    with urllib.request.urlopen(f"{base}{ep}", timeout=2.0) as r:
                        self.assertEqual(r.status, 200)

                # POST cập nhật thành công + hot-reload cả 2 camera + ghi file temp JSON
                code, res = _http_post_json(
                    f"{base}/api/aruco/config",
                    {
                        "cam1_fruit": {"dict_name": "DICT_5X5_100", "marker_size_mm": 20.0, "id_min": 5, "id_max": 50},
                        "cam2_tree": {"dict_name": "DICT_6X6_50", "marker_size_mm": 85.0, "id_min": 0, "id_max": 8, "confirm_frames": 3},
                    },
                )
                self.assertEqual(code, 200)
                self.assertTrue(res["ok"])
                self.assertTrue(cfg_path.exists())
                self.assertEqual(cam1_det.dict_name, "DICT_5X5_100")
                self.assertEqual(cam1_det.marker_size_mm, 20.0)
                self.assertEqual(cam2_wrk.dict_name, "DICT_6X6_50")
                self.assertEqual(cam2_wrk.confirm_frames, 3)

                # POST sai tham số -> 400
                code_bad, _ = _http_post_json(f"{base}/api/aruco/config", {"cam1_fruit": {"id_min": 90, "id_max": 10}})
                self.assertEqual(code_bad, 400)

                # POST khôi phục chuẩn PDF
                code_rst, res_rst = _http_post_json(f"{base}/api/aruco/config", {"reset_defaults": True})
                self.assertEqual(code_rst, 200)
                self.assertEqual(res_rst["config"]["cam1_fruit"]["dict_name"], "DICT_4X4_100")
                self.assertEqual(res_rst["config"]["cam1_fruit"]["marker_size_mm"], 15.0)
                self.assertEqual(res_rst["config"]["cam2_tree"]["marker_size_mm"], 75.0)
                self.assertEqual(cam1_det.dict_name, "DICT_4X4_100")
                self.assertEqual(cam2_wrk.id_max, 6)

                # Khi match_active == 1 -> khóa cứng HTTP 403
                reporter.process_rx_bytes(pack_frame(2, MsgType.MSG_ESP_TELEMETRY, pack_esp_telemetry(EspTelemetryPayload(match_active=1))))
                code_lock, lock_data = _http_post_json(f"{base}/api/aruco/config", {"reset_defaults": True})
                self.assertEqual(code_lock, 403)
                self.assertTrue(lock_data["match_active"])
            finally:
                server.stop()


if __name__ == "__main__":
    unittest.main()
