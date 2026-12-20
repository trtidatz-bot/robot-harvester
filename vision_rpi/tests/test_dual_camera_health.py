"""Unit test cho UART1 Health Protocol, QR parser, Camera Health & Read-Only Dashboard.

Chạy hoàn toàn độc lập không cần phần cứng camera hay cổng serial thật:
  python -m unittest discover -s vision_rpi/tests -v
"""

from __future__ import annotations

import json
import sys
import unittest
import urllib.request
from pathlib import Path

VISION_DIR = Path(__file__).resolve().parents[1]
if str(VISION_DIR) not in sys.path:
    sys.path.insert(0, str(VISION_DIR))

try:
    import cv2
except ImportError:
    cv2 = None


class TestUartProtocolAndHealth(unittest.TestCase):
    """Kiểm tra CRC-16, FrameParser và struct payload 12B/10B."""

    def test_crc16_ccitt_standard_vector(self) -> None:
        from uart_health import crc16_ccitt

        self.assertEqual(crc16_ccitt(b"123456789"), 0x29B1)
        self.assertEqual(crc16_ccitt(b""), 0xFFFF)

    def test_pack_and_frame_parser_resilience(self) -> None:
        from uart_health import FrameParser, MsgType, pack_frame

        f1 = pack_frame(1, MsgType.MSG_HEARTBEAT, b"ping")
        f2 = pack_frame(2, MsgType.MSG_ACK, b"\x01\x11")

        # 1. Nhiễu rác + byte 0xAA lẻ trước SOF + 2 gói dính nhau
        stream = b"\x00\xFF\xAA\x12\x34" + f1 + f2
        parser = FrameParser()
        parsed = parser.feed(stream)
        self.assertEqual(len(parsed), 2)
        self.assertEqual(parsed[0], (1, int(MsgType.MSG_HEARTBEAT), b"ping"))
        self.assertEqual(parsed[1], (2, int(MsgType.MSG_ACK), b"\x01\x11"))

        # 2. Tách từng byte lẻ
        parser.reset()
        byte_parsed = []
        for idx in range(len(f1)):
            byte_parsed.extend(parser.feed(f1[idx : idx + 1]))
        self.assertEqual(byte_parsed, [(1, int(MsgType.MSG_HEARTBEAT), b"ping")])

        # 3. Sai CRC -> bỏ qua gói hỏng và vẫn bắt được gói hợp lệ phía sau
        bad_crc = bytearray(f1)
        bad_crc[-1] ^= 0xFF
        parser.reset()
        res_bad = parser.feed(bytes(bad_crc) + f2)
        self.assertEqual(parser.crc_err_count, 1)
        self.assertEqual(res_bad, [(2, int(MsgType.MSG_ACK), b"\x01\x11")])

        # 4. Độ dài LEN > 64 -> pack_frame raise ValueError, parser bỏ qua và bắt gói sau
        with self.assertRaises(ValueError):
            pack_frame(3, MsgType.MSG_HEARTBEAT, b"A" * 65)

        oversize_header = b"\xAA\x55\x05\x10\x41"  # LEN = 65 (> 64)
        parser.reset()
        res_len = parser.feed(oversize_header + f2)
        self.assertGreaterEqual(parser.len_err_count, 1)
        self.assertEqual(res_len, [(2, int(MsgType.MSG_ACK), b"\x01\x11")])

    def test_vision_health_and_esp_telemetry_structs(self) -> None:
        from uart_health import (
            CamStatus,
            EspTelemetryPayload,
            FsmState,
            VisionFlags,
            VisionHealthPayload,
            pack_esp_telemetry,
            pack_vision_health,
            unpack_esp_telemetry,
            unpack_vision_health,
        )

        health = VisionHealthPayload(
            cam_main_status=int(CamStatus.OK),
            cam_qr_status=int(CamStatus.UNSTABLE),
            cam_main_fps_x10=300,
            cam_qr_fps_x10=125,
            tag_count=4,
            qr_tree_id=2,
            fsm_state=int(FsmState.VISION_IK),
            vision_flags=int(VisionFlags.CAM_QR_UNSTABLE | VisionFlags.STREAM_ACTIVE),
            uptime_s=1234,
        )
        raw_h = pack_vision_health(health)
        self.assertEqual(len(raw_h), 12)
        self.assertEqual(unpack_vision_health(raw_h), health)

        telem = EspTelemetryPayload(
            match_active=1,
            match_elapsed_s=230,
            hw_err_mask=0x02,
            arm_base_deg_x10=-450,
            arm_sh_deg_x10=625,
            arm_el_deg_x10=-1100,
        )
        raw_t = pack_esp_telemetry(telem)
        self.assertEqual(len(raw_t), 10)
        self.assertEqual(unpack_esp_telemetry(raw_t), telem)

    def test_uart_reporter_rx_processing(self) -> None:
        from uart_health import (
            EspTelemetryPayload,
            MsgType,
            UartHealthReporter,
            pack_esp_telemetry,
            pack_frame,
        )

        reporter = UartHealthReporter(port="COM_NONE")
        telem = EspTelemetryPayload(
            match_active=1,
            match_elapsed_s=42,
            hw_err_mask=0,
            arm_base_deg_x10=150,
            arm_sh_deg_x10=300,
            arm_el_deg_x10=-200,
        )
        frame = pack_frame(7, MsgType.MSG_ESP_TELEMETRY, pack_esp_telemetry(telem))
        cnt = reporter.process_rx_bytes(frame)
        self.assertEqual(cnt, 1)

        st = reporter.get_status()
        self.assertTrue(st["esp32_connected"])
        self.assertTrue(st["uart_ever_connected"])
        self.assertEqual(st["rx_count"], 1)
        self.assertEqual(st["esp_telemetry"]["match_elapsed_s"], 42)
        self.assertEqual(st["esp_telemetry"]["arm_base_deg_x10"], 150)


@unittest.skipIf(cv2 is None, "Thiếu OpenCV trong môi trường hiện tại")
class TestDualCameraAndServer(unittest.TestCase):
    """Kiểm tra evaluate_camera_health, parse_qr_tree_id và HTTP endpoints trên 127.0.0.1:0."""

    def test_evaluate_camera_health_states(self) -> None:
        from camera_stream import evaluate_camera_health
        from uart_health import CamStatus

        t0 = 100.0
        # INIT: đang mở trong grace_s chưa có frame lỗi
        self.assertEqual(
            evaluate_camera_health(
                opened=False,
                consecutive_fails=0,
                ema_fps=0.0,
                min_stable_fps=10.0,
                max_consecutive_fails=10,
                started_at=t0,
                grace_s=3.0,
                now=t0 + 1.0,
            ),
            CamStatus.INIT,
        )
        # OK: đã mở, 0 lỗi, FPS >= min_stable_fps
        self.assertEqual(
            evaluate_camera_health(
                opened=True,
                consecutive_fails=0,
                ema_fps=29.5,
                min_stable_fps=10.0,
                max_consecutive_fails=10,
                started_at=t0,
                now=t0 + 5.0,
            ),
            CamStatus.OK,
        )
        # UNSTABLE: FPS thấp hoặc rớt 1..9 frame
        self.assertEqual(
            evaluate_camera_health(
                opened=True,
                consecutive_fails=0,
                ema_fps=6.0,
                min_stable_fps=10.0,
                max_consecutive_fails=10,
                started_at=t0,
                now=t0 + 5.0,
            ),
            CamStatus.UNSTABLE,
        )
        self.assertEqual(
            evaluate_camera_health(
                opened=True,
                consecutive_fails=4,
                ema_fps=30.0,
                min_stable_fps=10.0,
                max_consecutive_fails=10,
                started_at=t0,
                now=t0 + 5.0,
            ),
            CamStatus.UNSTABLE,
        )
        # FAIL: không mở được sau khi fail hoặc rớt >= 10 frame
        self.assertEqual(
            evaluate_camera_health(
                opened=False,
                consecutive_fails=1,
                ema_fps=0.0,
                min_stable_fps=10.0,
                max_consecutive_fails=10,
                started_at=t0,
                now=t0 + 1.0,
            ),
            CamStatus.FAIL,
        )
        self.assertEqual(
            evaluate_camera_health(
                opened=True,
                consecutive_fails=10,
                ema_fps=30.0,
                min_stable_fps=10.0,
                max_consecutive_fails=10,
                started_at=t0,
                now=t0 + 5.0,
            ),
            CamStatus.FAIL,
        )

    def test_parse_qr_tree_id(self) -> None:
        from qr_camera import parse_qr_tree_id, select_csi_camera_num

        self.assertEqual(parse_qr_tree_id("1"), 1)
        self.assertEqual(parse_qr_tree_id("TREE_2"), 2)
        self.assertEqual(parse_qr_tree_id("ID:3"), 3)
        self.assertEqual(parse_qr_tree_id('{"tree_id": 2}'), 2)
        self.assertIsNone(parse_qr_tree_id("NO_NUMBER_HERE"))

        usb_only = [
            {"Model": " C93", "Id": "/base/scb/pcie@7d500000/pci@0,0/usb@0,0-1.4:1.0-046d:0891", "Num": 0}
        ]
        self.assertIsNone(select_csi_camera_num(usb_only))

        mixed = [
            {"Model": " C93", "Id": "/base/scb/pcie@7d500000/pci@0,0/usb@0,0-1.4:1.0-046d:0891", "Num": 0},
            {"Model": "ov5647", "Id": "/base/soc/i2c0mux/i2c@1/ov5647@36", "Num": 1},
        ]
        self.assertEqual(select_csi_camera_num(mixed), 1)

    def test_resolve_usb_camera_source(self) -> None:
        from unittest import mock

        import camera_stream

        with mock.patch.object(camera_stream.sys, "platform", "win32"):
            self.assertEqual(camera_stream.resolve_usb_camera_source("auto"), 0)
            self.assertEqual(camera_stream.resolve_usb_camera_source(1), 1)

        with mock.patch.object(camera_stream.sys, "platform", "linux"):
            with mock.patch.object(camera_stream, "_is_non_usb_v4l2_device", side_effect=lambda p: "video0" in p):
                self.assertEqual(camera_stream.resolve_usb_camera_source("/dev/video1"), "/dev/video1")
                with mock.patch.object(
                    camera_stream.glob,
                    "glob",
                    side_effect=lambda pat: (
                        ["/dev/v4l/by-id/usb-046d_Logitech_C930-video-index0"]
                        if "by-id" in pat
                        else []
                    ),
                ):
                    self.assertEqual(
                        camera_stream.resolve_usb_camera_source("auto"),
                        "/dev/v4l/by-id/usb-046d_Logitech_C930-video-index0",
                    )
                    self.assertEqual(
                        camera_stream.resolve_usb_camera_source(0),
                        "/dev/v4l/by-id/usb-046d_Logitech_C930-video-index0",
                    )

    def test_mjpeg_server_read_only_endpoints(self) -> None:
        from camera_stream import MJPEGStreamServer, make_status_placeholder_frame

        ph = make_status_placeholder_frame("CAM TEST", "Detail")
        self.assertEqual(ph.shape, (480, 640, 3))

        server = MJPEGStreamServer(host="127.0.0.1", port=0)
        server.start()
        base = f"http://127.0.0.1:{server.port}"
        try:
            with urllib.request.urlopen(f"{base}/health", timeout=2.0) as r:
                self.assertEqual(r.status, 200)
                self.assertEqual(r.read().decode("utf-8"), "ok")

            with urllib.request.urlopen(f"{base}/", timeout=2.0) as r:
                html = r.read().decode("utf-8")
                self.assertIn("/video_feed", html)
                self.assertIn("/video_feed_qr", html)
                self.assertIn("/api/sensors", html)
                self.assertIn("READ-ONLY MONITOR", html)
                self.assertIn('data-standby-ctrl="1"', html)
                self.assertIn("applySafetyLock", html)
                self.assertIn("imu-canvas", html)

            with urllib.request.urlopen(f"{base}/api/status", timeout=2.0) as r:
                status_data = json.loads(r.read().decode("utf-8"))
                self.assertTrue(status_data["read_only"])
                self.assertIn("cam_main", status_data)
                self.assertIn("cam_qr", status_data)
                self.assertIn("uart", status_data)
                self.assertNotIn("lcd_lines", status_data)

            with urllib.request.urlopen(f"{base}/api/qr", timeout=2.0) as r:
                qr_data = json.loads(r.read().decode("utf-8"))
                self.assertIn("qr_tree_id", qr_data)
                self.assertIn("detections", qr_data)

            with urllib.request.urlopen(f"{base}/api/apriltags", timeout=2.0) as r:
                ap_data = json.loads(r.read().decode("utf-8"))
                self.assertIn("count", ap_data)
                self.assertIn("detections", ap_data)
        finally:
            server.stop()

    def test_qr_decode_skips_cv_fallback_and_worker_status(self) -> None:
        from unittest import mock
        import numpy as np

        import qr_camera

        blank = np.full((120, 120, 3), 128, dtype=np.uint8)
        mock_cv_det = mock.MagicMock()
        mock_pyzbar = mock.MagicMock()
        mock_pyzbar.decode.return_value = []
        with mock.patch.object(qr_camera, "_pyzbar", mock_pyzbar):
            res = qr_camera.decode_qr_codes(blank, cv_detector=mock_cv_det)
        self.assertEqual(res, [])
        mock_pyzbar.decode.assert_called_once()
        mock_cv_det.detectAndDecodeMulti.assert_not_called()
        mock_cv_det.detectAndDecode.assert_not_called()

        worker = qr_camera.QrCameraWorker()
        self.assertTrue(worker.auto_exposure)
        st = worker.get_status()
        self.assertIn("mean_luma", st)
        self.assertEqual(st["exposure_mode"], "auto")
        worker._qr_tree_id = 2
        worker._last_text = "TREE_2"
        worker.reset_qr()
        st_after = worker.get_status()
        self.assertEqual(st_after["qr_tree_id"], 0)
        self.assertIsNone(st_after["last_text"])

    def test_qr_test_tool_render_and_decode(self) -> None:
        if not hasattr(cv2, "QRCodeEncoder_create"):
            self.skipTest("OpenCV thiếu QRCodeEncoder_create")
        from qr_camera import decode_qr_codes
        from qr_test_tool import render_qr_card

        card = render_qr_card("TREE_2")
        dets = decode_qr_codes(card, allow_cv_fallback=True)
        self.assertTrue(dets)
        self.assertEqual(dets[0]["text"], "TREE_2")
        self.assertEqual(dets[0]["tree_id"], 2)


if __name__ == "__main__":
    unittest.main()
