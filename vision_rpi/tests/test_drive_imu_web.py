"""Unit test cho tầng giao thức IMU/Drive UART1 và Web Dashboard /api/sensors, /api/drive/*.

Chạy độc lập không cần phần cứng thật:
  python -m unittest discover -s vision_rpi/tests -v
"""

from __future__ import annotations

import json
import struct
import threading
import time
import unittest
import urllib.error
import urllib.request
from pathlib import Path
import sys

VISION_DIR = Path(__file__).resolve().parents[1]
if str(VISION_DIR) not in sys.path:
    sys.path.insert(0, str(VISION_DIR))

try:
    import cv2
except ImportError:
    cv2 = None


class _MockSerial:
    """Cổng serial giả lập trong bộ nhớ để kiểm thử TX/RX và ACK tức thời."""

    def __init__(self, auto_ack: bool = True, on_write=None) -> None:
        self.auto_ack = auto_ack
        self.on_write = on_write
        self.written_frames: list[bytes] = []
        self._rx_buf = bytearray()
        self._lock = threading.Lock()
        self.in_waiting: int = 0
        self.closed: bool = False

    def write(self, data: bytes) -> int:
        from uart_health import FrameParser, MsgType, pack_frame

        raw = bytes(data)
        with self._lock:
            self.written_frames.append(raw)
        if self.on_write is not None:
            self.on_write(raw)

        if self.auto_ack:
            parser = FrameParser()
            for seq, msg_type, _payload in parser.feed(raw):
                if msg_type >= 0x30:
                    ack = pack_frame(
                        seq,
                        MsgType.MSG_ACK,
                        struct.pack("<BB", seq & 0xFF, msg_type & 0xFF),
                    )
                    with self._lock:
                        self._rx_buf.extend(ack)
                        self.in_waiting = len(self._rx_buf)
        return len(raw)

    def read(self, size: int = 1) -> bytes:
        with self._lock:
            if not self._rx_buf:
                return b""
            n = min(len(self._rx_buf), max(1, int(size)))
            out = bytes(self._rx_buf[:n])
            del self._rx_buf[:n]
            self.in_waiting = len(self._rx_buf)
            return out

    def close(self) -> None:
        self.closed = True


class TestImuAndCommandProtocol(unittest.TestCase):
    """Kiểm tra struct 34B MSG_IMU_ODOM, 6 hàm pack_cmd_* và UartHealthReporter ACK."""

    def test_imu_odom_34_bytes_roundtrip_and_dict(self) -> None:
        from uart_health import (
            ImuOdomFlags,
            ImuOdomPayload,
            MsgType,
            imu_odom_to_dict,
            pack_imu_odom,
            unpack_imu_odom,
        )

        self.assertEqual(int(MsgType.MSG_IMU_ODOM), 0x22)
        self.assertEqual(int(MsgType.CMD_SET_SPEED_CFG), 0x32)

        flags = int(ImuOdomFlags.IMU_OK | ImuOdomFlags.IN_CURVE_180 | ImuOdomFlags.DRIVE_ACTIVE)
        odom = ImuOdomPayload(
            roll_deg_x10=-15,
            pitch_deg_x10=23,
            yaw_deg_x10=1795,
            ax_mg=-120,
            ay_mg=45,
            az_mg=985,
            gx_dps_x10=12,
            gy_dps_x10=-8,
            gz_dps_x10=340,
            left_vel_mm_s=248,
            right_vel_mm_s=377,
            left_dist_mm=12500,
            right_dist_mm=-420,
            target_speed_mm_s=250,
            flags=flags,
            pwm_pct=78,
        )
        raw = pack_imu_odom(odom)
        self.assertEqual(len(raw), 34)
        self.assertEqual(unpack_imu_odom(raw), odom)

        with self.assertRaises(ValueError):
            unpack_imu_odom(b"\x00" * 33)

        d = imu_odom_to_dict(odom)
        self.assertIsNotNone(d)
        assert d is not None
        self.assertEqual(d["roll_deg"], -1.5)
        self.assertEqual(d["pitch_deg"], 2.3)
        self.assertEqual(d["yaw_deg"], 179.5)
        self.assertEqual(d["az_mg"], 985)
        self.assertEqual(d["az_g"], 0.985)
        self.assertEqual(d["gz_dps"], 34.0)
        self.assertEqual(d["left_vel_mm_s"], 248)
        self.assertEqual(d["right_dist_mm"], -420)
        self.assertTrue(d["imu_ok"])
        self.assertTrue(d["in_curve_180"])
        self.assertFalse(d["estop_latched"])
        self.assertTrue(d["drive_active"])
        self.assertEqual(d["pwm_pct"], 78)

    def test_pack_all_6_commands_exact_lengths(self) -> None:
        from uart_health import (
            ArmHomeAction,
            HwErrMask,
            MsgType,
            pack_cmd_arm_home,
            pack_cmd_arm_move,
            pack_cmd_drive,
            pack_cmd_gripper,
            pack_cmd_set_speed_cfg,
            pack_cmd_stop,
        )

        p_drive = pack_cmd_drive(-250, max_dist_mm=1200, mode=4, flags=1)
        self.assertEqual(len(p_drive), 6)
        self.assertEqual(struct.unpack("<hHBB", p_drive), (-250, 1200, 4, 1))

        p_stop = pack_cmd_stop(reason=1)
        self.assertEqual(len(p_stop), 2)
        self.assertEqual(struct.unpack("<BB", p_stop), (1, 0))

        # Clamp max_pwm_pct <= 80 và cruise_speed_mm_s <= 800
        p_cfg = pack_cmd_set_speed_cfg(cruise_speed_mm_s=950, max_pwm_pct=99, diff_ratio_x1000=1520)
        self.assertEqual(len(p_cfg), 6)
        self.assertEqual(struct.unpack("<HBBH", p_cfg), (800, 80, 0, 1520))

        p_arm = pack_cmd_arm_move(-450, 625, -1100, speed_pct=75)
        self.assertEqual(len(p_arm), 8)
        self.assertEqual(struct.unpack("<hhhH", p_arm), (-450, 625, -1100, 75))

        p_grip = pack_cmd_gripper(action=2, angle_deg=110)
        self.assertEqual(len(p_grip), 2)
        self.assertEqual(struct.unpack("<BB", p_grip), (2, 110))

        p_home = pack_cmd_arm_home(action=ArmHomeAction.HOME_BASE_ONLY)
        self.assertEqual(len(p_home), 1)
        self.assertEqual(struct.unpack("<B", p_home), (1,))
        self.assertEqual(int(MsgType.CMD_ARM_HOME), 0x43)
        self.assertEqual(
            int(HwErrMask.LIMIT_BASE | HwErrMask.LIMIT_SHLD | HwErrMask.LIMIT_ELBW | HwErrMask.HOME_TIMEOUT),
            0x0F,
        )

    def test_uart_reporter_imu_rx_and_send_command_ack(self) -> None:
        from uart_health import (
            ImuOdomFlags,
            ImuOdomPayload,
            MsgType,
            UartHealthReporter,
            pack_cmd_drive,
            pack_frame,
            pack_imu_odom,
        )

        reporter = UartHealthReporter(port="COM_NONE")
        odom = ImuOdomPayload(
            roll_deg_x10=12,
            pitch_deg_x10=-34,
            yaw_deg_x10=900,
            ax_mg=10,
            ay_mg=-20,
            az_mg=1000,
            gx_dps_x10=5,
            gy_dps_x10=6,
            gz_dps_x10=7,
            left_vel_mm_s=260,
            right_vel_mm_s=255,
            left_dist_mm=1000,
            right_dist_mm=995,
            target_speed_mm_s=260,
            flags=int(ImuOdomFlags.IMU_OK | ImuOdomFlags.ESTOP_LATCHED),
            pwm_pct=65,
        )
        cnt = reporter.process_rx_bytes(
            pack_frame(5, MsgType.MSG_IMU_ODOM, pack_imu_odom(odom))
        )
        self.assertEqual(cnt, 1)
        st = reporter.get_status()
        self.assertEqual(st["imu_odom"]["yaw_deg"], 90.0)
        self.assertTrue(st["imu_odom"]["estop_latched"])
        self.assertEqual(st["drive_config"]["cruise_speed_mm_s"], 250)

        # Khi cổng chưa mở, set_drive_config vẫn lưu trên RPi để tự đồng bộ sau
        cfg_res = reporter.set_drive_config(320, max_pwm_pct=95, diff_ratio=1.6)
        self.assertTrue(cfg_res["ok"])
        self.assertFalse(cfg_res["uart_sent"])
        self.assertEqual(cfg_res["drive_config"]["cruise_speed_mm_s"], 320)
        self.assertEqual(cfg_res["drive_config"]["max_pwm_pct"], 80)
        self.assertEqual(cfg_res["drive_config"]["diff_ratio_x1000"], 1600)

        # Gắn mock serial + bơm ACK qua thread RX giả lập
        mock_ser = _MockSerial(auto_ack=True)
        reporter._ser = mock_ser
        stop_rx = threading.Event()

        def _pump_rx() -> None:
            while not stop_rx.is_set():
                chunk = mock_ser.read(64)
                if chunk:
                    reporter.process_rx_bytes(chunk)
                else:
                    time.sleep(0.005)

        rx_thread = threading.Thread(target=_pump_rx, daemon=True)
        rx_thread.start()
        try:
            ack_res = reporter.send_command(
                int(MsgType.CMD_DRIVE),
                pack_cmd_drive(320, mode=3),
                wait_ack=True,
                timeout_s=0.3,
                retries=2,
            )
            self.assertTrue(ack_res["ok"])
            self.assertTrue(ack_res["sent"])
            self.assertTrue(ack_res["ack"])
            self.assertEqual(ack_res["ack_msg_type"], int(MsgType.CMD_DRIVE))
        finally:
            stop_rx.set()
            rx_thread.join(timeout=1.0)

    def test_uart_disconnect_clears_stale_telemetry_and_clamps_diff_ratio(self) -> None:
        from uart_health import (
            EspNetStatusPayload,
            EspOtaFlags,
            EspTelemetryPayload,
            EspWifiState,
            MsgType,
            UartHealthReporter,
            pack_esp_net_status,
            pack_esp_telemetry,
            pack_frame,
        )

        reporter = UartHealthReporter(port="COM_NONE", timeout_s=0.5)
        now = time.monotonic()
        reporter.process_rx_bytes(
            pack_frame(
                1,
                MsgType.MSG_ESP_TELEMETRY,
                pack_esp_telemetry(EspTelemetryPayload(match_active=1, match_elapsed_s=42)),
            ),
            now=now,
        )
        reporter.process_rx_bytes(
            pack_frame(
                2,
                MsgType.MSG_NET_STATUS,
                pack_esp_net_status(
                    EspNetStatusPayload(
                        wifi_state=int(EspWifiState.STA_CONNECTED),
                        ota_flags=int(EspOtaFlags.OTA_READY),
                        ip_v4=bytes((192, 168, 137, 50)),
                        rssi_dbm=-55,
                        wifi_profile_idx=0,
                        ota_port=3232,
                    )
                ),
            ),
            now=now,
        )
        st_live = reporter.get_status()
        self.assertTrue(st_live["esp32_connected"])
        self.assertFalse(st_live["telemetry_stale"])
        self.assertIsNotNone(st_live["esp_telemetry"])
        self.assertIsNotNone(st_live["esp_net"])

        # Giả lập quá hạn timeout UART1 -> phải xóa dữ liệu cũ để không treo HTTP 403 / IP cũ
        reporter._last_rx_monotonic = time.monotonic() - 10.0
        st_dead = reporter.get_status()
        self.assertFalse(st_dead["esp32_connected"])
        self.assertTrue(st_dead["telemetry_stale"])
        self.assertIsNone(st_dead["esp_telemetry"])
        self.assertIsNone(st_dead["imu_odom"])
        self.assertIsNone(st_dead["esp_net"])

        # Clamp diff_ratio_x1000 khớp firmware [1000, 3000]
        r_low = reporter.set_drive_config(250, max_pwm_pct=80, diff_ratio_x1000=500)
        self.assertEqual(r_low["drive_config"]["diff_ratio_x1000"], 1000)
        r_high = reporter.set_drive_config(250, max_pwm_pct=80, diff_ratio_x1000=5000)
        self.assertEqual(r_high["drive_config"]["diff_ratio_x1000"], 3000)

    def test_send_command_does_not_retry_on_permanent_nack(self) -> None:
        from uart_health import (
            FrameParser,
            MsgType,
            NackErrCode,
            UartHealthReporter,
            pack_cmd_drive,
            pack_frame,
        )

        class _NackSerial(_MockSerial):
            def write(self, data: bytes) -> int:
                raw = bytes(data)
                with self._lock:
                    self.written_frames.append(raw)
                for seq, _msg_type, _payload in FrameParser().feed(raw):
                    nack = pack_frame(
                        seq,
                        MsgType.MSG_NACK,
                        struct.pack("<BB", seq & 0xFF, int(NackErrCode.LOCKED)),
                    )
                    with self._lock:
                        self._rx_buf.extend(nack)
                        self.in_waiting = len(self._rx_buf)
                return len(raw)

        reporter = UartHealthReporter(port="COM_NONE")
        mock_ser = _NackSerial(auto_ack=False)
        reporter._ser = mock_ser
        stop_rx = threading.Event()

        def _pump_rx() -> None:
            while not stop_rx.is_set():
                chunk = mock_ser.read(64)
                if chunk:
                    reporter.process_rx_bytes(chunk)
                else:
                    time.sleep(0.005)

        rx_thread = threading.Thread(target=_pump_rx, daemon=True)
        rx_thread.start()
        try:
            res = reporter.send_command(
                int(MsgType.CMD_DRIVE),
                pack_cmd_drive(250, mode=3),
                wait_ack=True,
                timeout_s=0.3,
                retries=3,
            )
            self.assertFalse(res["ok"])
            self.assertEqual(res["attempts"], 1)
            self.assertEqual(res["nack_err_code"], int(NackErrCode.LOCKED))
        finally:
            stop_rx.set()
            rx_thread.join(timeout=1.0)


@unittest.skipIf(cv2 is None, "Thiếu OpenCV trong môi trường hiện tại")
class TestWebSensorsAndDriveLockout(unittest.TestCase):
    """Kiểm tra HTTP /api/sensors, /api/drive/config, /api/drive/command và khóa 403 khi thi."""

    @staticmethod
    def _http_post_json(url: str, payload: dict) -> tuple[int, dict]:
        data = json.dumps(payload).encode("utf-8")
        req = urllib.request.Request(
            url,
            data=data,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=2.0) as resp:
                return resp.status, json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as err:
            return err.code, json.loads(err.read().decode("utf-8"))

    def test_sensors_drive_config_commands_and_403_lockout(self) -> None:
        from camera_stream import MJPEGStreamServer
        from uart_health import (
            EspTelemetryPayload,
            FrameParser,
            ImuOdomFlags,
            ImuOdomPayload,
            MsgType,
            UartHealthReporter,
            pack_esp_telemetry,
            pack_frame,
            pack_imu_odom,
        )

        reporter = UartHealthReporter(port="COM_NONE")
        mock_ser = _MockSerial(auto_ack=True)
        reporter._ser = mock_ser
        stop_rx = threading.Event()

        def _pump_rx() -> None:
            while not stop_rx.is_set():
                chunk = mock_ser.read(128)
                if chunk:
                    reporter.process_rx_bytes(chunk)
                else:
                    time.sleep(0.005)

        rx_thread = threading.Thread(target=_pump_rx, daemon=True)
        rx_thread.start()

        # Bơm gói IMU và Telemetry STANDBY (match_active = 0)
        reporter.process_rx_bytes(
            pack_frame(
                1,
                MsgType.MSG_IMU_ODOM,
                pack_imu_odom(
                    ImuOdomPayload(
                        roll_deg_x10=25,
                        pitch_deg_x10=-10,
                        yaw_deg_x10=450,
                        az_mg=1000,
                        left_vel_mm_s=120,
                        right_vel_mm_s=122,
                        flags=int(ImuOdomFlags.IMU_OK),
                        pwm_pct=40,
                    )
                ),
            )
        )
        reporter.process_rx_bytes(
            pack_frame(
                2,
                MsgType.MSG_ESP_TELEMETRY,
                pack_esp_telemetry(EspTelemetryPayload(match_active=0, match_elapsed_s=0)),
            )
        )

        server = MJPEGStreamServer(host="127.0.0.1", port=0, uart_reporter=reporter)
        server.start()
        base = f"http://127.0.0.1:{server.port}"
        try:
            # 1. GET /api/sensors
            with urllib.request.urlopen(f"{base}/api/sensors", timeout=2.0) as r:
                self.assertEqual(r.status, 200)
                sdata = json.loads(r.read().decode("utf-8"))
                self.assertEqual(sdata["imu_odom"]["yaw_deg"], 45.0)
                self.assertFalse(sdata["safety"]["match_active"])
                self.assertFalse(sdata["safety"]["controls_locked"])
                self.assertEqual(sdata["drive_config"]["diff_ratio_x1000"], 1520)

            # 2. POST /api/drive/config -> clamp max_pwm_pct <= 80
            code, cfg_res = self._http_post_json(
                f"{base}/api/drive/config",
                {"cruise_speed_mm_s": 340, "max_pwm_pct": 95, "diff_ratio": 1.65},
            )
            self.assertEqual(code, 200)
            self.assertTrue(cfg_res["ok"])
            self.assertTrue(cfg_res["uart_sent"])
            self.assertTrue(cfg_res["ack"])
            self.assertEqual(cfg_res["drive_config"]["cruise_speed_mm_s"], 340)
            self.assertEqual(cfg_res["drive_config"]["max_pwm_pct"], 80)
            self.assertEqual(cfg_res["drive_config"]["diff_ratio_x1000"], 1650)

            # Từ chối speed > 800
            code_bad, _ = self._http_post_json(
                f"{base}/api/drive/config",
                {"cruise_speed_mm_s": 900, "max_pwm_pct": 80},
            )
            self.assertEqual(code_bad, 400)

            # 3. POST /api/drive/command (forward, stop, soft_estop)
            for act in ("forward", "stop", "soft_estop"):
                code_cmd, cmd_res = self._http_post_json(
                    f"{base}/api/drive/command",
                    {"action": act, "speed_mm_s": 300},
                )
                self.assertEqual(code_cmd, 200)
                self.assertTrue(cmd_res["ok"])
                self.assertTrue(cmd_res["ack"])

            # Kiểm tra khung bytes thực gửi có CMD_SET_SPEED_CFG, CMD_DRIVE, CMD_STOP
            parser = FrameParser()
            sent_msgs = []
            for raw in mock_ser.written_frames:
                for _seq, mtype, payload in parser.feed(raw):
                    sent_msgs.append((mtype, payload))
            msg_types = [m for m, _p in sent_msgs]
            self.assertIn(int(MsgType.CMD_SET_SPEED_CFG), msg_types)
            self.assertIn(int(MsgType.CMD_DRIVE), msg_types)
            self.assertIn(int(MsgType.CMD_STOP), msg_types)

            # 4. Chuyển sang RUNNING (match_active = 1) -> mọi lệnh web trả 403
            reporter.process_rx_bytes(
                pack_frame(
                    3,
                    MsgType.MSG_ESP_TELEMETRY,
                    pack_esp_telemetry(EspTelemetryPayload(match_active=1, match_elapsed_s=15)),
                )
            )
            code_lock1, lock1 = self._http_post_json(
                f"{base}/api/drive/config",
                {"cruise_speed_mm_s": 200, "max_pwm_pct": 70},
            )
            self.assertEqual(code_lock1, 403)
            self.assertFalse(lock1["ok"])
            self.assertTrue(lock1["match_active"])

            for act in ("forward", "reverse", "stop", "soft_estop", "clear_estop"):
                code_lock2, lock2 = self._http_post_json(
                    f"{base}/api/drive/command",
                    {"action": act},
                )
                self.assertEqual(code_lock2, 403)
                self.assertFalse(lock2["ok"])
        finally:
            stop_rx.set()
            rx_thread.join(timeout=1.0)
            server.stop()

    def test_git_status_and_sync_403_lockout(self) -> None:
        from camera_stream import MJPEGStreamServer
        from uart_health import EspTelemetryPayload, MsgType, UartHealthReporter, pack_esp_telemetry, pack_frame

        reporter = UartHealthReporter(port="COM_NONE")
        sync_calls: list[dict] = []

        def fake_git_status() -> dict:
            return {
                "is_git_repo": True,
                "branch": "main",
                "commit": "abcdef1234567890",
                "commit_short": "abcdef1",
                "subject": "test commit",
                "remote_url": "https://github.com/example/robot-harvester.git",
                "repo_dir": "/home/admin/robot_harvester",
            }

        def fake_git_sync(body: dict) -> dict:
            sync_calls.append(dict(body))
            return {
                "ok": True,
                "http_status": 200,
                "updated": True,
                "restarting": False,
                "message": "Đã cập nhật code từ GitHub.",
                "git_status": fake_git_status(),
            }

        reporter.process_rx_bytes(
            pack_frame(
                1,
                MsgType.MSG_ESP_TELEMETRY,
                pack_esp_telemetry(EspTelemetryPayload(match_active=0, match_elapsed_s=0)),
            )
        )

        server = MJPEGStreamServer(
            host="127.0.0.1",
            port=0,
            uart_reporter=reporter,
            git_status_provider=fake_git_status,
            git_sync_handler=fake_git_sync,
        )
        server.start()
        base = f"http://127.0.0.1:{server.port}"
        try:
            # 1. GET /api/system/git-status -> 200
            with urllib.request.urlopen(f"{base}/api/system/git-status", timeout=2.0) as r:
                self.assertEqual(r.status, 200)
                gdata = json.loads(r.read().decode("utf-8"))
                self.assertTrue(gdata["is_git_repo"])
                self.assertEqual(gdata["branch"], "main")
                self.assertEqual(gdata["commit_short"], "abcdef1")

            # 2. POST /api/system/git-sync khi STANDBY -> 200 & gọi callback
            code, sres = self._http_post_json(
                f"{base}/api/system/git-sync",
                {"branch": "main"},
            )
            self.assertEqual(code, 200)
            self.assertTrue(sres["ok"])
            self.assertTrue(sres["updated"])
            self.assertNotIn("http_status", sres)
            self.assertEqual(len(sync_calls), 1)
            self.assertEqual(sync_calls[0], {"branch": "main"})

            # 3. POST /api/system/git-sync khi RUNNING (match_active == 1) -> 403 & KHÔNG gọi callback
            reporter.process_rx_bytes(
                pack_frame(
                    2,
                    MsgType.MSG_ESP_TELEMETRY,
                    pack_esp_telemetry(EspTelemetryPayload(match_active=1, match_elapsed_s=20)),
                )
            )
            code_lock, lock_res = self._http_post_json(
                f"{base}/api/system/git-sync",
                {"branch": "main"},
            )
            self.assertEqual(code_lock, 403)
            self.assertFalse(lock_res["ok"])
            self.assertTrue(lock_res["match_active"])
            self.assertEqual(len(sync_calls), 1)
        finally:
            server.stop()

    def test_net_status_10_bytes_roundtrip_and_dict(self) -> None:
        from uart_health import (
            EspNetStatusPayload,
            EspOtaFlags,
            EspWifiState,
            MsgType,
            UartHealthReporter,
            esp_net_status_to_dict,
            pack_esp_net_status,
            pack_frame,
            unpack_esp_net_status,
        )

        self.assertEqual(int(MsgType.MSG_NET_STATUS), 0x23)

        flags = int(
            EspOtaFlags.OTA_READY
            | EspOtaFlags.OTA_AUTH_ENABLED
        )
        net = EspNetStatusPayload(
            wifi_state=int(EspWifiState.STA_CONNECTED),
            ota_flags=flags,
            ip_v4=bytes([192, 168, 137, 42]),
            rssi_dbm=-58,
            wifi_profile_idx=1,
            ota_port=3232,
        )
        raw = pack_esp_net_status(net)
        self.assertEqual(len(raw), 10)
        self.assertEqual(unpack_esp_net_status(raw), net)

        with self.assertRaises(ValueError):
            unpack_esp_net_status(b"\x00" * 9)

        d = esp_net_status_to_dict(net)
        self.assertIsNotNone(d)
        assert d is not None
        self.assertEqual(d["wifi_state_name"], "STA_CONNECTED")
        self.assertEqual(d["ip"], "192.168.137.42")
        self.assertEqual(d["rssi_dbm"], -58)
        self.assertEqual(d["wifi_profile_idx"], 1)
        self.assertEqual(d["ota_port"], 3232)
        self.assertTrue(d["ota_ready"])
        self.assertFalse(d["ota_locked_match"])
        self.assertTrue(d["ota_auth_enabled"])
        self.assertFalse(d["ap_rescue_active"])

        # Kiểm tra 0.0.0.0 -> None & AP_RESCUE_ACTIVE + OTA_LOCKED_MATCH
        net_zero = EspNetStatusPayload(
            wifi_state=int(EspWifiState.AP_FALLBACK),
            ota_flags=int(EspOtaFlags.AP_RESCUE_ACTIVE | EspOtaFlags.OTA_LOCKED_MATCH),
            ip_v4=b"\x00\x00\x00\x00",
            rssi_dbm=0,
            wifi_profile_idx=-1,
            ota_port=3232,
        )
        dz = esp_net_status_to_dict(net_zero)
        assert dz is not None
        self.assertIsNone(dz["ip"])
        self.assertEqual(dz["wifi_state_name"], "AP_FALLBACK")
        self.assertTrue(dz["ap_rescue_active"])
        self.assertTrue(dz["ota_locked_match"])

        # Kiểm tra UartHealthReporter nhận 0x23 và xuất esp_net
        reporter = UartHealthReporter(port="COM_NONE")
        cnt = reporter.process_rx_bytes(
            pack_frame(9, MsgType.MSG_NET_STATUS, raw)
        )
        self.assertEqual(cnt, 1)
        st = reporter.get_status()
        self.assertIsNotNone(st["esp_net"])
        self.assertEqual(st["esp_net"]["ip"], "192.168.137.42")
        self.assertTrue(st["esp_net"]["ota_ready"])

    @unittest.skipIf(cv2 is None, "OpenCV (cv2) không có sẵn")
    def test_system_network_endpoint(self) -> None:
        from camera_stream import MJPEGStreamServer
        from uart_health import (
            EspNetStatusPayload,
            EspOtaFlags,
            EspTelemetryPayload,
            EspWifiState,
            MsgType,
            UartHealthReporter,
            pack_esp_net_status,
            pack_esp_telemetry,
            pack_frame,
        )

        reporter = UartHealthReporter(port="COM_NONE")
        server = MJPEGStreamServer(
            host="127.0.0.1",
            port=0,
            uart_reporter=reporter,
        )
        server.start()
        base = f"http://127.0.0.1:{server.port}"
        try:
            # 1. Trước khi nhận 0x23 -> fallback esp32-harvester.local
            with urllib.request.urlopen(f"{base}/api/system/network", timeout=2.0) as r:
                self.assertEqual(r.status, 200)
                data = json.loads(r.read().decode("utf-8"))
                self.assertIn("rpi", data)
                self.assertIn("esp32", data)
                self.assertIn("git", data)
                self.assertIsNone(data["esp32"]["ip"])
                self.assertEqual(data["esp32"]["recommended_upload_port"], "esp32-harvester.local")
                self.assertFalse(data["esp32"]["ota_locked_match"])

            # 2. Sau khi nhận 0x23 có IP thật -> recommended_upload_port dùng thẳng IP
            reporter.process_rx_bytes(
                pack_frame(
                    3,
                    MsgType.MSG_NET_STATUS,
                    pack_esp_net_status(
                        EspNetStatusPayload(
                            wifi_state=int(EspWifiState.STA_CONNECTED),
                            ota_flags=int(EspOtaFlags.OTA_READY),
                            ip_v4=bytes([192, 168, 137, 88]),
                            rssi_dbm=-52,
                            wifi_profile_idx=0,
                            ota_port=3232,
                        )
                    ),
                )
            )
            with urllib.request.urlopen(f"{base}/api/system/network", timeout=2.0) as r:
                self.assertEqual(r.status, 200)
                data2 = json.loads(r.read().decode("utf-8"))
                self.assertEqual(data2["esp32"]["ip"], "192.168.137.88")
                self.assertEqual(data2["esp32"]["recommended_upload_port"], "192.168.137.88")
                self.assertTrue(data2["esp32"]["ota_ready"])
                self.assertFalse(data2["esp32"]["ota_locked_match"])

            # 3. Khi match_active == 1 -> /api/system/network vẫn HTTP 200 Read-Only và ota_locked_match == True
            reporter.process_rx_bytes(
                pack_frame(
                    4,
                    MsgType.MSG_ESP_TELEMETRY,
                    pack_esp_telemetry(EspTelemetryPayload(match_active=1, match_elapsed_s=15)),
                )
            )
            with urllib.request.urlopen(f"{base}/api/system/network", timeout=2.0) as r:
                self.assertEqual(r.status, 200)
                data3 = json.loads(r.read().decode("utf-8"))
                self.assertTrue(data3["esp32"]["ota_locked_match"])
        finally:
            server.stop()

    def test_arm_soft_limits_and_scan_park_pose_config(self) -> None:
        from tempfile import TemporaryDirectory
        from vision_config import (
            compute_elbow_interior_deg,
            default_camera_pose_config,
            load_camera_pose_config,
            save_camera_pose_config,
            validate_arm_joint_angles,
            validate_camera_pose_config,
        )

        self.assertAlmostEqual(compute_elbow_interior_deg(100.0, -40.0), 40.0, places=2)
        ok, inter, _ = validate_arm_joint_angles(-85.0, 100.0, -40.0)
        self.assertTrue(ok)
        self.assertAlmostEqual(inter, 40.0, places=1)

        # Vi phạm Base, Shoulder, Elbow, và góc khuỷu trong
        self.assertFalse(validate_arm_joint_angles(-95.0, 100.0, -40.0)[0])
        self.assertFalse(validate_arm_joint_angles(0.0, 145.0, 0.0)[0])
        self.assertFalse(validate_arm_joint_angles(0.0, 50.0, -120.0)[0])
        self.assertFalse(validate_arm_joint_angles(0.0, 130.0, -45.0)[0])  # el_inter = 5 deg < 28 deg

        defaults = default_camera_pose_config()
        self.assertEqual(defaults["scan_park_base_deg"], -85.0)
        self.assertEqual(defaults["scan_park_shld_deg"], 100.0)
        self.assertEqual(defaults["scan_park_elbw_deg"], -40.0)

        with self.assertRaises(ValueError):
            validate_camera_pose_config({"scan_park_base_deg": -100.0})

        with TemporaryDirectory() as tmp:
            cfg_path = Path(tmp) / "camera_pose_config.json"
            saved = save_camera_pose_config(
                {"scan_park_base_deg": -70.0, "scan_park_shld_deg": 95.0, "scan_park_elbw_deg": -35.0},
                cfg_path,
            )
            loaded = load_camera_pose_config(cfg_path)
            self.assertEqual(loaded["scan_park_base_deg"], saved["scan_park_base_deg"])
            self.assertEqual(loaded["scan_park_shld_deg"], 95.0)
            self.assertEqual(loaded["scan_park_elbw_deg"], -35.0)

    def test_arm_web_calibration_endpoints_and_403_lockout(self) -> None:
        from tempfile import TemporaryDirectory
        from camera_stream import CameraPoseConfigController, MJPEGStreamServer
        from uart_health import (
            ArmDoneFlags,
            ArmDonePayload,
            EspTelemetryPayload,
            FrameParser,
            HwErrMask,
            ImuOdomFlags,
            ImuOdomPayload,
            MsgType,
            StopReason,
            UartHealthReporter,
            pack_arm_done,
            pack_esp_telemetry,
            pack_frame,
            pack_imu_odom,
        )

        class _ArmMockSerial(_MockSerial):
            def write(self, data: bytes) -> int:
                raw = bytes(data)
                with self._lock:
                    self.written_frames.append(raw)
                for seq, mtype, _payload in FrameParser().feed(raw):
                    if mtype >= 0x30:
                        ack = pack_frame(
                            seq,
                            MsgType.MSG_ACK,
                            struct.pack("<BB", seq & 0xFF, mtype & 0xFF),
                        )
                        with self._lock:
                            self._rx_buf.extend(ack)
                            if mtype in (
                                int(MsgType.CMD_ARM_MOVE),
                                int(MsgType.CMD_ARM_HOME),
                                int(MsgType.CMD_GRIPPER),
                            ):
                                done = pack_frame(
                                    seq,
                                    MsgType.MSG_ARM_DONE,
                                    pack_arm_done(
                                        ArmDonePayload(
                                            cmd_seq=seq & 0xFF,
                                            cmd_type=mtype & 0xFF,
                                            arm_base_deg_x10=-800,
                                            arm_sh_deg_x10=1000,
                                            arm_el_deg_x10=-400,
                                            duration_ms=120,
                                            status_flags=int(ArmDoneFlags.OK | ArmDoneFlags.HOMED),
                                            grip_angle_deg=25,
                                        )
                                    ),
                                )
                                self._rx_buf.extend(done)
                            self.in_waiting = len(self._rx_buf)
                return len(raw)

        class _FakeFsm:
            def __init__(self) -> None:
                self.updated: list[dict] = []

            def update_tree_config(self, cfg: dict) -> None:
                self.updated.append(dict(cfg))

        reporter = UartHealthReporter(port="COM_NONE")
        mock_ser = _ArmMockSerial(auto_ack=False)
        reporter._ser = mock_ser
        stop_rx = threading.Event()

        def _pump_rx() -> None:
            while not stop_rx.is_set():
                chunk = mock_ser.read(256)
                if chunk:
                    reporter.process_rx_bytes(chunk)
                else:
                    time.sleep(0.005)

        rx_thread = threading.Thread(target=_pump_rx, daemon=True)
        rx_thread.start()

        reporter.process_rx_bytes(
            pack_frame(
                1,
                MsgType.MSG_ESP_TELEMETRY,
                pack_esp_telemetry(
                    EspTelemetryPayload(
                        match_active=0,
                        match_elapsed_s=0,
                        hw_err_mask=int(HwErrMask.LIMIT_BASE | HwErrMask.LIMIT_ELBW),
                        arm_base_deg_x10=-850,
                        arm_sh_deg_x10=1000,
                        arm_el_deg_x10=-400,
                    )
                ),
            )
        )
        reporter.process_rx_bytes(
            pack_frame(
                2,
                MsgType.MSG_IMU_ODOM,
                pack_imu_odom(ImuOdomPayload(flags=int(ImuOdomFlags.IMU_OK | ImuOdomFlags.ARM_HOMED))),
            )
        )

        with TemporaryDirectory() as tmp:
            fake_fsm = _FakeFsm()
            pose_ctrl = CameraPoseConfigController(
                config_path=Path(tmp) / "camera_pose_config.json",
                fsm_controller=fake_fsm,
            )
            server = MJPEGStreamServer(
                host="127.0.0.1",
                port=0,
                uart_reporter=reporter,
                camera_pose_controller=pose_ctrl,
            )
            server.start()
            base = f"http://127.0.0.1:{server.port}"
            try:
                # 1. GET /api/sensors có block "arm"
                with urllib.request.urlopen(f"{base}/api/sensors", timeout=2.0) as r:
                    self.assertEqual(r.status, 200)
                    sdata = json.loads(r.read().decode("utf-8"))
                    arm = sdata["arm"]
                    self.assertTrue(arm["connected"])
                    self.assertEqual(arm["base_deg"], -85.0)
                    self.assertEqual(arm["sh_deg"], 100.0)
                    self.assertEqual(arm["el_deg"], -40.0)
                    self.assertAlmostEqual(arm["elbow_interior_deg"], 40.0, places=1)
                    self.assertTrue(arm["arm_homed"])
                    self.assertTrue(arm["limit_base"])
                    self.assertFalse(arm["limit_shld"])
                    self.assertTrue(arm["limit_elbw"])
                    self.assertEqual(arm["scan_park_pose_deg"], [-85.0, 100.0, -40.0])

                # 2. POST /api/arm/move tương đối (+5 deg Base) & tuyệt đối
                code, r_jog = self._http_post_json(
                    f"{base}/api/arm/move",
                    {"delta_base_deg": 5.0, "speed_pct": 30},
                )
                self.assertEqual(code, 200)
                self.assertTrue(r_jog["ok"])
                self.assertEqual(r_jog["target_deg"], [-80.0, 100.0, -40.0])

                code, r_abs = self._http_post_json(
                    f"{base}/api/arm/move",
                    {"base_deg": -70.0, "sh_deg": 95.0, "el_deg": -35.0, "speed_pct": 40},
                )
                self.assertEqual(code, 200)
                self.assertTrue(r_abs["ok"])

                # Từ chối góc vi phạm Soft Limit & góc khuỷu trong
                code_bad1, _ = self._http_post_json(
                    f"{base}/api/arm/move",
                    {"base_deg": -99.0, "sh_deg": 100.0, "el_deg": -40.0},
                )
                self.assertEqual(code_bad1, 400)
                code_bad2, _ = self._http_post_json(
                    f"{base}/api/arm/move",
                    {"base_deg": 0.0, "sh_deg": 130.0, "el_deg": -45.0},
                )
                self.assertEqual(code_bad2, 400)

                # 3. Lưu Tư thế Quét Cam 1 qua /api/camera/pose -> FSM nhận hot-reload
                code_pose, r_pose = self._http_post_json(
                    f"{base}/api/camera/pose",
                    {"scan_park_base_deg": -72.0, "scan_park_shld_deg": 96.0, "scan_park_elbw_deg": -36.0},
                )
                self.assertEqual(code_pose, 200)
                self.assertEqual(r_pose["config"]["scan_park_base_deg"], -72.0)
                self.assertEqual(len(fake_fsm.updated), 1)
                self.assertEqual(fake_fsm.updated[0]["scan_park_base_deg"], -72.0)

                # 4. POST /api/arm/home (số 3, "base", "scan_park")
                for act in (3, "base", "scan_park"):
                    code_h, r_h = self._http_post_json(f"{base}/api/arm/home", {"action": act})
                    self.assertEqual(code_h, 200)
                    self.assertTrue(r_h["ok"])

                # 5. POST /api/arm/stop (STOP_ARM_ONLY=3) & /api/arm/gripper
                code_s, r_s = self._http_post_json(f"{base}/api/arm/stop", {})
                self.assertEqual(code_s, 200)
                self.assertTrue(r_s["ok"])

                code_g, r_g = self._http_post_json(
                    f"{base}/api/arm/gripper",
                    {"action": "soft_relax", "angle_deg": 105},
                )
                self.assertEqual(code_g, 200)
                self.assertTrue(r_g["ok"])

                # Kiểm tra có gửi đúng gói STOP_ARM_ONLY=3
                parser = FrameParser()
                frames_sent = []
                for raw in mock_ser.written_frames:
                    frames_sent.extend(parser.feed(raw))
                self.assertTrue(
                    any(
                        mt == int(MsgType.CMD_STOP) and payload[0] == int(StopReason.STOP_ARM_ONLY)
                        for _seq, mt, payload in frames_sent
                    )
                )

                # 6. Khi match_active == 1 -> khóa cứng HTTP 403 toàn bộ API cánh tay, 0 lệnh điều khiển (0x30..0x44) gửi thêm
                sent_before = len(mock_ser.written_frames)
                reporter.process_rx_bytes(
                    pack_frame(
                        9,
                        MsgType.MSG_ESP_TELEMETRY,
                        pack_esp_telemetry(EspTelemetryPayload(match_active=1, match_elapsed_s=10)),
                    )
                )
                for ep, body in (
                    ("/api/arm/home", {"action": 0}),
                    ("/api/arm/move", {"delta_base_deg": 5.0}),
                    ("/api/arm/stop", {}),
                    ("/api/arm/gripper", {"action": "open", "angle_deg": 25}),
                ):
                    code_403, d_403 = self._http_post_json(f"{base}{ep}", body)
                    self.assertEqual(code_403, 403, f"{ep} phải bị khóa HTTP 403")
                    self.assertFalse(d_403["ok"])
                cmd_parser = FrameParser()
                cmd_after = []
                for raw in mock_ser.written_frames[sent_before:]:
                    for _seq, mt, _payload in cmd_parser.feed(raw):
                        if mt >= 0x30:
                            cmd_after.append(mt)
                self.assertEqual(cmd_after, [])
            finally:
                stop_rx.set()
                rx_thread.join(timeout=1.0)
                server.stop()

    def test_arm_estop_423_unhomed_bench_jog_and_stop_epoch(self) -> None:
        from camera_stream import MJPEGStreamServer
        from uart_health import (
            ArmDoneFlags,
            ArmDonePayload,
            EspTelemetryPayload,
            FrameParser,
            ImuOdomFlags,
            ImuOdomPayload,
            MsgType,
            UartHealthReporter,
            pack_arm_done,
            pack_esp_telemetry,
            pack_frame,
            pack_imu_odom,
        )

        class _UnhomedMockSerial(_MockSerial):
            def __init__(self) -> None:
                super().__init__(auto_ack=False)
                self.drop_next_arm_done = False

            def write(self, data: bytes) -> int:
                raw = bytes(data)
                with self._lock:
                    self.written_frames.append(raw)
                for seq, mtype, _payload in FrameParser().feed(raw):
                    if mtype >= 0x30:
                        ack = pack_frame(
                            seq,
                            MsgType.MSG_ACK,
                            struct.pack("<BB", seq & 0xFF, mtype & 0xFF),
                        )
                        with self._lock:
                            self._rx_buf.extend(ack)
                            if (
                                mtype in (int(MsgType.CMD_ARM_MOVE), int(MsgType.CMD_ARM_HOME), int(MsgType.CMD_GRIPPER))
                                and not self.drop_next_arm_done
                            ):
                                done = pack_frame(
                                    seq,
                                    MsgType.MSG_ARM_DONE,
                                    pack_arm_done(
                                        ArmDonePayload(
                                            cmd_seq=seq & 0xFF,
                                            cmd_type=mtype & 0xFF,
                                            arm_base_deg_x10=-150,
                                            arm_sh_deg_x10=0,
                                            arm_el_deg_x10=0,
                                            duration_ms=80,
                                            status_flags=int(ArmDoneFlags.OK),
                                            grip_angle_deg=25,
                                        )
                                    ),
                                )
                                self._rx_buf.extend(done)
                            self.in_waiting = len(self._rx_buf)
                return len(raw)

        reporter = UartHealthReporter(port="COM_NONE")
        mock_ser = _UnhomedMockSerial()
        reporter._ser = mock_ser
        stop_rx = threading.Event()

        def _pump_rx() -> None:
            while not stop_rx.is_set():
                chunk = mock_ser.read(256)
                if chunk:
                    reporter.process_rx_bytes(chunk)
                else:
                    time.sleep(0.005)

        rx_thread = threading.Thread(target=_pump_rx, daemon=True)
        rx_thread.start()

        server = MJPEGStreamServer(host="127.0.0.1", port=0, uart_reporter=reporter)
        server.start()
        base = f"http://127.0.0.1:{server.port}"
        try:
            # 1. ESTOP_LATCHED=1 -> trả HTTP 423 cho /api/arm/home, /move, /gripper
            reporter.process_rx_bytes(
                pack_frame(
                    1,
                    MsgType.MSG_ESP_TELEMETRY,
                    pack_esp_telemetry(EspTelemetryPayload(match_active=0, hw_err_mask=8)),
                )
            )
            reporter.process_rx_bytes(
                pack_frame(
                    2,
                    MsgType.MSG_IMU_ODOM,
                    pack_imu_odom(ImuOdomPayload(flags=int(ImuOdomFlags.IMU_OK | ImuOdomFlags.ESTOP_LATCHED))),
                )
            )
            with urllib.request.urlopen(f"{base}/api/sensors", timeout=2.0) as r:
                sdata = json.loads(r.read().decode("utf-8"))
                self.assertTrue(sdata["arm"]["estop_latched"])
                self.assertTrue(sdata["arm"]["home_timeout"])

            for ep, body in (
                ("/api/arm/home", {"action": 0}),
                ("/api/arm/move", {"delta_base_deg": 5.0}),
                ("/api/arm/gripper", {"action": "open", "angle_deg": 25}),
            ):
                code_423, d_423 = self._http_post_json(f"{base}{ep}", body)
                self.assertEqual(code_423, 423, f"{ep} phải trả HTTP 423 khi E-Stop khóa")
                self.assertTrue(d_423["estop_latched"])

            # 2. Mở E-Stop nhưng CHƯA HOME (0,0,0 -> el_inter=180 deg)
            reporter.process_rx_bytes(
                pack_frame(
                    3,
                    MsgType.MSG_ESP_TELEMETRY,
                    pack_esp_telemetry(EspTelemetryPayload(match_active=0, hw_err_mask=0)),
                )
            )
            reporter.process_rx_bytes(
                pack_frame(
                    4,
                    MsgType.MSG_IMU_ODOM,
                    pack_imu_odom(ImuOdomPayload(flags=int(ImuOdomFlags.IMU_OK))),
                )
            )

            # Cho phép Unhomed Bench Jog 1 trục <= 15 deg, tự kẹp speed_pct <= 25
            code_j1, r_j1 = self._http_post_json(
                f"{base}/api/arm/move",
                {"delta_base_deg": -15.0, "speed_pct": 60},
            )
            self.assertEqual(code_j1, 200)
            self.assertTrue(r_j1["ok"])
            self.assertTrue(r_j1["unhomed_jog"])
            self.assertEqual(r_j1["speed_pct"], 25)

            code_j2, r_j2 = self._http_post_json(
                f"{base}/api/arm/move",
                {"delta_sh_deg": -5.0, "speed_pct": 20},
            )
            self.assertEqual(code_j2, 200)
            self.assertTrue(r_j2["unhomed_jog"])

            # Chặn HTTP 409 với góc tuyệt đối, đa trục, |delta|>15, scan_park, fold
            for ep, body in (
                ("/api/arm/move", {"base_deg": -50.0, "sh_deg": 90.0, "el_deg": -30.0}),
                ("/api/arm/move", {"delta_base_deg": 5.0, "delta_sh_deg": 5.0}),
                ("/api/arm/move", {"delta_base_deg": 20.0}),
                ("/api/arm/home", {"action": "scan_park"}),
                ("/api/arm/home", {"action": "fold"}),
            ):
                code_409, d_409 = self._http_post_json(f"{base}{ep}", body)
                self.assertEqual(code_409, 409, f"{ep} ({body}) phải trả HTTP 409 khi chưa Home")
                self.assertFalse(d_409["ok"])

            # 3. STOP_ARM_ONLY ngắt lệnh đang chờ ngay cả khi gói 0x25 bị rớt
            mock_ser.drop_next_arm_done = True
            t_res: dict = {}

            def _run_home_wait() -> None:
                t_res["res"] = reporter.send_cmd_arm_home(action=0, timeout_s=10.0)

            th = threading.Thread(target=_run_home_wait, daemon=True)
            th.start()
            time.sleep(0.12)
            # Lệnh thứ 2 phải bị từ chối ngay (non-blocking _arm_cmd_lock)
            busy_res = reporter.send_cmd_arm_move(-10.0, 0.0, 0.0, speed_pct=20, timeout_s=2.0)
            self.assertFalse(busy_res["ok"])
            self.assertTrue(busy_res.get("busy"))
            # Bấm STOP_ARM_ONLY -> giải phóng thread 1 nhanh chóng (< 1s)
            t0 = time.monotonic()
            stop_res = reporter.send_stop_arm_only()
            self.assertTrue(stop_res["ok"])
            th.join(timeout=1.5)
            self.assertFalse(th.is_alive())
            self.assertLess(time.monotonic() - t0, 1.0)
            self.assertFalse(t_res["res"]["ok"])
            self.assertTrue(t_res["res"].get("aborted"))
        finally:
            stop_rx.set()
            rx_thread.join(timeout=1.0)
            server.stop()

    def test_http11_keepalive_backlog_and_500_json_guard(self) -> None:
        import http.client
        from camera_stream import MJPEGStreamServer, ThreadedHTTPServer
        from uart_health import (
            EspTelemetryPayload,
            ImuOdomFlags,
            ImuOdomPayload,
            MsgType,
            UartHealthReporter,
            pack_esp_telemetry,
            pack_frame,
            pack_imu_odom,
        )

        self.assertGreaterEqual(ThreadedHTTPServer.request_queue_size, 64)

        reporter = UartHealthReporter(port="COM_NONE")
        reporter.process_rx_bytes(
            pack_frame(
                1,
                MsgType.MSG_ESP_TELEMETRY,
                pack_esp_telemetry(EspTelemetryPayload(match_active=0)),
            )
        )
        reporter.process_rx_bytes(
            pack_frame(
                2,
                MsgType.MSG_IMU_ODOM,
                pack_imu_odom(ImuOdomPayload(flags=int(ImuOdomFlags.IMU_OK))),
            )
        )

        server = MJPEGStreamServer(host="127.0.0.1", port=0, uart_reporter=reporter)
        server.start()
        conn = None
        try:
            conn = http.client.HTTPConnection("127.0.0.1", server.port, timeout=3.0)

            conn.request("GET", "/api/sensors")
            r1 = conn.getresponse()
            body1 = r1.read()
            self.assertEqual(r1.status, 200)
            self.assertEqual(r1.version, 11)
            self.assertIsNotNone(r1.getheader("Content-Length"))
            sock_id_1 = id(conn.sock)
            self.assertTrue(json.loads(body1.decode("utf-8"))["arm"]["connected"])

            conn.request("GET", "/api/status")
            r2 = conn.getresponse()
            r2.read()
            self.assertEqual(r2.status, 200)
            self.assertEqual(r2.version, 11)
            self.assertIsNotNone(r2.getheader("Content-Length"))
            self.assertEqual(id(conn.sock), sock_id_1)

            post_body = json.dumps({"delta_base_deg": 0})
            conn.request(
                "POST",
                "/api/arm/move",
                body=post_body,
                headers={"Content-Type": "application/json"},
            )
            r3 = conn.getresponse()
            body3 = r3.read()
            self.assertEqual(r3.status, 409)
            self.assertEqual(r3.version, 11)
            self.assertIsNotNone(r3.getheader("Content-Length"))
            self.assertEqual(id(conn.sock), sock_id_1)
            self.assertFalse(json.loads(body3.decode("utf-8"))["ok"])

            # /video_feed phải trả Connection: close để không giữ Keep-Alive
            server.buffer.update(b"\xff\xd8\xff\xd9")
            conn_vid = http.client.HTTPConnection("127.0.0.1", server.port, timeout=3.0)
            try:
                conn_vid.request("GET", "/video_feed")
                rv = conn_vid.getresponse()
                self.assertEqual(rv.status, 200)
                self.assertEqual((rv.getheader("Connection") or "").lower(), "close")
            finally:
                conn_vid.close()
        finally:
            if conn is not None:
                conn.close()
            server.stop()

        # Ngoại lệ nội bộ trong sensors_provider phải trả HTTP 500 JSON thay vì đóng socket rỗng
        def _boom() -> dict:
            raise RuntimeError("boom-test-error")

        err_server = MJPEGStreamServer(host="127.0.0.1", port=0, sensors_provider=_boom)
        err_server.start()
        try:
            code, err_data = self._http_post_json(f"http://127.0.0.1:{err_server.port}/api/arm/move", {})
            self.assertEqual(code, 500)
            self.assertFalse(err_data["ok"])
            self.assertIn("boom-test-error", err_data["error"])

            c_get = http.client.HTTPConnection("127.0.0.1", err_server.port, timeout=3.0)
            try:
                c_get.request("GET", "/api/sensors")
                rg = c_get.getresponse()
                g_body = rg.read()
                self.assertEqual(rg.status, 500)
                g_json = json.loads(g_body.decode("utf-8"))
                self.assertFalse(g_json["ok"])
                self.assertIn("boom-test-error", g_json["error"])
            finally:
                c_get.close()
        finally:
            err_server.stop()


if __name__ == "__main__":
    unittest.main()
