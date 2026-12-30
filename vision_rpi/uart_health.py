"""Giao thức UART1 nhị phân (RPi 4B <-> ESP32-S3).

Tuân thủ tuyệt đối Gate 1 SSOT tại `docs/uart_protocol.md`:
- Khung nhị phân: SOF (0xAA 0x55) + SEQ + MSG_TYPE + LEN + PAYLOAD (<= 64B) + CRC16-CCITT-FALSE (<H).
- An toàn khi chưa cắm cổng UART / chưa cài `pyserial` (non-crashing, tự thử mở lại mỗi 3.0s).
- Không ghi đĩa khi vận hành để giảm hao mòn thẻ MicroSD.
"""

from __future__ import annotations

import struct
import threading
import time
from dataclasses import asdict, dataclass
from enum import IntEnum, IntFlag
from typing import Any, Callable, Optional

try:
    import serial  # type: ignore
except ImportError:
    serial = None

from vision_config import (
    CAM_RECONNECT_INTERVAL_S,
    UART_BAUDRATE,
    UART_DEFAULT_PORT,
    UART_HEALTH_INTERVAL_S,
)

SOF: bytes = b"\xAA\x55"
MAX_PAYLOAD_LEN: int = 64
UART_TIMEOUT_S: float = 3.0

_VISION_HEALTH_STRUCT = struct.Struct("<BBHHBBBBH")  # 12 bytes
_ESP_TELEMETRY_STRUCT = struct.Struct("<BHBhhh")  # 10 bytes
_IMU_ODOM_STRUCT = struct.Struct("<hhhhhhhhhhhiiHBB")  # 34 bytes
_NET_STATUS_STRUCT = struct.Struct("<BB4sbbH")  # 10 bytes
_STEP_DONE_STRUCT = struct.Struct("<ihhhhHBB")  # 16 bytes
_ARM_DONE_STRUCT = struct.Struct("<BBhhhHBB")  # 12 bytes
_ACK_STRUCT = struct.Struct("<BB")

_CMD_DRIVE_STRUCT = struct.Struct("<hHBB")  # 6 bytes
_CMD_STOP_STRUCT = struct.Struct("<BB")  # 2 bytes
_CMD_SET_SPEED_CFG_STRUCT = struct.Struct("<HBBH")  # 6 bytes
_CMD_ARM_MOVE_STRUCT = struct.Struct("<hhhH")  # 8 bytes
_CMD_GRIPPER_STRUCT = struct.Struct("<BB")  # 2 bytes
_CMD_ARM_HOME_STRUCT = struct.Struct("<B")  # 1 byte
_CMD_ARM_LINEAR_STRUCT = struct.Struct("<hhHBB")  # 8 bytes

DEFAULT_CRUISE_SPEED_MM_S: int = 250
MAX_CRUISE_SPEED_MM_S: int = 800
MAX_SAFE_PWM_PCT: int = 80
DEFAULT_DIFF_RATIO_X1000: int = 1520


class CamStatus(IntEnum):
    """Trạng thái sức khỏe từng camera."""

    INIT = 0
    OK = 1
    UNSTABLE = 2
    FAIL = 3


class FsmState(IntEnum):
    """Trạng thái máy trạng thái Look-then-Move."""

    BOOT = 0
    READY = 1
    CRUISE = 2
    STOP_AT_TREE = 3
    VISION_IK = 4
    PICK_DEPOSIT = 5
    CUTOFF_RETURN = 6
    DONE = 7
    FAULT = 255


class VisionFlags(IntFlag):
    """Bitmask cờ cảnh báo thị giác trong `MSG_VISION_HEALTH`."""

    NONE = 0x00
    CAM_MAIN_ERR = 0x01
    CAM_TREE_ERR = 0x02
    CAM_MAIN_UNSTABLE = 0x04
    CAM_TREE_UNSTABLE = 0x08
    STREAM_ACTIVE = 0x10


class ImuOdomFlags(IntFlag):
    """Bitmask cờ trạng thái IMU/Odom/An toàn trong `0x22 MSG_IMU_ODOM`."""

    NONE = 0x00
    IMU_OK = 0x01
    IN_CURVE_180 = 0x02
    ESTOP_LATCHED = 0x04
    DRIVE_ACTIVE = 0x08
    DRIVE_SETTLED = 0x10
    SLIP_SKEW_WARN = 0x20
    ARM_BUSY = 0x40
    ARM_HOMED = 0x80


class ArmDoneFlags(IntFlag):
    """Bitmask trạng thái hoàn tất lệnh cánh tay trong `0x25 MSG_ARM_DONE`."""

    NONE = 0x00
    OK = 0x01
    HOMED = 0x02
    LIMIT_HIT = 0x04
    TIMEOUT = 0x08
    ABORTED = 0x10
    GRIP_RELAXED = 0x20


class StepDoneFlags(IntFlag):
    """Bitmask cờ trạng thái trong `0x24 MSG_STEP_DONE`."""

    NONE = 0x00
    SETTLED = 0x01
    SLIP_SKEW_WARN = 0x02
    GYRO_BIAS_OK = 0x04
    TIMEOUT_STOP = 0x08


class MsgType(IntEnum):
    """Mã loại bản tin UART1."""

    MSG_ACK = 0x01
    MSG_NACK = 0x02
    MSG_HEARTBEAT = 0x10
    MSG_VISION_HEALTH = 0x11
    MSG_ESP_TELEMETRY = 0x21
    MSG_IMU_ODOM = 0x22
    MSG_NET_STATUS = 0x23
    MSG_STEP_DONE = 0x24
    MSG_ARM_DONE = 0x25
    CMD_DRIVE = 0x30
    CMD_STOP = 0x31
    CMD_SET_SPEED_CFG = 0x32
    CMD_ARM_MOVE = 0x40
    CMD_GRIPPER = 0x41
    CMD_ARM_HOME = 0x43
    CMD_ARM_LINEAR = 0x44


class HwErrMask(IntFlag):
    """Bitmask lỗi phần cứng 0x21 MSG_ESP_TELEMETRY (3x KW12-3 + Homing + I2C0)."""

    NONE = 0x00
    LIMIT_BASE = 0x01
    LIMIT_SHLD = 0x02
    LIMIT_ELBW = 0x04
    HOME_TIMEOUT = 0x08
    I2C_BUS = 0x10


class ArmHomeAction(IntEnum):
    """Hành động lệnh 0x43 CMD_ARM_HOME."""

    HOME_ALL_AND_FOLD = 0
    HOME_BASE_ONLY = 1
    HOME_SHLD_ONLY = 2
    HOME_ELBW_ONLY = 3
    FOLD_ONLY = 4


class NackErrCode(IntEnum):
    """Mã lỗi MSG_NACK (0x02) đồng bộ firmware_esp32/include/uart_protocol.h."""

    CRC = 0x01
    LEN = 0x02
    UNSUPPORTED = 0x03
    LOCKED = 0x04
    SOFT_LIMIT = 0x05


class DriveMode(IntEnum):
    """Chế độ chạy bánh sau CMD_DRIVE (0x30)."""

    STOP = 0
    CRUISE_PID = 1
    SLOW_TREE = 2
    TEST_FWD = 3
    TEST_REV = 4
    DRIVE_STEP_DIST = 5


class DriveFlags(IntFlag):
    """Cờ lệnh CMD_DRIVE (0x30)."""

    NONE = 0x00
    USE_IMU_CURVE_DIFF = 0x01
    HEADING_HOLD = 0x02


class StopReason(IntEnum):
    """Lý do lệnh CMD_STOP (0x31)."""

    NORMAL = 0
    SOFT_ESTOP = 1
    CLEAR_ESTOP = 2
    STOP_ARM_ONLY = 3


class GripperAction(IntEnum):
    """Hành động lệnh CMD_GRIPPER (0x41)."""

    OPEN = 0
    CLOSE = 1
    CLOSE_AND_LIFT_25MM = 2
    CLOSE_SOFT_RELAX = 3


class EspWifiState(IntEnum):
    """Trạng thái Wi-Fi/OTA trên ESP32-S3 (`0x23 MSG_NET_STATUS`)."""

    OFF = 0
    CONNECTING = 1
    STA_CONNECTED = 2
    AP_FALLBACK = 3
    OTA_IN_PROGRESS = 4


class EspOtaFlags(IntFlag):
    """Bitmask cờ OTA/SoftAP trong `0x23 MSG_NET_STATUS`."""

    NONE = 0x00
    OTA_READY = 0x01
    OTA_LOCKED_MATCH = 0x02
    OTA_AUTH_ENABLED = 0x04
    AP_RESCUE_ACTIVE = 0x08


def crc16_ccitt(data: bytes) -> int:
    """Tính CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF, xorout=0x0000).

    Vector kiểm chuẩn: `crc16_ccitt(b"123456789") == 0x29B1`.
    """
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def pack_frame(seq: int, msg_type: int, payload: bytes = b"") -> bytes:
    """Đóng gói 1 khung bản tin nhị phân theo `docs/uart_protocol.md`."""
    payload_bytes = bytes(payload)
    length = len(payload_bytes)
    if length > MAX_PAYLOAD_LEN:
        raise ValueError(f"Payload quá dài ({length} > {MAX_PAYLOAD_LEN} bytes).")
    body = struct.pack("<BBB", seq & 0xFF, int(msg_type) & 0xFF, length) + payload_bytes
    crc = crc16_ccitt(body)
    return SOF + body + struct.pack("<H", crc)


class FrameParser:
    """Bộ tách khung nhị phân chống nhiễu theo từng byte hoặc chunk."""

    def __init__(self, max_buffer_bytes: int = 4096) -> None:
        self._buf = bytearray()
        self._max_buffer_bytes = max_buffer_bytes
        self.crc_err_count: int = 0
        self.len_err_count: int = 0

    def reset(self) -> None:
        self._buf.clear()

    def feed(self, data: bytes) -> list[tuple[int, int, bytes]]:
        """Nạp thêm dữ liệu nhận được và trả về list `(seq, msg_type, payload)` hợp lệ."""
        if not data:
            return []
        self._buf.extend(data)
        if len(self._buf) > self._max_buffer_bytes:
            # Giữ phần đuôi mới nhất nếu luồng rác làm tràn bộ đệm
            del self._buf[: len(self._buf) - self._max_buffer_bytes]

        frames: list[tuple[int, int, bytes]] = []
        while True:
            sof_idx = self._buf.find(SOF)
            if sof_idx < 0:
                # Giữ lại 1 byte cuối nếu là 0xAA phòng trường hợp 0x55 tới ở chunk sau
                if self._buf.endswith(SOF[:1]):
                    del self._buf[:-1]
                else:
                    self._buf.clear()
                break

            if sof_idx > 0:
                del self._buf[:sof_idx]

            # Cần tối thiểu 5 byte đầu (SOF0, SOF1, SEQ, MSG_TYPE, LEN)
            if len(self._buf) < 5:
                break

            seq = self._buf[2]
            msg_type = self._buf[3]
            length = self._buf[4]
            if length > MAX_PAYLOAD_LEN:
                self.len_err_count += 1
                # Bỏ SOF0 hiện tại để tiếp tục dò SOF hợp lệ phía sau
                del self._buf[:1]
                continue

            total_len = 7 + length
            if len(self._buf) < total_len:
                break

            body = bytes(self._buf[2 : 5 + length])
            rx_crc = struct.unpack_from("<H", self._buf, 5 + length)[0]
            calc_crc = crc16_ccitt(body)
            if rx_crc != calc_crc:
                self.crc_err_count += 1
                del self._buf[:1]
                continue

            payload = bytes(self._buf[5 : 5 + length])
            frames.append((seq, msg_type, payload))
            del self._buf[:total_len]

        return frames


@dataclass(frozen=True)
class VisionHealthPayload:
    """Payload 12 bytes cho `0x11 MSG_VISION_HEALTH` (`<BBHHBBBBH`)."""

    cam_main_status: int = int(CamStatus.INIT)
    cam_tree_status: int = int(CamStatus.INIT)
    cam_main_fps_x10: int = 0
    cam_tree_fps_x10: int = 0
    fruit_aruco_count: int = 0
    tree_aruco_id: int = 0
    fsm_state: int = int(FsmState.BOOT)
    vision_flags: int = 0
    uptime_s: int = 0


def _clamp_u8(val: int) -> int:
    return max(0, min(255, int(val)))


def _clamp_u16(val: int) -> int:
    return max(0, min(65535, int(val)))


def _clamp_i16(val: int) -> int:
    return max(-32768, min(32767, int(val)))


def _clamp_i32(val: int) -> int:
    return max(-2147483648, min(2147483647, int(val)))


def pack_vision_health(health: VisionHealthPayload) -> bytes:
    """Đóng gói `VisionHealthPayload` thành 12 bytes `<BBHHBBBBH`."""
    return _VISION_HEALTH_STRUCT.pack(
        _clamp_u8(health.cam_main_status),
        _clamp_u8(health.cam_tree_status),
        _clamp_u16(health.cam_main_fps_x10),
        _clamp_u16(health.cam_tree_fps_x10),
        _clamp_u8(health.fruit_aruco_count),
        _clamp_u8(health.tree_aruco_id),
        _clamp_u8(health.fsm_state),
        _clamp_u8(health.vision_flags),
        _clamp_u16(health.uptime_s),
    )


def unpack_vision_health(data: bytes) -> VisionHealthPayload:
    """Giải mã 12 bytes `<BBHHBBBBH` thành `VisionHealthPayload`."""
    if len(data) != _VISION_HEALTH_STRUCT.size:
        raise ValueError(
            f"MSG_VISION_HEALTH phải dài {_VISION_HEALTH_STRUCT.size} bytes, nhận {len(data)} bytes."
        )
    vals = _VISION_HEALTH_STRUCT.unpack(data)
    return VisionHealthPayload(*vals)


@dataclass(frozen=True)
class EspTelemetryPayload:
    """Payload 10 bytes cho `0x21 MSG_ESP_TELEMETRY` (`<BHBhhh`)."""

    match_active: int = 0
    match_elapsed_s: int = 0
    hw_err_mask: int = 0
    arm_base_deg_x10: int = 0
    arm_sh_deg_x10: int = 0
    arm_el_deg_x10: int = 0


def pack_esp_telemetry(telem: EspTelemetryPayload) -> bytes:
    """Đóng gói `EspTelemetryPayload` thành 10 bytes `<BHBhhh`."""
    return _ESP_TELEMETRY_STRUCT.pack(
        _clamp_u8(telem.match_active),
        _clamp_u16(telem.match_elapsed_s),
        _clamp_u8(telem.hw_err_mask),
        _clamp_i16(telem.arm_base_deg_x10),
        _clamp_i16(telem.arm_sh_deg_x10),
        _clamp_i16(telem.arm_el_deg_x10),
    )


def unpack_esp_telemetry(data: bytes) -> EspTelemetryPayload:
    """Giải mã 10 bytes `<BHBhhh` thành `EspTelemetryPayload`."""
    if len(data) != _ESP_TELEMETRY_STRUCT.size:
        raise ValueError(
            f"MSG_ESP_TELEMETRY phải dài {_ESP_TELEMETRY_STRUCT.size} bytes, nhận {len(data)} bytes."
        )
    vals = _ESP_TELEMETRY_STRUCT.unpack(data)
    return EspTelemetryPayload(*vals)


@dataclass(frozen=True)
class ImuOdomPayload:
    """Payload 34 bytes cho `0x22 MSG_IMU_ODOM` (`<hhhhhhhhhhhiiHBB`)."""

    roll_deg_x10: int = 0
    pitch_deg_x10: int = 0
    yaw_deg_x10: int = 0
    ax_mg: int = 0
    ay_mg: int = 0
    az_mg: int = 0
    gx_dps_x10: int = 0
    gy_dps_x10: int = 0
    gz_dps_x10: int = 0
    left_vel_mm_s: int = 0
    right_vel_mm_s: int = 0
    left_dist_mm: int = 0
    right_dist_mm: int = 0
    target_speed_mm_s: int = 0
    flags: int = 0
    pwm_pct: int = 0


def pack_imu_odom(odom: ImuOdomPayload) -> bytes:
    """Đóng gói `ImuOdomPayload` thành 34 bytes `<hhhhhhhhhhhiiHBB`."""
    return _IMU_ODOM_STRUCT.pack(
        _clamp_i16(odom.roll_deg_x10),
        _clamp_i16(odom.pitch_deg_x10),
        _clamp_i16(odom.yaw_deg_x10),
        _clamp_i16(odom.ax_mg),
        _clamp_i16(odom.ay_mg),
        _clamp_i16(odom.az_mg),
        _clamp_i16(odom.gx_dps_x10),
        _clamp_i16(odom.gy_dps_x10),
        _clamp_i16(odom.gz_dps_x10),
        _clamp_i16(odom.left_vel_mm_s),
        _clamp_i16(odom.right_vel_mm_s),
        _clamp_i32(odom.left_dist_mm),
        _clamp_i32(odom.right_dist_mm),
        _clamp_u16(odom.target_speed_mm_s),
        _clamp_u8(odom.flags),
        max(0, min(MAX_SAFE_PWM_PCT, int(odom.pwm_pct))),
    )


def unpack_imu_odom(data: bytes) -> ImuOdomPayload:
    """Giải mã 34 bytes `<hhhhhhhhhhhiiHBB` thành `ImuOdomPayload`."""
    if len(data) != _IMU_ODOM_STRUCT.size:
        raise ValueError(
            f"MSG_IMU_ODOM phải dài {_IMU_ODOM_STRUCT.size} bytes, nhận {len(data)} bytes."
        )
    vals = _IMU_ODOM_STRUCT.unpack(data)
    return ImuOdomPayload(*vals)


def imu_odom_to_dict(odom: Optional[ImuOdomPayload]) -> Optional[dict[str, Any]]:
    """Quy đổi `ImuOdomPayload` sang dict JSON (độ, g/mg, dps, mm/s, mm, cờ an toàn)."""
    if odom is None:
        return None
    flags = int(odom.flags)
    return {
        "roll_deg": round(float(odom.roll_deg_x10) / 10.0, 1),
        "pitch_deg": round(float(odom.pitch_deg_x10) / 10.0, 1),
        "yaw_deg": round(float(odom.yaw_deg_x10) / 10.0, 1),
        "ax_mg": int(odom.ax_mg),
        "ay_mg": int(odom.ay_mg),
        "az_mg": int(odom.az_mg),
        "ax_g": round(float(odom.ax_mg) / 1000.0, 3),
        "ay_g": round(float(odom.ay_mg) / 1000.0, 3),
        "az_g": round(float(odom.az_mg) / 1000.0, 3),
        "gx_dps": round(float(odom.gx_dps_x10) / 10.0, 1),
        "gy_dps": round(float(odom.gy_dps_x10) / 10.0, 1),
        "gz_dps": round(float(odom.gz_dps_x10) / 10.0, 1),
        "left_vel_mm_s": int(odom.left_vel_mm_s),
        "right_vel_mm_s": int(odom.right_vel_mm_s),
        "left_dist_mm": int(odom.left_dist_mm),
        "right_dist_mm": int(odom.right_dist_mm),
        "target_speed_mm_s": int(odom.target_speed_mm_s),
        "flags": flags,
        "pwm_pct": int(odom.pwm_pct),
        "imu_ok": bool(flags & int(ImuOdomFlags.IMU_OK)),
        "in_curve_180": bool(flags & int(ImuOdomFlags.IN_CURVE_180)),
        "estop_latched": bool(flags & int(ImuOdomFlags.ESTOP_LATCHED)),
        "drive_active": bool(flags & int(ImuOdomFlags.DRIVE_ACTIVE)),
        "drive_settled": bool(flags & int(ImuOdomFlags.DRIVE_SETTLED)),
        "slip_skew_warn": bool(flags & int(ImuOdomFlags.SLIP_SKEW_WARN)),
        "arm_busy": bool(flags & int(ImuOdomFlags.ARM_BUSY)),
        "arm_homed": bool(flags & int(ImuOdomFlags.ARM_HOMED)),
    }


@dataclass(frozen=True)
class StepDonePayload:
    """Payload 16 bytes cho `0x24 MSG_STEP_DONE` (`<ihhhhHBB`)."""

    delta_y_mm_x10: int = 0
    delta_lr_diff_mm_x10: int = 0
    delta_yaw_deg_x100: int = 0
    delta_pitch_deg_x10: int = 0
    delta_roll_deg_x10: int = 0
    settle_ms: int = 0
    cmd_seq: int = 0
    status_flags: int = 0


def pack_step_done(step: StepDonePayload) -> bytes:
    """Đóng gói `StepDonePayload` thành 16 bytes `<ihhhhHBB`."""
    return _STEP_DONE_STRUCT.pack(
        _clamp_i32(step.delta_y_mm_x10),
        _clamp_i16(step.delta_lr_diff_mm_x10),
        _clamp_i16(step.delta_yaw_deg_x100),
        _clamp_i16(step.delta_pitch_deg_x10),
        _clamp_i16(step.delta_roll_deg_x10),
        _clamp_u16(step.settle_ms),
        _clamp_u8(step.cmd_seq),
        _clamp_u8(step.status_flags),
    )


def unpack_step_done(data: bytes) -> StepDonePayload:
    """Giải mã 16 bytes `<ihhhhHBB` thành `StepDonePayload`."""
    if len(data) != _STEP_DONE_STRUCT.size:
        raise ValueError(
            f"MSG_STEP_DONE phải dài {_STEP_DONE_STRUCT.size} bytes, nhận {len(data)} bytes."
        )
    vals = _STEP_DONE_STRUCT.unpack(data)
    return StepDonePayload(*vals)


def step_done_to_dict(step: Optional[StepDonePayload]) -> Optional[dict[str, Any]]:
    """Quy đổi `StepDonePayload` sang dict JSON (mm, độ, cờ settled/slip)."""
    if step is None:
        return None
    flags = int(step.status_flags)
    return {
        "delta_y_mm": round(float(step.delta_y_mm_x10) / 10.0, 1),
        "delta_lr_diff_mm": round(float(step.delta_lr_diff_mm_x10) / 10.0, 1),
        "delta_yaw_deg": round(float(step.delta_yaw_deg_x100) / 100.0, 2),
        "delta_pitch_deg": round(float(step.delta_pitch_deg_x10) / 10.0, 1),
        "delta_roll_deg": round(float(step.delta_roll_deg_x10) / 10.0, 1),
        "settle_ms": int(step.settle_ms),
        "cmd_seq": int(step.cmd_seq),
        "status_flags": flags,
        "settled": bool(flags & int(StepDoneFlags.SETTLED)),
        "slip_skew_warn": bool(flags & int(StepDoneFlags.SLIP_SKEW_WARN)),
        "gyro_bias_ok": bool(flags & int(StepDoneFlags.GYRO_BIAS_OK)),
        "timeout_stop": bool(flags & int(StepDoneFlags.TIMEOUT_STOP)),
    }


@dataclass(frozen=True)
class EspNetStatusPayload:
    """Payload 10 bytes cho `0x23 MSG_NET_STATUS` (`<BB4sbbH`)."""

    wifi_state: int = int(EspWifiState.OFF)
    ota_flags: int = 0
    ip_v4: bytes = b"\x00\x00\x00\x00"
    rssi_dbm: int = 0
    wifi_profile_idx: int = -1
    ota_port: int = 3232


def _clamp_i8(val: int) -> int:
    return max(-128, min(127, int(val)))


def pack_esp_net_status(net: EspNetStatusPayload) -> bytes:
    """Đóng gói `EspNetStatusPayload` thành 10 bytes `<BB4sbbH`."""
    ip_bytes = bytes(net.ip_v4)
    if len(ip_bytes) != 4:
        raise ValueError(f"ip_v4 phải đúng 4 bytes, nhận {len(ip_bytes)} bytes.")
    return _NET_STATUS_STRUCT.pack(
        _clamp_u8(net.wifi_state),
        _clamp_u8(net.ota_flags),
        ip_bytes,
        _clamp_i8(net.rssi_dbm),
        _clamp_i8(net.wifi_profile_idx),
        _clamp_u16(net.ota_port),
    )


def unpack_esp_net_status(data: bytes) -> EspNetStatusPayload:
    """Giải mã 10 bytes `<BB4sbbH` thành `EspNetStatusPayload`."""
    if len(data) != _NET_STATUS_STRUCT.size:
        raise ValueError(
            f"MSG_NET_STATUS phải dài {_NET_STATUS_STRUCT.size} bytes, nhận {len(data)} bytes."
        )
    vals = _NET_STATUS_STRUCT.unpack(data)
    return EspNetStatusPayload(*vals)


def esp_net_status_to_dict(net: Optional[EspNetStatusPayload]) -> Optional[dict[str, Any]]:
    """Quy đổi `EspNetStatusPayload` sang dict JSON thân thiện cho Dashboard & script OTA."""
    if net is None:
        return None
    flags = int(net.ota_flags)
    ip_bytes = bytes(net.ip_v4)
    ip_str = (
        f"{ip_bytes[0]}.{ip_bytes[1]}.{ip_bytes[2]}.{ip_bytes[3]}"
        if len(ip_bytes) == 4 and ip_bytes != b"\x00\x00\x00\x00"
        else None
    )
    try:
        state_name = EspWifiState(int(net.wifi_state)).name
    except ValueError:
        state_name = f"UNKNOWN_{int(net.wifi_state)}"
    return {
        "wifi_state": int(net.wifi_state),
        "wifi_state_name": state_name,
        "ota_flags": flags,
        "ip": ip_str,
        "rssi_dbm": int(net.rssi_dbm),
        "wifi_profile_idx": int(net.wifi_profile_idx),
        "ota_port": int(net.ota_port),
        "ota_ready": bool(flags & int(EspOtaFlags.OTA_READY)),
        "ota_locked_match": bool(flags & int(EspOtaFlags.OTA_LOCKED_MATCH)),
        "ota_auth_enabled": bool(flags & int(EspOtaFlags.OTA_AUTH_ENABLED)),
        "ap_rescue_active": bool(flags & int(EspOtaFlags.AP_RESCUE_ACTIVE)),
    }


def pack_cmd_drive(
    speed_mm_s: int,
    max_dist_mm: int = 0,
    mode: int = 1,
    flags: int = 1,
) -> bytes:
    """Đóng gói lệnh `0x30 CMD_DRIVE` (6 bytes `<hHBB`)."""
    return _CMD_DRIVE_STRUCT.pack(
        _clamp_i16(speed_mm_s),
        _clamp_u16(max_dist_mm),
        _clamp_u8(mode),
        _clamp_u8(flags),
    )


def pack_cmd_stop(reason: int = 0, reserved: int = 0) -> bytes:
    """Đóng gói lệnh `0x31 CMD_STOP` (2 bytes `<BB`)."""
    return _CMD_STOP_STRUCT.pack(_clamp_u8(reason), _clamp_u8(reserved))


def pack_cmd_set_speed_cfg(
    cruise_speed_mm_s: int,
    max_pwm_pct: int = MAX_SAFE_PWM_PCT,
    diff_ratio_x1000: int = DEFAULT_DIFF_RATIO_X1000,
    reserved: int = 0,
) -> bytes:
    """Đóng gói lệnh `0x32 CMD_SET_SPEED_CFG` (6 bytes `<HBBH`), khóa cứng PWM <= 80%."""
    speed = max(0, min(MAX_CRUISE_SPEED_MM_S, int(cruise_speed_mm_s)))
    pwm = max(0, min(MAX_SAFE_PWM_PCT, int(max_pwm_pct)))
    ratio = _clamp_u16(diff_ratio_x1000)
    return _CMD_SET_SPEED_CFG_STRUCT.pack(speed, pwm, _clamp_u8(reserved), ratio)


def pack_cmd_arm_move(
    base_deg_x10: int,
    sh_deg_x10: int,
    el_deg_x10: int,
    speed_pct: int = 60,
) -> bytes:
    """Đóng gói lệnh `0x40 CMD_ARM_MOVE` (8 bytes `<hhhH`)."""
    return _CMD_ARM_MOVE_STRUCT.pack(
        _clamp_i16(base_deg_x10),
        _clamp_i16(sh_deg_x10),
        _clamp_i16(el_deg_x10),
        max(0, min(100, int(speed_pct))),
    )


def pack_cmd_gripper(action: int = 0, angle_deg: int = 90) -> bytes:
    """Đóng gói lệnh `0x41 CMD_GRIPPER` (2 bytes `<BB`)."""
    return _CMD_GRIPPER_STRUCT.pack(
        _clamp_u8(action),
        max(0, min(180, int(angle_deg))),
    )


@dataclass(frozen=True)
class ArmDonePayload:
    """Payload 12 bytes cho `0x25 MSG_ARM_DONE` (`<BBhhhHBB`)."""

    cmd_seq: int = 0
    cmd_type: int = 0
    arm_base_deg_x10: int = 0
    arm_sh_deg_x10: int = 0
    arm_el_deg_x10: int = 0
    duration_ms: int = 0
    status_flags: int = 0
    grip_angle_deg: int = 0


def pack_arm_done(ev: ArmDonePayload) -> bytes:
    """Đóng gói `ArmDonePayload` thành 12 bytes `<BBhhhHBB`."""
    return _ARM_DONE_STRUCT.pack(
        _clamp_u8(ev.cmd_seq),
        _clamp_u8(ev.cmd_type),
        _clamp_i16(ev.arm_base_deg_x10),
        _clamp_i16(ev.arm_sh_deg_x10),
        _clamp_i16(ev.arm_el_deg_x10),
        _clamp_u16(ev.duration_ms),
        _clamp_u8(ev.status_flags),
        _clamp_u8(ev.grip_angle_deg),
    )


def unpack_arm_done(data: bytes) -> ArmDonePayload:
    """Giải mã 12 bytes `<BBhhhHBB` thành `ArmDonePayload`."""
    if len(data) != _ARM_DONE_STRUCT.size:
        raise ValueError(
            f"MSG_ARM_DONE phải dài {_ARM_DONE_STRUCT.size} bytes, nhận {len(data)} bytes."
        )
    vals = _ARM_DONE_STRUCT.unpack(data)
    return ArmDonePayload(*vals)


def arm_done_to_dict(ev: Optional[ArmDonePayload]) -> Optional[dict[str, Any]]:
    """Quy đổi `ArmDonePayload` sang dict JSON (độ, ms, cờ kết thúc)."""
    if ev is None:
        return None
    flags = int(ev.status_flags)
    return {
        "cmd_seq": int(ev.cmd_seq),
        "cmd_type": int(ev.cmd_type),
        "arm_base_deg": round(float(ev.arm_base_deg_x10) / 10.0, 1),
        "arm_sh_deg": round(float(ev.arm_sh_deg_x10) / 10.0, 1),
        "arm_el_deg": round(float(ev.arm_el_deg_x10) / 10.0, 1),
        "duration_ms": int(ev.duration_ms),
        "status_flags": flags,
        "grip_angle_deg": int(ev.grip_angle_deg),
        "ok": bool(flags & int(ArmDoneFlags.OK)),
        "homed": bool(flags & int(ArmDoneFlags.HOMED)),
        "limit_hit": bool(flags & int(ArmDoneFlags.LIMIT_HIT)),
        "timeout": bool(flags & int(ArmDoneFlags.TIMEOUT)),
        "aborted": bool(flags & int(ArmDoneFlags.ABORTED)),
        "grip_relaxed": bool(flags & int(ArmDoneFlags.GRIP_RELAXED)),
    }


def pack_cmd_arm_home(action: int = 0) -> bytes:
    """Đóng gói lệnh `0x43 CMD_ARM_HOME` (1 byte `<B`)."""
    return _CMD_ARM_HOME_STRUCT.pack(_clamp_u8(action))


def pack_cmd_arm_linear(
    delta_r_mm: float,
    delta_z_mm: float,
    speed_mm_s: int = 80,
    step_mm: int = 4,
    flags: int = 0,
) -> bytes:
    """Đóng gói lệnh `0x44 CMD_ARM_LINEAR` (8 bytes `<hhHBB`, khóa cứng `Base`)."""
    dr_x10 = max(-2000, min(2000, int(round(float(delta_r_mm) * 10.0))))
    dz_x10 = max(-2000, min(2000, int(round(float(delta_z_mm) * 10.0))))
    spd = 0 if int(speed_mm_s) <= 0 else max(20, min(250, int(round(float(speed_mm_s)))))
    stp = 0 if int(step_mm) <= 0 else max(2, min(20, int(round(float(step_mm)))))
    return _CMD_ARM_LINEAR_STRUCT.pack(dr_x10, dz_x10, spd, stp, _clamp_u8(flags))


class UartHealthReporter:
    """Luồng daemon gửi `0x11 MSG_VISION_HEALTH` & nhận `0x21 MSG_ESP_TELEMETRY` qua UART1."""

    def __init__(
        self,
        port: str = UART_DEFAULT_PORT,
        baudrate: int = UART_BAUDRATE,
        health_provider: Optional[Callable[[], VisionHealthPayload]] = None,
        health_interval_s: float = UART_HEALTH_INTERVAL_S,
        timeout_s: float = UART_TIMEOUT_S,
        reconnect_interval_s: float = CAM_RECONNECT_INTERVAL_S,
    ) -> None:
        self.port = str(port)
        self.baudrate = int(baudrate)
        self.health_provider = health_provider
        self.health_interval_s = float(health_interval_s)
        self.timeout_s = float(timeout_s)
        self.reconnect_interval_s = float(reconnect_interval_s)

        self._lock = threading.Lock()
        self._tx_lock = threading.Lock()
        self._ack_cond = threading.Condition(self._lock)
        self._step_cond = threading.Condition(self._lock)
        self._arm_done_cond = threading.Condition(self._lock)
        self._stop_event = threading.Event()
        self._wake_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self._ser: Any = None
        self._parser = FrameParser()
        self._seq: int = 0
        self._last_open_attempt: float = 0.0
        self._last_tx_time: float = 0.0
        self._last_sent_sig: Optional[tuple[int, int, int]] = None
        self._last_rx_monotonic: Optional[float] = None
        self._uart_ever_connected: bool = False
        self._esp_telemetry: Optional[EspTelemetryPayload] = None
        self._latest_imu_odom: Optional[ImuOdomPayload] = None
        self._latest_net_status: Optional[EspNetStatusPayload] = None
        self._latest_step_done: Optional[StepDonePayload] = None
        self._step_done_counter: int = 0
        self._latest_arm_done: Optional[ArmDonePayload] = None
        self._arm_done_counter: int = 0
        self._arm_done_results: dict[tuple[int, int], ArmDonePayload] = {}
        self._arm_cmd_lock = threading.Lock()
        self._arm_stop_epoch: int = 0
        self._arm_busy_seen_true_since_cmd: bool = False
        self._arm_idle_consec_count: int = 0
        self._drive_config: dict[str, Any] = {
            "cruise_speed_mm_s": DEFAULT_CRUISE_SPEED_MM_S,
            "max_pwm_pct": MAX_SAFE_PWM_PCT,
            "diff_ratio_x1000": DEFAULT_DIFF_RATIO_X1000,
            "diff_ratio": round(DEFAULT_DIFF_RATIO_X1000 / 1000.0, 3),
        }
        self._drive_cfg_dirty: bool = False
        self._last_cfg_sync_attempt: float = 0.0
        self._pending_cfg_seqs: set[int] = set()
        self._ack_results: dict[int, tuple[bool, int]] = {}
        self._tx_count: int = 0
        self._rx_count: int = 0
        self._last_error: Optional[str] = (
            None if serial is not None else "Chưa cài thư viện pyserial."
        )

    def start(self) -> None:
        """Khởi động daemon thread UART1 (an toàn ngay cả khi chưa cắm cổng)."""
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._run_loop,
            name="uart1-health-reporter",
            daemon=True,
        )
        self._thread.start()

    def stop(self) -> None:
        """Dừng luồng UART1 và đóng cổng serial an toàn."""
        self._stop_event.set()
        self._wake_event.set()
        with self._ack_cond:
            self._ack_cond.notify_all()
        with self._step_cond:
            self._step_cond.notify_all()
        with self._arm_done_cond:
            self._arm_done_cond.notify_all()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        self._close_port()

    def notify_state_change(self) -> None:
        """Đánh thức luồng để gửi ngay `MSG_VISION_HEALTH` khi trạng thái camera đổi."""
        self._wake_event.set()

    def _close_port(self) -> None:
        with self._lock:
            ser = self._ser
            self._ser = None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def _try_open_port(self, now: float) -> None:
        if serial is None:
            return
        if self._ser is not None:
            return
        if (now - self._last_open_attempt) < self.reconnect_interval_s:
            return
        self._last_open_attempt = now
        try:
            ser = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.05,
                write_timeout=0.2,
            )
            with self._lock:
                self._ser = ser
                self._last_error = None
                self._parser.reset()
            print(
                f"[UART1] Đã mở cổng {self.port} @ {self.baudrate} bps.",
                flush=True,
            )
        except Exception as exc:
            with self._lock:
                self._last_error = str(exc)

    @staticmethod
    def _describe_nack_error(err_code: int, *, estop_latched: bool = False) -> str:
        code = int(err_code)
        if code == int(NackErrCode.CRC):
            return "ESP32 trả NACK (CRC sai — kiểm tra dây UART1 TX/RX/GND)."
        if code == int(NackErrCode.LEN):
            return "ESP32 trả NACK (độ dài payload không hợp lệ)."
        if code == int(NackErrCode.UNSUPPORTED):
            return "ESP32 trả NACK (mã lệnh hoặc action không được hỗ trợ)."
        if code == int(NackErrCode.LOCKED):
            if estop_latched:
                return "ESP32 từ chối (LOCKED): E-Stop đang khóa — hãy kiểm tra nút E-Stop vật lý và bấm 'Mở khóa E-Stop'."
            return "ESP32 từ chối (LOCKED): hệ thống đang bận, chưa Homing đủ hoặc đang bị khóa an toàn."
        if code == int(NackErrCode.SOFT_LIMIT):
            return "ESP32 từ chối (SOFT_LIMIT): góc/bước vượt giới hạn an toàn hoặc quy tắc Unhomed Bench Jog (1 trục, <=15°)."
        return f"ESP32 trả NACK (err_code={code})."

    @staticmethod
    def _describe_arm_done_error(
        done: ArmDonePayload,
        *,
        estop_latched: bool = False,
        hw_err_mask: int = 0,
    ) -> str:
        flags = int(done.status_flags)
        parts: list[str] = []
        if flags & int(ArmDoneFlags.TIMEOUT):
            parts.append("TIMEOUT (hết thời gian/chưa chạm công tắc KW12-3 hoặc đứt dây NC/ngược DIR)")
        if flags & int(ArmDoneFlags.LIMIT_HIT):
            parts.append("LIMIT_HIT (chạm công tắc hành trình KW12-3)")
        if flags & int(ArmDoneFlags.ABORTED):
            parts.append("ABORTED (đã bị ngắt)")
        if estop_latched or (int(hw_err_mask) & int(HwErrMask.HOME_TIMEOUT)):
            parts.append("E-Stop đã khóa (HOME_TIMEOUT) — kiểm tra công tắc/chiều quay và bấm 'Mở khóa E-Stop'")
        detail = "; ".join(parts) if parts else f"cờ lỗi 0x{flags:02X}"
        return f"Lệnh 0x{int(done.cmd_type):02X} thất bại ({detail})."

    def _write_frame_with_seq(
        self,
        msg_type: int,
        payload: bytes,
        track_cfg_seq: bool = False,
    ) -> Optional[int]:
        """Đóng gói và gửi 1 khung nhị phân thread-safe, trả về `seq` nếu ghi thành công."""
        with self._tx_lock:
            with self._lock:
                ser = self._ser
                if ser is None:
                    return None
                seq = self._seq
                self._seq = (self._seq + 1) & 0xFF
                self._ack_results.pop(seq, None)
                self._arm_done_results.pop((seq, int(msg_type)), None)
                if track_cfg_seq:
                    self._pending_cfg_seqs.add(seq)
            frame = pack_frame(seq, msg_type, payload)
            try:
                ser.write(frame)
                with self._lock:
                    self._tx_count += 1
                self._wake_event.set()
                return seq
            except Exception as exc:
                with self._lock:
                    self._last_error = str(exc)
                    self._pending_cfg_seqs.discard(seq)
                self._close_port()
                return None

    def _write_frame(self, msg_type: int, payload: bytes) -> bool:
        return self._write_frame_with_seq(msg_type, payload) is not None

    def send_command(
        self,
        msg_type: int,
        payload: bytes,
        wait_ack: bool = True,
        timeout_s: float = 0.1,
        retries: int = 3,
    ) -> dict[str, Any]:
        """Gửi lệnh điều khiển tới ESP32 qua UART1 với cơ chế chờ ACK & retry."""
        max_attempts = max(1, int(retries))
        last_seq: Optional[int] = None
        last_err: Optional[str] = None
        any_sent = False

        for attempt in range(1, max_attempts + 1):
            seq = self._write_frame_with_seq(
                msg_type,
                payload,
                track_cfg_seq=(int(msg_type) == int(MsgType.CMD_SET_SPEED_CFG)),
            )
            if seq is None:
                return {
                    "ok": False,
                    "sent": any_sent,
                    "ack": False,
                    "seq": last_seq,
                    "attempts": attempt - 1 if any_sent else 0,
                    "error": self._last_error or "Cổng UART1 chưa mở.",
                }
            any_sent = True
            last_seq = seq
            if not wait_ack:
                return {
                    "ok": True,
                    "sent": True,
                    "ack": None,
                    "seq": seq,
                    "attempts": attempt,
                    "error": None,
                }

            deadline = time.monotonic() + max(0.01, float(timeout_s))
            with self._ack_cond:
                while seq not in self._ack_results and not self._stop_event.is_set():
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        break
                    self._ack_cond.wait(timeout=remaining)
                ack_info = self._ack_results.pop(seq, None)

            if ack_info is not None:
                is_ack, code = ack_info
                if is_ack:
                    return {
                        "ok": True,
                        "sent": True,
                        "ack": True,
                        "seq": seq,
                        "ack_msg_type": int(code),
                        "attempts": attempt,
                        "error": None,
                    }
                err_code = int(code)
                estop_now = (
                    self._latest_imu_odom is not None
                    and bool(int(self._latest_imu_odom.flags) & int(ImuOdomFlags.ESTOP_LATCHED))
                )
                last_err = self._describe_nack_error(err_code, estop_latched=estop_now)
                # Không retry lại đối với lỗi NACK vĩnh viễn
                if err_code in (
                    int(NackErrCode.UNSUPPORTED),
                    int(NackErrCode.LOCKED),
                    int(NackErrCode.SOFT_LIMIT),
                ):
                    return {
                        "ok": False,
                        "sent": True,
                        "ack": False,
                        "nack_err_code": err_code,
                        "estop_latched": estop_now,
                        "seq": seq,
                        "attempts": attempt,
                        "error": last_err,
                    }
            else:
                last_err = "Timeout chờ ACK từ ESP32"

        return {
            "ok": False,
            "sent": any_sent,
            "ack": False,
            "seq": last_seq,
            "attempts": max_attempts,
            "error": last_err or "Không nhận được ACK từ ESP32.",
        }

    def get_drive_config(self) -> dict[str, Any]:
        """Trả về bản sao cấu hình vận tốc 2 bánh sau đang lưu trên RPi."""
        with self._lock:
            return dict(self._drive_config)

    def is_match_active(self) -> bool:
        """Kiểm tra trận đấu đang chạy (`match_active == 1`) từ telemetry ESP32."""
        with self._lock:
            return self._esp_telemetry is not None and bool(self._esp_telemetry.match_active)

    def set_drive_config(
        self,
        cruise_speed_mm_s: int,
        max_pwm_pct: int = MAX_SAFE_PWM_PCT,
        diff_ratio_x1000: Optional[int] = None,
        diff_ratio: Optional[float] = None,
    ) -> dict[str, Any]:
        """Lưu cấu hình vận tốc 2 bánh sau & đồng bộ `CMD_SET_SPEED_CFG` xuống ESP32."""
        speed = max(0, min(MAX_CRUISE_SPEED_MM_S, int(round(float(cruise_speed_mm_s)))))
        pwm = max(0, min(MAX_SAFE_PWM_PCT, int(round(float(max_pwm_pct)))))
        with self._lock:
            cur_ratio = int(self._drive_config["diff_ratio_x1000"])
        if diff_ratio_x1000 is not None:
            ratio_x1000 = max(1000, min(3000, int(round(float(diff_ratio_x1000)))))
        elif diff_ratio is not None:
            ratio_x1000 = max(1000, min(3000, int(round(float(diff_ratio) * 1000.0))))
        else:
            ratio_x1000 = cur_ratio

        new_cfg = {
            "cruise_speed_mm_s": speed,
            "max_pwm_pct": pwm,
            "diff_ratio_x1000": ratio_x1000,
            "diff_ratio": round(ratio_x1000 / 1000.0, 3),
        }
        with self._lock:
            self._drive_config = dict(new_cfg)
            self._drive_cfg_dirty = True

        payload = pack_cmd_set_speed_cfg(speed, pwm, ratio_x1000)
        res = self.send_command(
            int(MsgType.CMD_SET_SPEED_CFG),
            payload,
            wait_ack=True,
            timeout_s=0.1,
            retries=3,
        )
        if res.get("sent") and res.get("ack"):
            with self._lock:
                self._drive_cfg_dirty = False
        return {
            "ok": True,
            "drive_config": dict(new_cfg),
            "uart_sent": bool(res.get("sent", False)),
            "ack": bool(res.get("ack", False)),
            "uart_result": res,
        }

    def send_drive_action(
        self,
        action: str,
        speed_mm_s: Optional[int] = None,
        max_dist_mm: int = 0,
        use_imu_diff: bool = True,
    ) -> dict[str, Any]:
        """Gửi lệnh chạy thử tiến/lùi/dừng hoặc E-Stop mềm tới ESP32."""
        act = str(action).strip().lower()
        with self._lock:
            default_speed = int(self._drive_config["cruise_speed_mm_s"])

        if act in ("forward", "reverse"):
            spd = default_speed if speed_mm_s is None else abs(int(round(float(speed_mm_s))))
            spd = max(0, min(MAX_CRUISE_SPEED_MM_S, spd))
            signed_spd = spd if act == "forward" else -spd
            mode = 3 if act == "forward" else 4
            flags = 1 if use_imu_diff else 0
            msg_type = int(MsgType.CMD_DRIVE)
            payload = pack_cmd_drive(signed_spd, max_dist_mm=max_dist_mm, mode=mode, flags=flags)
        elif act == "stop":
            msg_type = int(MsgType.CMD_STOP)
            payload = pack_cmd_stop(reason=0)
        elif act == "soft_estop":
            msg_type = int(MsgType.CMD_STOP)
            payload = pack_cmd_stop(reason=1)
        elif act == "clear_estop":
            msg_type = int(MsgType.CMD_STOP)
            payload = pack_cmd_stop(reason=2)
        else:
            raise ValueError(f"Hành động lái không hợp lệ: '{action}'")

        res = self.send_command(msg_type, payload, wait_ack=True, timeout_s=0.1, retries=3)
        return {
            "ok": True,
            "action": act,
            "uart_sent": bool(res.get("sent", False)),
            "ack": bool(res.get("ack", False)),
            "uart_result": res,
        }

    def execute_motion_stereo_step(
        self,
        dist_mm: int = 150,
        speed_mm_s: int = 100,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        """Gửi lệnh nhích TIẾN (+ΔY) phục vụ Motion-Stereo và chờ gói `0x24 MSG_STEP_DONE`."""
        step_dist = max(20, min(400, int(round(float(dist_mm)))))
        step_speed = max(30, min(200, abs(int(round(float(speed_mm_s))))))
        with self._lock:
            prev_count = self._step_done_counter

        payload = pack_cmd_drive(
            speed_mm_s=step_speed,
            max_dist_mm=step_dist,
            mode=int(DriveMode.DRIVE_STEP_DIST),
            flags=int(DriveFlags.HEADING_HOLD),
        )
        cmd_res = self.send_command(
            int(MsgType.CMD_DRIVE),
            payload,
            wait_ack=True,
            timeout_s=0.15,
            retries=3,
        )
        if not cmd_res.get("ok"):
            return {
                "ok": False,
                "step_done": None,
                "cmd_result": cmd_res,
                "error": cmd_res.get("error") or "Gửi lệnh DRIVE_STEP_DIST thất bại.",
            }

        expected_seq = int(cmd_res["seq"]) & 0xFF
        deadline = time.monotonic() + max(0.5, float(timeout_s))
        matched: Optional[StepDonePayload] = None
        with self._step_cond:
            while not self._stop_event.is_set():
                if (
                    self._step_done_counter != prev_count
                    and self._latest_step_done is not None
                    and int(self._latest_step_done.cmd_seq) == expected_seq
                ):
                    matched = self._latest_step_done
                    break
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    break
                self._step_cond.wait(timeout=remaining)

        if matched is None:
            return {
                "ok": False,
                "step_done": None,
                "cmd_result": cmd_res,
                "error": f"Timeout ({timeout_s:.1f}s) chờ MSG_STEP_DONE cho seq={expected_seq}.",
            }
        return {
            "ok": True,
            "step_done": matched,
            "step_done_dict": step_done_to_dict(matched),
            "cmd_result": cmd_res,
            "error": None,
        }

    def execute_arm_command_and_wait(
        self,
        msg_type: int,
        payload: bytes,
        timeout_s: Optional[float] = None,
        retries: int = 3,
    ) -> dict[str, Any]:
        """Gửi lệnh cánh tay/kẹp (`0x40/0x41/0x43/0x44`) và chờ `0x25 MSG_ARM_DONE`.

        - Dùng `_arm_cmd_lock` non-blocking để chống chồng lệnh từ nhiều request web.
        - Lưu map `_arm_done_results[(seq, msg_type)]` chống ghi đè mất sự kiện.
        - Fallback `0x22 MSG_IMU_ODOM.flags` (`ARM_BUSY`) có grace window `0.5s` tự thức dậy
          để không nuốt gói `0x25` lỗi đến trễ và không báo `ok: True` giả khi E-Stop khóa.
        """
        mt = int(msg_type)
        home_action: Optional[int] = None
        if mt == int(MsgType.CMD_ARM_HOME) and payload:
            home_action = int(payload[0])
        if timeout_s is None:
            if mt == int(MsgType.CMD_ARM_HOME):
                if home_action == int(ArmHomeAction.HOME_ALL_AND_FOLD):
                    timeout_s = 55.0
                elif home_action == int(ArmHomeAction.FOLD_ONLY):
                    timeout_s = 12.0
                else:
                    timeout_s = 22.0
            elif mt == int(MsgType.CMD_ARM_LINEAR):
                timeout_s = 5.0
            elif mt == int(MsgType.CMD_GRIPPER):
                act = payload[0] if payload else 0
                timeout_s = 4.0 if act == int(GripperAction.CLOSE_AND_LIFT_25MM) else 2.5
            else:
                timeout_s = 10.0

        if not self._arm_cmd_lock.acquire(blocking=False):
            return {
                "ok": False,
                "busy": True,
                "error_code": "ARM_CMD_IN_FLIGHT",
                "arm_done": None,
                "arm_done_dict": None,
                "via_fallback": False,
                "cmd_result": None,
                "error": "Cánh tay đang thực thi lệnh khác, vui lòng đợi xong hoặc bấm DỪNG PHANH TAY.",
            }

        try:
            with self._lock:
                self._arm_busy_seen_true_since_cmd = False
                self._arm_idle_consec_count = 0
                stop_epoch_start = self._arm_stop_epoch
                hw_before = int(self._esp_telemetry.hw_err_mask) if self._esp_telemetry is not None else 0
                had_home_tmo_before = bool(hw_before & int(HwErrMask.HOME_TIMEOUT))

            cmd_res = self.send_command(mt, payload, wait_ack=True, timeout_s=0.15, retries=retries)
            if not cmd_res.get("ok"):
                return {
                    "ok": False,
                    "arm_done": None,
                    "arm_done_dict": None,
                    "via_fallback": False,
                    "cmd_result": cmd_res,
                    "error": cmd_res.get("error") or f"Gửi lệnh tay 0x{mt:02X} thất bại.",
                }

            expected_seq = int(cmd_res["seq"]) & 0xFF
            key = (expected_seq, mt)
            sent_at = time.monotonic()
            deadline = sent_at + max(0.3, float(timeout_s))
            fallback_grace_s = 0.5
            fallback_idle_since: Optional[float] = None
            stop_seen_at: Optional[float] = None
            matched: Optional[ArmDonePayload] = None
            via_fallback = False
            stopped_externally = False

            with self._arm_done_cond:
                while not self._stop_event.is_set():
                    if key in self._arm_done_results:
                        matched = self._arm_done_results.pop(key)
                        break

                    now = time.monotonic()
                    if self._arm_stop_epoch != stop_epoch_start:
                        if stop_seen_at is None:
                            stop_seen_at = now
                        stop_rem = (stop_seen_at + 0.25) - now
                        if stop_rem <= 0.0:
                            stopped_externally = True
                            break
                        self._arm_done_cond.wait(timeout=max(0.01, min(deadline - now, stop_rem)))
                        continue

                    idle_ready = (now - sent_at) >= 0.25 and (
                        (
                            self._arm_busy_seen_true_since_cmd
                            and self._latest_imu_odom is not None
                            and not (int(self._latest_imu_odom.flags) & int(ImuOdomFlags.ARM_BUSY))
                        )
                        or self._arm_idle_consec_count >= 2
                    )
                    if idle_ready:
                        if fallback_idle_since is None:
                            fallback_idle_since = now
                        grace_rem = (fallback_idle_since + fallback_grace_s) - now
                        if grace_rem <= 0.0:
                            via_fallback = True
                            break
                        wait_t = min(deadline - now, grace_rem)
                    else:
                        fallback_idle_since = None
                        wait_t = deadline - now

                    if wait_t <= 0.0:
                        break
                    self._arm_done_cond.wait(timeout=wait_t)

            with self._lock:
                odom_now = self._latest_imu_odom
                telem_now = self._esp_telemetry
            estop_now = odom_now is not None and bool(int(odom_now.flags) & int(ImuOdomFlags.ESTOP_LATCHED))
            homed_now = odom_now is not None and bool(int(odom_now.flags) & int(ImuOdomFlags.ARM_HOMED))
            hw_now = int(telem_now.hw_err_mask) if telem_now is not None else 0

            if matched is not None:
                flags = int(matched.status_flags)
                err_bits = int(ArmDoneFlags.ABORTED | ArmDoneFlags.TIMEOUT | ArmDoneFlags.LIMIT_HIT)
                ok = bool(flags & int(ArmDoneFlags.OK)) and not bool(flags & err_bits)
                return {
                    "ok": ok,
                    "arm_done": matched,
                    "arm_done_dict": arm_done_to_dict(matched),
                    "via_fallback": False,
                    "estop_latched": estop_now,
                    "cmd_result": cmd_res,
                    "error": None if ok else self._describe_arm_done_error(matched, estop_latched=estop_now, hw_err_mask=hw_now),
                }
            if stopped_externally:
                return {
                    "ok": False,
                    "aborted": True,
                    "arm_done": None,
                    "arm_done_dict": None,
                    "via_fallback": False,
                    "estop_latched": estop_now,
                    "cmd_result": cmd_res,
                    "error": "Đã dừng phanh tay (STOP_ARM_ONLY).",
                }
            if via_fallback:
                new_home_tmo = (not had_home_tmo_before) and bool(hw_now & int(HwErrMask.HOME_TIMEOUT))
                if estop_now:
                    return {
                        "ok": False,
                        "arm_done": None,
                        "arm_done_dict": None,
                        "via_fallback": True,
                        "estop_latched": True,
                        "cmd_result": cmd_res,
                        "error": "E-Stop đang khóa (LATCHED) — lệnh cánh tay không hoàn tất.",
                    }
                if mt == int(MsgType.CMD_ARM_HOME) and (
                    new_home_tmo or (home_action == int(ArmHomeAction.HOME_ALL_AND_FOLD) and not homed_now)
                ):
                    return {
                        "ok": False,
                        "arm_done": None,
                        "arm_done_dict": None,
                        "via_fallback": True,
                        "estop_latched": estop_now,
                        "cmd_result": cmd_res,
                        "error": "Homing không hoàn tất (ARM_HOMED vẫn = 0 hoặc HOME_TIMEOUT). Kiểm tra công tắc KW12-3 và chiều quay.",
                    }
                return {
                    "ok": True,
                    "arm_done": None,
                    "arm_done_dict": None,
                    "via_fallback": True,
                    "cmd_result": cmd_res,
                    "error": None,
                }
            return {
                "ok": False,
                "timeout": True,
                "arm_done": None,
                "arm_done_dict": None,
                "via_fallback": False,
                "cmd_result": cmd_res,
                "error": f"Timeout ({timeout_s:.1f}s) chờ MSG_ARM_DONE cho cmd=0x{mt:02X}, seq={expected_seq}.",
            }
        finally:
            self._arm_cmd_lock.release()

    def send_cmd_arm_linear(
        self,
        delta_r_mm: float,
        delta_z_mm: float,
        speed_mm_s: int = 80,
        step_mm: int = 4,
        flags: int = 0,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        """Gửi `0x44 CMD_ARM_LINEAR` (khóa cứng Base) và chờ hoàn tất."""
        payload = pack_cmd_arm_linear(delta_r_mm, delta_z_mm, speed_mm_s, step_mm, flags)
        return self.execute_arm_command_and_wait(
            int(MsgType.CMD_ARM_LINEAR), payload, timeout_s=timeout_s
        )

    def send_cmd_arm_move(
        self,
        base_deg: float,
        sh_deg: float,
        el_deg: float,
        speed_pct: int = 60,
        timeout_s: Optional[float] = None,
    ) -> dict[str, Any]:
        """Gửi `0x40 CMD_ARM_MOVE` và chờ hoàn tất."""
        eff_timeout = (
            max(10.0, 10.0 * 50.0 / max(10, int(speed_pct)))
            if timeout_s is None
            else float(timeout_s)
        )
        payload = pack_cmd_arm_move(
            int(round(base_deg * 10.0)),
            int(round(sh_deg * 10.0)),
            int(round(el_deg * 10.0)),
            speed_pct=speed_pct,
        )
        return self.execute_arm_command_and_wait(
            int(MsgType.CMD_ARM_MOVE), payload, timeout_s=eff_timeout
        )

    def send_cmd_gripper(
        self,
        action: int,
        angle_deg: int = 0,
        timeout_s: Optional[float] = None,
    ) -> dict[str, Any]:
        """Gửi `0x41 CMD_GRIPPER` và chờ hoàn tất."""
        payload = pack_cmd_gripper(action, angle_deg)
        return self.execute_arm_command_and_wait(
            int(MsgType.CMD_GRIPPER), payload, timeout_s=timeout_s
        )

    def send_cmd_arm_home(
        self,
        action: int = int(ArmHomeAction.HOME_ALL_AND_FOLD),
        timeout_s: Optional[float] = None,
    ) -> dict[str, Any]:
        """Gửi `0x43 CMD_ARM_HOME` và chờ hoàn tất (gồm cả pha `FOLDING`)."""
        payload = pack_cmd_arm_home(action)
        return self.execute_arm_command_and_wait(
            int(MsgType.CMD_ARM_HOME), payload, timeout_s=timeout_s
        )

    def send_stop_arm_only(self) -> dict[str, Any]:
        """Gửi `0x31 CMD_STOP(STOP_ARM_ONLY=3)` — giữ phanh tĩnh stepper, không dừng xe."""
        payload = pack_cmd_stop(reason=int(StopReason.STOP_ARM_ONLY))
        res = self.send_command(int(MsgType.CMD_STOP), payload, wait_ack=True, timeout_s=0.15, retries=2)
        with self._lock:
            self._arm_stop_epoch += 1
        with self._arm_done_cond:
            self._arm_done_cond.notify_all()
        return res

    def process_rx_bytes(self, data: bytes, now: Optional[float] = None) -> int:
        """Giải mã dữ liệu nhận từ ESP32-S3, cập nhật telemetry/IMU/ACK và trả về số gói hợp lệ."""
        ts = time.monotonic() if now is None else now
        frames = self._parser.feed(data)
        for rx_seq, msg_type, payload in frames:
            with self._lock:
                was_connected = (
                    self._last_rx_monotonic is not None
                    and (ts - self._last_rx_monotonic) <= self.timeout_s
                )
                self._rx_count += 1
                self._last_rx_monotonic = ts
                self._uart_ever_connected = True
                if not was_connected:
                    self._drive_cfg_dirty = True
                if msg_type == int(MsgType.MSG_ESP_TELEMETRY) and len(payload) == _ESP_TELEMETRY_STRUCT.size:
                    self._esp_telemetry = unpack_esp_telemetry(payload)
                elif msg_type == int(MsgType.MSG_IMU_ODOM) and len(payload) == _IMU_ODOM_STRUCT.size:
                    odom = unpack_imu_odom(payload)
                    self._latest_imu_odom = odom
                    if int(odom.flags) & int(ImuOdomFlags.ARM_BUSY):
                        self._arm_busy_seen_true_since_cmd = True
                        self._arm_idle_consec_count = 0
                    else:
                        self._arm_idle_consec_count += 1
                    self._arm_done_cond.notify_all()
                elif msg_type == int(MsgType.MSG_NET_STATUS) and len(payload) == _NET_STATUS_STRUCT.size:
                    self._latest_net_status = unpack_esp_net_status(payload)
                elif msg_type == int(MsgType.MSG_STEP_DONE) and len(payload) == _STEP_DONE_STRUCT.size:
                    self._latest_step_done = unpack_step_done(payload)
                    self._step_done_counter += 1
                    self._step_cond.notify_all()
                elif msg_type == int(MsgType.MSG_ARM_DONE) and len(payload) == _ARM_DONE_STRUCT.size:
                    ev = unpack_arm_done(payload)
                    self._latest_arm_done = ev
                    self._arm_done_results[(int(ev.cmd_seq), int(ev.cmd_type))] = ev
                    while len(self._arm_done_results) > 64:
                        oldest_key = next(iter(self._arm_done_results))
                        self._arm_done_results.pop(oldest_key, None)
                    self._arm_done_counter += 1
                    self._arm_done_cond.notify_all()
                elif msg_type == int(MsgType.MSG_ACK) and len(payload) == _ACK_STRUCT.size:
                    ack_seq, ack_msg_type = _ACK_STRUCT.unpack(payload)
                    self._ack_results[ack_seq] = (True, ack_msg_type)
                    if ack_seq in self._pending_cfg_seqs:
                        self._drive_cfg_dirty = False
                        self._pending_cfg_seqs.discard(ack_seq)
                    self._ack_cond.notify_all()
                elif msg_type == int(MsgType.MSG_NACK) and len(payload) == _ACK_STRUCT.size:
                    nack_seq, err_code = _ACK_STRUCT.unpack(payload)
                    self._ack_results[nack_seq] = (False, err_code)
                    self._ack_cond.notify_all()

            if msg_type in (int(MsgType.MSG_ESP_TELEMETRY), int(MsgType.MSG_HEARTBEAT)):
                self._write_frame(
                    int(MsgType.MSG_ACK),
                    _ACK_STRUCT.pack(rx_seq & 0xFF, msg_type & 0xFF),
                )
        return len(frames)

    def _read_available(self, now: float) -> None:
        with self._lock:
            ser = self._ser
        if ser is None:
            return
        try:
            waiting = getattr(ser, "in_waiting", 0)
            chunk = ser.read(max(1, int(waiting)))
            if chunk:
                self.process_rx_bytes(chunk, now=now)
        except Exception as exc:
            with self._lock:
                self._last_error = str(exc)
            self._close_port()

    def _send_health_if_due(self, now: float) -> None:
        if self.health_provider is None:
            return
        health = self.health_provider()
        sig = (
            int(health.cam_main_status),
            int(health.cam_tree_status),
            int(health.vision_flags),
        )
        state_changed = self._last_sent_sig is not None and sig != self._last_sent_sig
        interval_due = (now - self._last_tx_time) >= self.health_interval_s
        if not (state_changed or interval_due or self._last_sent_sig is None):
            return

        payload = pack_vision_health(health)
        if self._write_frame(int(MsgType.MSG_VISION_HEALTH), payload):
            self._last_tx_time = now
            self._last_sent_sig = sig

    def _sync_drive_config_if_dirty(self, now: float) -> None:
        with self._lock:
            dirty = self._drive_cfg_dirty
            ser_open = self._ser is not None
            cfg = dict(self._drive_config)
            due = (now - self._last_cfg_sync_attempt) >= self.health_interval_s
        if not (dirty and ser_open and due):
            return
        with self._lock:
            self._last_cfg_sync_attempt = now
        payload = pack_cmd_set_speed_cfg(
            cfg["cruise_speed_mm_s"],
            cfg["max_pwm_pct"],
            cfg["diff_ratio_x1000"],
        )
        self._write_frame_with_seq(
            int(MsgType.CMD_SET_SPEED_CFG),
            payload,
            track_cfg_seq=True,
        )

    def _run_loop(self) -> None:
        while not self._stop_event.is_set():
            now = time.monotonic()
            self._try_open_port(now)
            self._read_available(now)
            self._send_health_if_due(now)
            self._sync_drive_config_if_dirty(now)
            if self._wake_event.wait(timeout=0.05):
                self._wake_event.clear()

    def get_status(self) -> dict[str, Any]:
        """Trả về trạng thái kết nối UART1, telemetry ESP32-S3, IMU/Odom & cấu hình bánh sau."""
        now = time.monotonic()
        with self._lock:
            last_rx_age = (
                round(now - self._last_rx_monotonic, 3)
                if self._last_rx_monotonic is not None
                else None
            )
            esp32_connected = (
                self._last_rx_monotonic is not None
                and (now - self._last_rx_monotonic) <= self.timeout_s
            )
            has_cached_telem = (
                self._esp_telemetry is not None
                or self._latest_imu_odom is not None
                or self._latest_net_status is not None
            )
            telemetry_stale = (not esp32_connected) and has_cached_telem
            if esp32_connected:
                telem_dict = asdict(self._esp_telemetry) if self._esp_telemetry is not None else None
                imu_dict = imu_odom_to_dict(self._latest_imu_odom)
                net_dict = esp_net_status_to_dict(self._latest_net_status)
                step_dict = step_done_to_dict(self._latest_step_done)
                arm_done_dict = arm_done_to_dict(self._latest_arm_done)
            else:
                telem_dict = None
                imu_dict = None
                net_dict = None
                step_dict = None
                arm_done_dict = None
            return {
                "pyserial_available": serial is not None,
                "port": self.port,
                "baudrate": self.baudrate,
                "port_open": self._ser is not None,
                "esp32_connected": esp32_connected,
                "telemetry_stale": telemetry_stale,
                "uart_ever_connected": self._uart_ever_connected,
                "tx_count": self._tx_count,
                "rx_count": self._rx_count,
                "crc_err_count": self._parser.crc_err_count,
                "len_err_count": self._parser.len_err_count,
                "last_rx_age_s": last_rx_age,
                "last_error": self._last_error,
                "esp_telemetry": telem_dict,
                "imu_odom": imu_dict,
                "esp_net": net_dict,
                "latest_step_done": step_dict,
                "latest_arm_done": arm_done_dict,
                "drive_config": dict(self._drive_config),
                "drive_config_synced": not self._drive_cfg_dirty,
            }
