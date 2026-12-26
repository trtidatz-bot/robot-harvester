#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// ============================================================================
// Robot Harvester — UART1 Binary Protocol (RPi 4B <-> ESP32-S3)
// SSOT: docs/uart_protocol.md (Gate 1 Locked)
// Frame: [SOF0=0xAA][SOF1=0x55][SEQ][MSG_TYPE][LEN][PAYLOAD...][CRC_L][CRC_H]
// CRC-16/CCITT-FALSE: poly=0x1021, init=0xFFFF, over [SEQ, MSG_TYPE, LEN, PAYLOAD]
// ============================================================================

constexpr uint8_t UART_SOF0        = 0xAA;
constexpr uint8_t UART_SOF1        = 0x55;
constexpr uint8_t UART_MAX_PAYLOAD = 64;
constexpr size_t  UART_MAX_FRAME   = 7 + UART_MAX_PAYLOAD;  // 71 bytes

enum MsgType : uint8_t {
  MSG_ACK           = 0x01,
  MSG_NACK          = 0x02,
  MSG_HEARTBEAT     = 0x10,
  MSG_VISION_HEALTH = 0x11,
  MSG_ESP_TELEMETRY = 0x21,
  MSG_IMU_ODOM      = 0x22,
  MSG_NET_STATUS    = 0x23,
  MSG_STEP_DONE     = 0x24,
  MSG_ARM_DONE      = 0x25,
  CMD_DRIVE         = 0x30,
  CMD_STOP          = 0x31,
  CMD_SET_SPEED_CFG = 0x32,
  CMD_ARM_MOVE      = 0x40,
  CMD_GRIPPER       = 0x41,
  CMD_ARM_HOME      = 0x43,
  CMD_ARM_LINEAR    = 0x44
};

enum NackErrCode : uint8_t {
  NACK_ERR_CRC         = 0x01,
  NACK_ERR_LEN         = 0x02,
  NACK_ERR_UNSUPPORTED = 0x03,
  NACK_ERR_LOCKED      = 0x04,
  NACK_ERR_SOFT_LIMIT  = 0x05
};

enum ImuOdomFlags : uint8_t {
  IMU_OK         = 0x01,
  IN_CURVE_180   = 0x02,
  ESTOP_LATCHED  = 0x04,
  DRIVE_ACTIVE   = 0x08,
  DRIVE_SETTLED  = 0x10,
  SLIP_SKEW_WARN = 0x20,
  ARM_BUSY       = 0x40,
  ARM_HOMED      = 0x80
};

enum ArmDoneFlags : uint8_t {
  ARM_DONE_NONE         = 0x00,
  ARM_DONE_OK           = 0x01,
  ARM_DONE_HOMED        = 0x02,
  ARM_DONE_LIMIT_HIT    = 0x04,
  ARM_DONE_TIMEOUT      = 0x08,
  ARM_DONE_ABORTED      = 0x10,
  ARM_DONE_GRIP_RELAXED = 0x20
};

enum StepDoneFlags : uint8_t {
  STEP_FLAG_NONE           = 0x00,
  STEP_FLAG_SETTLED        = 0x01,
  STEP_FLAG_SLIP_SKEW_WARN = 0x02,
  STEP_FLAG_GYRO_BIAS_OK   = 0x04,
  STEP_FLAG_TIMEOUT_STOP   = 0x08
};

enum DriveMode : uint8_t {
  DRIVE_STOP       = 0,
  DRIVE_CRUISE_PID = 1,
  DRIVE_SLOW_TREE  = 2,
  DRIVE_TEST_FWD   = 3,
  DRIVE_TEST_REV   = 4,
  DRIVE_STEP_DIST  = 5
};

enum DriveFlags : uint8_t {
  DRIVE_FLAG_USE_IMU_CURVE_DIFF = 0x01,
  DRIVE_FLAG_HEADING_HOLD       = 0x02
};

enum StopReason : uint8_t {
  STOP_NORMAL      = 0,
  STOP_SOFT_ESTOP  = 1,
  STOP_CLEAR_ESTOP = 2,
  STOP_ARM_ONLY    = 3
};

enum GripperAction : uint8_t {
  GRIP_OPEN               = 0,
  GRIP_CLOSE              = 1,
  GRIP_CLOSE_AND_LIFT_25MM = 2,
  GRIP_CLOSE_SOFT_RELAX   = 3
};

enum ArmHomeAction : uint8_t {
  HOME_ALL_AND_FOLD = 0,
  HOME_BASE_ONLY    = 1,
  HOME_SHLD_ONLY    = 2,
  HOME_ELBW_ONLY    = 3,
  FOLD_ONLY         = 4
};

enum CamStatus : uint8_t {
  CAM_INIT     = 0,
  CAM_OK       = 1,
  CAM_UNSTABLE = 2,
  CAM_FAIL     = 3
};

enum VisionFsmState : uint8_t {
  FSM_BOOT          = 0,
  FSM_READY         = 1,
  FSM_CRUISE        = 2,
  FSM_STOP_AT_TREE  = 3,
  FSM_VISION_IK     = 4,
  FSM_PICK_DEPOSIT  = 5,
  FSM_CUTOFF_RETURN = 6,
  FSM_DONE          = 7,
  FSM_FAULT         = 255
};

enum VisionFlags : uint8_t {
  VF_CAM_MAIN_ERR      = 0x01,
  VF_CAM_TREE_ERR      = 0x02,
  VF_CAM_MAIN_UNSTABLE = 0x04,
  VF_CAM_TREE_UNSTABLE = 0x08,
  VF_STREAM_ACTIVE     = 0x10
};

enum HwErrMask : uint8_t {
  HW_ERR_NONE         = 0x00,
  HW_ERR_LIMIT_BASE   = 0x01,
  HW_ERR_LIMIT_SHLD   = 0x02,
  HW_ERR_LIMIT_ELBW   = 0x04,
  HW_ERR_HOME_TIMEOUT = 0x08,
  HW_ERR_I2C_BUS      = 0x10
};

enum EspWifiState : uint8_t {
  NET_WIFI_OFF           = 0,
  NET_WIFI_CONNECTING    = 1,
  NET_WIFI_STA_CONNECTED = 2,
  NET_WIFI_AP_FALLBACK   = 3,
  NET_OTA_IN_PROGRESS    = 4
};

enum EspOtaFlags : uint8_t {
  OTA_FLAG_NONE         = 0x00,
  OTA_FLAG_READY        = 0x01,
  OTA_FLAG_LOCKED_MATCH = 0x02,
  OTA_FLAG_AUTH_ENABLED = 0x04,
  OTA_FLAG_AP_RESCUE    = 0x08
};

#pragma pack(push, 1)

struct AckPayload {
  uint8_t ack_seq;
  uint8_t ack_msg_type;
};
static_assert(sizeof(AckPayload) == 2, "AckPayload must be 2 bytes");

struct NackPayload {
  uint8_t nack_seq;
  uint8_t err_code;
};
static_assert(sizeof(NackPayload) == 2, "NackPayload must be 2 bytes");

// 0x11 MSG_VISION_HEALTH (<BBHHBBBBH -> 12 bytes)
struct VisionHealthPayload {
  uint8_t  cam_main_status;   // 0=INIT, 1=OK, 2=UNSTABLE, 3=FAIL
  uint8_t  cam_tree_status;   // 0=INIT, 1=OK, 2=UNSTABLE, 3=FAIL
  uint16_t cam_main_fps_x10;  // FPS * 10
  uint16_t cam_tree_fps_x10;  // FPS * 10
  uint8_t  fruit_aruco_count; // Detected fruit ArUco 15x15mm count (ID 10-99)
  uint8_t  tree_aruco_id;     // Nearest tree ArUco 75x75mm ID (1-6, 0 if none)
  uint8_t  fsm_state;         // VisionFsmState
  uint8_t  vision_flags;      // VisionFlags bitmask
  uint16_t uptime_s;          // Vision service uptime (s, saturates at 65535)
};
static_assert(sizeof(VisionHealthPayload) == 12, "VisionHealthPayload must be 12 bytes");

// 0x21 MSG_ESP_TELEMETRY (<BHBhhh -> 10 bytes)
struct EspTelemetryPayload {
  uint8_t  match_active;     // 0=STANDBY (OTA allowed), 1=RUNNING (230s timer active)
  uint16_t match_elapsed_s;  // Elapsed seconds since LA16-11 Start
  uint8_t  hw_err_mask;      // HwErrMask bitmask
  int16_t  arm_base_deg_x10; // Base Yaw estimated angle (deg * 10)
  int16_t  arm_sh_deg_x10;   // Shoulder estimated angle (deg * 10)
  int16_t  arm_el_deg_x10;   // Elbow estimated angle (deg * 10)
};
static_assert(sizeof(EspTelemetryPayload) == 10, "EspTelemetryPayload must be 10 bytes");

// 0x22 MSG_IMU_ODOM (<hhhhhhhhhhhiiHBB -> 34 bytes)
struct ImuOdomPayload {
  int16_t  roll_deg_x10;
  int16_t  pitch_deg_x10;
  int16_t  yaw_deg_x10;
  int16_t  ax_mg;
  int16_t  ay_mg;
  int16_t  az_mg;
  int16_t  gx_dps_x10;
  int16_t  gy_dps_x10;
  int16_t  gz_dps_x10;
  int16_t  left_vel_mm_s;
  int16_t  right_vel_mm_s;
  int32_t  left_dist_mm;
  int32_t  right_dist_mm;
  uint16_t target_speed_mm_s;
  uint8_t  flags;
  uint8_t  pwm_pct;
};
static_assert(sizeof(ImuOdomPayload) == 34, "ImuOdomPayload must be 34 bytes");

// 0x23 MSG_NET_STATUS (<BB4sbbH -> 10 bytes)
struct EspNetStatusPayload {
  uint8_t  wifi_state;       // EspWifiState
  uint8_t  ota_flags;        // EspOtaFlags bitmask
  uint8_t  ip_v4[4];         // Raw IPv4 octets (0.0.0.0 if none)
  int8_t   rssi_dbm;         // Wi-Fi RSSI in dBm (0 if disconnected/AP)
  int8_t   wifi_profile_idx; // Active profile index (0..N, -1 if none/AP)
  uint16_t ota_port;         // TCP port for ArduinoOTA (default 3232)
};
static_assert(sizeof(EspNetStatusPayload) == 10, "EspNetStatusPayload must be 10 bytes");

// 0x24 MSG_STEP_DONE (<ihhhhHBB -> 16 bytes)
struct StepDonePayload {
  int32_t  delta_y_mm_x10;        // Average forward distance (0.1 mm)
  int16_t  delta_lr_diff_mm_x10;  // (delta_L - delta_R) (0.1 mm)
  int16_t  delta_yaw_deg_x100;    // Integrated zero-bias yaw (0.01 deg)
  int16_t  delta_pitch_deg_x10;   // Pitch change (0.1 deg)
  int16_t  delta_roll_deg_x10;    // Roll change (0.1 deg)
  uint16_t settle_ms;             // Settling time after stopping (ms)
  uint8_t  cmd_seq;               // Sequence ID of matching CMD_DRIVE(DRIVE_STEP_DIST)
  uint8_t  status_flags;          // StepDoneFlags bitmask
};
static_assert(sizeof(StepDonePayload) == 16, "StepDonePayload must be 16 bytes");

// 0x25 MSG_ARM_DONE (<BBhhhHBB -> 12 bytes)
struct ArmDonePayload {
  uint8_t  cmd_seq;          // Sequence ID of matching arm/gripper command
  uint8_t  cmd_type;         // MsgType (0x40/0x41/0x43/0x44)
  int16_t  arm_base_deg_x10; // Final base angle (deg * 10)
  int16_t  arm_sh_deg_x10;   // Final shoulder angle (deg * 10)
  int16_t  arm_el_deg_x10;   // Final elbow angle (deg * 10)
  uint16_t duration_ms;      // Command execution duration (ms, saturates at 65535)
  uint8_t  status_flags;     // ArmDoneFlags bitmask
  uint8_t  grip_angle_deg;   // Current MG996R angle (0..180 deg)
};
static_assert(sizeof(ArmDonePayload) == 12, "ArmDonePayload must be 12 bytes");

// 0x30 CMD_DRIVE (<hHBB -> 6 bytes)
struct CmdDrivePayload {
  int16_t  speed_mm_s;
  uint16_t max_dist_mm;
  uint8_t  mode;
  uint8_t  flags;
};
static_assert(sizeof(CmdDrivePayload) == 6, "CmdDrivePayload must be 6 bytes");

// 0x31 CMD_STOP (<BB -> 2 bytes)
struct CmdStopPayload {
  uint8_t reason;
  uint8_t reserved;
};
static_assert(sizeof(CmdStopPayload) == 2, "CmdStopPayload must be 2 bytes");

// 0x32 CMD_SET_SPEED_CFG (<HBBH -> 6 bytes)
struct CmdSetSpeedCfgPayload {
  uint16_t cruise_speed_mm_s;
  uint8_t  max_pwm_pct;
  uint8_t  reserved;
  uint16_t diff_ratio_x1000;
};
static_assert(sizeof(CmdSetSpeedCfgPayload) == 6, "CmdSetSpeedCfgPayload must be 6 bytes");

// 0x40 CMD_ARM_MOVE (<hhhH -> 8 bytes)
struct CmdArmMovePayload {
  int16_t  base_deg_x10;
  int16_t  sh_deg_x10;
  int16_t  el_deg_x10;
  uint16_t speed_pct;
};
static_assert(sizeof(CmdArmMovePayload) == 8, "CmdArmMovePayload must be 8 bytes");

// 0x41 CMD_GRIPPER (<BB -> 2 bytes)
struct CmdGripperPayload {
  uint8_t action;
  uint8_t angle_deg;
};
static_assert(sizeof(CmdGripperPayload) == 2, "CmdGripperPayload must be 2 bytes");

// 0x43 CMD_ARM_HOME (<B -> 1 byte)
struct CmdArmHomePayload {
  uint8_t action;
};
static_assert(sizeof(CmdArmHomePayload) == 1, "CmdArmHomePayload must be 1 byte");

// 0x44 CMD_ARM_LINEAR (<hhHBB -> 8 bytes)
struct CmdArmLinearPayload {
  int16_t  delta_r_mm_x10; // Radial tip delta (0.1 mm, Base locked)
  int16_t  delta_z_mm_x10; // Vertical tip delta (0.1 mm)
  uint16_t speed_mm_s;     // Linear tip speed (20..250 mm/s, 0 -> 80)
  uint8_t  step_mm;        // Interpolation step (2..20 mm, 0 -> 4)
  uint8_t  flags;          // 0x00 = STRICT_PRECHECK
};
static_assert(sizeof(CmdArmLinearPayload) == 8, "CmdArmLinearPayload must be 8 bytes");

#pragma pack(pop)

struct UartParsedFrame {
  uint8_t seq;
  uint8_t msg_type;
  uint8_t len;
  uint8_t payload[UART_MAX_PAYLOAD];
};

// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, xorout 0x0000, no reflection.
// Test vector: crc16_ccitt("123456789", 9) == 0x29B1.
inline uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFFU;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      if ((crc & 0x8000U) != 0U) {
        crc = static_cast<uint16_t>((crc << 1) ^ 0x1021U);
      } else {
        crc = static_cast<uint16_t>(crc << 1);
      }
    }
  }
  return crc;
}

// Build complete UART binary frame into out_buf. Returns total bytes written, or 0 on error.
inline size_t build_uart_frame(
    uint8_t seq,
    uint8_t msg_type,
    const uint8_t* payload,
    uint8_t len,
    uint8_t* out_buf,
    size_t out_cap) {
  if (out_buf == nullptr || len > UART_MAX_PAYLOAD) {
    return 0;
  }
  if (len > 0 && payload == nullptr) {
    return 0;
  }
  const size_t total_len = static_cast<size_t>(7U + len);
  if (out_cap < total_len) {
    return 0;
  }

  out_buf[0] = UART_SOF0;
  out_buf[1] = UART_SOF1;
  out_buf[2] = seq;
  out_buf[3] = msg_type;
  out_buf[4] = len;
  if (len > 0) {
    memcpy(&out_buf[5], payload, len);
  }

  const uint16_t crc = crc16_ccitt(&out_buf[2], static_cast<size_t>(3U + len));
  out_buf[5 + len] = static_cast<uint8_t>(crc & 0xFFU);
  out_buf[6 + len] = static_cast<uint8_t>((crc >> 8) & 0xFFU);
  return total_len;
}

// Non-blocking byte-by-byte UART frame parser.
class UartFrameParser {
 public:
  enum ParseStatus : uint8_t {
    PARSE_INCOMPLETE = 0,
    PARSE_OK         = 1,
    PARSE_ERR_CRC    = 2,
    PARSE_ERR_LEN    = 3
  };

  UartFrameParser() { reset(); }

  void reset() {
    state_ = State::WAIT_SOF0;
    payload_idx_ = 0;
    crc_low_ = 0;
    last_seq_ = 0;
  }

  ParseStatus feed(uint8_t byte, UartParsedFrame& out_frame, uint8_t* err_seq = nullptr) {
    switch (state_) {
      case State::WAIT_SOF0:
        if (byte == UART_SOF0) {
          state_ = State::WAIT_SOF1;
        }
        return PARSE_INCOMPLETE;

      case State::WAIT_SOF1:
        if (byte == UART_SOF1) {
          state_ = State::READ_SEQ;
        } else if (byte != UART_SOF0) {
          state_ = State::WAIT_SOF0;
        }
        return PARSE_INCOMPLETE;

      case State::READ_SEQ:
        crc_buf_[0] = byte;
        last_seq_ = byte;
        state_ = State::READ_TYPE;
        return PARSE_INCOMPLETE;

      case State::READ_TYPE:
        crc_buf_[1] = byte;
        state_ = State::READ_LEN;
        return PARSE_INCOMPLETE;

      case State::READ_LEN:
        if (byte > UART_MAX_PAYLOAD) {
          if (err_seq != nullptr) {
            *err_seq = last_seq_;
          }
          reset();
          return PARSE_ERR_LEN;
        }
        crc_buf_[2] = byte;
        payload_idx_ = 0;
        state_ = (byte == 0) ? State::READ_CRC_L : State::READ_PAYLOAD;
        return PARSE_INCOMPLETE;

      case State::READ_PAYLOAD:
        crc_buf_[3 + payload_idx_] = byte;
        ++payload_idx_;
        if (payload_idx_ >= crc_buf_[2]) {
          state_ = State::READ_CRC_L;
        }
        return PARSE_INCOMPLETE;

      case State::READ_CRC_L:
        crc_low_ = byte;
        state_ = State::READ_CRC_H;
        return PARSE_INCOMPLETE;

      case State::READ_CRC_H: {
        const uint16_t rx_crc = static_cast<uint16_t>(crc_low_) |
                                (static_cast<uint16_t>(byte) << 8);
        const uint8_t len = crc_buf_[2];
        const uint16_t calc_crc = crc16_ccitt(crc_buf_, static_cast<size_t>(3U + len));
        if (rx_crc != calc_crc) {
          if (err_seq != nullptr) {
            *err_seq = last_seq_;
          }
          reset();
          return PARSE_ERR_CRC;
        }

        out_frame.seq = crc_buf_[0];
        out_frame.msg_type = crc_buf_[1];
        out_frame.len = len;
        if (len > 0) {
          memcpy(out_frame.payload, &crc_buf_[3], len);
        }
        reset();
        return PARSE_OK;
      }
    }
    reset();
    return PARSE_INCOMPLETE;
  }

 private:
  enum class State : uint8_t {
    WAIT_SOF0 = 0,
    WAIT_SOF1,
    READ_SEQ,
    READ_TYPE,
    READ_LEN,
    READ_PAYLOAD,
    READ_CRC_L,
    READ_CRC_H
  };

  State state_;
  uint8_t crc_buf_[3 + UART_MAX_PAYLOAD];
  uint8_t payload_idx_;
  uint8_t crc_low_;
  uint8_t last_seq_;
};
