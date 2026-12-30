#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

#include "arm_actuators.h"
#include "drive_control.h"
#include "imu_mpu6050.h"
#include "ota_manager.h"
#include "pinout.h"
#include "safety_ui.h"
#include "sensors_arm.h"
#include "uart_protocol.h"

namespace {

constexpr uint32_t IMU_ODOM_TX_PERIOD_MS         = 200UL;   // 5 Hz
constexpr uint32_t TELEMETRY_ACTIVE_TX_PERIOD_MS = 200UL;   // 5 Hz while arm moving/homing
constexpr uint32_t NET_STATUS_TX_PERIOD_MS       = 2000UL;  // 0.5 Hz

UartFrameParser     g_uartParser;
VisionHealthPayload g_latestVision{};

bool     g_uartConnected     = false;
bool     g_uartEverConnected = false;
uint32_t g_lastRpiRxMs       = 0;
uint32_t g_lastTelemetryTxMs = 0;
uint32_t g_lastImuOdomTxMs   = 0;
uint32_t g_lastNetStatusTxMs = 0;
uint8_t  g_txSeq             = 0;
bool     g_prevArmBusy       = false;
uint8_t  g_prevHwErrMask     = 0U;

int16_t clampInt16(long v) {
  if (v > 32767L) return 32767;
  if (v < -32768L) return -32768;
  return static_cast<int16_t>(v);
}

void onEmergencyHardwareCut() {
  driveEmergencyStop();
  armEmergencyStop();
}

void sendUartPacket(uint8_t msgType, const uint8_t* payload, uint8_t len) {
  uint8_t frameBuf[UART_MAX_FRAME];
  const size_t frameLen = build_uart_frame(
      g_txSeq++, msgType, payload, len, frameBuf, sizeof(frameBuf));
  if (frameLen > 0) {
    Serial1.write(frameBuf, frameLen);
  }
}

void sendAck(uint8_t ackSeq, uint8_t ackMsgType) {
  AckPayload ack{};
  ack.ack_seq      = ackSeq;
  ack.ack_msg_type = ackMsgType;
  sendUartPacket(MSG_ACK, reinterpret_cast<const uint8_t*>(&ack), sizeof(ack));
}

void sendNack(uint8_t nackSeq, uint8_t errCode) {
  NackPayload nack{};
  nack.nack_seq = nackSeq;
  nack.err_code = errCode;
  sendUartPacket(MSG_NACK, reinterpret_cast<const uint8_t*>(&nack), sizeof(nack));
}

uint8_t currentCombinedHwErrMask() {
  static bool           s_imuEverOk = false;
  const ArmSensorState& armSens     = sensorsArmGetState();
  const ImuData         imuData     = imuMpu6050GetData();
  if (imuData.imu_ok) {
    s_imuEverOk = true;
  }
  uint8_t mask = static_cast<uint8_t>(armSens.hw_err_mask | armGetHomeErrMask());
  if (s_imuEverOk && !imuData.imu_ok) {
    mask |= HW_ERR_I2C_BUS;
  }
  return mask;
}

void sendTelemetry() {
  float baseDeg = 0.0f;
  float shDeg   = 0.0f;
  float elDeg   = 0.0f;
  armGetCurrentAnglesDeg(&baseDeg, &shDeg, &elDeg);

  EspTelemetryPayload telem{};
  telem.match_active    = safetyIsMatchActive() ? 1U : 0U;
  telem.match_elapsed_s = safetyMatchElapsedSec();
  telem.hw_err_mask     = currentCombinedHwErrMask();
  telem.arm_base_deg_x10 = clampInt16(lroundf(baseDeg * 10.0f));
  telem.arm_sh_deg_x10   = clampInt16(lroundf(shDeg * 10.0f));
  telem.arm_el_deg_x10   = clampInt16(lroundf(elDeg * 10.0f));

  sendUartPacket(
      MSG_ESP_TELEMETRY, reinterpret_cast<const uint8_t*>(&telem), sizeof(telem));
}

void sendImuOdom() {
  const ImuData        imu   = imuMpu6050GetData();
  const DriveTelemetry drive = driveGetTelemetry();

  ImuOdomPayload pkt{};
  pkt.roll_deg_x10      = clampInt16(lroundf(imu.roll_deg * 10.0f));
  pkt.pitch_deg_x10     = clampInt16(lroundf(imu.pitch_deg * 10.0f));
  pkt.yaw_deg_x10       = clampInt16(lroundf(imu.yaw_deg * 10.0f));
  pkt.ax_mg             = clampInt16(lroundf(imu.ax_mg));
  pkt.ay_mg             = clampInt16(lroundf(imu.ay_mg));
  pkt.az_mg             = clampInt16(lroundf(imu.az_mg));
  pkt.gx_dps_x10        = clampInt16(lroundf(imu.gx_dps * 10.0f));
  pkt.gy_dps_x10        = clampInt16(lroundf(imu.gy_dps * 10.0f));
  pkt.gz_dps_x10        = clampInt16(lroundf(imu.gz_dps * 10.0f));
  pkt.left_vel_mm_s     = drive.left_vel_mm_s;
  pkt.right_vel_mm_s    = drive.right_vel_mm_s;
  pkt.left_dist_mm      = drive.left_dist_mm;
  pkt.right_dist_mm     = drive.right_dist_mm;
  pkt.target_speed_mm_s = drive.target_speed_mm_s;

  uint8_t flags = 0U;
  if (imu.imu_ok)             flags |= IMU_OK;
  if (imu.in_curve_180)       flags |= IN_CURVE_180;
  if (safetyIsEstopLatched()) flags |= ESTOP_LATCHED;
  if (drive.drive_active)     flags |= DRIVE_ACTIVE;
  if (drive.drive_settled)    flags |= DRIVE_SETTLED;
  if (drive.slip_skew_warn)   flags |= SLIP_SKEW_WARN;
  if (armIsBusy())            flags |= ARM_BUSY;
  if (armIsHomed())           flags |= ARM_HOMED;
  pkt.flags   = flags;
  pkt.pwm_pct = (drive.pwm_pct <= 80U) ? drive.pwm_pct : 80U;

  sendUartPacket(
      MSG_IMU_ODOM, reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
}

void sendArmDoneIfReady() {
  ArmDoneEvent ev{};
  while (armPopDoneEvent(&ev)) {
    ArmDonePayload pkt{};
    pkt.cmd_seq          = ev.cmd_seq;
    pkt.cmd_type         = ev.cmd_type;
    pkt.arm_base_deg_x10 = clampInt16(lroundf(ev.base_deg * 10.0f));
    pkt.arm_sh_deg_x10   = clampInt16(lroundf(ev.sh_deg * 10.0f));
    pkt.arm_el_deg_x10   = clampInt16(lroundf(ev.el_deg * 10.0f));
    pkt.duration_ms      = ev.duration_ms;
    pkt.status_flags     = ev.status_flags;
    pkt.grip_angle_deg   = ev.grip_angle_deg;
    sendUartPacket(
        MSG_ARM_DONE, reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
  }
}

void sendStepDoneIfReady() {
  DriveStepDoneEvent ev{};
  if (!drivePopStepDoneEvent(ev)) {
    return;
  }
  StepDonePayload pkt{};
  pkt.delta_y_mm_x10       = ev.delta_y_mm_x10;
  pkt.delta_lr_diff_mm_x10 = ev.delta_lr_diff_mm_x10;
  pkt.delta_yaw_deg_x100   = ev.delta_yaw_deg_x100;
  pkt.delta_pitch_deg_x10  = ev.delta_pitch_deg_x10;
  pkt.delta_roll_deg_x10   = ev.delta_roll_deg_x10;
  pkt.settle_ms            = ev.settle_ms;
  pkt.cmd_seq              = ev.cmd_seq;
  pkt.status_flags         = ev.status_flags;
  sendUartPacket(
      MSG_STEP_DONE, reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
}

void sendNetStatus() {
  const EspNetStatusPayload net = otaManagerGetNetStatus(safetyIsMatchActive());
  sendUartPacket(
      MSG_NET_STATUS, reinterpret_cast<const uint8_t*>(&net), sizeof(net));
}

void onOtaStart() {
  safetyTriggerEstop();
  sendNetStatus();
}

void handleCmdDrive(const UartParsedFrame& frame) {
  if (frame.len != sizeof(CmdDrivePayload)) {
    sendNack(frame.seq, NACK_ERR_LEN);
    return;
  }
  CmdDrivePayload cmd{};
  memcpy(&cmd, frame.payload, sizeof(cmd));

  // Lock web manual test drive while match is active
  if (safetyIsMatchActive() &&
      (cmd.mode == DRIVE_TEST_FWD || cmd.mode == DRIVE_TEST_REV)) {
    sendNack(frame.seq, NACK_ERR_LOCKED);
    return;
  }

  if (cmd.mode == DRIVE_STOP) {
    driveStop();
    sendAck(frame.seq, frame.msg_type);
    return;
  }

  if (safetyIsEstopLatched()) {
    sendNack(frame.seq, NACK_ERR_LOCKED);
    return;
  }

  if (cmd.mode == DRIVE_STEP_DIST) {
    if (armIsBusy()) {
      sendNack(frame.seq, NACK_ERR_LOCKED);
      return;
    }
    const uint16_t speedMag = (cmd.speed_mm_s != 0)
                                  ? static_cast<uint16_t>(abs(cmd.speed_mm_s))
                                  : 100U;
    if (!driveStartStepDist(cmd.max_dist_mm, speedMag, frame.seq, cmd.flags)) {
      sendNack(frame.seq, NACK_ERR_LEN);
      return;
    }
    sendAck(frame.seq, frame.msg_type);
    return;
  }

  if (cmd.mode > DRIVE_STEP_DIST) {
    sendNack(frame.seq, NACK_ERR_UNSUPPORTED);
    return;
  }

  if (armIsBusy()) {
    sendNack(frame.seq, NACK_ERR_LOCKED);
    return;
  }

  driveSetCommand(cmd.speed_mm_s, cmd.max_dist_mm, cmd.mode, cmd.flags);
  sendAck(frame.seq, frame.msg_type);
}

void handleCmdStop(const UartParsedFrame& frame) {
  if (frame.len != sizeof(CmdStopPayload)) {
    sendNack(frame.seq, NACK_ERR_LEN);
    return;
  }
  CmdStopPayload cmd{};
  memcpy(&cmd, frame.payload, sizeof(cmd));

  switch (cmd.reason) {
    case STOP_NORMAL:
      driveStop();
      sendAck(frame.seq, frame.msg_type);
      break;

    case STOP_SOFT_ESTOP:
      safetyTriggerEstop();
      sendAck(frame.seq, frame.msg_type);
      break;

    case STOP_CLEAR_ESTOP:
      sensorsArmClearErrors();
      armClearHomeError();
      if (safetyClearEstop(currentCombinedHwErrMask())) {
        sendAck(frame.seq, frame.msg_type);
      } else {
        sendNack(frame.seq, NACK_ERR_LOCKED);
      }
      break;

    case STOP_ARM_ONLY:
      armStopHold();
      sendAck(frame.seq, frame.msg_type);
      break;

    default:
      sendNack(frame.seq, NACK_ERR_UNSUPPORTED);
      break;
  }
}

void handleCmdSetSpeedCfg(const UartParsedFrame& frame) {
  if (frame.len != sizeof(CmdSetSpeedCfgPayload)) {
    sendNack(frame.seq, NACK_ERR_LEN);
    return;
  }
  CmdSetSpeedCfgPayload cmd{};
  memcpy(&cmd, frame.payload, sizeof(cmd));

  driveSetSpeedConfig(
      cmd.cruise_speed_mm_s,
      cmd.max_pwm_pct,
      cmd.diff_ratio_x1000);
  sendAck(frame.seq, frame.msg_type);
}

void handleCmdArmMove(const UartParsedFrame& frame) {
  if (frame.len != sizeof(CmdArmMovePayload)) {
    sendNack(frame.seq, NACK_ERR_LEN);
    return;
  }
  CmdArmMovePayload cmd{};
  memcpy(&cmd, frame.payload, sizeof(cmd));

  if (safetyIsEstopLatched() || armIsLiftInProgress() || armIsHoming() ||
      armIsLinearActive() || driveGetTelemetry().drive_active) {
    sendNack(frame.seq, NACK_ERR_LOCKED);
    return;
  }

  const float baseDeg = static_cast<float>(cmd.base_deg_x10) / 10.0f;
  const float shDeg   = static_cast<float>(cmd.sh_deg_x10) / 10.0f;
  const float elDeg   = static_cast<float>(cmd.el_deg_x10) / 10.0f;

  if (armIsHomed()) {
    if (!armCheckSoftLimits(baseDeg, shDeg, elDeg)) {
      sendNack(frame.seq, NACK_ERR_SOFT_LIMIT);
      return;
    }
  } else if (safetyIsMatchActive()) {
    sendNack(frame.seq, NACK_ERR_LOCKED);
    return;
  }

  const bool allowUnhomedJog = !safetyIsMatchActive();
  if (armMoveToAngles(baseDeg, shDeg, elDeg, cmd.speed_pct, false, frame.seq, allowUnhomedJog)) {
    sendAck(frame.seq, frame.msg_type);
  } else {
    sendNack(frame.seq, armIsHomed() ? NACK_ERR_LOCKED : NACK_ERR_SOFT_LIMIT);
  }
}

void handleCmdArmLinear(const UartParsedFrame& frame) {
  if (frame.len != sizeof(CmdArmLinearPayload)) {
    sendNack(frame.seq, NACK_ERR_LEN);
    return;
  }
  CmdArmLinearPayload cmd{};
  memcpy(&cmd, frame.payload, sizeof(cmd));

  if (safetyIsEstopLatched() || armIsLiftInProgress() || armIsHoming() ||
      armIsLinearActive() || armIsGripperBusy() || driveGetTelemetry().drive_active) {
    sendNack(frame.seq, NACK_ERR_LOCKED);
    return;
  }

  const float dR = static_cast<float>(cmd.delta_r_mm_x10) / 10.0f;
  const float dZ = static_cast<float>(cmd.delta_z_mm_x10) / 10.0f;
  if (!armStartLinear(dR, dZ, cmd.speed_mm_s, cmd.step_mm, cmd.flags, frame.seq, false)) {
    sendNack(frame.seq, NACK_ERR_SOFT_LIMIT);
    return;
  }
  sendAck(frame.seq, frame.msg_type);
}

void handleCmdGripper(const UartParsedFrame& frame) {
  if (frame.len != sizeof(CmdGripperPayload)) {
    sendNack(frame.seq, NACK_ERR_LEN);
    return;
  }
  CmdGripperPayload cmd{};
  memcpy(&cmd, frame.payload, sizeof(cmd));

  if (safetyIsEstopLatched() || armIsHoming() || armIsLinearActive() ||
      driveGetTelemetry().drive_active) {
    sendNack(frame.seq, NACK_ERR_LOCKED);
    return;
  }
  if (cmd.action > GRIP_CLOSE_SOFT_RELAX) {
    sendNack(frame.seq, NACK_ERR_UNSUPPORTED);
    return;
  }

  if (armCommandGripper(cmd.action, cmd.angle_deg, false, frame.seq)) {
    sendAck(frame.seq, frame.msg_type);
  } else {
    sendNack(frame.seq, NACK_ERR_LOCKED);
  }
}

void handleCmdArmHome(const UartParsedFrame& frame) {
  if (frame.len != sizeof(CmdArmHomePayload)) {
    sendNack(frame.seq, NACK_ERR_LEN);
    return;
  }
  CmdArmHomePayload cmd{};
  memcpy(&cmd, frame.payload, sizeof(cmd));

  if (safetyIsEstopLatched() || driveGetTelemetry().drive_active || armIsLinearActive() ||
      armIsHoming() || armIsLiftInProgress() || armIsGripperBusy()) {
    sendNack(frame.seq, NACK_ERR_LOCKED);
    return;
  }
  if (cmd.action > FOLD_ONLY) {
    sendNack(frame.seq, NACK_ERR_UNSUPPORTED);
    return;
  }

  if (armStartHoming(cmd.action, false, frame.seq)) {
    sendAck(frame.seq, frame.msg_type);
  } else {
    sendNack(frame.seq, NACK_ERR_LOCKED);
  }
}

void handleIncomingFrame(const UartParsedFrame& frame, uint32_t nowMs) {
  g_uartConnected     = true;
  g_uartEverConnected = true;
  g_lastRpiRxMs       = nowMs;

  switch (frame.msg_type) {
    case MSG_VISION_HEALTH:
      if (frame.len == sizeof(VisionHealthPayload)) {
        memcpy(&g_latestVision, frame.payload, sizeof(VisionHealthPayload));
        sendAck(frame.seq, frame.msg_type);
      } else {
        sendNack(frame.seq, NACK_ERR_LEN);
      }
      break;

    case MSG_HEARTBEAT:
      sendAck(frame.seq, frame.msg_type);
      break;

    case MSG_ACK:
    case MSG_NACK:
      break;

    case CMD_DRIVE:
      handleCmdDrive(frame);
      break;

    case CMD_STOP:
      handleCmdStop(frame);
      break;

    case CMD_SET_SPEED_CFG:
      handleCmdSetSpeedCfg(frame);
      break;

    case CMD_ARM_MOVE:
      handleCmdArmMove(frame);
      break;

    case CMD_GRIPPER:
      handleCmdGripper(frame);
      break;

    case CMD_ARM_HOME:
      handleCmdArmHome(frame);
      break;

    case CMD_ARM_LINEAR:
      handleCmdArmLinear(frame);
      break;

    default:
      sendNack(frame.seq, NACK_ERR_UNSUPPORTED);
      break;
  }
}

void pollUart1(uint32_t nowMs) {
  while (Serial1.available() > 0) {
    const int raw = Serial1.read();
    if (raw < 0) {
      break;
    }
    UartParsedFrame frame{};
    uint8_t errSeq = 0;
    const UartFrameParser::ParseStatus status =
        g_uartParser.feed(static_cast<uint8_t>(raw), frame, &errSeq);

    if (status == UartFrameParser::PARSE_OK) {
      handleIncomingFrame(frame, nowMs);
    } else if (status == UartFrameParser::PARSE_ERR_CRC) {
      sendNack(errSeq, NACK_ERR_CRC);
    } else if (status == UartFrameParser::PARSE_ERR_LEN) {
      sendNack(errSeq, NACK_ERR_LEN);
    }
  }

  if (g_uartConnected && (nowMs - g_lastRpiRxMs > UART_LINK_TIMEOUT_MS)) {
    g_uartConnected = false;
    Serial.println(F("[UART1] RPi: LOST UART!"));
  }
}

// Lightweight non-blocking UART0 bench test console (single-char commands).
void pollDebugSerial() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    switch (c) {
      case 'r':
      case 'R':
        safetyResetToStandby();
        Serial.println(F("[BENCH] Reset to STANDBY"));
        break;
      case 'e':
      case 'E':
        safetyTriggerEstop();
        Serial.println(F("[BENCH] E-STOP LATCHED"));
        break;
      case 'c':
      case 'C':
        sensorsArmClearErrors();
        armClearHomeError();
        safetyClearEstop(0U);
        Serial.println(F("[BENCH] E-STOP CLEARED"));
        break;
      case 'h':
      case 'H':
        if (!safetyIsEstopLatched() && !driveGetTelemetry().drive_active && !armIsBusy()) {
          armStartHoming(HOME_ALL_AND_FOLD, false);
          Serial.println(F("[BENCH] Arm KW12-3 Homing + Fold started"));
        }
        break;
      case 'u':
      case 'U':
        if (!safetyIsMatchActive()) {
          armReleaseSteppers();
          Serial.println(F("[BENCH] Steppers released (EN=HIGH) for manual angle measurement"));
        } else {
          Serial.println(F("[BENCH] Denied: match is active"));
        }
        break;
      case 'f':
      case 'F':
        if (!safetyIsEstopLatched() && !armIsBusy()) {
          driveSetCommand(250, 0, DRIVE_TEST_FWD, 0);
          Serial.println(F("[BENCH] Drive TEST_FWD 250 mm/s"));
        }
        break;
      case 'b':
      case 'B':
        if (!safetyIsEstopLatched() && !armIsBusy()) {
          driveSetCommand(250, 0, DRIVE_TEST_REV, 0);
          Serial.println(F("[BENCH] Drive TEST_REV 250 mm/s"));
        }
        break;
      case 'x':
      case 'X':
        driveStop();
        Serial.println(F("[BENCH] Drive STOP"));
        break;
      case 'w':
      case 'W':
        otaManagerPrintStatus(Serial, safetyIsMatchActive());
        break;
      case 'p':
      case 'P': {
        const ImuData         imu   = imuMpu6050GetData();
        const DriveTelemetry  drive = driveGetTelemetry();
        const ArmSensorState& sens  = sensorsArmGetState();
        float armB = 0.0f, armS = 0.0f, armE = 0.0f;
        armGetCurrentAnglesDeg(&armB, &armS, &armE);
        Serial.printf(
            "[STATUS] match=%u(%us) estop=%u imu_ok=%u R/P/Y=(%.1f,%.1f,%.1f) gz=%.1f curve=%u "
            "velL/R=(%d,%d) distL/R=(%ld,%ld) pwm=%u%% lim=0x%X homed=%u arm=(%.1f,%.1f,%.1f)\n",
            static_cast<unsigned>(safetyIsMatchActive()),
            static_cast<unsigned>(safetyMatchElapsedSec()),
            static_cast<unsigned>(safetyIsEstopLatched()),
            static_cast<unsigned>(imu.imu_ok),
            imu.roll_deg,
            imu.pitch_deg,
            imu.yaw_deg,
            imu.gz_dps,
            static_cast<unsigned>(imu.in_curve_180),
            drive.left_vel_mm_s,
            drive.right_vel_mm_s,
            static_cast<long>(drive.left_dist_mm),
            static_cast<long>(drive.right_dist_mm),
            static_cast<unsigned>(drive.pwm_pct),
            static_cast<unsigned>(sens.limit_mask),
            static_cast<unsigned>(armIsHomed()),
            armB,
            armS,
            armE);
        break;
      }
      default:
        break;
    }
  }
}

}  // namespace

void setup() {
  // 1. Immediately lock 3x DRV8825 drivers and zero IBT-2 PWM pins.
  pinMode(PIN_STEP_EN, OUTPUT);
  digitalWrite(PIN_STEP_EN, HIGH);

  pinMode(PIN_L_RPWM, OUTPUT);
  pinMode(PIN_L_LPWM, OUTPUT);
  pinMode(PIN_R_RPWM, OUTPUT);
  pinMode(PIN_R_LPWM, OUTPUT);
  digitalWrite(PIN_L_RPWM, LOW);
  digitalWrite(PIN_L_LPWM, LOW);
  digitalWrite(PIN_R_RPWM, LOW);
  digitalWrite(PIN_R_LPWM, LOW);

  // 2. Initialize UART0 (debug) and UART1 (RPi 4B link @ 115200 bps).
  Serial.begin(UART1_BAUD);
  Serial1.begin(UART1_BAUD, SERIAL_8N1, PIN_UART1_RX, PIN_UART1_TX);

  // 3. Initialize single I2C bus (Wire @ 100 kHz) with 9-pulse bus clear & bounded timeout.
  imuRecoverI2cBus(PIN_I2C0_SDA, PIN_I2C0_SCL);
  Wire.begin(PIN_I2C0_SDA, PIN_I2C0_SCL, I2C0_FREQ_HZ);
  Wire.setTimeOut(20);

  // 4. Initialize safety, drive, arm actuators, IMU, and 3x KW12-3 limit switches.
  safetyUiInit(onEmergencyHardwareCut);
  driveControlInit();
  armActuatorsInit();
  imuMpu6050Init(Wire);
  sensorsArmInit();

  const uint32_t nowMs = millis();
  g_lastTelemetryTxMs = nowMs;
  g_lastImuOdomTxMs   = nowMs;
  g_lastNetStatusTxMs = nowMs;

  // 5. Non-blocking multi-Wi-Fi/Hotspot + SoftAP rescue + ArduinoOTA (locked during match).
  otaManagerInit(onOtaStart);

  Serial.println(F("Robot Harvester ESP32-S3 Ready (commands: P=print, W=wifi/ota, R=standby, E=estop, C=clear, H=home, U=release arm, F/B/X=drive)"));
}

void loop() {
  const uint32_t nowMs = millis();

  armStepTick(safetyIsEstopLatched());
  pollUart1(nowMs);
  pollDebugSerial();

  // Pause 100 kHz I2C reads (~1.4 ms) while arm is stepping/linear/homing (chassis stationary)
  // to keep software stepper pulses jitter-free; imu_mpu6050 clamps dt safely on resume.
  if (!armIsMoving() && !armIsLinearActive() && !armIsHoming()) {
    imuMpu6050Update(Wire, nowMs);
  }
  // Refresh timestamp AFTER UART/Serial/I2C polling so no handler records startMs > tickNowMs.
  const uint32_t tickNowMs = millis();
  sensorsArmUpdate(tickNowMs);

  const ImuData         imuData    = imuMpu6050GetData();
  const ArmSensorState& armSens    = sensorsArmGetState();
  const DriveTelemetry  driveTelem = driveGetTelemetry();
  const uint8_t         hwErrMask  = currentCombinedHwErrMask();

  const bool matchJustStarted = safetyUiUpdate(
      tickNowMs,
      g_uartConnected,
      g_uartEverConnected,
      driveTelem.drive_active,
      hwErrMask);

  const bool estopLatched = safetyIsEstopLatched();

  driveControlUpdate(tickNowMs, imuData.in_curve_180, estopLatched, imuData.gz_dps);
  armActuatorsUpdate(tickNowMs, armSens, estopLatched);
  armStepTick(estopLatched);
  sendStepDoneIfReady();
  sendArmDoneIfReady();

  // 5 Hz IMU + Odometry packet (0x22), plus immediate push when ARM_BUSY transitions 1 -> 0.
  const bool armBusyNow = armIsBusy();
  const bool armJustIdle = (g_prevArmBusy && !armBusyNow);
  g_prevArmBusy = armBusyNow;
  if (armJustIdle || (static_cast<int32_t>(tickNowMs - g_lastImuOdomTxMs) >= 0 &&
                      tickNowMs - g_lastImuOdomTxMs >= IMU_ODOM_TX_PERIOD_MS)) {
    g_lastImuOdomTxMs = tickNowMs;
    sendImuOdom();
  }

  // 1 Hz ESP Telemetry packet (0x21), or 5 Hz while arm moving/homing, plus on-change for Start/hwErr/armIdle
  const bool armMotionActive = armIsMoving() || armIsHoming() || armIsLinearActive();
  const bool hwErrChanged    = (hwErrMask != g_prevHwErrMask);
  g_prevHwErrMask = hwErrMask;
  const uint32_t telemPeriodMs = armMotionActive ? TELEMETRY_ACTIVE_TX_PERIOD_MS : UART_HEARTBEAT_PERIOD_MS;
  if (matchJustStarted || hwErrChanged || armJustIdle ||
      (static_cast<int32_t>(tickNowMs - g_lastTelemetryTxMs) >= 0 &&
       tickNowMs - g_lastTelemetryTxMs >= telemPeriodMs)) {
    g_lastTelemetryTxMs = tickNowMs;
    sendTelemetry();
  }

  // Non-blocking multi-Wi-Fi/Hotspot + SoftAP rescue + ArduinoOTA
  // Pause OTA polling while steppers are active to keep software STEP pulses jitter-free,
  // except when matchJustStarted (must lock OTA immediately) or OTA flash is already underway.
  bool netChanged = false;
  if (!armMotionActive || matchJustStarted || otaManagerIsUpdating()) {
    netChanged = otaManagerUpdate(tickNowMs, safetyIsMatchActive());
  }
  if (netChanged || matchJustStarted ||
      (static_cast<int32_t>(tickNowMs - g_lastNetStatusTxMs) >= 0 &&
       tickNowMs - g_lastNetStatusTxMs >= NET_STATUS_TX_PERIOD_MS)) {
    g_lastNetStatusTxMs = tickNowMs;
    sendNetStatus();
  }
}
