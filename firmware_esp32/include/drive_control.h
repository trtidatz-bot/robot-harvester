#pragma once

#include <stdint.h>

// ============================================================================
// Robot Harvester — 2-Wheel Differential Drive Control (IBT-2 + PCNT Encoders)
// - PWM 20 kHz, 10-bit, HARD CAPPED <= 80% (MAX_DRIVE_PWM_RATIO = 0.80f)
// - Hardware quadrature PCNT0 (Left GPIO10/11) & PCNT1 (Right GPIO12/13)
// - 20 ms PID + feedforward loop with 180-deg curve differential compensation
// ============================================================================

constexpr float    WHEEL_DIAMETER_MM        = 60.0f;
constexpr float    WHEEL_CIRCUMFERENCE_MM   = 3.14159265f * WHEEL_DIAMETER_MM;
// Default JGB37-520 (11 PPR * 4 quadrature edges * 30:1 gearbox = 1320 counts/rev).
// Adjust after rolling-distance bench calibration if gear ratio differs.
constexpr float    ENC_COUNTS_PER_WHEEL_REV = 1320.0f;
constexpr int8_t   ENC_L_SIGN               = 1;
constexpr int8_t   ENC_R_SIGN               = -1;

constexpr uint32_t DRIVE_PID_PERIOD_MS      = 20UL;
constexpr float    MAX_DRIVE_SPEED_MM_S     = 800.0f;
// Optional bench-tuned stiction feed-forward floor (0.0f safe for unloaded bench test; 0.06..0.12f on rail).
constexpr float    DRIVE_MIN_STICTION_PWM   = 0.0f;

struct DriveTelemetry {
  int16_t  left_vel_mm_s;
  int16_t  right_vel_mm_s;
  int32_t  left_dist_mm;
  int32_t  right_dist_mm;
  uint16_t target_speed_mm_s;
  uint8_t  pwm_pct;       // Peak applied %PWM (0..80)
  bool     drive_active;
  bool     drive_settled;
  bool     slip_skew_warn;
};

struct DriveStepDoneEvent {
  int32_t  delta_y_mm_x10;
  int16_t  delta_lr_diff_mm_x10;
  int16_t  delta_yaw_deg_x100;
  int16_t  delta_pitch_deg_x10;
  int16_t  delta_roll_deg_x10;
  uint16_t settle_ms;
  uint8_t  cmd_seq;
  uint8_t  status_flags;
};

// Initialize LEDC 20 kHz PWM (GPIO4..7) and hardware PCNT0/PCNT1 (GPIO10..13).
void driveControlInit();

// Apply speed configuration from Web/RPi (CMD_SET_SPEED_CFG).
// maxPwmPct is strictly clamped <= 80%.
void driveSetSpeedConfig(
    uint16_t cruiseSpeedMmS,
    uint8_t maxPwmPct,
    uint16_t diffRatioX1000);

// Command drive mode/velocity (CMD_DRIVE).
void driveSetCommand(
    int16_t speedMmS,
    uint16_t maxDistMm,
    uint8_t mode,
    uint8_t flags);

// Forward-only trapezoidal positioning step for Motion-Stereo (DRIVE_STEP_DIST).
// Returns false if distMm == 0 (invalid length).
bool driveStartStepDist(
    uint16_t distMm,
    uint16_t maxSpeedMmS,
    uint8_t cmdSeq,
    uint8_t flags);

// Pop pending 0x24 MSG_STEP_DONE event if ready.
bool drivePopStepDoneEvent(DriveStepDoneEvent& out);

// Normal brake stop.
void driveStop();

// Immediate E-Stop cut (zeros PWM and disables drive).
void driveEmergencyStop();

// Reset accumulated wheel distances to zero.
void driveResetDistance();

// Non-blocking 20 ms encoder + PID update.
void driveControlUpdate(uint32_t nowMs, bool inCurve180, bool estopLatched, float gzDps = 0.0f);

// Read latest drive telemetry snapshot.
DriveTelemetry driveGetTelemetry();
