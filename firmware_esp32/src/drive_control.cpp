#include "drive_control.h"

#include <Arduino.h>
#include <math.h>

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
#include <driver/pulse_cnt.h>
#else
#include <driver/pcnt.h>
#endif

#include "imu_mpu6050.h"
#include "pinout.h"
#include "uart_protocol.h"

namespace {

constexpr uint32_t LEDC_MAX_RAW = (1UL << DRIVE_PWM_RES_BITS) - 1UL;  // 1023
constexpr uint32_t HARD_MAX_PWM_DUTY =
    static_cast<uint32_t>(static_cast<float>(LEDC_MAX_RAW) * MAX_DRIVE_PWM_RATIO);  // 818 (<=80%)

constexpr uint8_t LEDC_CH_L_RPWM = 0;
constexpr uint8_t LEDC_CH_L_LPWM = 1;
constexpr uint8_t LEDC_CH_R_RPWM = 2;
constexpr uint8_t LEDC_CH_R_LPWM = 3;

constexpr uint16_t DEFAULT_SLOW_TREE_MM_S = 150U;
constexpr float    PID_KP               = 0.00065f;
constexpr float    PID_KI               = 0.00120f;
constexpr float    PID_KD               = 0.00004f;
constexpr float    PID_INT_MAX          = 0.25f;

constexpr float    STEP_MAX_SPEED_MM_S  = 120.0f;
constexpr float    STEP_MIN_SPEED_MM_S  = 28.0f;
constexpr float    STEP_ACCEL_MM_S2     = 200.0f;
constexpr float    STEP_SYNC_KP         = 2.2f;     // mm/s correction per mm (dL - dR)
constexpr float    STEP_SLIP_WARN_MM    = 4.0f;
constexpr uint32_t STEP_MOVE_TIMEOUT_MS = 6000UL;

inline bool elapsedAtLeast(uint32_t nowMs, uint32_t startMs, uint32_t durMs) {
  const int32_t diff = static_cast<int32_t>(nowMs - startMs);
  return (diff >= 0) && (static_cast<uint32_t>(diff) >= durMs);
}
constexpr uint32_t STEP_SETTLE_HOLD_MS  = 150UL;
constexpr uint32_t STEP_SETTLE_TMO_MS   = 1500UL;
constexpr int16_t  STEP_SETTLE_VEL_MM_S = 3;
constexpr float    STEP_SETTLE_GZ_DPS   = 1.5f;

enum class StepPhase : uint8_t {
  IDLE = 0,
  PRE_BIAS,
  MOVING,
  SETTLING
};

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
pcnt_unit_handle_t s_pcntLeft  = nullptr;
pcnt_unit_handle_t s_pcntRight = nullptr;
#endif

// Configurable drive parameters (aligned with vision_rpi/uart_health.py defaults)
uint16_t s_cfgCruiseMmS   = 250U;
uint8_t  s_cfgMaxPwmPct   = 80U;
float    s_cfgDiffRatio   = DIFF_CURVE_RATIO;

// Active command state
uint8_t  s_mode             = DRIVE_STOP;
int16_t  s_cmdSpeedMmS      = 0;
uint16_t s_cmdMaxDistMm     = 0;
uint8_t  s_cmdFlags         = DRIVE_FLAG_USE_IMU_CURVE_DIFF;
bool     s_driveActive      = false;

// Odometry & PID state
uint32_t s_lastUpdateMs     = 0;
float    s_leftDistFloatMm  = 0.0f;
float    s_rightDistFloatMm = 0.0f;
float    s_startLeftDistMm  = 0.0f;
float    s_startRightDistMm = 0.0f;

float    s_intL             = 0.0f;
float    s_intR             = 0.0f;
float    s_prevErrL         = 0.0f;
float    s_prevErrR         = 0.0f;

StepPhase          s_stepPhase         = StepPhase::IDLE;
uint8_t            s_stepCmdSeq        = 0;
uint16_t           s_stepTargetDistMm  = 0;
float              s_stepMaxVelMmS     = STEP_MAX_SPEED_MM_S;
float              s_stepCurrVelMmS    = 0.0f;
uint32_t           s_stepPhaseStartMs  = 0;
uint32_t           s_stepSettleStartMs = 0;
uint32_t           s_stepQuietSinceMs  = 0;
bool               s_stepQuietActive   = false;
bool               s_stepTimedOut      = false;
bool               s_stepEventReady    = false;
DriveStepDoneEvent s_stepEvent{};

DriveTelemetry s_telem{};

float clampFloat(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

void writePwmPin(uint8_t pin, uint8_t ledcCh, uint32_t duty) {
  if (duty > HARD_MAX_PWM_DUTY) {
    duty = HARD_MAX_PWM_DUTY;
  }
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  (void)ledcCh;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(ledcCh, duty);
#endif
}

// Final hardware PWM output stage: strictly enforces MAX_DRIVE_PWM_RATIO <= 0.80f.
void applyMotorPwm(
    uint8_t rpwmPin,
    uint8_t rpwmCh,
    uint8_t lpwmPin,
    uint8_t lpwmCh,
    float signedRatio,
    uint8_t maxPctCfg,
    uint8_t& outPct) {
  const float cfgCap = clampFloat(static_cast<float>(maxPctCfg) / 100.0f, 0.0f, MAX_DRIVE_PWM_RATIO);
  const float hardCap = (cfgCap < MAX_DRIVE_PWM_RATIO) ? cfgCap : MAX_DRIVE_PWM_RATIO;
  float adjusted = signedRatio;
  if (DRIVE_MIN_STICTION_PWM > 0.0f && fabsf(adjusted) > 0.005f && fabsf(adjusted) < DRIVE_MIN_STICTION_PWM) {
    adjusted = (adjusted >= 0.0f) ? DRIVE_MIN_STICTION_PWM : -DRIVE_MIN_STICTION_PWM;
  }
  const float clamped = clampFloat(adjusted, -hardCap, hardCap);

  uint32_t duty = static_cast<uint32_t>(fabsf(clamped) * static_cast<float>(LEDC_MAX_RAW) + 0.5f);
  if (duty > HARD_MAX_PWM_DUTY) {
    duty = HARD_MAX_PWM_DUTY;
  }

  if (duty == 0U) {
    writePwmPin(rpwmPin, rpwmCh, 0U);
    writePwmPin(lpwmPin, lpwmCh, 0U);
    outPct = 0U;
    return;
  }

  if (clamped >= 0.0f) {
    writePwmPin(lpwmPin, lpwmCh, 0U);
    writePwmPin(rpwmPin, rpwmCh, duty);
  } else {
    writePwmPin(rpwmPin, rpwmCh, 0U);
    writePwmPin(lpwmPin, lpwmCh, duty);
  }

  uint32_t pct = (duty * 100UL + (LEDC_MAX_RAW / 2UL)) / LEDC_MAX_RAW;
  if (pct > 80UL) {
    pct = 80UL;
  }
  outPct = static_cast<uint8_t>(pct);
}

void zeroAllMotorPwm() {
  writePwmPin(PIN_L_RPWM, LEDC_CH_L_RPWM, 0U);
  writePwmPin(PIN_L_LPWM, LEDC_CH_L_LPWM, 0U);
  writePwmPin(PIN_R_RPWM, LEDC_CH_R_RPWM, 0U);
  writePwmPin(PIN_R_LPWM, LEDC_CH_R_LPWM, 0U);
  s_telem.pwm_pct = 0U;
}

void resetPidState() {
  s_intL     = 0.0f;
  s_intR     = 0.0f;
  s_prevErrL = 0.0f;
  s_prevErrR = 0.0f;
}

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)

void setupPcntChannelPair(pcnt_unit_handle_t& unit, uint8_t pinA, uint8_t pinB) {
  pinMode(pinA, INPUT_PULLUP);
  pinMode(pinB, INPUT_PULLUP);

  pcnt_unit_config_t unitCfg = {};
  unitCfg.low_limit  = -30000;
  unitCfg.high_limit = 30000;
  pcnt_new_unit(&unitCfg, &unit);

  pcnt_glitch_filter_config_t filterCfg = {};
  filterCfg.max_glitch_ns = 1200;
  pcnt_unit_set_glitch_filter(unit, &filterCfg);

  pcnt_chan_config_t chanACfg = {};
  chanACfg.edge_gpio_num  = pinA;
  chanACfg.level_gpio_num = pinB;
  pcnt_channel_handle_t chanA = nullptr;
  pcnt_new_channel(unit, &chanACfg, &chanA);
  pcnt_channel_set_edge_action(
      chanA, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
  pcnt_channel_set_level_action(
      chanA, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

  pcnt_chan_config_t chanBCfg = {};
  chanBCfg.edge_gpio_num  = pinB;
  chanBCfg.level_gpio_num = pinA;
  pcnt_channel_handle_t chanB = nullptr;
  pcnt_new_channel(unit, &chanBCfg, &chanB);
  pcnt_channel_set_edge_action(
      chanB, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
  pcnt_channel_set_level_action(
      chanB, PCNT_CHANNEL_LEVEL_ACTION_INVERSE, PCNT_CHANNEL_LEVEL_ACTION_KEEP);

  pcnt_unit_enable(unit);
  pcnt_unit_clear_count(unit);
  pcnt_unit_start(unit);
}

int16_t readAndClearPcntLeft() {
  int count = 0;
  if (s_pcntLeft != nullptr) {
    pcnt_unit_get_count(s_pcntLeft, &count);
    pcnt_unit_clear_count(s_pcntLeft);
  }
  return static_cast<int16_t>(count);
}

int16_t readAndClearPcntRight() {
  int count = 0;
  if (s_pcntRight != nullptr) {
    pcnt_unit_get_count(s_pcntRight, &count);
    pcnt_unit_clear_count(s_pcntRight);
  }
  return static_cast<int16_t>(count);
}

#else

void setupPcntUnitLegacy(pcnt_unit_t unit, uint8_t pinA, uint8_t pinB) {
  pinMode(pinA, INPUT_PULLUP);
  pinMode(pinB, INPUT_PULLUP);

  pcnt_config_t ch0{};
  ch0.pulse_gpio_num = pinA;
  ch0.ctrl_gpio_num  = pinB;
  ch0.lctrl_mode     = PCNT_MODE_KEEP;
  ch0.hctrl_mode     = PCNT_MODE_REVERSE;
  ch0.pos_mode       = PCNT_COUNT_INC;
  ch0.neg_mode       = PCNT_COUNT_DEC;
  ch0.counter_h_lim  = 30000;
  ch0.counter_l_lim  = -30000;
  ch0.unit           = unit;
  ch0.channel        = PCNT_CHANNEL_0;
  pcnt_unit_config(&ch0);

  pcnt_config_t ch1{};
  ch1.pulse_gpio_num = pinB;
  ch1.ctrl_gpio_num  = pinA;
  ch1.lctrl_mode     = PCNT_MODE_KEEP;
  ch1.hctrl_mode     = PCNT_MODE_REVERSE;
  ch1.pos_mode       = PCNT_COUNT_DEC;
  ch1.neg_mode       = PCNT_COUNT_INC;
  ch1.counter_h_lim  = 30000;
  ch1.counter_l_lim  = -30000;
  ch1.unit           = unit;
  ch1.channel        = PCNT_CHANNEL_1;
  pcnt_unit_config(&ch1);

  pcnt_set_filter_value(unit, 100);
  pcnt_filter_enable(unit);

  pcnt_counter_pause(unit);
  pcnt_counter_clear(unit);
  pcnt_counter_resume(unit);
}

int16_t readAndClearPcntLeft() {
  int16_t count = 0;
  pcnt_get_counter_value(PCNT_UNIT_0, &count);
  pcnt_counter_clear(PCNT_UNIT_0);
  return count;
}

int16_t readAndClearPcntRight() {
  int16_t count = 0;
  pcnt_get_counter_value(PCNT_UNIT_1, &count);
  pcnt_counter_clear(PCNT_UNIT_1);
  return count;
}

#endif

float computeWheelPid(
    float targetVelMmS,
    float measuredVelMmS,
    float dtSec,
    float maxCapRatio,
    float& integral,
    float& prevErr) {
  const float err  = targetVelMmS - measuredVelMmS;
  const float dErr = (dtSec > 0.0f) ? ((err - prevErr) / dtSec) : 0.0f;
  prevErr = err;

  integral = clampFloat(integral + err * dtSec, -PID_INT_MAX / PID_KI, PID_INT_MAX / PID_KI);

  const float ff = (targetVelMmS / MAX_DRIVE_SPEED_MM_S) * maxCapRatio;
  const float out = ff + (PID_KP * err) + (PID_KI * integral) + (PID_KD * dErr);
  return clampFloat(out, -maxCapRatio, maxCapRatio);
}

}  // namespace

void driveControlInit() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(PIN_L_RPWM, DRIVE_PWM_FREQ_HZ, DRIVE_PWM_RES_BITS);
  ledcAttach(PIN_L_LPWM, DRIVE_PWM_FREQ_HZ, DRIVE_PWM_RES_BITS);
  ledcAttach(PIN_R_RPWM, DRIVE_PWM_FREQ_HZ, DRIVE_PWM_RES_BITS);
  ledcAttach(PIN_R_LPWM, DRIVE_PWM_FREQ_HZ, DRIVE_PWM_RES_BITS);

  setupPcntChannelPair(s_pcntLeft, PIN_ENC_L_A, PIN_ENC_L_B);
  setupPcntChannelPair(s_pcntRight, PIN_ENC_R_A, PIN_ENC_R_B);
#else
  ledcSetup(LEDC_CH_L_RPWM, DRIVE_PWM_FREQ_HZ, DRIVE_PWM_RES_BITS);
  ledcAttachPin(PIN_L_RPWM, LEDC_CH_L_RPWM);
  ledcSetup(LEDC_CH_L_LPWM, DRIVE_PWM_FREQ_HZ, DRIVE_PWM_RES_BITS);
  ledcAttachPin(PIN_L_LPWM, LEDC_CH_L_LPWM);
  ledcSetup(LEDC_CH_R_RPWM, DRIVE_PWM_FREQ_HZ, DRIVE_PWM_RES_BITS);
  ledcAttachPin(PIN_R_RPWM, LEDC_CH_R_RPWM);
  ledcSetup(LEDC_CH_R_LPWM, DRIVE_PWM_FREQ_HZ, DRIVE_PWM_RES_BITS);
  ledcAttachPin(PIN_R_LPWM, LEDC_CH_R_LPWM);

  setupPcntUnitLegacy(PCNT_UNIT_0, PIN_ENC_L_A, PIN_ENC_L_B);
  setupPcntUnitLegacy(PCNT_UNIT_1, PIN_ENC_R_A, PIN_ENC_R_B);
#endif

  zeroAllMotorPwm();
  resetPidState();
  s_stepPhase    = StepPhase::IDLE;
  s_stepEventReady = false;
  s_telem        = DriveTelemetry{};
  s_telem.drive_settled = true;
  s_lastUpdateMs = millis();
}

void driveSetSpeedConfig(
    uint16_t cruiseSpeedMmS,
    uint8_t maxPwmPct,
    uint16_t diffRatioX1000) {
  if (cruiseSpeedMmS <= static_cast<uint16_t>(MAX_DRIVE_SPEED_MM_S)) {
    s_cfgCruiseMmS = cruiseSpeedMmS;
  } else {
    s_cfgCruiseMmS = static_cast<uint16_t>(MAX_DRIVE_SPEED_MM_S);
  }
  s_cfgMaxPwmPct = (maxPwmPct <= 80U) ? maxPwmPct : 80U;
  if (diffRatioX1000 >= 1000U && diffRatioX1000 <= 3000U) {
    s_cfgDiffRatio = static_cast<float>(diffRatioX1000) / 1000.0f;
  }
}

void driveSetCommand(
    int16_t speedMmS,
    uint16_t maxDistMm,
    uint8_t mode,
    uint8_t flags) {
  if (mode == DRIVE_STOP) {
    driveStop();
    return;
  }
  s_stepPhase    = StepPhase::IDLE;
  s_mode         = mode;
  s_cmdSpeedMmS  = speedMmS;
  s_cmdMaxDistMm = maxDistMm;
  s_cmdFlags     = flags;
  s_driveActive  = true;
  s_telem.drive_settled = false;
  s_telem.slip_skew_warn = false;

  s_startLeftDistMm  = s_leftDistFloatMm;
  s_startRightDistMm = s_rightDistFloatMm;
  resetPidState();
}

bool driveStartStepDist(
    uint16_t distMm,
    uint16_t maxSpeedMmS,
    uint8_t cmdSeq,
    uint8_t flags) {
  if (distMm == 0U) {
    return false;
  }
  const uint16_t clampedDist = (distMm < 20U) ? 20U : ((distMm > 400U) ? 400U : distMm);
  const float reqSpeed = (maxSpeedMmS > 0U) ? static_cast<float>(maxSpeedMmS) : STEP_MAX_SPEED_MM_S;

  s_mode             = DRIVE_STEP_DIST;
  s_cmdSpeedMmS      = static_cast<int16_t>(lroundf(clampFloat(reqSpeed, STEP_MIN_SPEED_MM_S, STEP_MAX_SPEED_MM_S)));
  s_cmdMaxDistMm     = clampedDist;
  s_cmdFlags         = static_cast<uint8_t>(flags & ~DRIVE_FLAG_USE_IMU_CURVE_DIFF);
  s_driveActive      = true;

  s_stepCmdSeq       = cmdSeq;
  s_stepTargetDistMm = clampedDist;
  s_stepMaxVelMmS    = clampFloat(reqSpeed, STEP_MIN_SPEED_MM_S, STEP_MAX_SPEED_MM_S);
  s_stepCurrVelMmS   = 0.0f;
  s_stepPhase        = StepPhase::PRE_BIAS;
  s_stepPhaseStartMs = millis();
  s_stepQuietActive  = false;
  s_stepTimedOut     = false;
  s_stepEventReady   = false;

  s_startLeftDistMm  = s_leftDistFloatMm;
  s_startRightDistMm = s_rightDistFloatMm;
  s_telem.drive_settled  = false;
  s_telem.slip_skew_warn = false;
  resetPidState();
  zeroAllMotorPwm();
  imuStepBeginZeroBias(s_stepPhaseStartMs);
  return true;
}

bool drivePopStepDoneEvent(DriveStepDoneEvent& out) {
  if (!s_stepEventReady) {
    return false;
  }
  out = s_stepEvent;
  s_stepEventReady = false;
  return true;
}

void driveStop() {
  imuStepAbort();
  s_mode                    = DRIVE_STOP;
  s_cmdSpeedMmS             = 0;
  s_cmdMaxDistMm            = 0;
  s_driveActive             = false;
  s_stepPhase               = StepPhase::IDLE;
  s_stepCurrVelMmS          = 0.0f;
  s_telem.drive_active      = false;
  s_telem.target_speed_mm_s = 0;
  resetPidState();
  zeroAllMotorPwm();
}

void driveEmergencyStop() {
  imuStepAbort();
  driveStop();
}

void driveResetDistance() {
  s_leftDistFloatMm  = 0.0f;
  s_rightDistFloatMm = 0.0f;
  s_startLeftDistMm  = 0.0f;
  s_startRightDistMm = 0.0f;
  s_telem.left_dist_mm  = 0;
  s_telem.right_dist_mm = 0;
}

void driveControlUpdate(uint32_t nowMs, bool inCurve180, bool estopLatched, float gzDps) {
  if (estopLatched) {
    if (s_driveActive || s_telem.pwm_pct > 0U || s_stepPhase != StepPhase::IDLE) {
      driveEmergencyStop();
    }
    // Still keep encoder odometry updating at 20 ms even when stopped
  }

  if (!elapsedAtLeast(nowMs, s_lastUpdateMs, DRIVE_PID_PERIOD_MS)) {
    return;
  }
  const float dtSec = static_cast<float>(nowMs - s_lastUpdateMs) * 1.0e-3f;
  s_lastUpdateMs    = nowMs;

  // 1. Read quadrature encoders via hardware PCNT
  const int16_t cntL = static_cast<int16_t>(readAndClearPcntLeft() * ENC_L_SIGN);
  const int16_t cntR = static_cast<int16_t>(readAndClearPcntRight() * ENC_R_SIGN);

  const float mmPerCount = WHEEL_CIRCUMFERENCE_MM / ENC_COUNTS_PER_WHEEL_REV;
  const float dLeftMm    = static_cast<float>(cntL) * mmPerCount;
  const float dRightMm   = static_cast<float>(cntR) * mmPerCount;

  s_leftDistFloatMm  += dLeftMm;
  s_rightDistFloatMm += dRightMm;

  const float velLMmS = (dtSec > 0.0f) ? (dLeftMm / dtSec) : 0.0f;
  const float velRMmS = (dtSec > 0.0f) ? (dRightMm / dtSec) : 0.0f;

  s_telem.left_vel_mm_s  = static_cast<int16_t>(lroundf(velLMmS));
  s_telem.right_vel_mm_s = static_cast<int16_t>(lroundf(velRMmS));
  s_telem.left_dist_mm   = static_cast<int32_t>(lroundf(s_leftDistFloatMm));
  s_telem.right_dist_mm  = static_cast<int32_t>(lroundf(s_rightDistFloatMm));

  if (estopLatched || !s_driveActive || s_mode == DRIVE_STOP) {
    zeroAllMotorPwm();
    s_telem.drive_active      = false;
    s_telem.target_speed_mm_s = 0;
    s_telem.drive_settled     = (abs(s_telem.left_vel_mm_s) <= STEP_SETTLE_VEL_MM_S &&
                                 abs(s_telem.right_vel_mm_s) <= STEP_SETTLE_VEL_MM_S);
    return;
  }

  // 1A. Forward-only trapezoidal Motion-Stereo positioning state machine
  if (s_mode == DRIVE_STEP_DIST) {
    const float dL = s_leftDistFloatMm - s_startLeftDistMm;
    const float dR = s_rightDistFloatMm - s_startRightDistMm;
    const float avgTraveled = 0.5f * (dL + dR);
    const float distRem = static_cast<float>(s_stepTargetDistMm) - avgTraveled;

    if (s_stepPhase == StepPhase::PRE_BIAS) {
      zeroAllMotorPwm();
      s_telem.drive_active      = true;
      s_telem.drive_settled     = false;
      s_telem.target_speed_mm_s = 0;
      if (imuStepIsBiasReady()) {
        s_startLeftDistMm  = s_leftDistFloatMm;
        s_startRightDistMm = s_rightDistFloatMm;
        s_stepPhase        = StepPhase::MOVING;
        s_stepPhaseStartMs = nowMs;
        s_stepCurrVelMmS   = STEP_MIN_SPEED_MM_S;
        resetPidState();
        imuStepStartIntegrate();
      }
      return;
    }

    if (s_stepPhase == StepPhase::MOVING) {
      const bool moveTimedOut = elapsedAtLeast(nowMs, s_stepPhaseStartMs, STEP_MOVE_TIMEOUT_MS);
      if (distRem <= 1.0f || moveTimedOut) {
        zeroAllMotorPwm();
        resetPidState();
        s_stepCurrVelMmS    = 0.0f;
        s_stepTimedOut      = moveTimedOut;
        s_stepPhase         = StepPhase::SETTLING;
        s_stepSettleStartMs = nowMs;
        s_stepQuietActive   = false;
        s_telem.target_speed_mm_s = 0;
        return;
      }

      // Trapezoidal ramp with braking bound sqrt(2 * a * distRem)
      const float vBrake = sqrtf(2.0f * STEP_ACCEL_MM_S2 * ((distRem > 0.0f) ? distRem : 0.0f));
      const float vAccel = s_stepCurrVelMmS + STEP_ACCEL_MM_S2 * dtSec;
      float vCmd = (vAccel < s_stepMaxVelMmS) ? vAccel : s_stepMaxVelMmS;
      if (vBrake < vCmd) {
        vCmd = vBrake;
      }
      s_stepCurrVelMmS = clampFloat(vCmd, STEP_MIN_SPEED_MM_S, s_stepMaxVelMmS);

      // Cross-coupling sync keeps wheels aligned inside rail clearance (no curve diff)
      float targetLMmS = s_stepCurrVelMmS;
      float targetRMmS = s_stepCurrVelMmS;
      if ((s_cmdFlags & DRIVE_FLAG_HEADING_HOLD) != 0U) {
        const float syncCorr = clampFloat(STEP_SYNC_KP * (dL - dR), -25.0f, 25.0f);
        targetLMmS = clampFloat(s_stepCurrVelMmS - syncCorr, 0.0f, STEP_MAX_SPEED_MM_S);
        targetRMmS = clampFloat(s_stepCurrVelMmS + syncCorr, 0.0f, STEP_MAX_SPEED_MM_S);
      }

      const float maxCapRatio =
          clampFloat(static_cast<float>(s_cfgMaxPwmPct) / 100.0f, 0.0f, MAX_DRIVE_PWM_RATIO);
      const float pwmCmdL = computeWheelPid(targetLMmS, velLMmS, dtSec, maxCapRatio, s_intL, s_prevErrL);
      const float pwmCmdR = computeWheelPid(targetRMmS, velRMmS, dtSec, maxCapRatio, s_intR, s_prevErrR);

      uint8_t pctL = 0;
      uint8_t pctR = 0;
      applyMotorPwm(PIN_L_RPWM, LEDC_CH_L_RPWM, PIN_L_LPWM, LEDC_CH_L_LPWM, pwmCmdL, s_cfgMaxPwmPct, pctL);
      applyMotorPwm(PIN_R_RPWM, LEDC_CH_R_RPWM, PIN_R_LPWM, LEDC_CH_R_LPWM, pwmCmdR, s_cfgMaxPwmPct, pctR);

      s_telem.target_speed_mm_s = static_cast<uint16_t>(lroundf(s_stepCurrVelMmS));
      s_telem.pwm_pct           = (pctL > pctR) ? pctL : pctR;
      s_telem.drive_active      = true;
      s_telem.drive_settled     = false;
      return;
    }

    if (s_stepPhase == StepPhase::SETTLING) {
      zeroAllMotorPwm();
      s_telem.drive_active      = true;
      s_telem.target_speed_mm_s = 0;
      const bool quiet = (abs(s_telem.left_vel_mm_s) <= STEP_SETTLE_VEL_MM_S &&
                          abs(s_telem.right_vel_mm_s) <= STEP_SETTLE_VEL_MM_S &&
                          fabsf(gzDps) < STEP_SETTLE_GZ_DPS);
      if (quiet) {
        if (!s_stepQuietActive) {
          s_stepQuietActive  = true;
          s_stepQuietSinceMs = nowMs;
        }
      } else {
        s_stepQuietActive = false;
      }

      const int32_t settleDiff = static_cast<int32_t>(nowMs - s_stepSettleStartMs);
      const uint32_t settleElapsed = (settleDiff > 0) ? static_cast<uint32_t>(settleDiff) : 0UL;
      const bool settleDone = (s_stepQuietActive && elapsedAtLeast(nowMs, s_stepQuietSinceMs, STEP_SETTLE_HOLD_MS));
      const bool settleTimedOut = (settleElapsed >= STEP_SETTLE_TMO_MS);
      if (settleDone || settleTimedOut) {
        float dYaw = 0.0f;
        float dPitch = 0.0f;
        float dRoll = 0.0f;
        bool biasOk = false;
        imuStepFinish(dYaw, dPitch, dRoll, biasOk);

        const float lrDiff = dL - dR;
        const bool slipWarn = (fabsf(lrDiff) > STEP_SLIP_WARN_MM);
        uint8_t flags = 0U;
        if (settleDone && !s_stepTimedOut) flags |= STEP_FLAG_SETTLED;
        if (slipWarn)                      flags |= STEP_FLAG_SLIP_SKEW_WARN;
        if (biasOk)                        flags |= STEP_FLAG_GYRO_BIAS_OK;
        if (s_stepTimedOut || settleTimedOut) flags |= STEP_FLAG_TIMEOUT_STOP;

        s_stepEvent.delta_y_mm_x10       = static_cast<int32_t>(lroundf(avgTraveled * 10.0f));
        s_stepEvent.delta_lr_diff_mm_x10 = static_cast<int16_t>(lroundf(clampFloat(lrDiff * 10.0f, -32768.0f, 32767.0f)));
        s_stepEvent.delta_yaw_deg_x100   = static_cast<int16_t>(lroundf(clampFloat(dYaw * 100.0f, -32768.0f, 32767.0f)));
        s_stepEvent.delta_pitch_deg_x10  = static_cast<int16_t>(lroundf(clampFloat(dPitch * 10.0f, -32768.0f, 32767.0f)));
        s_stepEvent.delta_roll_deg_x10   = static_cast<int16_t>(lroundf(clampFloat(dRoll * 10.0f, -32768.0f, 32767.0f)));
        s_stepEvent.settle_ms            = static_cast<uint16_t>((settleElapsed > 65535UL) ? 65535UL : settleElapsed);
        s_stepEvent.cmd_seq              = s_stepCmdSeq;
        s_stepEvent.status_flags         = flags;
        s_stepEventReady                 = true;

        s_telem.drive_settled  = (settleDone && !s_stepTimedOut);
        s_telem.slip_skew_warn = slipWarn;
        driveStop();
      }
      return;
    }
  }

  // 2. Check max distance stop condition
  if (s_cmdMaxDistMm > 0U) {
    const float avgTraveled = fabsf(
        0.5f * ((s_leftDistFloatMm - s_startLeftDistMm) +
                (s_rightDistFloatMm - s_startRightDistMm)));
    if (avgTraveled >= static_cast<float>(s_cmdMaxDistMm)) {
      driveStop();
      return;
    }
  }

  // 3. Determine target speed per mode
  float baseTargetMmS = 0.0f;
  switch (s_mode) {
    case DRIVE_CRUISE_PID:
      baseTargetMmS = (s_cmdSpeedMmS != 0) ? static_cast<float>(s_cmdSpeedMmS)
                                           : static_cast<float>(s_cfgCruiseMmS);
      break;
    case DRIVE_SLOW_TREE:
      baseTargetMmS = (s_cmdSpeedMmS != 0) ? static_cast<float>(s_cmdSpeedMmS)
                                           : static_cast<float>(DEFAULT_SLOW_TREE_MM_S);
      break;
    case DRIVE_TEST_FWD: {
      const int16_t mag = (s_cmdSpeedMmS != 0) ? abs(s_cmdSpeedMmS)
                                               : static_cast<int16_t>(s_cfgCruiseMmS);
      baseTargetMmS = static_cast<float>(mag);
      break;
    }
    case DRIVE_TEST_REV: {
      const int16_t mag = (s_cmdSpeedMmS != 0) ? abs(s_cmdSpeedMmS)
                                               : static_cast<int16_t>(s_cfgCruiseMmS);
      baseTargetMmS = -static_cast<float>(mag);
      break;
    }
    default:
      driveStop();
      return;
  }

  baseTargetMmS = clampFloat(baseTargetMmS, -MAX_DRIVE_SPEED_MM_S, MAX_DRIVE_SPEED_MM_S);

  // 4. 180-deg curve differential compensation (clockwise track => Left wheel is outer)
  float targetLMmS = baseTargetMmS;
  float targetRMmS = baseTargetMmS;
  const bool useCurveDiff = ((s_cmdFlags & DRIVE_FLAG_USE_IMU_CURVE_DIFF) != 0U);
  if (inCurve180 && useCurveDiff && (s_mode == DRIVE_CRUISE_PID || s_mode == DRIVE_SLOW_TREE)) {
    const float r = s_cfgDiffRatio;
    targetLMmS = baseTargetMmS * ((2.0f * r) / (r + 1.0f));
    targetRMmS = baseTargetMmS * (2.0f / (r + 1.0f));
  }

  // 5. Run 20 ms PID + feedforward and output hard-capped PWM <= 80%
  const float maxCapRatio =
      clampFloat(static_cast<float>(s_cfgMaxPwmPct) / 100.0f, 0.0f, MAX_DRIVE_PWM_RATIO);

  const float pwmCmdL = computeWheelPid(targetLMmS, velLMmS, dtSec, maxCapRatio, s_intL, s_prevErrL);
  const float pwmCmdR = computeWheelPid(targetRMmS, velRMmS, dtSec, maxCapRatio, s_intR, s_prevErrR);

  uint8_t pctL = 0;
  uint8_t pctR = 0;
  applyMotorPwm(PIN_L_RPWM, LEDC_CH_L_RPWM, PIN_L_LPWM, LEDC_CH_L_LPWM, pwmCmdL, s_cfgMaxPwmPct, pctL);
  applyMotorPwm(PIN_R_RPWM, LEDC_CH_R_RPWM, PIN_R_LPWM, LEDC_CH_R_LPWM, pwmCmdR, s_cfgMaxPwmPct, pctR);

  s_telem.target_speed_mm_s = static_cast<uint16_t>(lroundf(fabsf(baseTargetMmS)));
  s_telem.pwm_pct           = (pctL > pctR) ? pctL : pctR;
  s_telem.drive_active      = true;
}

DriveTelemetry driveGetTelemetry() {
  return s_telem;
}
