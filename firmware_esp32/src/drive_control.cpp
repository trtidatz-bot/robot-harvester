#include "drive_control.h"

#include <Arduino.h>
#include <math.h>

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
#include <driver/pulse_cnt.h>
#else
#include <driver/pcnt.h>
#endif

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

constexpr uint16_t DEFAULT_SLOW_QR_MM_S = 150U;
constexpr float    PID_KP               = 0.00065f;
constexpr float    PID_KI               = 0.00120f;
constexpr float    PID_KD               = 0.00004f;
constexpr float    PID_INT_MAX          = 0.25f;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
pcnt_unit_handle_t s_pcntLeft  = nullptr;
pcnt_unit_handle_t s_pcntRight = nullptr;
#endif

// Configurable drive parameters (from CMD_SET_SPEED_CFG)
uint16_t s_cfgCruiseMmS   = 350U;
uint8_t  s_cfgMaxPwmPct   = 75U;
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
  const float clamped = clampFloat(signedRatio, -hardCap, hardCap);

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
  s_telem        = DriveTelemetry{};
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
  s_mode         = mode;
  s_cmdSpeedMmS  = speedMmS;
  s_cmdMaxDistMm = maxDistMm;
  s_cmdFlags     = flags;
  s_driveActive  = true;

  s_startLeftDistMm  = s_leftDistFloatMm;
  s_startRightDistMm = s_rightDistFloatMm;
  resetPidState();
}

void driveStop() {
  s_mode                   = DRIVE_STOP;
  s_cmdSpeedMmS            = 0;
  s_cmdMaxDistMm           = 0;
  s_driveActive            = false;
  s_telem.drive_active     = false;
  s_telem.target_speed_mm_s = 0;
  resetPidState();
  zeroAllMotorPwm();
}

void driveEmergencyStop() {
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

void driveControlUpdate(uint32_t nowMs, bool inCurve180, bool estopLatched) {
  if (estopLatched) {
    if (s_driveActive || s_telem.pwm_pct > 0U) {
      driveEmergencyStop();
    }
    // Still keep encoder odometry updating at 20 ms even when stopped
  }

  if (nowMs - s_lastUpdateMs < DRIVE_PID_PERIOD_MS) {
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
    return;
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
    case DRIVE_SLOW_QR:
      baseTargetMmS = (s_cmdSpeedMmS != 0) ? static_cast<float>(s_cmdSpeedMmS)
                                           : static_cast<float>(DEFAULT_SLOW_QR_MM_S);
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
  const bool useCurveDiff = ((s_cmdFlags & DRIVE_FLAG_USE_IMU_CURVE_DIFF) != 0U) ||
                            (s_mode == DRIVE_CRUISE_PID);
  if (inCurve180 && useCurveDiff && (s_mode == DRIVE_CRUISE_PID || s_mode == DRIVE_SLOW_QR)) {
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
