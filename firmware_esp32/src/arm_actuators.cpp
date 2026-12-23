#include "arm_actuators.h"

#include <Arduino.h>
#include <math.h>

#include "pinout.h"
#include "uart_protocol.h"

namespace {

// Stepper ratios @ 1/16 microstep (200 * 16 = 3200 microsteps/motor rev)
constexpr float BASE_STEPS_PER_DEG = (200.0f * 16.0f * 3.0f) / 360.0f;   // 26.6667 (GT2 1:3)
constexpr float SHLD_STEPS_PER_DEG = (200.0f * 16.0f * 14.0f) / 360.0f;  // 124.4444 (1:14)
constexpr float ELBW_STEPS_PER_DEG = (200.0f * 16.0f * 14.0f) / 360.0f;  // 124.4444 (1:14)

constexpr float BASE_MAX_VEL_SPS   = 3200.0f;
constexpr float SHLD_MAX_VEL_SPS   = 6400.0f;
constexpr float ELBW_MAX_VEL_SPS   = 6400.0f;
constexpr float MIN_START_VEL_SPS  = 120.0f;

// Servo LEDC setup (channel 4 so drive 0..3 stay isolated)
constexpr uint8_t  SERVO_LEDC_RES_BITS = 14;
constexpr uint32_t SERVO_LEDC_MAX_RAW  = (1UL << SERVO_LEDC_RES_BITS) - 1UL;  // 16383
constexpr uint8_t  LEDC_CH_SERVO_GRIP  = 4;
constexpr uint16_t SERVO_MIN_US        = 500U;
constexpr uint16_t SERVO_MAX_US        = 2500U;
constexpr uint32_t SERVO_PERIOD_US     = 20000UL;

constexpr uint8_t  GRIP_DEFAULT_OPEN_DEG  = 25U;
constexpr uint8_t  GRIP_DEFAULT_CLOSE_DEG = 105U;

// Z +25 mm vertical unhook lift (FK -> z + dz -> 2-branch IK)
constexpr uint32_t GRIP_CLOSE_SETTLE_MS   = 350UL;
constexpr float    LIFT_Z_CANDIDATES_MM[] = { ARM_LIFT_Z_MM, 20.0f, 15.0f };

// KW12-3 2-stage homing constants (Elbow -1 -> Shoulder +1 -> Base -1)
constexpr int8_t   HOME_DIR[ARM_JOINT_COUNT]        = { -1, +1, -1 };
constexpr float    HOME_REF_DEG[ARM_JOINT_COUNT]    = { HOME_BASE_DEG, HOME_SHLD_DEG, HOME_ELBW_DEG };
constexpr float    HOME_SEARCH_DEG[ARM_JOINT_COUNT] = { 400.0f, 220.0f, 220.0f };
constexpr uint16_t HOME_FAST_SPEED_PCT              = 35U;
constexpr uint16_t HOME_BACKOFF_SPEED_PCT           = 25U;
constexpr uint16_t HOME_SLOW_SPEED_PCT              = 15U;
constexpr float    HOME_BACKOFF_DEG                 = 3.0f;

struct StepAxis {
  uint8_t  stepPin;
  uint8_t  dirPin;
  float    stepsPerDeg;
  float    maxVelCap;
  float    softMinDeg;
  float    softMaxDeg;
  int32_t  currentSteps;
  int32_t  targetSteps;
  float    velSps;
  float    maxVelSps;
  float    accelSps2;
  uint32_t lastStepUs;
  uint32_t lastVelCalcUs;
  int8_t   lastDir;
};

StepAxis s_axes[ARM_JOINT_COUNT] = {
    {PIN_BASE_STEP, PIN_BASE_DIR, BASE_STEPS_PER_DEG, BASE_MAX_VEL_SPS, BASE_SOFT_MIN_DEG, BASE_SOFT_MAX_DEG, 0, 0, 0.0f, 1600.0f, 6400.0f, 0, 0, 1},
    {PIN_SHLD_STEP, PIN_SHLD_DIR, SHLD_STEPS_PER_DEG, SHLD_MAX_VEL_SPS, SHLD_SOFT_MIN_DEG, SHLD_SOFT_MAX_DEG, 0, 0, 0.0f, 3200.0f, 12800.0f, 0, 0, 1},
    {PIN_ELBW_STEP, PIN_ELBW_DIR, ELBW_STEPS_PER_DEG, ELBW_MAX_VEL_SPS, ELBW_SOFT_MIN_DEG, ELBW_SOFT_MAX_DEG, 0, 0, 0.0f, 3200.0f, 12800.0f, 0, 0, 1},
};

bool s_stepEnabled = false;

enum class GripLiftState : uint8_t {
  IDLE = 0,
  WAIT_GRIP_CLOSE,
  LIFTING_Z_25MM
};

GripLiftState s_gripLiftState    = GripLiftState::IDLE;
uint32_t      s_gripStateStartMs = 0;

enum class HomingStage : uint8_t {
  IDLE = 0,
  SEEK_FAST,
  BACKOFF,
  SEEK_SLOW,
  CLEARANCE
};

HomingStage s_homingStage        = HomingStage::IDLE;
uint8_t     s_homeQueue[3]       = { ARM_JOINT_ELBW, ARM_JOINT_SHLD, ARM_JOINT_BASE };
uint8_t     s_homeQueueLen       = 0;
uint8_t     s_homeQueueIdx       = 0;
bool        s_homeFoldAfter      = false;
uint32_t    s_homeStageStartMs   = 0;
uint8_t     s_homedAxisMask      = 0U;
bool        s_homeTimeoutErr     = false;

float clampFloat(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

void writeServoAngle(uint8_t pin, uint8_t ledcCh, uint8_t angleDeg) {
  const uint8_t clampedDeg = (angleDeg <= 180U) ? angleDeg : 180U;
  const uint32_t pulseUs = SERVO_MIN_US +
      (static_cast<uint32_t>(clampedDeg) * (SERVO_MAX_US - SERVO_MIN_US)) / 180UL;
  const uint32_t duty = (pulseUs * SERVO_LEDC_MAX_RAW) / SERVO_PERIOD_US;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  (void)ledcCh;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(ledcCh, duty);
#endif
}

void setStepperEnabled(bool en) {
  s_stepEnabled = en;
  digitalWrite(PIN_STEP_EN, en ? LOW : HIGH);
}

void configureAxisSpeed(uint8_t idx, uint16_t speedPct) {
  StepAxis& ax = s_axes[idx];
  const float pct = clampFloat(static_cast<float>(speedPct), 10.0f, 100.0f) / 100.0f;
  ax.maxVelSps     = ax.maxVelCap * pct;
  ax.accelSps2     = ax.maxVelSps * 4.0f;
  ax.lastVelCalcUs = micros();
}

void setAxisTargetDeg(uint8_t idx, float deg, uint16_t speedPct) {
  StepAxis& ax = s_axes[idx];
  const float clampedDeg = clampFloat(deg, ax.softMinDeg, ax.softMaxDeg);
  ax.targetSteps = static_cast<int32_t>(lroundf(clampedDeg * ax.stepsPerDeg));
  configureAxisSpeed(idx, speedPct);
}

void setAxisRelativeDeg(uint8_t idx, float deltaDeg, uint16_t speedPct) {
  StepAxis& ax = s_axes[idx];
  const int32_t deltaSteps = static_cast<int32_t>(lroundf(deltaDeg * ax.stepsPerDeg));
  ax.targetSteps = ax.currentSteps + deltaSteps;
  configureAxisSpeed(idx, speedPct);
}

void stopAxisImmediate(uint8_t idx) {
  s_axes[idx].targetSteps = s_axes[idx].currentSteps;
  s_axes[idx].velSps      = 0.0f;
}

void triggerLift25Mm() {
  const float curShDeg = static_cast<float>(s_axes[1].currentSteps) / s_axes[1].stepsPerDeg;
  const float curElDeg = static_cast<float>(s_axes[2].currentSteps) / s_axes[2].stepsPerDeg;
  const float radSh = curShDeg * (static_cast<float>(M_PI) / 180.0f);
  const float radEl = curElDeg * (static_cast<float>(M_PI) / 180.0f);

  const float curRw = ARM_L1_MM * cosf(radSh) + ARM_L2_MM * cosf(radEl);
  const float curZw = ARM_L1_MM * sinf(radSh) + ARM_L2_MM * sinf(radEl);
  const float dMin  = fabsf(ARM_L1_MM - ARM_L2_MM);

  bool  found  = false;
  float bestSh = curShDeg;
  float bestEl = curElDeg;
  const float curBaseDeg = static_cast<float>(s_axes[0].currentSteps) / s_axes[0].stepsPerDeg;

  for (size_t k = 0; k < sizeof(LIFT_Z_CANDIDATES_MM) / sizeof(LIFT_Z_CANDIDATES_MM[0]); ++k) {
    const float zw = curZw + LIFT_Z_CANDIDATES_MM[k];
    const float dw = hypotf(curRw, zw);
    if (curRw <= 0.0f || dw > ARM_RW_MAX_MM || dw < dMin + 1.0e-3f) {
      continue;
    }

    const float phi = atan2f(zw, curRw);
    const float cosPsi = clampFloat(
        (ARM_L1_MM * ARM_L1_MM + dw * dw - ARM_L2_MM * ARM_L2_MM) / (2.0f * ARM_L1_MM * dw),
        -1.0f,
        1.0f);
    const float psi = acosf(cosPsi);

    float bestCost = 1.0e9f;
    for (int branch = 0; branch < 2; ++branch) {
      const float sign = (branch == 0) ? 1.0f : -1.0f;
      const float tsRad = phi + sign * psi;
      const float tsDeg = tsRad * (180.0f / static_cast<float>(M_PI));
      const float re = ARM_L1_MM * cosf(tsRad);
      const float ze = ARM_L1_MM * sinf(tsRad);
      const float tfDeg = atan2f(zw - ze, curRw - re) * (180.0f / static_cast<float>(M_PI));
      if (!armCheckSoftLimits(curBaseDeg, tsDeg, tfDeg)) {
        continue;
      }
      const float cost = fabsf(tsDeg - curShDeg) + fabsf(tfDeg - curElDeg);
      if (cost < bestCost) {
        bestCost = cost;
        bestSh   = tsDeg;
        bestEl   = tfDeg;
        found    = true;
      }
    }
    if (found) {
      break;
    }
  }

  // Hold base steady during vertical unhook lift
  s_axes[0].targetSteps = s_axes[0].currentSteps;
  if (!found) {
    // Stay safe in place rather than pulling horizontally or moving downward
    stopAxisImmediate(1);
    stopAxisImmediate(2);
    return;
  }

  setStepperEnabled(true);
  setAxisTargetDeg(1, bestSh, 60U);
  setAxisTargetDeg(2, bestEl, 60U);
}

void startCurrentHomingAxis(uint32_t nowMs) {
  const uint8_t axIdx = s_homeQueue[s_homeQueueIdx];
  setStepperEnabled(true);
  for (uint8_t i = 0; i < ARM_JOINT_COUNT; ++i) {
    stopAxisImmediate(i);
  }

  s_homeStageStartMs = nowMs;
  if (sensorsArmIsLimitTriggered(static_cast<ArmJointIndex>(axIdx))) {
    // Already resting on switch -> back off first before slow edge seek
    s_homingStage = HomingStage::BACKOFF;
    setAxisRelativeDeg(
        axIdx,
        -static_cast<float>(HOME_DIR[axIdx]) * HOME_BACKOFF_DEG,
        HOME_BACKOFF_SPEED_PCT);
  } else {
    s_homingStage = HomingStage::SEEK_FAST;
    setAxisRelativeDeg(
        axIdx,
        static_cast<float>(HOME_DIR[axIdx]) * HOME_SEARCH_DEG[axIdx],
        HOME_FAST_SPEED_PCT);
  }
}

void finishAxisHomedAndAdvance(uint8_t axIdx, uint32_t nowMs) {
  StepAxis& ax = s_axes[axIdx];
  ax.currentSteps = static_cast<int32_t>(lroundf(HOME_REF_DEG[axIdx] * ax.stepsPerDeg));
  ax.targetSteps  = ax.currentSteps;
  ax.velSps       = 0.0f;

  s_homedAxisMask |= static_cast<uint8_t>(1U << axIdx);
  ++s_homeQueueIdx;

  if (s_homeQueueIdx < s_homeQueueLen) {
    // After homing Elbow (-110 deg), move it to clearance (0 deg) before seeking Shoulder (+135 deg)
    // to avoid sweeping through tf - ts = -180 deg (Link1-Link2 self-collision).
    if (axIdx == ARM_JOINT_ELBW && s_homeQueue[s_homeQueueIdx] == ARM_JOINT_SHLD) {
      s_homingStage      = HomingStage::CLEARANCE;
      s_homeStageStartMs = nowMs;
      setAxisTargetDeg(ARM_JOINT_ELBW, HOME_ELBW_CLEARANCE_DEG, 40U);
      return;
    }
    startCurrentHomingAxis(nowMs);
    return;
  }

  s_homingStage = HomingStage::IDLE;
  if (s_homeFoldAfter) {
    armMoveToAngles(SAFE_FOLD_BASE_DEG, SAFE_FOLD_SHLD_DEG, SAFE_FOLD_ELBW_DEG, 50U, false);
  }
}

}  // namespace

void armActuatorsInit() {
  pinMode(PIN_STEP_EN, OUTPUT);
  setStepperEnabled(false);  // HIGH = disabled until homing or move command

  for (uint8_t i = 0; i < ARM_JOINT_COUNT; ++i) {
    pinMode(s_axes[i].stepPin, OUTPUT);
    pinMode(s_axes[i].dirPin, OUTPUT);
    digitalWrite(s_axes[i].stepPin, LOW);
    digitalWrite(s_axes[i].dirPin, LOW);
    s_axes[i].currentSteps  = 0;
    s_axes[i].targetSteps   = 0;
    s_axes[i].velSps        = 0.0f;
    s_axes[i].lastStepUs    = micros();
    s_axes[i].lastVelCalcUs = micros();
  }

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(PIN_SERVO_GRIP, SERVO_PWM_FREQ_HZ, SERVO_LEDC_RES_BITS);
#else
  ledcSetup(LEDC_CH_SERVO_GRIP, SERVO_PWM_FREQ_HZ, SERVO_LEDC_RES_BITS);
  ledcAttachPin(PIN_SERVO_GRIP, LEDC_CH_SERVO_GRIP);
#endif

  // Safe initial servo pose: gripper open
  writeServoAngle(PIN_SERVO_GRIP, LEDC_CH_SERVO_GRIP, GRIP_DEFAULT_OPEN_DEG);

  s_gripLiftState  = GripLiftState::IDLE;
  s_homingStage    = HomingStage::IDLE;
  s_homedAxisMask  = 0U;
  s_homeTimeoutErr = false;
}

float armComputeElbowInteriorDeg(float shDeg, float elDeg) {
  float diff = fmodf(elDeg - shDeg + 180.0f, 360.0f);
  if (diff < 0.0f) {
    diff += 360.0f;
  }
  diff = fabsf(diff - 180.0f);
  return 180.0f - diff;
}

bool armCheckSoftLimits(float baseDeg, float shDeg, float elDeg) {
  if (baseDeg < BASE_SOFT_MIN_DEG || baseDeg > BASE_SOFT_MAX_DEG) return false;
  if (shDeg < SHLD_SOFT_MIN_DEG || shDeg > SHLD_SOFT_MAX_DEG) return false;
  if (elDeg < ELBW_SOFT_MIN_DEG || elDeg > ELBW_SOFT_MAX_DEG) return false;
  const float elInter = armComputeElbowInteriorDeg(shDeg, elDeg);
  if (elInter < ELBW_INTERIOR_MIN_DEG || elInter > ELBW_INTERIOR_MAX_DEG) return false;
  return true;
}

bool armMoveToAngles(
    float baseDeg,
    float shDeg,
    float elDeg,
    uint16_t speedPct,
    bool estopLatched) {
  if (estopLatched || armIsHoming()) {
    return false;
  }
  if (!armCheckSoftLimits(baseDeg, shDeg, elDeg)) {
    return false;
  }
  // Safety rule: do not rotate base yaw until Z +25 mm unhook lift finishes
  if (s_gripLiftState != GripLiftState::IDLE) {
    return false;
  }

  setStepperEnabled(true);
  setAxisTargetDeg(0, baseDeg, speedPct);
  setAxisTargetDeg(1, shDeg, speedPct);
  setAxisTargetDeg(2, elDeg, speedPct);
  return true;
}

bool armStartHoming(uint8_t action, bool estopLatched) {
  if (estopLatched) {
    return false;
  }

  if (action == FOLD_ONLY) {
    if (armIsHoming()) {
      return false;
    }
    s_gripLiftState = GripLiftState::IDLE;
    return armMoveToAngles(SAFE_FOLD_BASE_DEG, SAFE_FOLD_SHLD_DEG, SAFE_FOLD_ELBW_DEG, 50U, false);
  }

  switch (action) {
    case HOME_ALL_AND_FOLD:
      s_homeQueue[0]  = ARM_JOINT_ELBW;
      s_homeQueue[1]  = ARM_JOINT_SHLD;
      s_homeQueue[2]  = ARM_JOINT_BASE;
      s_homeQueueLen  = 3U;
      s_homeFoldAfter = true;
      break;
    case HOME_BASE_ONLY:
      s_homeQueue[0]  = ARM_JOINT_BASE;
      s_homeQueueLen  = 1U;
      s_homeFoldAfter = false;
      break;
    case HOME_SHLD_ONLY:
      s_homeQueue[0]  = ARM_JOINT_SHLD;
      s_homeQueueLen  = 1U;
      s_homeFoldAfter = false;
      break;
    case HOME_ELBW_ONLY:
      s_homeQueue[0]  = ARM_JOINT_ELBW;
      s_homeQueueLen  = 1U;
      s_homeFoldAfter = false;
      break;
    default:
      return false;
  }

  s_gripLiftState  = GripLiftState::IDLE;
  s_homeTimeoutErr = false;
  s_homeQueueIdx   = 0U;
  startCurrentHomingAxis(millis());
  return true;
}

bool armCommandGripper(uint8_t action, uint8_t angleDeg, bool estopLatched) {
  if (estopLatched || armIsHoming()) {
    return false;
  }

  if (action == GRIP_OPEN) {
    s_gripLiftState = GripLiftState::IDLE;
    const uint8_t targetAngle = (angleDeg > 0U && angleDeg <= 180U) ? angleDeg : GRIP_DEFAULT_OPEN_DEG;
    writeServoAngle(PIN_SERVO_GRIP, LEDC_CH_SERVO_GRIP, targetAngle);
    return true;
  }

  if (action == GRIP_CLOSE) {
    s_gripLiftState = GripLiftState::IDLE;
    const uint8_t targetAngle = (angleDeg > 0U && angleDeg <= 180U) ? angleDeg : GRIP_DEFAULT_CLOSE_DEG;
    writeServoAngle(PIN_SERVO_GRIP, LEDC_CH_SERVO_GRIP, targetAngle);
    return true;
  }

  if (action == GRIP_CLOSE_AND_LIFT_25MM) {
    const uint8_t targetAngle = (angleDeg > 0U && angleDeg <= 180U) ? angleDeg : GRIP_DEFAULT_CLOSE_DEG;
    writeServoAngle(PIN_SERVO_GRIP, LEDC_CH_SERVO_GRIP, targetAngle);
    s_gripLiftState    = GripLiftState::WAIT_GRIP_CLOSE;
    s_gripStateStartMs = millis();
    return true;
  }

  return false;
}

void armEmergencyStop() {
  setStepperEnabled(false);
  s_gripLiftState = GripLiftState::IDLE;
  s_homingStage   = HomingStage::IDLE;
  for (uint8_t i = 0; i < ARM_JOINT_COUNT; ++i) {
    stopAxisImmediate(i);
  }
}

void armClearHomeError() {
  s_homeTimeoutErr = false;
}

void armStepTick(bool estopLatched) {
  if (estopLatched) {
    if (s_stepEnabled) {
      armEmergencyStop();
    }
    return;
  }
  if (!s_stepEnabled) {
    return;
  }

  const uint32_t nowUs = micros();

  for (uint8_t i = 0; i < ARM_JOINT_COUNT; ++i) {
    StepAxis& ax = s_axes[i];
    const int32_t diff = ax.targetSteps - ax.currentSteps;
    if (diff == 0) {
      ax.velSps        = 0.0f;
      ax.lastVelCalcUs = nowUs;
      continue;
    }

    const int8_t dirSign = (diff > 0) ? 1 : -1;
    // Hardware limit guard inside high-rate stepper loop when driving toward home endstop
    if (dirSign == HOME_DIR[i] &&
        sensorsArmIsLimitTriggered(static_cast<ArmJointIndex>(i))) {
      const bool homingThisAxis =
          (s_homingStage == HomingStage::SEEK_FAST || s_homingStage == HomingStage::SEEK_SLOW) &&
          (s_homeQueue[s_homeQueueIdx] == i);
      if (homingThisAxis || sensorsArmGetState().limit_ever_closed[i]) {
        ax.velSps        = 0.0f;
        ax.lastVelCalcUs = nowUs;
        continue;
      }
    }

    const float distAbs = static_cast<float>(abs(diff));

    float dtSec = static_cast<float>(nowUs - ax.lastVelCalcUs) * 1.0e-6f;
    if (dtSec > 0.05f) {
      dtSec = 0.001f;
    }
    ax.lastVelCalcUs = nowUs;

    // Trapezoidal velocity ramp with braking distance check
    const float stopDist = (ax.velSps * ax.velSps) / (2.0f * ax.accelSps2);
    if (distAbs > stopDist + 1.0f) {
      ax.velSps += ax.accelSps2 * dtSec;
      if (ax.velSps > ax.maxVelSps) {
        ax.velSps = ax.maxVelSps;
      }
    } else {
      ax.velSps -= ax.accelSps2 * dtSec;
      if (ax.velSps < MIN_START_VEL_SPS) {
        ax.velSps = MIN_START_VEL_SPS;
      }
    }
    if (ax.velSps < MIN_START_VEL_SPS) {
      ax.velSps = MIN_START_VEL_SPS;
    }

    const uint32_t intervalUs = static_cast<uint32_t>(1000000.0f / ax.velSps);
    if (nowUs - ax.lastStepUs >= intervalUs) {
      ax.lastStepUs = nowUs;
      if (dirSign != ax.lastDir) {
        ax.lastDir = dirSign;
        digitalWrite(ax.dirPin, (dirSign > 0) ? HIGH : LOW);
        delayMicroseconds(1);  // DRV8825 DIR setup >= 650 ns
      } else {
        digitalWrite(ax.dirPin, (dirSign > 0) ? HIGH : LOW);
      }
      digitalWrite(ax.stepPin, HIGH);
      delayMicroseconds(2);    // DRV8825 t_WH(STEP) >= 1.9 us
      digitalWrite(ax.stepPin, LOW);

      ax.currentSteps += dirSign;
    }
  }
}

void armActuatorsUpdate(uint32_t nowMs, const ArmSensorState& sensors, bool estopLatched) {
  if (estopLatched) {
    armEmergencyStop();
    return;
  }

  // 1. Non-blocking 2-stage KW12-3 homing FSM
  if (s_homingStage != HomingStage::IDLE) {
    const uint8_t axIdx = s_homeQueue[s_homeQueueIdx];
    const bool trig     = sensors.limit_triggered[axIdx];

    if (nowMs - s_homeStageStartMs >= HOME_AXIS_TIMEOUT_MS) {
      armEmergencyStop();
      s_homeTimeoutErr = true;
      return;
    }

    if (s_homingStage == HomingStage::SEEK_FAST) {
      if (trig) {
        stopAxisImmediate(axIdx);
        s_homingStage      = HomingStage::BACKOFF;
        s_homeStageStartMs = nowMs;
        setAxisRelativeDeg(
            axIdx,
            -static_cast<float>(HOME_DIR[axIdx]) * HOME_BACKOFF_DEG,
            HOME_BACKOFF_SPEED_PCT);
      } else if (s_axes[axIdx].currentSteps == s_axes[axIdx].targetSteps) {
        armEmergencyStop();
        s_homeTimeoutErr = true;
      }
    } else if (s_homingStage == HomingStage::BACKOFF) {
      if (s_axes[axIdx].currentSteps == s_axes[axIdx].targetSteps) {
        if (!trig) {
          s_homingStage      = HomingStage::SEEK_SLOW;
          s_homeStageStartMs = nowMs;
          setAxisRelativeDeg(
              axIdx,
              static_cast<float>(HOME_DIR[axIdx]) * (HOME_BACKOFF_DEG * 3.0f),
              HOME_SLOW_SPEED_PCT);
        } else {
          // Creep back further until switch releases (or axis timeout fires if unplugged)
          setAxisRelativeDeg(
              axIdx,
              -static_cast<float>(HOME_DIR[axIdx]) * 1.0f,
              HOME_SLOW_SPEED_PCT);
        }
      }
    } else if (s_homingStage == HomingStage::SEEK_SLOW) {
      if (trig) {
        finishAxisHomedAndAdvance(axIdx, nowMs);
      } else if (s_axes[axIdx].currentSteps == s_axes[axIdx].targetSteps) {
        armEmergencyStop();
        s_homeTimeoutErr = true;
      }
    } else if (s_homingStage == HomingStage::CLEARANCE) {
      if (s_axes[ARM_JOINT_ELBW].currentSteps == s_axes[ARM_JOINT_ELBW].targetSteps) {
        startCurrentHomingAxis(nowMs);
      }
    }
    return;
  }

  // 2. Endstop protection during normal moves (halt motion toward triggered connected switch)
  if (s_stepEnabled) {
    for (uint8_t i = 0; i < ARM_JOINT_COUNT; ++i) {
      if (sensors.limit_triggered[i] && sensors.limit_ever_closed[i]) {
        const int32_t diff = s_axes[i].targetSteps - s_axes[i].currentSteps;
        if ((HOME_DIR[i] < 0 && diff < 0) || (HOME_DIR[i] > 0 && diff > 0)) {
          stopAxisImmediate(i);
        }
      }
    }
  }

  // 3. Safe unhook state machine: wait grip close -> lift +25 mm Z
  if (s_gripLiftState == GripLiftState::WAIT_GRIP_CLOSE) {
    if (nowMs - s_gripStateStartMs >= GRIP_CLOSE_SETTLE_MS) {
      s_gripLiftState = GripLiftState::LIFTING_Z_25MM;
      triggerLift25Mm();
    }
  } else if (s_gripLiftState == GripLiftState::LIFTING_Z_25MM) {
    if (!armIsMoving()) {
      s_gripLiftState = GripLiftState::IDLE;
    }
  }
}

void armGetCurrentAnglesDeg(float* baseDeg, float* shDeg, float* elDeg) {
  if (baseDeg != nullptr) *baseDeg = static_cast<float>(s_axes[0].currentSteps) / s_axes[0].stepsPerDeg;
  if (shDeg != nullptr)   *shDeg   = static_cast<float>(s_axes[1].currentSteps) / s_axes[1].stepsPerDeg;
  if (elDeg != nullptr)   *elDeg   = static_cast<float>(s_axes[2].currentSteps) / s_axes[2].stepsPerDeg;
}

bool armIsMoving() {
  for (uint8_t i = 0; i < ARM_JOINT_COUNT; ++i) {
    if (s_axes[i].currentSteps != s_axes[i].targetSteps) {
      return true;
    }
  }
  return false;
}

bool armIsLiftInProgress() {
  return s_gripLiftState != GripLiftState::IDLE;
}

bool armIsHoming() {
  return s_homingStage != HomingStage::IDLE;
}

bool armIsHomed() {
  return (s_homedAxisMask & 0x07U) == 0x07U;
}

uint8_t armGetHomeErrMask() {
  return s_homeTimeoutErr ? HW_ERR_HOME_TIMEOUT : HW_ERR_NONE;
}
