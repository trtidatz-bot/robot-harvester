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

constexpr uint8_t  GRIP_MIN_ANGLE_DEG      = 15U;
constexpr uint8_t  GRIP_MAX_ANGLE_DEG      = 160U;
constexpr uint8_t  GRIP_DEFAULT_OPEN_DEG   = 25U;
constexpr uint8_t  GRIP_DEFAULT_CLOSE_DEG  = 105U;
constexpr uint8_t  GRIP_RAMP_STEP_DEG      = 3U;      // 3 deg / 20 ms (~150 deg/s)
constexpr uint32_t GRIP_RAMP_PERIOD_MS     = 20UL;
constexpr uint32_t GRIP_HOLD_PEAK_CLOSE_MS = 150UL;
constexpr uint32_t GRIP_HOLD_PEAK_RELAX_MS = 250UL;
constexpr uint8_t  GRIP_RELAX_BACKOFF_DEG  = 5U;
constexpr uint32_t GRIP_HOLD_MAX_MS        = 10000UL; // Cut PWM duty=0 coast after 10s

// Linear interpolation constants (0x44 CMD_ARM_LINEAR, Base locked)
constexpr uint8_t  MAX_LINEAR_WAYPOINTS    = 32U;
constexpr float    LIN_MIN_DIST_MM         = 0.5f;
constexpr float    LIN_MAX_DIST_MM         = 250.0f;
constexpr float    LIN_DEFAULT_SPEED_MM_S  = 80.0f;
constexpr float    LIN_MIN_SPEED_MM_S      = 20.0f;
constexpr float    LIN_MAX_SPEED_MM_S      = 250.0f;
constexpr float    LIN_DEFAULT_STEP_MM     = 4.0f;
constexpr float    LIN_MIN_STEP_MM         = 2.0f;
constexpr float    LIN_MAX_STEP_MM         = 20.0f;
constexpr float    LIN_RW_MIN_SAFE_MM      = 15.0f;
constexpr float    LIN_DW_MIN_SAFE_MM      = ARM_DW_MIN_MM;  // |600 - 300| + 1 = 301 mm
constexpr float    LIN_MAX_JOINT_JUMP_DEG  = 12.0f;   // Anti-singularity jump guard
constexpr float    LIN_BRANCH_EPS          = 0.05f;
constexpr float    LIN_MIN_VEL_SPS         = 160.0f;
constexpr float    LIN_ACCEL_MULT          = 4.0f;

// Z +25 mm vertical unhook lift fallback candidates
constexpr float    LIFT_Z_CANDIDATES_MM[] = { ARM_LIFT_Z_MM, 20.0f, 15.0f };

// KW12-3 2-stage homing constants (Elbow -1 -> Shoulder +1 -> Base -1)
constexpr int8_t   HOME_DIR[ARM_JOINT_COUNT]        = { -1, +1, -1 };
constexpr float    HOME_REF_DEG[ARM_JOINT_COUNT]    = { HOME_BASE_DEG, HOME_SHLD_DEG, HOME_ELBW_DEG };
constexpr float    HOME_SEARCH_DEG[ARM_JOINT_COUNT] = { 400.0f, 220.0f, 220.0f };
constexpr uint16_t HOME_FAST_SPEED_PCT              = 35U;
constexpr uint16_t HOME_BACKOFF_SPEED_PCT           = 25U;
constexpr uint16_t HOME_SLOW_SPEED_PCT              = 15U;
constexpr float    HOME_BACKOFF_DEG                 = 3.0f;

constexpr uint8_t  DONE_QUEUE_CAP = 8U;

struct StepAxis {
  uint8_t  stepPin;
  uint8_t  dirPin;
  bool     dirInvert;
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
    {PIN_BASE_STEP, PIN_BASE_DIR, BASE_DIR_INVERT, BASE_STEPS_PER_DEG, BASE_MAX_VEL_SPS, BASE_SOFT_MIN_DEG, BASE_SOFT_MAX_DEG, 0, 0, 0.0f, 1600.0f, 6400.0f, 0, 0, 1},
    {PIN_SHLD_STEP, PIN_SHLD_DIR, SHLD_DIR_INVERT, SHLD_STEPS_PER_DEG, SHLD_MAX_VEL_SPS, SHLD_SOFT_MIN_DEG, SHLD_SOFT_MAX_DEG, 0, 0, 0.0f, 3200.0f, 12800.0f, 0, 0, 1},
    {PIN_ELBW_STEP, PIN_ELBW_DIR, ELBW_DIR_INVERT, ELBW_STEPS_PER_DEG, ELBW_MAX_VEL_SPS, ELBW_SOFT_MIN_DEG, ELBW_SOFT_MAX_DEG, 0, 0, 0.0f, 3200.0f, 12800.0f, 0, 0, 1},
};

bool s_stepEnabled = false;

// Active command tracking for 0x25 MSG_ARM_DONE
bool     s_armCmdActive   = false;
uint8_t  s_armCmdSeq      = 0;
uint8_t  s_armCmdType     = 0;
uint32_t s_armCmdStartMs  = 0;

bool     s_gripCmdActive  = false;
uint8_t  s_gripCmdSeq     = 0;
uint8_t  s_gripCmdType    = 0;
uint32_t s_gripCmdStartMs = 0;

// Small FIFO ring buffer for ArmDoneEvents
ArmDoneEvent s_doneQueue[DONE_QUEUE_CAP]{};
uint8_t      s_doneHead  = 0;
uint8_t      s_doneTail  = 0;
uint8_t      s_doneCount = 0;

// Gripper non-blocking state machine
enum class GripState : uint8_t {
  IDLE = 0,
  RAMP_OPEN,
  RAMP_CLOSE,
  HOLD_PEAK,
  RELAXED_HOLD,
  COAST_OFF
};

GripState s_gripState           = GripState::IDLE;
uint8_t   s_gripCurrentDeg      = GRIP_DEFAULT_OPEN_DEG;
uint8_t   s_gripTargetDeg       = GRIP_DEFAULT_OPEN_DEG;
uint8_t   s_gripActiveAction    = GRIP_OPEN;
bool      s_gripRelaxPending    = false;
bool      s_gripLiftAfterHold   = false;
uint32_t  s_gripLastRampMs      = 0;
uint32_t  s_gripHoldStartMs     = 0;
uint32_t  s_gripRelaxHoldStart  = 0;

enum class GripLiftState : uint8_t {
  IDLE = 0,
  WAIT_GRIP_CLOSE,
  LIFTING_Z_25MM
};

GripLiftState s_gripLiftState = GripLiftState::IDLE;

// Homing state machine (with explicit FOLDING stage)
enum class HomingStage : uint8_t {
  IDLE = 0,
  SEEK_FAST,
  BACKOFF,
  SEEK_SLOW,
  CLEARANCE,
  FOLDING
};

HomingStage s_homingStage      = HomingStage::IDLE;
uint8_t     s_homeQueue[3]     = { ARM_JOINT_ELBW, ARM_JOINT_SHLD, ARM_JOINT_BASE };
uint8_t     s_homeQueueLen     = 0;
uint8_t     s_homeQueueIdx     = 0;
bool        s_homeFoldAfter    = false;
uint32_t    s_homeStageStartMs = 0;
uint8_t     s_homedAxisMask    = 0U;
bool        s_homeTimeoutErr   = false;

// Pre-validated linear path state (0x44 CMD_ARM_LINEAR, 0 trig inside armStepTick)
bool     s_linActive                            = false;
uint8_t  s_linCount                             = 0;
int32_t  s_linWaypoints[MAX_LINEAR_WAYPOINTS][2]{};  // [shSteps, elSteps]
int32_t  s_linStartSteps[2]                     = {0, 0};
uint32_t s_linSegCumMaster[MAX_LINEAR_WAYPOINTS]{};
uint32_t s_linTotalMasterSteps                  = 0;
uint32_t s_linMasterDone                        = 0;
uint8_t  s_linSegIdx                            = 0;
float    s_linMasterVelSps                      = 0.0f;
float    s_linMasterMaxVelSps                   = 0.0f;
float    s_linMasterAccelSps2                   = 0.0f;
uint32_t s_linLastStepUs                        = 0;
uint32_t s_linLastVelCalcUs                     = 0;

float clampFloat(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

uint8_t clampGripAngle(uint8_t req, uint8_t fallback) {
  const uint8_t val = (req > 0U && req <= 180U) ? req : fallback;
  if (val < GRIP_MIN_ANGLE_DEG) return GRIP_MIN_ANGLE_DEG;
  if (val > GRIP_MAX_ANGLE_DEG) return GRIP_MAX_ANGLE_DEG;
  return val;
}

void pushDoneEvent(uint8_t seq, uint8_t cmdType, uint32_t startMs, uint8_t statusFlags) {
  float b = 0.0f, s = 0.0f, e = 0.0f;
  armGetCurrentAnglesDeg(&b, &s, &e);
  const uint32_t elapsed = millis() - startMs;

  if (s_doneCount >= DONE_QUEUE_CAP) {
    // Overwrite oldest to keep most recent completion status
    s_doneHead = static_cast<uint8_t>((s_doneHead + 1U) % DONE_QUEUE_CAP);
    --s_doneCount;
  }
  ArmDoneEvent& ev = s_doneQueue[s_doneTail];
  ev.cmd_seq        = seq;
  ev.cmd_type       = cmdType;
  ev.base_deg       = b;
  ev.sh_deg         = s;
  ev.el_deg         = e;
  ev.duration_ms    = static_cast<uint16_t>((elapsed > 65535UL) ? 65535UL : elapsed);
  ev.status_flags   = statusFlags;
  ev.grip_angle_deg = s_gripCurrentDeg;

  s_doneTail = static_cast<uint8_t>((s_doneTail + 1U) % DONE_QUEUE_CAP);
  ++s_doneCount;
}

void writeServoDuty(uint8_t pin, uint8_t ledcCh, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  (void)ledcCh;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(ledcCh, duty);
#endif
}

void writeServoAngle(uint8_t pin, uint8_t ledcCh, uint8_t angleDeg) {
  const uint8_t clampedDeg = (angleDeg <= 180U) ? angleDeg : 180U;
  const uint32_t pulseUs = SERVO_MIN_US +
      (static_cast<uint32_t>(clampedDeg) * (SERVO_MAX_US - SERVO_MIN_US)) / 180UL;
  const uint32_t duty = (pulseUs * SERVO_LEDC_MAX_RAW) / SERVO_PERIOD_US;
  writeServoDuty(pin, ledcCh, duty);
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

void stepAxisOnePulse(uint8_t idx, int8_t dirSign) {
  StepAxis& ax = s_axes[idx];
  const bool dirHigh = (dirSign > 0) != ax.dirInvert;
  if (dirSign != ax.lastDir) {
    ax.lastDir = dirSign;
    digitalWrite(ax.dirPin, dirHigh ? HIGH : LOW);
    delayMicroseconds(1);  // DRV8825 DIR setup >= 650 ns
  } else {
    digitalWrite(ax.dirPin, dirHigh ? HIGH : LOW);
  }
  digitalWrite(ax.stepPin, HIGH);
  delayMicroseconds(2);    // DRV8825 t_WH(STEP) >= 1.9 us
  digitalWrite(ax.stepPin, LOW);
  ax.currentSteps += dirSign;
}

// Compute 2-branch IK for (rw, zw) closest to (refShDeg, refElDeg) with branch continuity guard.
bool solveLinearIkPoint(
    float curBaseDeg,
    float rw,
    float zw,
    float refShDeg,
    float refElDeg,
    float prevBranchSign,
    float* outShDeg,
    float* outElDeg,
    float* outBranchSign) {
  if (rw < LIN_RW_MIN_SAFE_MM) {
    return false;
  }
  const float dw = hypotf(rw, zw);
  if (dw < LIN_DW_MIN_SAFE_MM || dw > ARM_RW_MAX_MM) {
    return false;
  }

  const float phi = atan2f(zw, rw);
  const float cosPsi = clampFloat(
      (ARM_L1_MM * ARM_L1_MM + dw * dw - ARM_L2_MM * ARM_L2_MM) / (2.0f * ARM_L1_MM * dw),
      -1.0f,
      1.0f);
  const float psi = acosf(cosPsi);

  bool  found = false;
  float bestCost = 1.0e9f;
  float bestSh = refShDeg;
  float bestEl = refElDeg;
  float bestBranch = 0.0f;

  for (int branch = 0; branch < 2; ++branch) {
    const float sign = (branch == 0) ? 1.0f : -1.0f;
    const float tsRad = phi + sign * psi;
    const float tsDeg = tsRad * (180.0f / static_cast<float>(M_PI));
    const float re = ARM_L1_MM * cosf(tsRad);
    const float ze = ARM_L1_MM * sinf(tsRad);
    const float tfRad = atan2f(zw - ze, rw - re);
    const float tfDeg = tfRad * (180.0f / static_cast<float>(M_PI));

    if (!armCheckSoftLimits(curBaseDeg, tsDeg, tfDeg)) {
      continue;
    }

    const float curBranch = sinf(tfRad - tsRad);
    if (fabsf(prevBranchSign) > LIN_BRANCH_EPS && fabsf(curBranch) > LIN_BRANCH_EPS) {
      if (prevBranchSign * curBranch <= 0.0f) {
        continue;  // Prevent Elbow-Up <-> Elbow-Down branch flip
      }
    }

    if (fabsf(tsDeg - refShDeg) > LIN_MAX_JOINT_JUMP_DEG ||
        fabsf(tfDeg - refElDeg) > LIN_MAX_JOINT_JUMP_DEG) {
      continue;  // Prevent singularity jump
    }

    const float cost = fabsf(tsDeg - refShDeg) + fabsf(tfDeg - refElDeg);
    if (cost < bestCost) {
      bestCost   = cost;
      bestSh     = tsDeg;
      bestEl     = tfDeg;
      bestBranch = curBranch;
      found      = true;
    }
  }

  if (!found) {
    return false;
  }
  *outShDeg      = bestSh;
  *outElDeg      = bestEl;
  *outBranchSign = bestBranch;
  return true;
}

bool prepareLinearPlan(float deltaRMm, float deltaZMm, float speedMmS, float stepMm) {
  const float totalLen = hypotf(deltaRMm, deltaZMm);
  if (totalLen > LIN_MAX_DIST_MM) {
    return false;
  }

  const float effSpeed = (speedMmS > 0.0f)
                             ? clampFloat(speedMmS, LIN_MIN_SPEED_MM_S, LIN_MAX_SPEED_MM_S)
                             : LIN_DEFAULT_SPEED_MM_S;
  float effStep = (stepMm > 0.0f)
                      ? clampFloat(stepMm, LIN_MIN_STEP_MM, LIN_MAX_STEP_MM)
                      : LIN_DEFAULT_STEP_MM;

  int nSeg = static_cast<int>(ceilf(totalLen / effStep));
  if (nSeg < 1) nSeg = 1;
  if (nSeg > MAX_LINEAR_WAYPOINTS) {
    nSeg = MAX_LINEAR_WAYPOINTS;
    effStep = totalLen / static_cast<float>(nSeg);
  }

  const float curBaseDeg = static_cast<float>(s_axes[0].currentSteps) / s_axes[0].stepsPerDeg;
  const float curShDeg   = static_cast<float>(s_axes[1].currentSteps) / s_axes[1].stepsPerDeg;
  const float curElDeg   = static_cast<float>(s_axes[2].currentSteps) / s_axes[2].stepsPerDeg;
  const float radSh0     = curShDeg * (static_cast<float>(M_PI) / 180.0f);
  const float radEl0     = curElDeg * (static_cast<float>(M_PI) / 180.0f);

  const float rw0 = ARM_L1_MM * cosf(radSh0) + ARM_L2_MM * cosf(radEl0);
  const float zw0 = ARM_L1_MM * sinf(radSh0) + ARM_L2_MM * sinf(radEl0);

  int32_t prevShSteps = s_axes[1].currentSteps;
  int32_t prevElSteps = s_axes[2].currentSteps;
  float   refShDeg    = curShDeg;
  float   refElDeg    = curElDeg;
  float   prevBranch  = sinf(radEl0 - radSh0);

  uint32_t cumMaster = 0;
  float    totalTime = 0.0f;
  const float segLen = totalLen / static_cast<float>(nSeg);

  for (int k = 1; k <= nSeg; ++k) {
    const float frac = static_cast<float>(k) / static_cast<float>(nSeg);
    const float rwK  = rw0 + deltaRMm * frac;
    const float zwK  = zw0 + deltaZMm * frac;

    float shK = 0.0f, elK = 0.0f, branchK = 0.0f;
    if (!solveLinearIkPoint(curBaseDeg, rwK, zwK, refShDeg, refElDeg, prevBranch, &shK, &elK, &branchK)) {
      return false;
    }

    const int32_t shSteps = static_cast<int32_t>(lroundf(shK * s_axes[1].stepsPerDeg));
    const int32_t elSteps = static_cast<int32_t>(lroundf(elK * s_axes[2].stepsPerDeg));

    const uint32_t dSh = static_cast<uint32_t>(abs(shSteps - prevShSteps));
    const uint32_t dEl = static_cast<uint32_t>(abs(elSteps - prevElSteps));
    const uint32_t segMaster = (dSh > dEl) ? dSh : dEl;

    const float tLin = segLen / effSpeed;
    const float tSh  = static_cast<float>(dSh) / SHLD_MAX_VEL_SPS;
    const float tEl  = static_cast<float>(dEl) / ELBW_MAX_VEL_SPS;
    float tSeg = tLin;
    if (tSh > tSeg) tSeg = tSh;
    if (tEl > tSeg) tSeg = tEl;
    totalTime += tSeg;

    cumMaster += segMaster;
    s_linWaypoints[k - 1][0] = shSteps;
    s_linWaypoints[k - 1][1] = elSteps;
    s_linSegCumMaster[k - 1] = cumMaster;

    prevShSteps = shSteps;
    prevElSteps = elSteps;
    refShDeg    = shK;
    refElDeg    = elK;
    prevBranch  = branchK;
  }

  // Zero-step move check (already there)
  if (cumMaster == 0U) {
    s_linCount            = 0U;
    s_linTotalMasterSteps = 0U;
    return true;
  }

  s_linStartSteps[0]    = s_axes[1].currentSteps;
  s_linStartSteps[1]    = s_axes[2].currentSteps;
  s_linCount            = static_cast<uint8_t>(nSeg);
  s_linTotalMasterSteps = cumMaster;
  s_linMasterDone       = 0U;
  s_linSegIdx           = 0U;
  s_linMasterVelSps     = LIN_MIN_VEL_SPS;
  s_linMasterMaxVelSps  = clampFloat(
      (totalTime > 1.0e-4f) ? (static_cast<float>(cumMaster) / totalTime) : SHLD_MAX_VEL_SPS * 0.5f,
      LIN_MIN_VEL_SPS,
      SHLD_MAX_VEL_SPS);
  s_linMasterAccelSps2  = s_linMasterMaxVelSps * LIN_ACCEL_MULT;
  const uint32_t nowUs  = micros();
  s_linLastStepUs       = nowUs;
  s_linLastVelCalcUs    = nowUs;

  // Lock Base at current step and mirror final targets onto axis structs for visibility
  s_axes[0].targetSteps = s_axes[0].currentSteps;
  s_axes[1].targetSteps = s_linWaypoints[nSeg - 1][0];
  s_axes[2].targetSteps = s_linWaypoints[nSeg - 1][1];
  s_linActive           = true;
  setStepperEnabled(true);
  return true;
}

bool triggerLift25Mm() {
  for (size_t k = 0; k < sizeof(LIFT_Z_CANDIDATES_MM) / sizeof(LIFT_Z_CANDIDATES_MM[0]); ++k) {
    if (prepareLinearPlan(0.0f, LIFT_Z_CANDIDATES_MM[k], 60.0f, 4.0f)) {
      return true;
    }
  }
  stopAxisImmediate(1);
  stopAxisImmediate(2);
  return false;
}

void startCurrentHomingAxis(uint32_t nowMs) {
  const uint8_t axIdx = s_homeQueue[s_homeQueueIdx];
  setStepperEnabled(true);
  s_linActive = false;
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

  if (s_homeFoldAfter) {
    s_homingStage      = HomingStage::FOLDING;
    s_homeStageStartMs = nowMs;
    setStepperEnabled(true);
    setAxisTargetDeg(0, SAFE_FOLD_BASE_DEG, 50U);
    setAxisTargetDeg(1, SAFE_FOLD_SHLD_DEG, 50U);
    setAxisTargetDeg(2, SAFE_FOLD_ELBW_DEG, 50U);
    return;
  }

  s_homingStage = HomingStage::IDLE;
  if (s_armCmdActive) {
    s_armCmdActive = false;
    pushDoneEvent(s_armCmdSeq, s_armCmdType, s_armCmdStartMs, ARM_DONE_OK | ARM_DONE_HOMED);
  }
}

void linearStepTick() {
  if (!s_linActive || s_linCount == 0U) {
    return;
  }

  const uint32_t nowUs = micros();
  float dtSec = static_cast<float>(nowUs - s_linLastVelCalcUs) * 1.0e-6f;
  if (dtSec > 0.05f) {
    dtSec = 0.001f;
  }
  s_linLastVelCalcUs = nowUs;

  const uint32_t rem = (s_linTotalMasterSteps > s_linMasterDone)
                           ? (s_linTotalMasterSteps - s_linMasterDone)
                           : 0U;
  if (rem == 0U) {
    s_linActive = false;
    stopAxisImmediate(1);
    stopAxisImmediate(2);
    if (s_gripLiftState == GripLiftState::LIFTING_Z_25MM) {
      s_gripLiftState = GripLiftState::IDLE;
      if (s_gripCmdActive) {
        s_gripCmdActive = false;
        pushDoneEvent(
            s_gripCmdSeq, s_gripCmdType, s_gripCmdStartMs, ARM_DONE_OK | ARM_DONE_GRIP_RELAXED);
      }
    } else if (s_armCmdActive) {
      s_armCmdActive = false;
      pushDoneEvent(s_armCmdSeq, s_armCmdType, s_armCmdStartMs, ARM_DONE_OK);
    }
    return;
  }

  // Global trapezoidal profile over total master steps (no stops between segments)
  const float stopDist = (s_linMasterVelSps * s_linMasterVelSps) / (2.0f * s_linMasterAccelSps2);
  if (static_cast<float>(rem) > stopDist + 1.0f) {
    s_linMasterVelSps += s_linMasterAccelSps2 * dtSec;
    if (s_linMasterVelSps > s_linMasterMaxVelSps) {
      s_linMasterVelSps = s_linMasterMaxVelSps;
    }
  } else {
    s_linMasterVelSps -= s_linMasterAccelSps2 * dtSec;
    if (s_linMasterVelSps < LIN_MIN_VEL_SPS) {
      s_linMasterVelSps = LIN_MIN_VEL_SPS;
    }
  }
  if (s_linMasterVelSps < LIN_MIN_VEL_SPS) {
    s_linMasterVelSps = LIN_MIN_VEL_SPS;
  }

  const uint32_t intervalUs = static_cast<uint32_t>(1000000.0f / s_linMasterVelSps);
  if (nowUs - s_linLastStepUs < intervalUs) {
    return;
  }
  s_linLastStepUs = nowUs;

  // Guard both Shoulder and Elbow against KW12-3 triggers; halt BOTH synchronously on hit
  const ArmSensorState& sens = sensorsArmGetState();
  while (s_linSegIdx < static_cast<uint8_t>(s_linCount - 1U) &&
         s_linMasterDone >= s_linSegCumMaster[s_linSegIdx]) {
    ++s_linSegIdx;
  }

  const int32_t prevCum = (s_linSegIdx == 0U) ? 0 : static_cast<int32_t>(s_linSegCumMaster[s_linSegIdx - 1U]);
  const int32_t segMaster = static_cast<int32_t>(s_linSegCumMaster[s_linSegIdx]) - prevCum;
  const int32_t shStart   = (s_linSegIdx == 0U) ? s_linStartSteps[0] : s_linWaypoints[s_linSegIdx - 1U][0];
  const int32_t elStart   = (s_linSegIdx == 0U) ? s_linStartSteps[1] : s_linWaypoints[s_linSegIdx - 1U][1];
  const int32_t shEnd     = s_linWaypoints[s_linSegIdx][0];
  const int32_t elEnd     = s_linWaypoints[s_linSegIdx][1];

  const uint32_t nextMaster = s_linMasterDone + 1U;
  const int32_t  localDone  = static_cast<int32_t>(nextMaster) - prevCum;
  const int32_t  shTarget   = (segMaster > 0) ? (shStart + static_cast<int32_t>((static_cast<int64_t>(shEnd - shStart) * localDone) / segMaster)) : shEnd;
  const int32_t  elTarget   = (segMaster > 0) ? (elStart + static_cast<int32_t>((static_cast<int64_t>(elEnd - elStart) * localDone) / segMaster)) : elEnd;

  const int32_t shDiff = shTarget - s_axes[1].currentSteps;
  const int32_t elDiff = elTarget - s_axes[2].currentSteps;

  if (shDiff != 0) {
    const int8_t shDir = (shDiff > 0) ? 1 : -1;
    if (shDir == HOME_DIR[1] && sens.limit_triggered[1] && sens.limit_ever_closed[1]) {
      s_linActive = false;
      stopAxisImmediate(1);
      stopAxisImmediate(2);
      if (s_gripLiftState == GripLiftState::LIFTING_Z_25MM) {
        s_gripLiftState = GripLiftState::IDLE;
        if (s_gripCmdActive) {
          s_gripCmdActive = false;
          pushDoneEvent(s_gripCmdSeq, s_gripCmdType, s_gripCmdStartMs, ARM_DONE_LIMIT_HIT | ARM_DONE_ABORTED);
        }
      } else if (s_armCmdActive) {
        s_armCmdActive = false;
        pushDoneEvent(s_armCmdSeq, s_armCmdType, s_armCmdStartMs, ARM_DONE_LIMIT_HIT | ARM_DONE_ABORTED);
      }
      return;
    }
  }
  if (elDiff != 0) {
    const int8_t elDir = (elDiff > 0) ? 1 : -1;
    if (elDir == HOME_DIR[2] && sens.limit_triggered[2] && sens.limit_ever_closed[2]) {
      s_linActive = false;
      stopAxisImmediate(1);
      stopAxisImmediate(2);
      if (s_gripLiftState == GripLiftState::LIFTING_Z_25MM) {
        s_gripLiftState = GripLiftState::IDLE;
        if (s_gripCmdActive) {
          s_gripCmdActive = false;
          pushDoneEvent(s_gripCmdSeq, s_gripCmdType, s_gripCmdStartMs, ARM_DONE_LIMIT_HIT | ARM_DONE_ABORTED);
        }
      } else if (s_armCmdActive) {
        s_armCmdActive = false;
        pushDoneEvent(s_armCmdSeq, s_armCmdType, s_armCmdStartMs, ARM_DONE_LIMIT_HIT | ARM_DONE_ABORTED);
      }
      return;
    }
  }

  if (shDiff != 0) {
    stepAxisOnePulse(1, (shDiff > 0) ? 1 : -1);
  }
  if (elDiff != 0) {
    stepAxisOnePulse(2, (elDiff > 0) ? 1 : -1);
  }
  s_linMasterDone = nextMaster;
}

void updateGripperStateMachine(uint32_t nowMs) {
  switch (s_gripState) {
    case GripState::IDLE:
    case GripState::COAST_OFF:
      return;

    case GripState::RAMP_OPEN:
    case GripState::RAMP_CLOSE: {
      if (nowMs - s_gripLastRampMs < GRIP_RAMP_PERIOD_MS) {
        return;
      }
      s_gripLastRampMs = nowMs;

      if (s_gripCurrentDeg < s_gripTargetDeg) {
        const uint8_t next = static_cast<uint8_t>(s_gripCurrentDeg + GRIP_RAMP_STEP_DEG);
        s_gripCurrentDeg = (next > s_gripTargetDeg) ? s_gripTargetDeg : next;
      } else if (s_gripCurrentDeg > s_gripTargetDeg) {
        const int16_t next = static_cast<int16_t>(s_gripCurrentDeg) - static_cast<int16_t>(GRIP_RAMP_STEP_DEG);
        s_gripCurrentDeg = (next < static_cast<int16_t>(s_gripTargetDeg)) ? s_gripTargetDeg : static_cast<uint8_t>(next);
      }
      writeServoAngle(PIN_SERVO_GRIP, LEDC_CH_SERVO_GRIP, s_gripCurrentDeg);

      if (s_gripCurrentDeg == s_gripTargetDeg) {
        if (s_gripState == GripState::RAMP_OPEN) {
          s_gripState = GripState::IDLE;
          if (s_gripCmdActive) {
            s_gripCmdActive = false;
            pushDoneEvent(s_gripCmdSeq, s_gripCmdType, s_gripCmdStartMs, ARM_DONE_OK);
          }
        } else {
          s_gripState       = GripState::HOLD_PEAK;
          s_gripHoldStartMs = nowMs;
        }
      }
      return;
    }

    case GripState::HOLD_PEAK: {
      const uint32_t holdDur = (s_gripRelaxPending || s_gripLiftAfterHold)
                                   ? GRIP_HOLD_PEAK_RELAX_MS
                                   : GRIP_HOLD_PEAK_CLOSE_MS;
      if (nowMs - s_gripHoldStartMs < holdDur) {
        return;
      }

      uint8_t doneFlags = ARM_DONE_OK;
      if (s_gripRelaxPending) {
        const int16_t relaxed = static_cast<int16_t>(s_gripCurrentDeg) - static_cast<int16_t>(GRIP_RELAX_BACKOFF_DEG);
        s_gripCurrentDeg = (relaxed < static_cast<int16_t>(GRIP_MIN_ANGLE_DEG))
                               ? GRIP_MIN_ANGLE_DEG
                               : static_cast<uint8_t>(relaxed);
        writeServoAngle(PIN_SERVO_GRIP, LEDC_CH_SERVO_GRIP, s_gripCurrentDeg);
        doneFlags |= ARM_DONE_GRIP_RELAXED;
      }

      s_gripState          = GripState::RELAXED_HOLD;
      s_gripRelaxHoldStart = nowMs;
      s_gripRelaxPending   = false;

      if (s_gripLiftAfterHold) {
        s_gripLiftAfterHold = false;
        s_gripLiftState     = GripLiftState::LIFTING_Z_25MM;
        if (!triggerLift25Mm()) {
          s_gripLiftState = GripLiftState::IDLE;
          if (s_gripCmdActive) {
            s_gripCmdActive = false;
            pushDoneEvent(s_gripCmdSeq, s_gripCmdType, s_gripCmdStartMs, doneFlags | ARM_DONE_LIMIT_HIT);
          }
        }
        return;
      }

      // Release gripper busy flag immediately when entering RELAXED_HOLD so arm linear move can proceed.
      if (s_gripCmdActive) {
        s_gripCmdActive = false;
        pushDoneEvent(s_gripCmdSeq, s_gripCmdType, s_gripCmdStartMs, doneFlags);
      }
      return;
    }

    case GripState::RELAXED_HOLD: {
      // Background thermal guard: cut PWM (duty=0 coast) after 10s continuous hold without dropping fruit.
      if (nowMs - s_gripRelaxHoldStart >= GRIP_HOLD_MAX_MS) {
        writeServoDuty(PIN_SERVO_GRIP, LEDC_CH_SERVO_GRIP, 0U);
        s_gripState = GripState::COAST_OFF;
      }
      return;
    }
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
  s_gripCurrentDeg = GRIP_DEFAULT_OPEN_DEG;
  s_gripTargetDeg  = GRIP_DEFAULT_OPEN_DEG;
  writeServoAngle(PIN_SERVO_GRIP, LEDC_CH_SERVO_GRIP, s_gripCurrentDeg);

  s_gripState      = GripState::IDLE;
  s_gripLiftState  = GripLiftState::IDLE;
  s_homingStage    = HomingStage::IDLE;
  s_linActive      = false;
  s_armCmdActive   = false;
  s_gripCmdActive  = false;
  s_doneHead       = 0;
  s_doneTail       = 0;
  s_doneCount      = 0;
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
    bool estopLatched,
    uint8_t cmdSeq) {
  if (estopLatched || armIsHoming() || s_linActive) {
    return false;
  }
  if (!armCheckSoftLimits(baseDeg, shDeg, elDeg)) {
    return false;
  }
  if (s_gripLiftState != GripLiftState::IDLE) {
    return false;
  }

  setStepperEnabled(true);
  setAxisTargetDeg(0, baseDeg, speedPct);
  setAxisTargetDeg(1, shDeg, speedPct);
  setAxisTargetDeg(2, elDeg, speedPct);

  s_armCmdActive  = true;
  s_armCmdSeq     = cmdSeq;
  s_armCmdType    = CMD_ARM_MOVE;
  s_armCmdStartMs = millis();

  // If already at target steps, emit completion immediately.
  if (!armIsMoving()) {
    s_armCmdActive = false;
    pushDoneEvent(cmdSeq, CMD_ARM_MOVE, s_armCmdStartMs, ARM_DONE_OK);
  }
  return true;
}

bool armStartLinear(
    float deltaRMm,
    float deltaZMm,
    uint16_t speedMmS,
    uint8_t stepMm,
    uint8_t flags,
    uint8_t cmdSeq,
    bool estopLatched) {
  (void)flags;
  if (estopLatched || armIsHoming() || s_linActive || s_gripLiftState != GripLiftState::IDLE) {
    return false;
  }

  const float dist = hypotf(deltaRMm, deltaZMm);
  if (dist < LIN_MIN_DIST_MM) {
    // Idempotent no-op: ack & immediately emit done
    pushDoneEvent(cmdSeq, CMD_ARM_LINEAR, millis(), ARM_DONE_OK);
    return true;
  }
  if (!prepareLinearPlan(deltaRMm, deltaZMm, static_cast<float>(speedMmS), static_cast<float>(stepMm))) {
    return false;
  }
  if (s_linTotalMasterSteps == 0U) {
    s_linActive = false;
    pushDoneEvent(cmdSeq, CMD_ARM_LINEAR, millis(), ARM_DONE_OK);
    return true;
  }

  s_armCmdActive  = true;
  s_armCmdSeq     = cmdSeq;
  s_armCmdType    = CMD_ARM_LINEAR;
  s_armCmdStartMs = millis();
  return true;
}

bool armStartHoming(uint8_t action, bool estopLatched, uint8_t cmdSeq) {
  if (estopLatched) {
    return false;
  }

  s_linActive     = false;
  s_gripLiftState = GripLiftState::IDLE;

  if (action == FOLD_ONLY) {
    if (armIsHoming()) {
      return false;
    }
    const bool ok = armMoveToAngles(
        SAFE_FOLD_BASE_DEG, SAFE_FOLD_SHLD_DEG, SAFE_FOLD_ELBW_DEG, 50U, false, cmdSeq);
    if (ok) {
      s_armCmdType = CMD_ARM_HOME;
      if (!s_armCmdActive && s_doneCount > 0U) {
        const uint8_t lastIdx = static_cast<uint8_t>((s_doneTail + DONE_QUEUE_CAP - 1U) % DONE_QUEUE_CAP);
        s_doneQueue[lastIdx].cmd_type = CMD_ARM_HOME;
      }
    }
    return ok;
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

  s_homeTimeoutErr = false;
  s_homeQueueIdx   = 0U;
  s_armCmdActive   = true;
  s_armCmdSeq      = cmdSeq;
  s_armCmdType     = CMD_ARM_HOME;
  s_armCmdStartMs  = millis();
  startCurrentHomingAxis(s_armCmdStartMs);
  return true;
}

bool armCommandGripper(uint8_t action, uint8_t angleDeg, bool estopLatched, uint8_t cmdSeq) {
  if (estopLatched || armIsHoming() || s_linActive) {
    return false;
  }

  const uint32_t nowMs = millis();
  switch (action) {
    case GRIP_OPEN:
      s_gripLiftState     = GripLiftState::IDLE;
      s_gripLiftAfterHold = false;
      s_gripRelaxPending  = false;
      s_gripActiveAction  = action;
      s_gripTargetDeg     = clampGripAngle(angleDeg, GRIP_DEFAULT_OPEN_DEG);
      s_gripState         = GripState::RAMP_OPEN;
      s_gripLastRampMs    = nowMs;
      s_gripCmdActive     = true;
      s_gripCmdSeq        = cmdSeq;
      s_gripCmdType       = CMD_GRIPPER;
      s_gripCmdStartMs    = nowMs;
      if (s_gripCurrentDeg == s_gripTargetDeg) {
        writeServoAngle(PIN_SERVO_GRIP, LEDC_CH_SERVO_GRIP, s_gripCurrentDeg);
        s_gripState     = GripState::IDLE;
        s_gripCmdActive = false;
        pushDoneEvent(cmdSeq, CMD_GRIPPER, nowMs, ARM_DONE_OK);
      }
      return true;

    case GRIP_CLOSE:
      s_gripLiftState     = GripLiftState::IDLE;
      s_gripLiftAfterHold = false;
      s_gripRelaxPending  = false;
      s_gripActiveAction  = action;
      s_gripTargetDeg     = clampGripAngle(angleDeg, GRIP_DEFAULT_CLOSE_DEG);
      s_gripState         = GripState::RAMP_CLOSE;
      s_gripLastRampMs    = nowMs;
      s_gripCmdActive     = true;
      s_gripCmdSeq        = cmdSeq;
      s_gripCmdType       = CMD_GRIPPER;
      s_gripCmdStartMs    = nowMs;
      if (s_gripCurrentDeg == s_gripTargetDeg) {
        writeServoAngle(PIN_SERVO_GRIP, LEDC_CH_SERVO_GRIP, s_gripCurrentDeg);
        s_gripState       = GripState::HOLD_PEAK;
        s_gripHoldStartMs = nowMs;
      }
      return true;

    case GRIP_CLOSE_AND_LIFT_25MM:
      s_gripLiftAfterHold = true;
      s_gripRelaxPending  = true;
      s_gripActiveAction  = action;
      s_gripTargetDeg     = clampGripAngle(angleDeg, GRIP_DEFAULT_CLOSE_DEG);
      s_gripState         = GripState::RAMP_CLOSE;
      s_gripLastRampMs    = nowMs;
      s_gripCmdActive     = true;
      s_gripCmdSeq        = cmdSeq;
      s_gripCmdType       = CMD_GRIPPER;
      s_gripCmdStartMs    = nowMs;
      if (s_gripCurrentDeg == s_gripTargetDeg) {
        writeServoAngle(PIN_SERVO_GRIP, LEDC_CH_SERVO_GRIP, s_gripCurrentDeg);
        s_gripState       = GripState::HOLD_PEAK;
        s_gripHoldStartMs = nowMs;
      }
      return true;

    case GRIP_CLOSE_SOFT_RELAX:
      s_gripLiftState     = GripLiftState::IDLE;
      s_gripLiftAfterHold = false;
      s_gripRelaxPending  = true;
      s_gripActiveAction  = action;
      s_gripTargetDeg     = clampGripAngle(angleDeg, GRIP_DEFAULT_CLOSE_DEG);
      s_gripState         = GripState::RAMP_CLOSE;
      s_gripLastRampMs    = nowMs;
      s_gripCmdActive     = true;
      s_gripCmdSeq        = cmdSeq;
      s_gripCmdType       = CMD_GRIPPER;
      s_gripCmdStartMs    = nowMs;
      if (s_gripCurrentDeg == s_gripTargetDeg) {
        writeServoAngle(PIN_SERVO_GRIP, LEDC_CH_SERVO_GRIP, s_gripCurrentDeg);
        s_gripState       = GripState::HOLD_PEAK;
        s_gripHoldStartMs = nowMs;
      }
      return true;

    default:
      return false;
  }
}

void armStopHold() {
  // Cancel active motion/linear/homing/lift while KEEPING PIN_STEP_EN LOW (brake hold)
  // and preserving gripper hold state so fruit is not dropped.
  s_linActive     = false;
  s_homingStage   = HomingStage::IDLE;
  s_gripLiftState = GripLiftState::IDLE;
  for (uint8_t i = 0; i < ARM_JOINT_COUNT; ++i) {
    stopAxisImmediate(i);
  }
  if (s_armCmdActive) {
    s_armCmdActive = false;
    pushDoneEvent(s_armCmdSeq, s_armCmdType, s_armCmdStartMs, ARM_DONE_ABORTED);
  }
  if (s_gripCmdActive) {
    s_gripCmdActive     = false;
    s_gripLiftAfterHold = false;
    pushDoneEvent(s_gripCmdSeq, s_gripCmdType, s_gripCmdStartMs, ARM_DONE_ABORTED);
  }
}

void armEmergencyStop() {
  setStepperEnabled(false);
  s_linActive     = false;
  s_gripLiftState = GripLiftState::IDLE;
  s_homingStage   = HomingStage::IDLE;
  for (uint8_t i = 0; i < ARM_JOINT_COUNT; ++i) {
    stopAxisImmediate(i);
  }
  if (s_armCmdActive) {
    s_armCmdActive = false;
    pushDoneEvent(s_armCmdSeq, s_armCmdType, s_armCmdStartMs, ARM_DONE_ABORTED);
  }
  if (s_gripCmdActive) {
    s_gripCmdActive     = false;
    s_gripLiftAfterHold = false;
    pushDoneEvent(s_gripCmdSeq, s_gripCmdType, s_gripCmdStartMs, ARM_DONE_ABORTED);
  }
}

void armReleaseSteppers() {
  armEmergencyStop();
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

  if (s_linActive) {
    linearStepTick();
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
      stepAxisOnePulse(i, dirSign);
    }
  }
}

void armActuatorsUpdate(uint32_t nowMs, const ArmSensorState& sensors, bool estopLatched) {
  if (estopLatched) {
    armEmergencyStop();
    return;
  }

  // Always run non-blocking gripper ramp/relax/10s thermal coast guard
  updateGripperStateMachine(nowMs);

  // 1. Non-blocking 2-stage KW12-3 homing FSM
  if (s_homingStage != HomingStage::IDLE) {
    if (nowMs - s_homeStageStartMs >= HOME_AXIS_TIMEOUT_MS) {
      armEmergencyStop();
      s_homeTimeoutErr = true;
      return;
    }

    if (s_homingStage == HomingStage::FOLDING) {
      if (!armIsMoving()) {
        s_homingStage = HomingStage::IDLE;
        if (s_armCmdActive) {
          s_armCmdActive = false;
          pushDoneEvent(s_armCmdSeq, s_armCmdType, s_armCmdStartMs, ARM_DONE_OK | ARM_DONE_HOMED);
        }
      }
      return;
    }

    const uint8_t axIdx = s_homeQueue[s_homeQueueIdx];
    const bool trig     = sensors.limit_triggered[axIdx];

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
  if (s_stepEnabled && !s_linActive) {
    for (uint8_t i = 0; i < ARM_JOINT_COUNT; ++i) {
      if (sensors.limit_triggered[i] && sensors.limit_ever_closed[i]) {
        const int32_t diff = s_axes[i].targetSteps - s_axes[i].currentSteps;
        if ((HOME_DIR[i] < 0 && diff < 0) || (HOME_DIR[i] > 0 && diff > 0)) {
          stopAxisImmediate(i);
          if (s_armCmdActive) {
            s_armCmdActive = false;
            pushDoneEvent(s_armCmdSeq, s_armCmdType, s_armCmdStartMs, ARM_DONE_LIMIT_HIT | ARM_DONE_ABORTED);
          }
        }
      }
    }
  }

  // 3. Emit completion for normal CMD_ARM_MOVE / FOLD_ONLY
  if (s_armCmdActive && !s_linActive && !armIsMoving()) {
    s_armCmdActive = false;
    pushDoneEvent(s_armCmdSeq, s_armCmdType, s_armCmdStartMs, ARM_DONE_OK);
  }
}

bool armPopDoneEvent(ArmDoneEvent* out) {
  if (out == nullptr || s_doneCount == 0U) {
    return false;
  }
  *out = s_doneQueue[s_doneHead];
  s_doneHead = static_cast<uint8_t>((s_doneHead + 1U) % DONE_QUEUE_CAP);
  --s_doneCount;
  return true;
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

bool armIsLinearActive() {
  return s_linActive;
}

bool armIsLiftInProgress() {
  return s_gripLiftState != GripLiftState::IDLE;
}

bool armIsHoming() {
  return s_homingStage != HomingStage::IDLE;
}

bool armIsGripperBusy() {
  // Only busy while actively ramping or holding peak compression; false in RELAXED_HOLD so linear detach can run!
  return (s_gripState == GripState::RAMP_OPEN ||
          s_gripState == GripState::RAMP_CLOSE ||
          s_gripState == GripState::HOLD_PEAK);
}

bool armIsBusy() {
  return armIsMoving() || armIsLinearActive() || armIsHoming() || armIsLiftInProgress() || armIsGripperBusy();
}

bool armIsHomed() {
  return (s_homedAxisMask & 0x07U) == 0x07U;
}

uint8_t armGetGripAngleDeg() {
  return s_gripCurrentDeg;
}

uint8_t armGetHomeErrMask() {
  return s_homeTimeoutErr ? HW_ERR_HOME_TIMEOUT : HW_ERR_NONE;
}
