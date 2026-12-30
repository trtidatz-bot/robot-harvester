#pragma once

#include <stdint.h>

#include "sensors_arm.h"

// ============================================================================
// EEZYbotARM MK2 D-H Geometry (30/12/2026), Soft Limit & Safe Fold Angles
// SSOT: vision_rpi/vision_config.py & docs/vision_aruco_specs.md
// ============================================================================
constexpr float ARM_DH_L1_MM       =  70.0f;  // D-H l1 offset along X
constexpr float ARM_DH_L2_MM       =  85.0f;  // D-H l2 height (Base theta1 -> Shoulder theta2)
constexpr float ARM_L1_MM          = 350.0f;  // D-H l3 upper arm
constexpr float ARM_L2_MM          = 300.0f;  // D-H l4 forearm
constexpr float ARM_DH_L5_MM       = 100.0f;  // D-H l5 lateral offset
constexpr float ARM_L_GRIP_MM      =   0.0f;  // Merged into D-H (l1, l5)
constexpr float ARM_RW_MAX_MM      = 604.5f;  // 0.93 * (350 + 300)
constexpr float ARM_DW_MIN_MM      =  51.0f;  // |350 - 300| + 1
constexpr float ARM_RW_MIN_MM      = 105.0f;  // > l5 = 100 mm
constexpr float ARM_LIFT_Z_MM      =  25.0f;

// Soft Limit (Base KW12-3 home is -90 deg outward; +90 deg CCW -> 0 deg into tree +X).
constexpr float BASE_SOFT_MIN_DEG      =  -92.0f;
constexpr float BASE_SOFT_MAX_DEG      =  200.0f;
constexpr float SHLD_SOFT_MIN_DEG      =  -36.0f;
constexpr float SHLD_SOFT_MAX_DEG      =  140.0f;
constexpr float ELBW_SOFT_MIN_DEG      = -115.0f;
constexpr float ELBW_SOFT_MAX_DEG      =   70.0f;
constexpr float ELBW_INTERIOR_MIN_DEG  =   28.0f;
constexpr float ELBW_INTERIOR_MAX_DEG  =  155.0f;

// Safe fold pose: Base = -85 deg backs +5 deg CCW off KW12-3 (-90 deg) to release switch while stowed outward.
// el_inter(100, -40) = 40 deg, well inside [28, 155] deg.
constexpr float SAFE_FOLD_BASE_DEG      = -85.0f;
constexpr float SAFE_FOLD_SHLD_DEG      = 100.0f;
constexpr float SAFE_FOLD_ELBW_DEG      = -40.0f;

// Elbow clearance angle after homing Elbow (-110 deg) before seeking Shoulder (+135 deg).
constexpr float HOME_ELBW_CLEARANCE_DEG =   0.0f;

// Event pushed when an arm/gripper command completes or aborts (0x25 MSG_ARM_DONE).
struct ArmDoneEvent {
  uint8_t  cmd_seq;
  uint8_t  cmd_type;
  float    base_deg;
  float    sh_deg;
  float    el_deg;
  uint16_t duration_ms;
  uint8_t  status_flags;
  uint8_t  grip_angle_deg;
};

// Compute interior angle between Link1 and Link2 (degrees, [0, 180]).
float armComputeElbowInteriorDeg(float shDeg, float elDeg);

// Initialize DRV8825 STEP/DIR/EN pins (EN=HIGH locked) and 50 Hz LEDC servo PWM.
void armActuatorsInit();

// Validate target angles against Soft Limit v2.
bool armCheckSoftLimits(float baseDeg, float shDeg, float elDeg);

// Command non-blocking stepper move to (baseDeg, shDeg, elDeg) at speedPct (1..100).
// When !armIsHomed() and allowUnhomedJog=true (STANDBY only), allows single-axis
// relative bench jog (|delta| <= 15 deg, speed capped <= 25%) without false soft-limit lock.
// Returns false if Soft Limit violated, homing active, or E-Stop latched.
bool armMoveToAngles(
    float baseDeg,
    float shDeg,
    float elDeg,
    uint16_t speedPct,
    bool estopLatched,
    uint8_t cmdSeq = 0,
    bool allowUnhomedJog = false);

// Start atomic pre-validated linear (dR, dZ) move with Base locked (0x44 CMD_ARM_LINEAR).
// Returns false if Soft Limit, branch-flip, singularity, or distance bounds violated.
bool armStartLinear(
    float deltaRMm,
    float deltaZMm,
    uint16_t speedMmS,
    uint8_t stepMm,
    uint8_t flags,
    uint8_t cmdSeq,
    bool estopLatched);

// Start non-blocking 2-stage KW12-3 limit-switch homing (0x43 CMD_ARM_HOME).
// Action: ArmHomeAction (HOME_ALL_AND_FOLD, HOME_*_ONLY, or FOLD_ONLY).
bool armStartHoming(uint8_t action, bool estopLatched, uint8_t cmdSeq = 0);

// Execute gripper action: 0=OPEN, 1=CLOSE, 2=CLOSE_AND_LIFT_25MM, 3=GRIP_CLOSE_SOFT_RELAX.
bool armCommandGripper(uint8_t action, uint8_t angleDeg, bool estopLatched, uint8_t cmdSeq = 0);

// Stop active arm/linear/homing motion immediately while KEEPING PIN_STEP_EN LOW (brake hold).
// Does NOT release gripper or latch E-Stop. Emits ArmDoneEvent(ABORTED) if a command was active.
void armStopHold();

// Emergency stop: immediately pull PIN_STEP_EN HIGH and halt step/lift/linear/homing queues.
void armEmergencyStop();

// Release stepper holding torque (PIN_STEP_EN HIGH) for manual STANDBY measurement without latching E-Stop.
void armReleaseSteppers();

// Clear arm homing timeout error flag (after E-Stop reset).
void armClearHomeError();

// High-frequency non-blocking stepper pulse generator (call every loop()).
void armStepTick(bool estopLatched);

// Periodic non-blocking state machine (KW12-3 homing + grip ramp/relax/coast + endstop protection).
void armActuatorsUpdate(uint32_t nowMs, const ArmSensorState& sensors, bool estopLatched);

// Pop next pending 0x25 MSG_ARM_DONE event (returns true if available).
bool armPopDoneEvent(ArmDoneEvent* out);

// Read current estimated joint angles (degrees) from stepper step counters.
void armGetCurrentAnglesDeg(float* baseDeg, float* shDeg, float* elDeg);

// Status accessors.
bool    armIsMoving();
bool    armIsLinearActive();
bool    armIsLiftInProgress();
bool    armIsHoming();
bool    armIsGripperBusy();
bool    armIsBusy();
bool    armIsHomed();
uint8_t armGetGripAngleDeg();
uint8_t armGetHomeErrMask();  // Returns HW_ERR_HOME_TIMEOUT or HW_ERR_NONE
