#pragma once

#include <stdint.h>

#include "sensors_arm.h"

// ============================================================================
// EEZYbotARM MK2 Soft Limit v2 & Safe Fold Angles (degrees)
// Parameterizable here for field calibration with H=900/1200 mm trees.
// ============================================================================
constexpr float BASE_SOFT_MIN_DEG  = -185.0f;
constexpr float BASE_SOFT_MAX_DEG  =  185.0f;
constexpr float SHLD_SOFT_MIN_DEG  =  -36.0f;
constexpr float SHLD_SOFT_MAX_DEG  =  140.0f;
constexpr float ELBW_SOFT_MIN_DEG  = -115.0f;
constexpr float ELBW_SOFT_MAX_DEG  =   70.0f;

constexpr float SAFE_FOLD_BASE_DEG =    0.0f;
constexpr float SAFE_FOLD_SHLD_DEG =  110.0f;
constexpr float SAFE_FOLD_ELBW_DEG =  -90.0f;

// Initialize DRV8825 STEP/DIR/EN pins (EN=HIGH locked) and 50 Hz LEDC servo PWM.
void armActuatorsInit();

// Validate target angles against Soft Limit v2.
bool armCheckSoftLimits(float baseDeg, float shDeg, float elDeg);

// Command non-blocking stepper move to (baseDeg, shDeg, elDeg) at speedPct (1..100).
// Returns false if Soft Limit violated, homing active, or E-Stop latched.
bool armMoveToAngles(
    float baseDeg,
    float shDeg,
    float elDeg,
    uint16_t speedPct,
    bool estopLatched);

// Start non-blocking 2-stage KW12-3 limit-switch homing (0x43 CMD_ARM_HOME).
// Action: ArmHomeAction (HOME_ALL_AND_FOLD, HOME_*_ONLY, or FOLD_ONLY).
bool armStartHoming(uint8_t action, bool estopLatched);

// Execute gripper action: 0=OPEN, 1=CLOSE, 2=CLOSE_AND_LIFT_25MM.
bool armCommandGripper(uint8_t action, uint8_t angleDeg, bool estopLatched);

// Emergency stop: immediately pull PIN_STEP_EN HIGH and halt step/lift/homing queues.
void armEmergencyStop();

// Clear arm homing timeout error flag (after E-Stop reset).
void armClearHomeError();

// High-frequency non-blocking stepper pulse generator (call every loop()).
void armStepTick(bool estopLatched);

// Periodic non-blocking state machine (2-stage KW12-3 homing + grip-lift + endstop protection).
void armActuatorsUpdate(uint32_t nowMs, const ArmSensorState& sensors, bool estopLatched);

// Read current estimated joint angles (degrees) from stepper step counters.
void armGetCurrentAnglesDeg(float* baseDeg, float* shDeg, float* elDeg);

// Status accessors.
bool    armIsMoving();
bool    armIsLiftInProgress();
bool    armIsHoming();
bool    armIsHomed();
uint8_t armGetHomeErrMask();  // Returns HW_ERR_HOME_TIMEOUT or HW_ERR_NONE
