#pragma once

#include <Arduino.h>
#include <stdint.h>

enum ArmJointIndex : uint8_t {
  ARM_JOINT_BASE  = 0,
  ARM_JOINT_SHLD  = 1,
  ARM_JOINT_ELBW  = 2,
  ARM_JOINT_COUNT = 3
};

struct ArmSensorState {
  bool     limit_triggered[ARM_JOINT_COUNT];    // Debounced open/triggered state (HIGH for NC->GND)
  bool     limit_ever_closed[ARM_JOINT_COUNT];  // Set true once LOW is observed (avoids false alarms on bare board)
  uint8_t  limit_mask;                          // Bitmask (bit 0=Base, 1=Shld, 2=Elbw)
  uint8_t  hw_err_mask;                         // HwErrMask bits (HW_ERR_LIMIT_* only when ever_closed)
  uint32_t last_change_ms[ARM_JOINT_COUNT];
};

void sensorsArmInit();
void sensorsArmUpdate(uint32_t nowMs);
const ArmSensorState& sensorsArmGetState();
bool sensorsArmIsLimitTriggered(ArmJointIndex joint);
void sensorsArmClearErrors();
