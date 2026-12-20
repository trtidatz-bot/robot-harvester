#include "sensors_arm.h"
#include "pinout.h"
#include "uart_protocol.h"

namespace {

constexpr uint8_t  LIMIT_PINS[ARM_JOINT_COUNT] = {
  PIN_LIMIT_BASE,
  PIN_LIMIT_SHLD,
  PIN_LIMIT_ELBW
};
constexpr uint8_t  LIMIT_ERR_BITS[ARM_JOINT_COUNT] = {
  HW_ERR_LIMIT_BASE,
  HW_ERR_LIMIT_SHLD,
  HW_ERR_LIMIT_ELBW
};
constexpr uint32_t LIMIT_DEBOUNCE_MS = 20UL;

ArmSensorState s_state = {};
bool           s_rawTriggered[ARM_JOINT_COUNT] = {};
uint32_t       s_rawEdgeMs[ARM_JOINT_COUNT]    = {};

inline bool readRawTriggered(uint8_t joint) {
  const int level = digitalRead(LIMIT_PINS[joint]);
  return LIMIT_SWITCH_NC_ACTIVE_HIGH ? (level == HIGH) : (level == LOW);
}

void rebuildMasks() {
  uint8_t limMask = 0U;
  uint8_t errMask = 0U;
  for (uint8_t i = 0; i < ARM_JOINT_COUNT; ++i) {
    if (s_state.limit_triggered[i]) {
      limMask |= static_cast<uint8_t>(1U << i);
      if (s_state.limit_ever_closed[i]) {
        errMask |= LIMIT_ERR_BITS[i];
      }
    }
  }
  s_state.limit_mask  = limMask;
  s_state.hw_err_mask = errMask;
}

}  // namespace

void sensorsArmInit() {
  s_state = {};
  const uint32_t now = millis();
  for (uint8_t i = 0; i < ARM_JOINT_COUNT; ++i) {
    pinMode(LIMIT_PINS[i], INPUT_PULLUP);
    const bool trig = readRawTriggered(i);
    s_rawTriggered[i]             = trig;
    s_rawEdgeMs[i]                = now;
    s_state.limit_triggered[i]    = trig;
    s_state.limit_ever_closed[i]  = !trig;
    s_state.last_change_ms[i]     = now;
  }
  rebuildMasks();
}

void sensorsArmUpdate(uint32_t nowMs) {
  bool changed = false;
  for (uint8_t i = 0; i < ARM_JOINT_COUNT; ++i) {
    const bool raw = readRawTriggered(i);
    if (raw != s_rawTriggered[i]) {
      s_rawTriggered[i] = raw;
      s_rawEdgeMs[i]    = nowMs;
      continue;
    }
    if ((nowMs - s_rawEdgeMs[i]) >= LIMIT_DEBOUNCE_MS &&
        raw != s_state.limit_triggered[i]) {
      s_state.limit_triggered[i] = raw;
      s_state.last_change_ms[i]  = nowMs;
      if (!raw) {
        s_state.limit_ever_closed[i] = true;
      }
      changed = true;
    }
  }
  if (changed) {
    rebuildMasks();
  }
}

const ArmSensorState& sensorsArmGetState() {
  return s_state;
}

bool sensorsArmIsLimitTriggered(ArmJointIndex joint) {
  const uint8_t idx = static_cast<uint8_t>(joint);
  if (idx >= ARM_JOINT_COUNT) {
    return false;
  }
  return s_state.limit_triggered[idx];
}

void sensorsArmClearErrors() {
  s_state.hw_err_mask = 0U;
}
