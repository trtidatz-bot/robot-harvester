#include "safety_ui.h"

#include <Arduino.h>

#include "pinout.h"
#include "uart_protocol.h"

namespace {

constexpr uint32_t BTN_DEBOUNCE_MS      = 50UL;
constexpr uint32_t BTN_ABORT_HOLD_MS    = 3000UL;
constexpr uint8_t  ESTOP_HW_ERR_MASK    = HW_ERR_HOME_TIMEOUT;

SafetyEstopCutCallback s_cutCallback = nullptr;

bool     s_matchActive        = false;
bool     s_matchCutoffReached = false;
uint32_t s_matchStartMs       = 0;
uint16_t s_matchElapsedSec    = 0;
bool     s_estopLatched       = false;

// Debounced LA16-11 Start button state (HIGH = released, LOW = pressed)
bool     s_btnLastSample      = true;
bool     s_btnStableHigh      = true;
uint32_t s_btnLastChangeMs    = 0;
uint32_t s_btnPressStartMs    = 0;
bool     s_holdAbortArmed     = false;

void hardwareImmediateCut() {
  digitalWrite(PIN_STEP_EN, HIGH);
  if (s_cutCallback != nullptr) {
    s_cutCallback();
  }
}

}  // namespace

void safetyUiInit(SafetyEstopCutCallback cutCallback) {
  s_cutCallback = cutCallback;

  pinMode(PIN_BTN_START, INPUT_PULLUP);
  const uint32_t nowMs = millis();
  s_btnLastSample   = (digitalRead(PIN_BTN_START) == HIGH);
  s_btnStableHigh   = s_btnLastSample;
  s_btnLastChangeMs = nowMs;
  s_btnPressStartMs = nowMs;
  s_holdAbortArmed  = false;

  s_matchActive        = false;
  s_matchCutoffReached = false;
  s_matchStartMs       = 0;
  s_matchElapsedSec    = 0;
  s_estopLatched       = false;
}

void safetySetEstopCutCallback(SafetyEstopCutCallback cutCallback) {
  s_cutCallback = cutCallback;
}

bool safetyUiUpdate(
    uint32_t nowMs,
    bool uartConnected,
    bool uartEverConnected,
    bool driveActive,
    uint8_t hwErrMask) {
  bool matchJustStarted = false;

  // 1. Debounce LA16-11 Start button (active LOW)
  const bool sampleHigh = (digitalRead(PIN_BTN_START) == HIGH);
  if (sampleHigh != s_btnLastSample) {
    s_btnLastSample   = sampleHigh;
    s_btnLastChangeMs = nowMs;
  }

  if ((nowMs - s_btnLastChangeMs >= BTN_DEBOUNCE_MS) && (sampleHigh != s_btnStableHigh)) {
    s_btnStableHigh = sampleHigh;
    if (!s_btnStableHigh) {
      // Rising press edge (HIGH -> LOW)
      s_btnPressStartMs = nowMs;
      if (!s_matchActive) {
        s_matchActive        = true;
        s_matchCutoffReached = false;
        s_matchStartMs       = nowMs;
        s_matchElapsedSec    = 0;
        s_holdAbortArmed     = false;  // Require release before long-press abort
        matchJustStarted     = true;
      } else {
        s_holdAbortArmed     = true;
      }
    } else {
      // Released
      s_holdAbortArmed = false;
    }
  }

  // 2. Long-press >= 3000 ms while RUNNING resets cleanly back to STANDBY
  if (s_matchActive && !s_btnStableHigh && s_holdAbortArmed) {
    if (nowMs - s_btnPressStartMs >= BTN_ABORT_HOLD_MS) {
      s_holdAbortArmed = false;
      safetyResetToStandby();
    }
  }

  // 3. Match 230s cutoff timer
  if (s_matchActive) {
    s_matchElapsedSec = static_cast<uint16_t>((nowMs - s_matchStartMs) / 1000UL);
    if (!s_matchCutoffReached && (s_matchElapsedSec >= MATCH_CUTOFF_SEC)) {
      s_matchCutoffReached = true;
    }
  }

  // 4. Latch E-Stop on critical hardware errors or UART link loss while active
  const bool criticalHwErr = (hwErrMask & ESTOP_HW_ERR_MASK) != 0U;
  const bool uartLostWhileActive =
      uartEverConnected && (!uartConnected) && (s_matchActive || driveActive);
  if (criticalHwErr || uartLostWhileActive) {
    if (!s_estopLatched) {
      safetyTriggerEstop();
    } else {
      hardwareImmediateCut();
    }
  }

  return matchJustStarted;
}

void safetyTriggerEstop() {
  s_estopLatched = true;
  hardwareImmediateCut();
}

bool safetyClearEstop(uint8_t currentHwErrMask) {
  if ((currentHwErrMask & ESTOP_HW_ERR_MASK) != 0U) {
    return false;
  }
  s_estopLatched = false;
  return true;
}

void safetyResetToStandby() {
  s_matchActive        = false;
  s_matchCutoffReached = false;
  s_matchStartMs       = 0;
  s_matchElapsedSec    = 0;
  hardwareImmediateCut();
}

bool safetyIsMatchActive() {
  return s_matchActive;
}

bool safetyIsMatchCutoffReached() {
  return s_matchCutoffReached;
}

uint16_t safetyMatchElapsedSec() {
  return s_matchElapsedSec;
}

bool safetyIsEstopLatched() {
  return s_estopLatched;
}
