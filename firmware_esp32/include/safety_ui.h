#pragma once

#include <stdint.h>

// Callback invoked immediately when E-Stop triggers to zero drive PWM / arm motion.
using SafetyEstopCutCallback = void (*)();

// Initialize LA16-11 Start button (GPIO0, INPUT_PULLUP) and match/E-Stop state.
void safetyUiInit(SafetyEstopCutCallback cutCallback = nullptr);

// Register or update the emergency hardware-cut callback.
void safetySetEstopCutCallback(SafetyEstopCutCallback cutCallback);

// Non-blocking periodic update: debounces LA16-11 Start (50 ms), handles 3000 ms
// long-press abort back to STANDBY, updates 230s match cutoff timer, and latches
// E-Stop on critical hardware errors or UART timeout while running/driving.
// Returns true on the single loop tick when STANDBY -> RUNNING just occurred.
bool safetyUiUpdate(
    uint32_t nowMs,
    bool uartConnected,
    bool uartEverConnected,
    bool driveActive,
    uint8_t hwErrMask);

// Immediately latch E-Stop, cut drive/arm outputs, and pull PIN_STEP_EN HIGH.
void safetyTriggerEstop();

// Clear latched E-Stop if no active homing timeout error prevents clearing.
// Returns true if E-Stop is now cleared.
bool safetyClearEstop(uint8_t currentHwErrMask = 0);

// Reset match state cleanly back to STANDBY (e.g., via long-press or serial test).
void safetyResetToStandby();

// Match & E-Stop state accessors.
bool     safetyIsMatchActive();
bool     safetyIsMatchCutoffReached();
uint16_t safetyMatchElapsedSec();
bool     safetyIsEstopLatched();
