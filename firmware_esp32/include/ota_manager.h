#pragma once

#include <Print.h>
#include <stdint.h>

#include "uart_protocol.h"

// ============================================================================
// Robot Harvester — Non-blocking Multi-Wi-Fi/Hotspot & ArduinoOTA Manager
// - Rotates through 2.4 GHz STA profiles without delay() or WiFi.scanNetworks().
// - Enables SoftAP rescue (192.168.4.1) ONLY in STANDBY when no STA connects.
// - Immediately shuts down SoftAP and locks ArduinoOTA when match_active == 1.
// - Marks OTA image valid after stable runtime (prevents bricking / enables rollback).
// ============================================================================

using OtaStartCallback = void (*)(void);

void otaManagerInit(OtaStartCallback onOtaStart);

// Call every loop() iteration. Returns true if Wi-Fi/IP/OTA status changed
// (caller should immediately send MSG_NET_STATUS 0x23 over UART1).
bool otaManagerUpdate(uint32_t nowMs, bool matchActive);

EspNetStatusPayload otaManagerGetNetStatus(bool matchActive);

void otaManagerPrintStatus(Print& out, bool matchActive);

bool otaManagerIsUpdating();
