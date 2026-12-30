#pragma once

#include <stdint.h>

// ============================================================================
// Robot Harvester — ESP32-S3-DevKitC-1 N8R2 Pinout & Safety Constants
// SSOT: docs/wiring_architecture.md (24/36 clean GPIOs)
//
// FORBIDDEN (PSRAM Reserved — N8R2 2MB Quad PSRAM; kept forbidden for N16R8 compatibility): GPIO35, GPIO36, GPIO37
// RESERVED UART0 Debug/Flash:  GPIO43 (U0TXD), GPIO44 (U0RXD)
// RESERVED Strapping (NC):     GPIO45 (VDD_SPI), GPIO46 (Boot/ROM Log)
// SPARE (NC):                  GPIO3, GPIO15, GPIO16, GPIO20, GPIO21
// USB OTG DISABLED (-DARDUINO_USB_MODE=0 -DARDUINO_USB_CDC_ON_BOOT=0):
//                              GPIO19 (LIMIT_ELBW), GPIO20 (SPARE NC)
// ============================================================================

// --- Drive Motors: 2x IBT-2 (BTS7960) + JGB37-520 (12V on 4S 14.8V) ---
constexpr uint8_t PIN_L_RPWM = 4;
constexpr uint8_t PIN_L_LPWM = 5;
constexpr uint8_t PIN_R_RPWM = 6;
constexpr uint8_t PIN_R_LPWM = 7;

// --- Encoders: 2x Hall Quadrature (3.3V) -> PCNT0 / PCNT1 ---
constexpr uint8_t PIN_ENC_L_A = 10;
constexpr uint8_t PIN_ENC_L_B = 11;
constexpr uint8_t PIN_ENC_R_A = 12;
constexpr uint8_t PIN_ENC_R_B = 13;

// --- UART1 Hardware Link <-> Raspberry Pi 4B (/dev/ttyAMA0 @ 115200 bps) ---
constexpr uint8_t PIN_UART1_TX = 17;  // -> RPi J8 Pin 10 (GPIO15 RXD0)
constexpr uint8_t PIN_UART1_RX = 18;  // <- RPi J8 Pin 8  (GPIO14 TXD0)

// --- I2C0 Bus (Wire @ 100 kHz, ~30-35 cm twisted wire): MPU6050 (0x68) ---
constexpr uint8_t PIN_I2C0_SDA = 8;
constexpr uint8_t PIN_I2C0_SCL = 9;

// --- Arm Homing Limit Switches: 3x KW12-3 (NC -> GND with INPUT_PULLUP) ---
// Closed (normal) = LOW; Triggered or broken wire = HIGH.
constexpr uint8_t PIN_LIMIT_BASE = 1;
constexpr uint8_t PIN_LIMIT_SHLD = 2;
constexpr uint8_t PIN_LIMIT_ELBW = 19;
constexpr bool    LIMIT_SWITCH_NC_ACTIVE_HIGH = true;

// --- Gripper Servo: 1x MG996R (6.00V power, 3.3V 50Hz PWM) ---
constexpr uint8_t PIN_SERVO_GRIP = 14;  // MG996R Gripper (GPIO21 spare NC)

// --- Stepper Arm: 3x DRV8825 (1/16 microstep, plug-and-play on base 1.07) ---
constexpr uint8_t PIN_BASE_STEP = 42;   // DRV8825 #0 Base Yaw
constexpr uint8_t PIN_BASE_DIR  = 41;
constexpr uint8_t PIN_SHLD_STEP = 40;   // DRV8825 #1 Shoulder
constexpr uint8_t PIN_SHLD_DIR  = 39;
constexpr uint8_t PIN_ELBW_STEP = 47;   // DRV8825 #2 Elbow
constexpr uint8_t PIN_ELBW_DIR  = 38;
constexpr uint8_t PIN_STEP_EN   = 48;   // Shared EN (Active LOW; HIGH = disabled)

// --- Operator UI ---
constexpr uint8_t PIN_BTN_START = 0;    // LA16-11 Start Button (NO -> GND, INPUT_PULLUP)

// ============================================================================
// Safety, Drive, Match & Bus Configuration Constants
// ============================================================================
constexpr float    MAX_DRIVE_PWM_RATIO      = 0.80f;     // Hard cap <= 80% for 12V motor on 14.8V 4S
constexpr uint32_t DRIVE_PWM_FREQ_HZ        = 20000UL;
constexpr uint8_t  DRIVE_PWM_RES_BITS       = 10;
constexpr float    DIFF_CURVE_RATIO         = 1.520f;    // 180-deg curve differential ratio (760/500)
constexpr uint8_t  NUM_TREES                = 3;
constexpr uint16_t L_STRAIGHT_MM            = 2400;

constexpr uint32_t SERVO_PWM_FREQ_HZ        = 50UL;

constexpr uint16_t MATCH_CUTOFF_SEC         = 230;       // 3m50s auto return & arm-pick unload cutoff
constexpr uint16_t MATCH_DURATION_SEC       = 300;       // 5m00s total match duration

constexpr uint32_t I2C0_FREQ_HZ             = 100000UL;  // 100 kHz Standard Mode for ~30-35 cm wire to front Floor 2
constexpr uint8_t  MPU6050_I2C_ADDR         = 0x68;

// --- Arm Limit Switch Home Reference Angles, Motor DIR Invert & Homing Timeout ---
// Base KW12-3 sits facing outward from robot (-90 deg); +90 deg CCW points arm straight into tree (0 deg, +X).
constexpr float    HOME_BASE_DEG            = -90.0f;
constexpr float    HOME_SHLD_DEG            = 135.0f;
constexpr float    HOME_ELBW_DEG            = -110.0f;
constexpr uint32_t HOME_AXIS_TIMEOUT_MS     = 18000UL;

// Flip to true if physical stepper wiring moves opposite to math convention (+Base = CCW from top).
constexpr bool     BASE_DIR_INVERT          = false;
constexpr bool     SHLD_DIR_INVERT          = true;
constexpr bool     ELBW_DIR_INVERT          = true;

// --- Arm GT2 Belt Gear Ratios (measured ~OD 54mm / ~OD 15mm => 80T:20T = 4.0:1 nominal) ---
// Tune if actual 90 deg jog differs (e.g. 3.6f for 54/15 tooth OD, 4.25f for 85T:20T, 14.0f for planetary 1:14).
constexpr float    BASE_GEAR_RATIO          = 4.0f;
constexpr float    SHLD_GEAR_RATIO          = 4.0f;
constexpr float    ELBW_GEAR_RATIO          = 4.0f;

constexpr uint32_t UART1_BAUD               = 115200UL;
constexpr uint32_t UART_LINK_TIMEOUT_MS     = 3000UL;
constexpr uint32_t UART_ACK_TIMEOUT_MS      = 100UL;
constexpr uint32_t UART_HEARTBEAT_PERIOD_MS = 1000UL;
