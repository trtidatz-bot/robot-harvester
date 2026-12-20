#pragma once

#include <Wire.h>
#include <stdint.h>

struct ImuData {
  bool  imu_ok;
  bool  in_curve_180;
  float roll_deg;
  float pitch_deg;
  float yaw_deg;
  float ax_mg;
  float ay_mg;
  float az_mg;
  float gx_dps;
  float gy_dps;
  float gz_dps;
};

// Initialize MPU6050 state and probe on Wire (0x68).
// Never blocks or hangs if MPU6050 is not attached.
bool imuMpu6050Init(TwoWire& wire);

// Non-blocking periodic update:
// - Re-probes every 3000 ms when disconnected.
// - Collects 50-sample gyro zero calibration non-blockingly on connect.
// - Updates 0.98/0.02 complementary filter every 10 ms and 300 ms hysteresis for in_curve_180.
void imuMpu6050Update(TwoWire& wire, uint32_t nowMs);

// Reset integrated yaw angle to 0 deg.
void imuMpu6050ResetYaw();

// Read latest IMU snapshot.
ImuData imuMpu6050GetData();
