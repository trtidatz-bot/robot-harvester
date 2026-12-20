#include "imu_mpu6050.h"

#include <Arduino.h>
#include <math.h>

#include "pinout.h"

namespace {

constexpr uint8_t REG_CONFIG       = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG  = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;
constexpr uint8_t REG_WHO_AM_I     = 0x75;

constexpr float ACCEL_LSB_PER_G   = 8192.0f;  // +/- 4g
constexpr float GYRO_LSB_PER_DPS  = 65.5f;    // +/- 500 dps
constexpr float RAD_TO_DEG_F      = 57.2957795f;

constexpr uint32_t IMU_REPROBE_MS     = 3000UL;
constexpr uint32_t IMU_CALIB_STEP_MS  = 4UL;
constexpr uint16_t IMU_CALIB_SAMPLES  = 50U;
constexpr uint32_t IMU_UPDATE_MS      = 10UL;
constexpr float    CURVE_GZ_THRESH_DPS = 18.0f;
constexpr uint32_t CURVE_HOLD_MS      = 300UL;
constexpr uint8_t  MAX_CONSEC_I2C_ERR = 5U;

enum class ImuState : uint8_t {
  DISCONNECTED = 0,
  CALIBRATING,
  READY
};

ImuState s_state = ImuState::DISCONNECTED;
ImuData  s_data{};

uint32_t s_lastProbeMs    = 0;
uint32_t s_lastSampleMs   = 0;
uint32_t s_lastUpdateUs   = 0;
uint32_t s_lastCurveGzMs  = 0;
uint8_t  s_consecErrCount = 0;

uint16_t s_calibCount = 0;
int32_t  s_calibSumGx = 0;
int32_t  s_calibSumGy = 0;
int32_t  s_calibSumGz = 0;
float    s_biasGxRaw  = 0.0f;
float    s_biasGyRaw  = 0.0f;
float    s_biasGzRaw  = 0.0f;
bool     s_anglesSeeded = false;

bool writeReg(TwoWire& wire, uint8_t reg, uint8_t val) {
  wire.beginTransmission(MPU6050_I2C_ADDR);
  wire.write(reg);
  wire.write(val);
  return wire.endTransmission() == 0;
}

bool readRegs(TwoWire& wire, uint8_t startReg, uint8_t count, uint8_t* outBuf) {
  wire.beginTransmission(MPU6050_I2C_ADDR);
  wire.write(startReg);
  if (wire.endTransmission(false) != 0) {
    return false;
  }
  const uint8_t got = wire.requestFrom(static_cast<int>(MPU6050_I2C_ADDR), static_cast<int>(count));
  if (got != count) {
    while (wire.available() > 0) {
      (void)wire.read();
    }
    return false;
  }
  for (uint8_t i = 0; i < count; ++i) {
    outBuf[i] = static_cast<uint8_t>(wire.read());
  }
  return true;
}

bool readRawImu(
    TwoWire& wire,
    int16_t& ax,
    int16_t& ay,
    int16_t& az,
    int16_t& gx,
    int16_t& gy,
    int16_t& gz) {
  uint8_t buf[14] = {};
  if (!readRegs(wire, REG_ACCEL_XOUT_H, sizeof(buf), buf)) {
    return false;
  }
  ax = static_cast<int16_t>((static_cast<uint16_t>(buf[0]) << 8) | buf[1]);
  ay = static_cast<int16_t>((static_cast<uint16_t>(buf[2]) << 8) | buf[3]);
  az = static_cast<int16_t>((static_cast<uint16_t>(buf[4]) << 8) | buf[5]);
  // buf[6..7] = temperature (unused)
  gx = static_cast<int16_t>((static_cast<uint16_t>(buf[8]) << 8) | buf[9]);
  gy = static_cast<int16_t>((static_cast<uint16_t>(buf[10]) << 8) | buf[11]);
  gz = static_cast<int16_t>((static_cast<uint16_t>(buf[12]) << 8) | buf[13]);
  return true;
}

float wrapAngle180(float deg) {
  while (deg >= 180.0f) {
    deg -= 360.0f;
  }
  while (deg < -180.0f) {
    deg += 360.0f;
  }
  return deg;
}

void resetDisconnectedState() {
  s_state           = ImuState::DISCONNECTED;
  s_data.imu_ok     = false;
  s_data.in_curve_180 = false;
  s_consecErrCount  = 0;
  s_anglesSeeded    = false;
}

bool probeAndConfigure(TwoWire& wire, uint32_t nowMs) {
  uint8_t who = 0;
  if (!readRegs(wire, REG_WHO_AM_I, 1, &who)) {
    return false;
  }
  // Accept standard 0x68 and known GY-521 clone WHO_AM_I IDs.
  if (who != 0x68U && who != 0x69U && who != 0x70U && who != 0x72U && who != 0x98U) {
    return false;
  }

  if (!writeReg(wire, REG_PWR_MGMT_1, 0x00U)) return false;
  if (!writeReg(wire, REG_CONFIG, 0x03U)) return false;        // DLPF ~42 Hz
  if (!writeReg(wire, REG_GYRO_CONFIG, 0x08U)) return false;   // +/- 500 dps
  if (!writeReg(wire, REG_ACCEL_CONFIG, 0x08U)) return false;  // +/- 4g

  s_state          = ImuState::CALIBRATING;
  s_calibCount     = 0;
  s_calibSumGx     = 0;
  s_calibSumGy     = 0;
  s_calibSumGz     = 0;
  s_consecErrCount = 0;
  s_anglesSeeded   = false;
  s_lastSampleMs   = nowMs;
  s_data.imu_ok    = false;
  s_data.in_curve_180 = false;
  return true;
}

}  // namespace

bool imuMpu6050Init(TwoWire& wire) {
  s_data = ImuData{};
  const uint32_t nowMs = millis();
  s_lastProbeMs = nowMs;
  if (!probeAndConfigure(wire, nowMs)) {
    resetDisconnectedState();
    return false;
  }
  return true;
}

void imuMpu6050Update(TwoWire& wire, uint32_t nowMs) {
  if (s_state == ImuState::DISCONNECTED) {
    if (nowMs - s_lastProbeMs < IMU_REPROBE_MS) {
      return;
    }
    s_lastProbeMs = nowMs;
    probeAndConfigure(wire, nowMs);
    return;
  }

  if (s_state == ImuState::CALIBRATING) {
    if (nowMs - s_lastSampleMs < IMU_CALIB_STEP_MS) {
      return;
    }
    s_lastSampleMs = nowMs;

    int16_t ax, ay, az, gx, gy, gz;
    if (!readRawImu(wire, ax, ay, az, gx, gy, gz)) {
      if (++s_consecErrCount >= MAX_CONSEC_I2C_ERR) {
        resetDisconnectedState();
        s_lastProbeMs = nowMs;
      }
      return;
    }
    s_consecErrCount = 0;

    s_calibSumGx += gx;
    s_calibSumGy += gy;
    s_calibSumGz += gz;
    ++s_calibCount;

    if (s_calibCount >= IMU_CALIB_SAMPLES) {
      s_biasGxRaw = static_cast<float>(s_calibSumGx) / static_cast<float>(IMU_CALIB_SAMPLES);
      s_biasGyRaw = static_cast<float>(s_calibSumGy) / static_cast<float>(IMU_CALIB_SAMPLES);
      s_biasGzRaw = static_cast<float>(s_calibSumGz) / static_cast<float>(IMU_CALIB_SAMPLES);

      const float axG = static_cast<float>(ax) / ACCEL_LSB_PER_G;
      const float ayG = static_cast<float>(ay) / ACCEL_LSB_PER_G;
      const float azG = static_cast<float>(az) / ACCEL_LSB_PER_G;
      s_data.roll_deg  = atan2f(ayG, azG) * RAD_TO_DEG_F;
      s_data.pitch_deg = atan2f(-axG, sqrtf(ayG * ayG + azG * azG)) * RAD_TO_DEG_F;
      s_data.yaw_deg   = 0.0f;
      s_anglesSeeded   = true;

      s_state        = ImuState::READY;
      s_data.imu_ok  = true;
      s_lastSampleMs = nowMs;
      s_lastUpdateUs = micros();
    }
    return;
  }

  // State == READY: run 10 ms complementary filter update
  if (nowMs - s_lastSampleMs < IMU_UPDATE_MS) {
    return;
  }
  s_lastSampleMs = nowMs;

  int16_t ax, ay, az, gx, gy, gz;
  if (!readRawImu(wire, ax, ay, az, gx, gy, gz)) {
    if (++s_consecErrCount >= MAX_CONSEC_I2C_ERR) {
      resetDisconnectedState();
      s_lastProbeMs = nowMs;
    }
    return;
  }
  s_consecErrCount = 0;

  const uint32_t nowUs = micros();
  float dt = static_cast<float>(nowUs - s_lastUpdateUs) * 1.0e-6f;
  s_lastUpdateUs = nowUs;
  if (dt <= 0.0f || dt > 0.25f) {
    dt = static_cast<float>(IMU_UPDATE_MS) * 1.0e-3f;
  }

  const float axG = static_cast<float>(ax) / ACCEL_LSB_PER_G;
  const float ayG = static_cast<float>(ay) / ACCEL_LSB_PER_G;
  const float azG = static_cast<float>(az) / ACCEL_LSB_PER_G;

  s_data.ax_mg = axG * 1000.0f;
  s_data.ay_mg = ayG * 1000.0f;
  s_data.az_mg = azG * 1000.0f;

  s_data.gx_dps = (static_cast<float>(gx) - s_biasGxRaw) / GYRO_LSB_PER_DPS;
  s_data.gy_dps = (static_cast<float>(gy) - s_biasGyRaw) / GYRO_LSB_PER_DPS;
  s_data.gz_dps = (static_cast<float>(gz) - s_biasGzRaw) / GYRO_LSB_PER_DPS;

  const float accelRoll  = atan2f(ayG, azG) * RAD_TO_DEG_F;
  const float accelPitch = atan2f(-axG, sqrtf(ayG * ayG + azG * azG)) * RAD_TO_DEG_F;

  if (!s_anglesSeeded) {
    s_data.roll_deg  = accelRoll;
    s_data.pitch_deg = accelPitch;
    s_anglesSeeded   = true;
  } else {
    s_data.roll_deg  = 0.98f * (s_data.roll_deg + s_data.gx_dps * dt) + 0.02f * accelRoll;
    s_data.pitch_deg = 0.98f * (s_data.pitch_deg + s_data.gy_dps * dt) + 0.02f * accelPitch;
  }

  // Deadband tiny gyro drift (< 0.4 dps) to keep yaw stable at rest.
  const float gzFiltered = (fabsf(s_data.gz_dps) < 0.4f) ? 0.0f : s_data.gz_dps;
  s_data.yaw_deg = wrapAngle180(s_data.yaw_deg + gzFiltered * dt);

  // 180-deg curve detection with 300 ms hold hysteresis to prevent chatter.
  if (fabsf(s_data.gz_dps) > CURVE_GZ_THRESH_DPS) {
    s_data.in_curve_180 = true;
    s_lastCurveGzMs = nowMs;
  } else if (s_data.in_curve_180 && (nowMs - s_lastCurveGzMs >= CURVE_HOLD_MS)) {
    s_data.in_curve_180 = false;
  }
}

void imuMpu6050ResetYaw() {
  s_data.yaw_deg = 0.0f;
}

ImuData imuMpu6050GetData() {
  return s_data;
}
