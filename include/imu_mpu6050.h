#pragma once
#include <Arduino.h>
#include <Wire.h>

// ============================================================================
// Konfigurasi Default MPU6050 (bisa di-override sebelum #include "imu_mpu6050.h")
// ============================================================================
#ifndef MPU_SDA_PIN
  #define MPU_SDA_PIN 17
#endif

#ifndef MPU_SCL_PIN
  #define MPU_SCL_PIN 18
#endif

#ifndef MPU_ADDR
  #define MPU_ADDR 0x68
#endif

// Pilih sumbu kemiringan sesuai orientasi pemasangan MPU6050 di chassis:
// 0 = Pitch terhadap sumbu X (atan2(ay, az) + gx)
// 1 = Pitch terhadap sumbu Y (atan2(-ax, az) + gy)
#ifndef MPU_PITCH_AXIS
  #define MPU_PITCH_AXIS 1
#endif

// Ubah menjadi -1.0f jika saat robot miring ke DEPAN sudutnya terbaca negatif
#ifndef MPU_SIGN
  #define MPU_SIGN 1.0f
#endif

// Bobot Complementary Filter (0.98 = 98% Gyro + 2% Accelerometer)
#ifndef MPU_COMP_ALPHA
  #define MPU_COMP_ALPHA 0.98f
#endif

struct ImuData {
  float rawAccelAngle = 0.0f; // Sudut mentah dari accelerometer (derajat)
  float filteredAngle = 0.0f; // Sudut hasil Complementary Filter (derajat)
  float gyroRate = 0.0f;      // Kecepatan sudut (derajat/detik)
  float ax = 0.0f;            // Akselerasi sumbu X (g)
  float ay = 0.0f;            // Akselerasi sumbu Y (g)
  float az = 0.0f;            // Akselerasi sumbu Z (g)
  bool ok = false;            // Status pembacaan I2C terakhir
};

static ImuData _imuData;
static float _gyroOffset = 0.0f;
static float _angleZeroOffset = 0.0f;
static bool _imuInitialized = false;

static void _mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission(true);
}

static bool _mpuReadRaw14(int16_t& ax, int16_t& ay, int16_t& az,
                          int16_t& gx, int16_t& gy, int16_t& gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // Register awal ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;

  uint8_t count = Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14, (uint8_t)true);
  if (count != 14) return false;

  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // Lewati 2 byte temperatur
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
  return true;
}

static void _computeAxisFromRaw(int16_t axRaw, int16_t ayRaw, int16_t azRaw,
                                int16_t gxRaw, int16_t gyRaw,
                                float& accelAngleOut, float& gyroRateOut) {
  // Skala default: Accel +/-2g -> 16384 LSB/g, Gyro +/-250 deg/s -> 131 LSB/(deg/s)
  _imuData.ax = (float)axRaw / 16384.0f;
  _imuData.ay = (float)ayRaw / 16384.0f;
  _imuData.az = (float)azRaw / 16384.0f;

#if MPU_PITCH_AXIS == 0
  accelAngleOut = atan2f(_imuData.ay, _imuData.az) * RAD_TO_DEG;
  gyroRateOut   = (float)gxRaw / 131.0f;
#else
  accelAngleOut = atan2f(-_imuData.ax, _imuData.az) * RAD_TO_DEG;
  gyroRateOut   = (float)gyRaw / 131.0f;
#endif
}

inline bool imuInit(int sdaPin = MPU_SDA_PIN, int sclPin = MPU_SCL_PIN) {
  Wire.begin(sdaPin, sclPin);
  Wire.setClock(400000); // Fast Mode I2C 400 kHz

  // Cek apakah MPU6050 merespons di bus I2C
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission(true) != 0) {
    _imuInitialized = false;
    _imuData.ok = false;
    return false;
  }

  _mpuWriteReg(0x6B, 0x00); // PWR_MGMT_1: bangunkan MPU6050 dari mode sleep
  delay(50);
  _mpuWriteReg(0x1A, 0x03); // CONFIG: DLPF ~44 Hz untuk meredam getaran motor
  _mpuWriteReg(0x1B, 0x00); // GYRO_CONFIG: +/- 250 deg/s
  _mpuWriteReg(0x1C, 0x00); // ACCEL_CONFIG: +/- 2g

  _imuInitialized = true;
  _imuData.ok = true;
  return true;
}

inline void imuCalibrate(int samples = 500) {
  if (!_imuInitialized || samples <= 0) return;

  double gyroSum = 0.0;
  double angleSum = 0.0;
  int validCount = 0;

  for (int i = 0; i < samples; i++) {
    int16_t axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw;
    if (_mpuReadRaw14(axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw)) {
      float accAng = 0.0f;
      float gyrRate = 0.0f;
      _computeAxisFromRaw(axRaw, ayRaw, azRaw, gxRaw, gyRaw, accAng, gyrRate);
      angleSum += accAng;
      gyroSum += gyrRate;
      validCount++;
    }
    delay(2);
  }

  if (validCount > 0) {
    _angleZeroOffset = (float)(angleSum / validCount);
    _gyroOffset = (float)(gyroSum / validCount);
  }

  _imuData.rawAccelAngle = 0.0f;
  _imuData.filteredAngle = 0.0f;
  _imuData.gyroRate = 0.0f;
}

inline bool imuUpdate(float dtSec) {
  if (!_imuInitialized || dtSec <= 0.0f) {
    _imuData.ok = false;
    return false;
  }

  int16_t axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw;
  if (!_mpuReadRaw14(axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw)) {
    _imuData.ok = false;
    return false;
  }

  float accAng = 0.0f;
  float gyrRate = 0.0f;
  _computeAxisFromRaw(axRaw, ayRaw, azRaw, gxRaw, gyRaw, accAng, gyrRate);

  _imuData.rawAccelAngle = (accAng - _angleZeroOffset) * MPU_SIGN;
  _imuData.gyroRate = (gyrRate - _gyroOffset) * MPU_SIGN;

  // Complementary Filter: gabungkan integrasi gyro jangka pendek + accel jangka panjang
  const float alpha = MPU_COMP_ALPHA;
  _imuData.filteredAngle = alpha * (_imuData.filteredAngle + (_imuData.gyroRate * dtSec))
                         + (1.0f - alpha) * _imuData.rawAccelAngle;
  _imuData.ok = true;
  return true;
}

inline ImuData imuGetData() {
  return _imuData;
}
