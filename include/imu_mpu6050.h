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

// Sumbu utama kemiringan SBR untuk output filteredAngle & gyroRate:
// 0 = Rotasi terhadap sumbu X (Roll)
// 1 = Rotasi terhadap sumbu Y (Pitch)
#ifndef MPU_PITCH_AXIS
  #define MPU_PITCH_AXIS 0
#endif

// Ubah menjadi -1.0f jika saat robot miring ke DEPAN sudutnya terbaca negatif
#ifndef MPU_SIGN
  #define MPU_SIGN 1.0f
#endif

// ============================================================================
// Parameter Kombinasi Filter 3-Axis Gyro + 6-DoF Mahony Quaternion AHRS
// ============================================================================
// 1. Hardware: PLL Gyro Clock + 200 Hz Sync + DLPF ~20 Hz (0x1A = 0x04)
// 2. Median Filter 3-titik per sumbu (X, Y, Z)
#ifndef MPU_USE_GYRO_MEDIAN
  #define MPU_USE_GYRO_MEDIAN 1
#endif

// 3. 2nd-Order Butterworth Biquad LPF per sumbu (Hz)
#ifndef MPU_USE_GYRO_BIQUAD
  #define MPU_USE_GYRO_BIQUAD 1
#endif
#ifndef MPU_GYRO_LPF_HZ
  #define MPU_GYRO_LPF_HZ 20.0f
#endif

// 4. 6-DoF Mahony AHRS Gains (kolaborasi penuh X, Y, Z accel + X, Y, Z gyro)
#ifndef MPU_MAHONY_KP
  #define MPU_MAHONY_KP 1.0f
#endif
#ifndef MPU_MAHONY_KI
  #define MPU_MAHONY_KI 0.05f
#endif

// 5. Deadband kecil (deg/s) untuk output gyroRate ke D-term PID saat diam
#ifndef MPU_GYRO_DEADBAND
  #define MPU_GYRO_DEADBAND 0.05f
#endif

struct ImuData {
  float rawAccelAngle = 0.0f; // Sudut mentah 3D dari accelerometer (derajat)
  float filteredAngle = 0.0f; // Sudut sumbu terpilih hasil fusi 6-DoF Mahony (derajat)
  float rawGyroRate = 0.0f;   // Kecepatan sudut mentah sumbu terpilih (deg/s)
  float gyroRate = 0.0f;      // Kecepatan sudut hasil filter + koreksi bias (deg/s)
  float rollDeg = 0.0f;       // Orientasi absolut sumbu X (derajat)
  float pitchDeg = 0.0f;      // Orientasi absolut sumbu Y (derajat)
  float yawDeg = 0.0f;        // Orientasi relatif sumbu Z (derajat)
  float ax = 0.0f;            // Akselerasi sumbu X (g)
  float ay = 0.0f;            // Akselerasi sumbu Y (g)
  float az = 0.0f;            // Akselerasi sumbu Z (g)
  bool ok = false;            // Status pembacaan I2C terakhir
};

static ImuData _imuData;
static float _gyroOffset[3] = {0.0f, 0.0f, 0.0f};
static float _angleZeroOffset = 0.0f;
static bool _imuInitialized = false;

// State Filter 2: 3-Point Median Filter untuk masing-masing sumbu (0=X, 1=Y, 2=Z)
static float _gyroMedianBuf[3][3] = {{0}};
static uint8_t _gyroMedianIdx = 0;

// State Filter 3: 2nd-Order Butterworth Biquad LPF per sumbu (0=X, 1=Y, 2=Z)
static float _bqZ1[3] = {0.0f, 0.0f, 0.0f};
static float _bqZ2[3] = {0.0f, 0.0f, 0.0f};
static float _bqB0 = 1.0f, _bqB1 = 0.0f, _bqB2 = 0.0f;
static float _bqA1 = 0.0f, _bqA2 = 0.0f;
static float _bqLastDt = -1.0f;

// State Filter 4: Quaternion 6-DoF Mahony AHRS & Integral Bias (X, Y, Z)
static float _q0 = 1.0f, _q1 = 0.0f, _q2 = 0.0f, _q3 = 0.0f;
static float _integralFBx = 0.0f, _integralFBy = 0.0f, _integralFBz = 0.0f;

static float _median3(float a, float b, float c) {
  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}

static void _updateBiquadCoeffs(float dtSec) {
  if (fabsf(dtSec - _bqLastDt) < 0.0002f) return;
  _bqLastDt = dtSec;

  float fs = 1.0f / dtSec;
  float fc = constrain(MPU_GYRO_LPF_HZ, 1.0f, fs * 0.45f);
  float omega = 2.0f * PI * fc / fs;
  float sn = sinf(omega);
  float cs = cosf(omega);
  float alpha = sn / (2.0f * 0.70710678f); // Butterworth Q = 1/sqrt(2)
  float a0 = 1.0f + alpha;

  _bqB0 = ((1.0f - cs) * 0.5f) / a0;
  _bqB1 = (1.0f - cs) / a0;
  _bqB2 = _bqB0;
  _bqA1 = (-2.0f * cs) / a0;
  _bqA2 = (1.0f - alpha) / a0;
}

static float _applyBiquadAxis(uint8_t axis, float x, float dtSec) {
  _updateBiquadCoeffs(dtSec);
  float y = _bqB0 * x + _bqZ1[axis];
  _bqZ1[axis] = _bqB1 * x - _bqA1 * y + _bqZ2[axis];
  _bqZ2[axis] = _bqB2 * x - _bqA2 * y;
  return y;
}

static void _initQuaternionFromEuler(float rollRad, float pitchRad) {
  float cr = cosf(rollRad * 0.5f);
  float sr = sinf(rollRad * 0.5f);
  float cp = cosf(pitchRad * 0.5f);
  float sp = sinf(pitchRad * 0.5f);

  _q0 = cr * cp;
  _q1 = sr * cp;
  _q2 = cr * sp;
  _q3 = -sr * sp;
}

static void _resetFilterStates() {
  for (int ax = 0; ax < 3; ax++) {
    for (int i = 0; i < 3; i++) _gyroMedianBuf[ax][i] = 0.0f;
    _bqZ1[ax] = 0.0f;
    _bqZ2[ax] = 0.0f;
  }
  _gyroMedianIdx = 0;

  _q0 = 1.0f; _q1 = 0.0f; _q2 = 0.0f; _q3 = 0.0f;
  _integralFBx = 0.0f; _integralFBy = 0.0f; _integralFBz = 0.0f;
}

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

inline bool imuInit(int sdaPin = MPU_SDA_PIN, int sclPin = MPU_SCL_PIN) {
  Wire.begin(sdaPin, sclPin);
  Wire.setClock(400000); // Fast Mode I2C 400 kHz

  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission(true) != 0) {
    _imuInitialized = false;
    _imuData.ok = false;
    return false;
  }

  _mpuWriteReg(0x6B, 0x01); // PWR_MGMT_1: PLL Gyro X clock
  delay(50);
  _mpuWriteReg(0x1A, 0x04); // CONFIG: Hardware DLPF ~20 Hz
  _mpuWriteReg(0x19, 0x04); // SMPLRT_DIV: tepat 200 Hz
  _mpuWriteReg(0x1B, 0x00); // GYRO_CONFIG: +/- 250 deg/s
  _mpuWriteReg(0x1C, 0x00); // ACCEL_CONFIG: +/- 2g

  _resetFilterStates();
  _imuInitialized = true;
  _imuData.ok = true;
  return true;
}

inline void imuCalibrate(int samples = 500) {
  if (!_imuInitialized || samples <= 0) return;

  double accSum[3] = {0.0, 0.0, 0.0};
  double gyrSum[3] = {0.0, 0.0, 0.0};
  int validCount = 0;

  for (int i = 0; i < samples; i++) {
    int16_t axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw;
    if (_mpuReadRaw14(axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw)) {
      accSum[0] += (double)axRaw / 16384.0;
      accSum[1] += (double)ayRaw / 16384.0;
      accSum[2] += (double)azRaw / 16384.0;
      gyrSum[0] += (double)gxRaw / 131.0;
      gyrSum[1] += (double)gyRaw / 131.0;
      gyrSum[2] += (double)gzRaw / 131.0;
      validCount++;
    }
    delay(2);
  }

  _resetFilterStates();

  if (validCount > 0) {
    float ax0 = (float)(accSum[0] / validCount);
    float ay0 = (float)(accSum[1] / validCount);
    float az0 = (float)(accSum[2] / validCount);

    _gyroOffset[0] = (float)(gyrSum[0] / validCount);
    _gyroOffset[1] = (float)(gyrSum[1] / validCount);
    _gyroOffset[2] = (float)(gyrSum[2] / validCount);

    // Inisialisasi quaternion langsung ke sudut istirahat 3D saat kalibrasi
    float roll0Rad  = atan2f(ay0, az0);
    float pitch0Rad = atan2f(-ax0, sqrtf(ay0 * ay0 + az0 * az0));
    _initQuaternionFromEuler(roll0Rad, pitch0Rad);

#if MPU_PITCH_AXIS == 0
    _angleZeroOffset = atan2f(ay0, sqrtf(ax0 * ax0 + az0 * az0)) * RAD_TO_DEG;
#else
    _angleZeroOffset = pitch0Rad * RAD_TO_DEG;
#endif
  }

  _imuData.rawAccelAngle = 0.0f;
  _imuData.filteredAngle = 0.0f;
  _imuData.rawGyroRate = 0.0f;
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

  // Konversi seluruh 6 sumbu ke satuan fisik (g dan deg/s)
  float ax = (float)axRaw / 16384.0f;
  float ay = (float)ayRaw / 16384.0f;
  float az = (float)azRaw / 16384.0f;
  _imuData.ax = ax;
  _imuData.ay = ay;
  _imuData.az = az;

  float gDeg[3] = {
    ((float)gxRaw / 131.0f) - _gyroOffset[0],
    ((float)gyRaw / 131.0f) - _gyroOffset[1],
    ((float)gzRaw / 131.0f) - _gyroOffset[2]
  };

#if MPU_PITCH_AXIS == 0
  _imuData.rawGyroRate = gDeg[0] * MPU_SIGN;
#else
  _imuData.rawGyroRate = gDeg[1] * MPU_SIGN;
#endif

  // --- Filter 2 & 3: Median 3-Titik + 2nd-Order Butterworth Biquad untuk X, Y, Z ---
#if MPU_USE_GYRO_MEDIAN
  for (int i = 0; i < 3; i++) {
    _gyroMedianBuf[i][_gyroMedianIdx] = gDeg[i];
    gDeg[i] = _median3(_gyroMedianBuf[i][0], _gyroMedianBuf[i][1], _gyroMedianBuf[i][2]);
  }
  _gyroMedianIdx = (_gyroMedianIdx + 1) % 3;
#endif

#if MPU_USE_GYRO_BIQUAD
  for (uint8_t i = 0; i < 3; i++) {
    gDeg[i] = _applyBiquadAxis(i, gDeg[i], dtSec);
  }
#endif

  // Konversi ke rad/s untuk integrasi Quaternion 3D
  float gx = gDeg[0] * DEG_TO_RAD;
  float gy = gDeg[1] * DEG_TO_RAD;
  float gz = gDeg[2] * DEG_TO_RAD;

  // --- Filter 4: Vibration-Gated 6-DoF Mahony Quaternion AHRS ---
  float accelMag = sqrtf(ax * ax + ay * ay + az * az);
  float accelErr = fabsf(accelMag - 1.0f);

  if (accelMag > 0.01f && accelErr <= 0.35f) {
    float invNorm = 1.0f / accelMag;
    float axn = ax * invNorm;
    float ayn = ay * invNorm;
    float azn = az * invNorm;

    // Proyeksi vektor gravitasi yang diprediksi oleh quaternion saat ini
    float vx = 2.0f * (_q1 * _q3 - _q0 * _q2);
    float vy = 2.0f * (_q0 * _q1 + _q2 * _q3);
    float vz = _q0 * _q0 - _q1 * _q1 - _q2 * _q2 + _q3 * _q3;

    // Cross-product error antara gravitasi terukur 3D vs prediksi quaternion
    float ex = (ayn * vz - azn * vy);
    float ey = (azn * vx - axn * vz);
    float ez = (axn * vy - ayn * vx);

    // Kurangi gain koreksi accel secara adaptif saat ada getaran motor
    float kpEff = MPU_MAHONY_KP / (1.0f + 25.0f * accelErr * accelErr);

    if (MPU_MAHONY_KI > 0.0f) {
      _integralFBx += MPU_MAHONY_KI * ex * dtSec;
      _integralFBy += MPU_MAHONY_KI * ey * dtSec;
      _integralFBz += MPU_MAHONY_KI * ez * dtSec;
      gx += _integralFBx;
      gy += _integralFBy;
      gz += _integralFBz;
    }

    gx += kpEff * ex;
    gy += kpEff * ey;
    gz += kpEff * ez;
  }

  // Integrasi quaternion 3D (orde-1, normalisasi ulang)
  float halfDt = 0.5f * dtSec;
  float qa = _q0, qb = _q1, qc = _q2, qd = _q3;
  _q0 += (-qb * gx - qc * gy - qd * gz) * halfDt;
  _q1 += ( qa * gx + qc * gz - qd * gy) * halfDt;
  _q2 += ( qa * gy - qb * gz + qd * gx) * halfDt;
  _q3 += ( qa * gz + qb * gy - qc * gx) * halfDt;

  float qNorm = sqrtf(_q0 * _q0 + _q1 * _q1 + _q2 * _q2 + _q3 * _q3);
  if (qNorm > 0.0f) {
    float invQ = 1.0f / qNorm;
    _q0 *= invQ; _q1 *= invQ; _q2 *= invQ; _q3 *= invQ;
  }

  // Ekstraksi sudut Euler 3D dari Quaternion
  _imuData.rollDeg  = atan2f(2.0f * (_q0 * _q1 + _q2 * _q3),
                             1.0f - 2.0f * (_q1 * _q1 + _q2 * _q2)) * RAD_TO_DEG;
  float sinp = constrain(2.0f * (_q0 * _q2 - _q3 * _q1), -1.0f, 1.0f);
  _imuData.pitchDeg = asinf(sinp) * RAD_TO_DEG;
  _imuData.yawDeg   = atan2f(2.0f * (_q0 * _q3 + _q1 * _q2),
                             1.0f - 2.0f * (_q2 * _q2 + _q3 * _q3)) * RAD_TO_DEG;

#if MPU_PITCH_AXIS == 0
  float rawAcc3D = atan2f(ay, sqrtf(ax * ax + az * az)) * RAD_TO_DEG;
  _imuData.filteredAngle = (_imuData.rollDeg - _angleZeroOffset) * MPU_SIGN;
  float rateOut = (gDeg[0] + (_integralFBx * RAD_TO_DEG)) * MPU_SIGN;
#else
  float rawAcc3D = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
  _imuData.filteredAngle = (_imuData.pitchDeg - _angleZeroOffset) * MPU_SIGN;
  float rateOut = (gDeg[1] + (_integralFBy * RAD_TO_DEG)) * MPU_SIGN;
#endif

  _imuData.rawAccelAngle = (rawAcc3D - _angleZeroOffset) * MPU_SIGN;
  _imuData.gyroRate      = (fabsf(rateOut) < MPU_GYRO_DEADBAND) ? 0.0f : rateOut;
  _imuData.ok = true;
  return true;
}

inline ImuData imuGetData() {
  return _imuData;
}
