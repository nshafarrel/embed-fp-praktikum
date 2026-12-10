#pragma once
#include <Arduino.h>

// ============================================================================
// PID Balance Controller untuk Self-Balancing Robot
// Konvensi tanda:
//   - Robot miring ke DEPAN  -> currentAngle > 0, gyroRate > 0
//   - Roda berputar ke DEPAN -> output PWM > 0
// ============================================================================
#ifndef PID_FALL_ANGLE_DEG
  #define PID_FALL_ANGLE_DEG 45.0f
#endif

#ifndef PID_INTEGRAL_LIMIT
  #define PID_INTEGRAL_LIMIT 150.0f
#endif

#ifndef PID_OUTPUT_LIMIT
  #define PID_OUTPUT_LIMIT 255.0f
#endif

struct PidGains {
  float kp = 0.0f;
  float ki = 0.0f;
  float kd = 0.0f;
};

struct PidState {
  float error = 0.0f;
  float integral = 0.0f;
  float output = 0.0f;
  bool fallen = false;
};

static PidGains _pidGains;
static PidState _pidState;

inline void pidSetGains(float kp, float ki, float kd) {
  _pidGains.kp = kp;
  _pidGains.ki = ki;
  _pidGains.kd = kd;
}

inline PidGains pidGetGains() {
  return _pidGains;
}

inline void pidReset() {
  _pidState.error = 0.0f;
  _pidState.integral = 0.0f;
  _pidState.output = 0.0f;
  _pidState.fallen = false;
}

inline void pidInit(float kp, float ki, float kd) {
  pidSetGains(kp, ki, kd);
  pidReset();
}

inline bool pidIsFallen() {
  return _pidState.fallen;
}

inline PidState pidGetState() {
  return _pidState;
}

inline float pidCompute(float targetAngle, float currentAngle, float gyroRate, float dtSec) {
  // Safety cutoff jika robot terjatuh melewati batas sudut aman
  if (fabsf(currentAngle) > PID_FALL_ANGLE_DEG) {
    _pidState.integral = 0.0f;
    _pidState.output = 0.0f;
    _pidState.fallen = true;
    return 0.0f;
  }

  _pidState.fallen = false;

  // error positif saat robot lebih condong ke depan daripada target -> roda dorong maju (+PWM)
  _pidState.error = currentAngle - targetAngle;

  // Integral dengan anti-windup
  _pidState.integral = constrain(
    _pidState.integral + (_pidGains.ki * _pidState.error * dtSec),
    -PID_INTEGRAL_LIMIT,
    PID_INTEGRAL_LIMIT
  );

  // Derivative-on-measurement memakai gyroRate langsung (bebas noise & bebas derivative kick)
  float out = (_pidGains.kp * _pidState.error)
            + _pidState.integral
            + (_pidGains.kd * gyroRate);

  _pidState.output = constrain(out, -PID_OUTPUT_LIMIT, PID_OUTPUT_LIMIT);
  return _pidState.output;
}
