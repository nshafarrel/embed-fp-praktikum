#pragma once
#include <Arduino.h>

// ============================================================================
// Konfigurasi Default L9110 / L9110S (bisa di-override sebelum #include)
// ============================================================================
#ifndef MOTOR_A_IA
  #define MOTOR_A_IA 4
#endif
#ifndef MOTOR_A_IB
  #define MOTOR_A_IB 5
#endif
#ifndef MOTOR_B_IA
  #define MOTOR_B_IA 6
#endif
#ifndef MOTOR_B_IB
  #define MOTOR_B_IB 7
#endif

// Set true jika arah putaran motor terbalik saat diberi PWM positif
#ifndef MOTOR_A_INVERT
  #define MOTOR_A_INVERT false
#endif
#ifndef MOTOR_B_INVERT
  #define MOTOR_B_INVERT false
#endif

#ifndef MOTOR_PWM_FREQ
  #define MOTOR_PWM_FREQ 1000  // 1 kHz (ideal untuk L9110S BJT)
#endif
#ifndef MOTOR_PWM_RES
  #define MOTOR_PWM_RES 8      // 8-bit (0..255)
#endif
#ifndef MOTOR_MIN_PWM
  #define MOTOR_MIN_PWM 0
#endif

// Deadzone & pengali kecepatan masing-masing roda (untuk menyamakan kiri vs kanan)
#ifndef MOTOR_MIN_PWM_LEFT
  #define MOTOR_MIN_PWM_LEFT MOTOR_MIN_PWM
#endif
#ifndef MOTOR_MIN_PWM_RIGHT
  #define MOTOR_MIN_PWM_RIGHT MOTOR_MIN_PWM
#endif
#ifndef MOTOR_SCALE_LEFT
  #define MOTOR_SCALE_LEFT 1.0f
#endif
#ifndef MOTOR_SCALE_RIGHT
  #define MOTOR_SCALE_RIGHT 1.0f
#endif

static int _motorMinPwmLeft   = MOTOR_MIN_PWM_LEFT;
static int _motorMinPwmRight  = MOTOR_MIN_PWM_RIGHT;
static float _motorScaleLeft  = MOTOR_SCALE_LEFT;
static float _motorScaleRight = MOTOR_SCALE_RIGHT;

// Mendukung Arduino-ESP32 Core 2.x maupun Core 3.x
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  static void _pwmAttachPin(uint8_t pin, uint8_t /*channel*/) {
    ledcAttach(pin, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
  }
  static void _pwmWritePin(uint8_t pin, uint8_t /*channel*/, uint32_t duty) {
    ledcWrite(pin, duty);
  }
#else
  static void _pwmAttachPin(uint8_t pin, uint8_t channel) {
    ledcSetup(channel, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
    ledcAttachPin(pin, channel);
  }
  static void _pwmWritePin(uint8_t /*pin*/, uint8_t channel, uint32_t duty) {
    ledcWrite(channel, duty);
  }
#endif

static int _applyDeadzone(float pwm, int minPwmCfg) {
  float mag = fabsf(pwm);
  if (mag < 2.0f) return 0; // Deadband kecil agar tenang di titik tegak

  float sign = (pwm > 0.0f) ? 1.0f : -1.0f;
  if (mag > 255.0f) mag = 255.0f;

  int minPwm = constrain(minPwmCfg, 0, 254);
  int scaled = 0;
  if (mag < 15.0f) {
    // Soft ramp 0 -> minPwm agar perubahan arah kecil tidak membanting sasis
    scaled = (int)roundf((mag / 15.0f) * minPwm);
  } else {
    scaled = (int)roundf(minPwm + ((mag - 15.0f) / 240.0f) * (255.0f - minPwm));
  }
  return (int)sign * constrain(scaled, 0, 255);
}

static void _driveChannel(uint8_t pinA, uint8_t chA,
                          uint8_t pinB, uint8_t chB,
                          float pwm, bool invert,
                          int minPwmCfg, float scale) {
  float scaledPwm = constrain(pwm * scale, -255.0f, 255.0f);
  int val = _applyDeadzone(invert ? -scaledPwm : scaledPwm, minPwmCfg);

  if (val > 0) {
    _pwmWritePin(pinA, chA, (uint32_t)val);
    _pwmWritePin(pinB, chB, 0);
  } else if (val < 0) {
    _pwmWritePin(pinA, chA, 0);
    _pwmWritePin(pinB, chB, (uint32_t)(-val));
  } else {
    _pwmWritePin(pinA, chA, 0);
    _pwmWritePin(pinB, chB, 0);
  }
}

inline void motorSetDeadzone(int minPwm) {
  int clamped = constrain(minPwm, 0, 254);
  _motorMinPwmLeft = clamped;
  _motorMinPwmRight = clamped;
}

inline void motorSetDeadzoneLeft(int minPwm) {
  _motorMinPwmLeft = constrain(minPwm, 0, 254);
}

inline void motorSetDeadzoneRight(int minPwm) {
  _motorMinPwmRight = constrain(minPwm, 0, 254);
}

inline void motorSetScaleLeft(float scale) {
  _motorScaleLeft = constrain(scale, 0.1f, 2.0f);
}

inline void motorSetScaleRight(float scale) {
  _motorScaleRight = constrain(scale, 0.1f, 2.0f);
}

inline void motorStop() {
  _pwmWritePin(MOTOR_A_IA, 0, 0);
  _pwmWritePin(MOTOR_A_IB, 1, 0);
  _pwmWritePin(MOTOR_B_IA, 2, 0);
  _pwmWritePin(MOTOR_B_IB, 3, 0);
}

inline void motorInit() {
  _pwmAttachPin(MOTOR_A_IA, 0);
  _pwmAttachPin(MOTOR_A_IB, 1);
  _pwmAttachPin(MOTOR_B_IA, 2);
  _pwmAttachPin(MOTOR_B_IB, 3);
  motorStop();
}

inline void motorSetLeft(float pwm) {
  _driveChannel(MOTOR_A_IA, 0, MOTOR_A_IB, 1, pwm, MOTOR_A_INVERT,
                _motorMinPwmLeft, _motorScaleLeft);
}

inline void motorSetRight(float pwm) {
  _driveChannel(MOTOR_B_IA, 2, MOTOR_B_IB, 3, pwm, MOTOR_B_INVERT,
                _motorMinPwmRight, _motorScaleRight);
}

inline void motorSetBoth(float leftPwm, float rightPwm) {
  motorSetLeft(leftPwm);
  motorSetRight(rightPwm);
}
