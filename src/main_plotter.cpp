#include <Arduino.h>

// ============================================================================
// MAIN 1: MODE SERIAL PLOTTER + BLE LIVE TUNING + SAVE KE FLASH (NVS)
// Environment PlatformIO: env:sbr_plotter
// ============================================================================

// --- 1. Mode Program ---
#define SBR_PLOTTER_MODE       1     // 1 = Format '>' untuk Serial Plotter (30 ms)
#define SBR_ALLOW_BLE_PID_TUNE 1     // 1 = Izinkan tuning P/I/D/T & *SAVE# dari HP
#define SBR_USE_NVS_PID        1     // 1 = Muat nilai PID tersimpan dari Flash saat boot

// --- 2. Pin & Sensor (sesuai mapping-final-esp32-s3.md) ---
#define MPU_SDA_PIN    17
#define MPU_SCL_PIN    18
#define MPU_PITCH_AXIS 0
#define MPU_SIGN       1.0f

// --- 3. Pin & Kalibrasi Motor L9110S ---
#define MOTOR_A_IA           4
#define MOTOR_A_IB           5
#define MOTOR_B_IA           6
#define MOTOR_B_IB           7
#define MOTOR_A_INVERT       true
#define MOTOR_B_INVERT       false
#define MOTOR_PWM_FREQ       1000
#define MOTOR_MIN_PWM_LEFT   85
#define MOTOR_MIN_PWM_RIGHT  110
#define MOTOR_SCALE_LEFT     0.50f
#define MOTOR_SCALE_RIGHT    1.0f

// --- 4. Konfigurasi BLE ---
#define BLE_DEVICE_NAME "SBR_KelompokX"
#define BLE_FAILSAFE_MS 300

// --- 5. Nilai Default PID (dipakai jika belum pernah tekan SAVE di HP) ---
#define DEFAULT_KP       38.0f
#define DEFAULT_KI       0.5f
#define DEFAULT_KD       1.20f
#define DEFAULT_TRIM_DEG 0.0f

#include "sbr_core.h"

void setup() {
  sbrSetup();
}

void loop() {
  sbrLoop();
}
