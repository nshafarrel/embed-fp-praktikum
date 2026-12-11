#include <Arduino.h>

// ============================================================================
// MAIN 2: MODE NORMAL (SERIAL MONITOR BIASA + PID KONSTAN & TERKUNCI)
// Environment PlatformIO: env:sbr_normal
// ============================================================================

// --- 1. Mode Program ---
#define SBR_PLOTTER_MODE       0     // 0 = Tampilan Serial Monitor biasa (Pitch Tgt Gyro | Bal L R | BLE | PID)
#define SBR_ALLOW_BLE_PID_TUNE 1     // 0 = PID konstan (terkunci dari tombol tuning HP saat jalan/lomba)
#define SBR_USE_NVS_PID        1     // 1 = Pakai hasil *SAVE# dari Flash (ubah ke 0 jika ingin paksa pakai DEFAULT_*)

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
#define MOTOR_SCALE_LEFT     0.85f
#define MOTOR_SCALE_RIGHT    1.0f

// --- 4. Konfigurasi BLE ---
#define BLE_DEVICE_NAME "SBR_Kelompok_6"
#define BLE_FAILSAFE_MS 300

// --- 5. Nilai Default PID Konstan (cadangan jika Flash kosong / SBR_USE_NVS_PID = 0) ---
#define DEFAULT_KP       60.0f
#define DEFAULT_KI       0.0f
#define DEFAULT_KD       1.40f
#define DEFAULT_TRIM_DEG 6.8f

#include "sbr_core.h"

void setup() {
  sbrSetup();
}

void loop() {
  sbrLoop();
}
