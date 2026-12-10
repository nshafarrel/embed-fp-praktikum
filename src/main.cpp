#include <Arduino.h>

// ============================================================================
// TAHAP 4: INTEGRASI DUAL-CORE SBR (MPU6050 + L9110S + BLE + PID)
// ============================================================================

// --- 1. Konfigurasi Pin & Sensor (sesuai mapping-final-esp32-s3.md) ---
#define MPU_SDA_PIN    17
#define MPU_SCL_PIN    18
#define MPU_PITCH_AXIS 1
#define MPU_SIGN       1.0f

#define MOTOR_A_IA     4
#define MOTOR_A_IB     5
#define MOTOR_B_IA     6
#define MOTOR_B_IB     7
#define MOTOR_A_INVERT false
#define MOTOR_B_INVERT false
#define MOTOR_PWM_FREQ 1000
#define MOTOR_MIN_PWM  0     // Update dengan nilai deadzone setelah wiring motor diperbaiki

// --- 2. Konfigurasi BLE ---
#define BLE_DEVICE_NAME "SBR_KelompokX"
#define BLE_FAILSAFE_MS 300

#include "imu_mpu6050.h"
#include "motor_l9110.h"
#include "pid_controller.h"
#include "remote_types.h"
#include "remote_ble.h"

// --- 3. Parameter Tuning Awal (Mulai dari 0 / rendah saat bench test) ---
static float baseTrimDeg        = 0.0f;  // Sudut keseimbangan alami sasis (deg)
static float maxDriveAngleDeg   = 3.5f;  // Kemiringan maksimal saat maju/mundur penuh
static float maxTurnPwm         = 60.0f; // Kecepatan belok saat jalan
static float spinPwm            = 80.0f; // Kecepatan putar di tempat (L/R)

static portMUX_TYPE _ctrlMux = portMUX_INITIALIZER_UNLOCKED;

struct TelemetryData {
  float pitch = 0.0f;
  float targetPitch = 0.0f;
  float gyroRate = 0.0f;
  float balPwm = 0.0f;
  float leftPwm = 0.0f;
  float rightPwm = 0.0f;
  bool fallen = false;
};

static TelemetryData _telemetry;

// ============================================================================
// CORE 1: Real-Time Control Loop 200 Hz (dt = 5 ms)
// ============================================================================
void controlLoopTask(void* /*pvParameters*/) {
  const TickType_t periodTicks = pdMS_TO_TICKS(5);
  const float dtSec = 0.005f;
  TickType_t lastWakeTime = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&lastWakeTime, periodTicks);

    imuUpdate(dtSec);
    ImuData imu = imuGetData();
    RemoteCommand cmd = remoteGetCommand();

    portENTER_CRITICAL(&_ctrlMux);
    float trim = baseTrimDeg;
    portEXIT_CRITICAL(&_ctrlMux);

    float targetPitch = trim + cmd.tiltAngleDeg + (cmd.throttle * maxDriveAngleDeg);
    float balPwm = pidCompute(targetPitch, imu.filteredAngle, imu.gyroRate, dtSec);

    float leftPwm = 0.0f;
    float rightPwm = 0.0f;

    if (pidIsFallen() || !imu.ok) {
      motorStop();
    } else {
      float turnPwm = (cmd.spin != 0.0f) ? (cmd.spin * spinPwm) : (cmd.steering * maxTurnPwm);
      leftPwm = constrain(balPwm + turnPwm, -255.0f, 255.0f);
      rightPwm = constrain(balPwm - turnPwm, -255.0f, 255.0f);
      motorSetBoth(leftPwm, rightPwm);
    }

    portENTER_CRITICAL(&_ctrlMux);
    _telemetry.pitch = imu.filteredAngle;
    _telemetry.targetPitch = targetPitch;
    _telemetry.gyroRate = imu.gyroRate;
    _telemetry.balPwm = balPwm;
    _telemetry.leftPwm = leftPwm;
    _telemetry.rightPwm = rightPwm;
    _telemetry.fallen = pidIsFallen();
    portEXIT_CRITICAL(&_ctrlMux);
  }
}

// ============================================================================
// Live Tuning via Serial Monitor (Core 0)
// ============================================================================
void handleTuningCommand(String line) {
  line.trim();
  if (line.length() == 0) return;

  char cmdChar = tolower(line.charAt(0));
  float val = line.substring(1).toFloat();
  PidGains g = pidGetGains();

  if (line.startsWith("dz")) {
    int minPwm = (int)line.substring(2).toFloat();
    motorSetDeadzone(minPwm);
    Serial.printf("[TUNE] Deadzone MIN_PWM = %d\n", minPwm);
    return;
  }

  switch (cmdChar) {
    case 'p':
      pidSetGains(val, g.ki, g.kd);
      Serial.printf("[TUNE] Kp=%.2f Ki=%.2f Kd=%.2f\n", val, g.ki, g.kd);
      break;
    case 'i':
      pidSetGains(g.kp, val, g.kd);
      Serial.printf("[TUNE] Kp=%.2f Ki=%.2f Kd=%.2f\n", g.kp, val, g.kd);
      break;
    case 'd':
      pidSetGains(g.kp, g.ki, val);
      Serial.printf("[TUNE] Kp=%.2f Ki=%.2f Kd=%.2f\n", g.kp, g.ki, val);
      break;
    case 't':
      portENTER_CRITICAL(&_ctrlMux);
      baseTrimDeg = val;
      portEXIT_CRITICAL(&_ctrlMux);
      Serial.printf("[TUNE] baseTrimDeg = %.2f deg\n", val);
      break;
    case 'z':
      pidReset();
      Serial.println("[TUNE] PID integral di-reset");
      break;
    default:
      Serial.println("[TUNE] Perintah: p<val> | i<val> | d<val> | t<trimDeg> | dz<minPwm> | z");
      break;
  }
}

// ============================================================================
// CORE 0: Remote BLE + Serial Telemetry & Live Tuning
// ============================================================================
void remoteTelemetryTask(void* /*pvParameters*/) {
  unsigned long lastPrintMs = 0;

  for (;;) {
    remoteUpdate();

    if (Serial.available()) {
      String line = Serial.readStringUntil('\n');
      handleTuningCommand(line);
    }

    if (millis() - lastPrintMs >= 150) {
      lastPrintMs = millis();

      portENTER_CRITICAL(&_ctrlMux);
      TelemetryData t = _telemetry;
      portEXIT_CRITICAL(&_ctrlMux);

      PidGains g = pidGetGains();
      RemoteCommand cmd = remoteGetCommand();

      Serial.printf("Pitch:%+.2f Tgt:%+.2f Gyro:%+.1f | Bal:%+.0f L:%+.0f R:%+.0f | BLE:%s%s | PID(%.1f,%.1f,%.2f)\n",
                    t.pitch, t.targetPitch, t.gyroRate,
                    t.balPwm, t.leftPwm, t.rightPwm,
                    cmd.connected ? "ON" : "OFF",
                    t.fallen ? " [FALLEN]" : "",
                    g.kp, g.ki, g.kd);
    }

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  motorInit();
  motorSetDeadzone(MOTOR_MIN_PWM);

  Serial.println("[INIT] Menginisialisasi MPU6050...");
  while (!imuInit(MPU_SDA_PIN, MPU_SCL_PIN)) {
    Serial.println("[INIT] MPU6050 tidak terdeteksi di I2C! Cek kabel SDA(17)/SCL(18).");
    delay(1000);
  }

  Serial.println("[INIT] JANGAN GERAKKAN ROBOT! Kalibrasi MPU6050 (~1 detik)...");
  imuCalibrate(500);

  // Mulai dengan gain awal kecil (ubah via Serial Monitor saat tuning di lantai)
  pidInit(15.0f, 0.0f, 0.5f);

  remoteInit();

  Serial.println("[INIT] Sistem siap! Menjalankan Dual-Core FreeRTOS (Core 1: PID 200Hz, Core 0: BLE)");
  Serial.println("[TUNE] Ketik di Serial Monitor: p18 | d0.8 | i0.5 | t0.5 | dz40 | z");

  xTaskCreatePinnedToCore(controlLoopTask, "PID_200Hz", 4096, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(remoteTelemetryTask, "BLE_Telem", 4096, NULL, 1, NULL, 0);
}

void loop() {
  // Tidak dipakai karena seluruh pekerjaan berjalan di FreeRTOS Task Core 0 & Core 1
  vTaskDelay(pdMS_TO_TICKS(1000));
}
