#pragma once
#include <Arduino.h>
#include <Preferences.h>

#include "imu_mpu6050.h"
#include "motor_l9110.h"
#include "pid_controller.h"
#include "remote_types.h"
#include "remote_ble.h"

// ============================================================================
// Konfigurasi Mode (di-set di main_plotter.cpp atau main.cpp sebelum #include)
// ============================================================================
#ifndef SBR_PLOTTER_MODE
  #define SBR_PLOTTER_MODE 0
#endif

#ifndef SBR_ALLOW_BLE_PID_TUNE
  #define SBR_ALLOW_BLE_PID_TUNE 1
#endif

#ifndef SBR_USE_NVS_PID
  #define SBR_USE_NVS_PID 1
#endif

#ifndef DEFAULT_KP
  #define DEFAULT_KP 38.0f
#endif
#ifndef DEFAULT_KI
  #define DEFAULT_KI 0.5f
#endif
#ifndef DEFAULT_KD
  #define DEFAULT_KD 1.20f
#endif
#ifndef DEFAULT_TRIM_DEG
  #define DEFAULT_TRIM_DEG 0.0f
#endif

static float baseTrimDeg        = DEFAULT_TRIM_DEG;
static float maxDriveAngleDeg   = 3.5f;
static float maxTurnPwm         = 60.0f;
static float spinPwm            = 80.0f;

static portMUX_TYPE _ctrlMux = portMUX_INITIALIZER_UNLOCKED;
static bool manualMotorMode = false;
static float manualLeftPwm  = 0.0f;
static float manualRightPwm = 0.0f;
static bool plotterMode     = (SBR_PLOTTER_MODE != 0);

static Preferences _nvsPrefs;

struct TelemetryData {
  float rawPitch = 0.0f;
  float pitch = 0.0f;
  float targetPitch = 0.0f;
  float gyroRate = 0.0f;
  float pTerm = 0.0f;
  float iTerm = 0.0f;
  float dTerm = 0.0f;
  float balPwm = 0.0f;
  float leftPwm = 0.0f;
  float rightPwm = 0.0f;
  bool fallen = false;
};

static TelemetryData _telemetry;

// ============================================================================
// Penyimpanan PID ke Memori Flash ESP32-S3 (NVS / Preferences)
// ============================================================================
inline void sendPidToPhone(const char* prefix = "") {
  PidGains g = pidGetGains();
  portENTER_CRITICAL(&_ctrlMux);
  float trim = baseTrimDeg;
  portEXIT_CRITICAL(&_ctrlMux);

  char buf[72];
  snprintf(buf, sizeof(buf), "*T%sP:%.1f I:%.1f D:%.2f T:%+.1f*",
           prefix, g.kp, g.ki, g.kd, trim);
  remoteSendText(buf);
}

inline void sbrLoadPidFromFlash() {
  float kp = DEFAULT_KP;
  float ki = DEFAULT_KI;
  float kd = DEFAULT_KD;
  float trim = DEFAULT_TRIM_DEG;

#if SBR_USE_NVS_PID
  _nvsPrefs.begin("sbr_pid", true);
  bool hasSaved = _nvsPrefs.getBool("saved", false);
  if (hasSaved) {
    kp   = _nvsPrefs.getFloat("kp", DEFAULT_KP);
    ki   = _nvsPrefs.getFloat("ki", DEFAULT_KI);
    kd   = _nvsPrefs.getFloat("kd", DEFAULT_KD);
    trim = _nvsPrefs.getFloat("trim", DEFAULT_TRIM_DEG);
  }
  _nvsPrefs.end();

  if (hasSaved) {
    Serial.printf("[NVS] Memuat PID tersimpan dari Flash: Kp=%.1f Ki=%.1f Kd=%.2f Trim=%+.1f\n",
                  kp, ki, kd, trim);
  } else {
    Serial.printf("[NVS] Belum ada PID di Flash -> pakai default: Kp=%.1f Ki=%.1f Kd=%.2f Trim=%+.1f\n",
                  kp, ki, kd, trim);
  }
#else
  Serial.printf("[PID] Mode konstanta kode: Kp=%.1f Ki=%.1f Kd=%.2f Trim=%+.1f\n",
                kp, ki, kd, trim);
#endif

  pidInit(kp, ki, kd);
  portENTER_CRITICAL(&_ctrlMux);
  baseTrimDeg = trim;
  portEXIT_CRITICAL(&_ctrlMux);
}

inline void sbrSavePidToFlash() {
  PidGains g = pidGetGains();
  portENTER_CRITICAL(&_ctrlMux);
  float trim = baseTrimDeg;
  portEXIT_CRITICAL(&_ctrlMux);

  _nvsPrefs.begin("sbr_pid", false);
  _nvsPrefs.putBool("saved", true);
  _nvsPrefs.putFloat("kp", g.kp);
  _nvsPrefs.putFloat("ki", g.ki);
  _nvsPrefs.putFloat("kd", g.kd);
  _nvsPrefs.putFloat("trim", trim);
  _nvsPrefs.end();

  Serial.printf("[NVS] PID TERSIMPAN KE FLASH! Kp=%.1f Ki=%.1f Kd=%.2f Trim=%+.1f\n",
                g.kp, g.ki, g.kd, trim);
  sendPidToPhone("SAVED ");
}

inline void sbrClearPidFlash() {
  _nvsPrefs.begin("sbr_pid", false);
  _nvsPrefs.clear();
  _nvsPrefs.end();

  pidInit(DEFAULT_KP, DEFAULT_KI, DEFAULT_KD);
  portENTER_CRITICAL(&_ctrlMux);
  baseTrimDeg = DEFAULT_TRIM_DEG;
  portEXIT_CRITICAL(&_ctrlMux);

  Serial.println("[NVS] Flash PID di-reset ke default kode!");
  sendPidToPhone("DEF ");
}

// ============================================================================
// CORE 1: Real-Time Control Loop 200 Hz (dt = 5 ms)
// ============================================================================
inline void controlLoopTask(void* /*pvParameters*/) {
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
    bool isManual = manualMotorMode;
    float manL = manualLeftPwm;
    float manR = manualRightPwm;
    portEXIT_CRITICAL(&_ctrlMux);

    float targetPitch = trim + cmd.tiltAngleDeg + (cmd.throttle * maxDriveAngleDeg);
    float balPwm = 0.0f;
    float leftPwm = 0.0f;
    float rightPwm = 0.0f;

    if (isManual) {
      leftPwm = manL;
      rightPwm = manR;
      motorSetBoth(leftPwm, rightPwm);
    } else {
      balPwm = pidCompute(targetPitch, imu.filteredAngle, imu.gyroRate, dtSec);
      if (pidIsFallen() || !imu.ok) {
        motorStop();
      } else {
        float turnPwm = (cmd.spin != 0.0f) ? (cmd.spin * spinPwm) : (cmd.steering * maxTurnPwm);
        leftPwm = constrain(balPwm + turnPwm, -255.0f, 255.0f);
        rightPwm = constrain(balPwm - turnPwm, -255.0f, 255.0f);
        motorSetBoth(leftPwm, rightPwm);
      }
    }

    PidState ps = pidGetState();
    portENTER_CRITICAL(&_ctrlMux);
    _telemetry.rawPitch = imu.rawAccelAngle;
    _telemetry.pitch = imu.filteredAngle;
    _telemetry.targetPitch = targetPitch;
    _telemetry.gyroRate = imu.gyroRate;
    _telemetry.pTerm = ps.pTerm;
    _telemetry.iTerm = ps.iTerm;
    _telemetry.dTerm = ps.dTerm;
    _telemetry.balPwm = balPwm;
    _telemetry.leftPwm = leftPwm;
    _telemetry.rightPwm = rightPwm;
    _telemetry.fallen = pidIsFallen();
    portEXIT_CRITICAL(&_ctrlMux);
  }
}

// ============================================================================
// Live Tuning via Serial Monitor & BLE (Core 0)
// ============================================================================
inline void handleBleTuneCommand(const String& pkt) {
  if (pkt.length() == 0) return;

#if !SBR_ALLOW_BLE_PID_TUNE
  // Pada mode konstan/lomba, abaikan ubah PID via BLE agar tidak kepencet
  sendPidToPhone("LOCKED ");
  return;
#endif

  if (pkt == "SAVE") {
    sbrSavePidToFlash();
    return;
  }
  if (pkt == "DEF") {
    sbrClearPidFlash();
    return;
  }

  if (pkt.length() < 2) return;
  char head = pkt.charAt(0);
  String arg = pkt.substring(1);
  PidGains g = pidGetGains();

  if (head == 'P') {
    float newKp = (arg == "+") ? (g.kp + 2.0f)
                : (arg == "-") ? max(0.0f, g.kp - 2.0f)
                : max(0.0f, arg.toFloat() / 10.0f);
    pidSetGains(newKp, g.ki, g.kd);
    Serial.printf("[BLE-TUNE] Kp=%.1f Ki=%.1f Kd=%.2f\n", newKp, g.ki, g.kd);
  } else if (head == 'I') {
    float newKi = (arg == "+") ? (g.ki + 0.2f)
                : (arg == "-") ? max(0.0f, g.ki - 0.2f)
                : max(0.0f, arg.toFloat() / 10.0f);
    pidSetGains(g.kp, newKi, g.kd);
    if (newKi == 0.0f) pidReset();
    Serial.printf("[BLE-TUNE] Kp=%.1f Ki=%.1f Kd=%.2f\n", g.kp, newKi, g.kd);
  } else if (head == 'D') {
    float newKd = (arg == "+") ? (g.kd + 0.10f)
                : (arg == "-") ? max(0.0f, g.kd - 0.10f)
                : max(0.0f, arg.toFloat() / 100.0f);
    pidSetGains(g.kp, g.ki, newKd);
    Serial.printf("[BLE-TUNE] Kp=%.1f Ki=%.1f Kd=%.2f\n", g.kp, g.ki, newKd);
  } else if (head == 'T') {
    portENTER_CRITICAL(&_ctrlMux);
    if (arg == "+")      baseTrimDeg += 0.2f;
    else if (arg == "-") baseTrimDeg -= 0.2f;
    else                 baseTrimDeg  = arg.toFloat() / 10.0f;
    float trimNow = baseTrimDeg;
    portEXIT_CRITICAL(&_ctrlMux);
    Serial.printf("[BLE-TUNE] baseTrimDeg = %+.1f deg\n", trimNow);
  }

  sendPidToPhone();
}

inline void handleTuningCommand(String line) {
  line.trim();
  if (line.length() == 0) return;

  String lower = line;
  lower.toLowerCase();

  if (lower == "save") {
    sbrSavePidToFlash();
    return;
  }
  if (lower == "def") {
    sbrClearPidFlash();
    return;
  }
  if (lower == "plot") {
    plotterMode = true;
    Serial.println("[MODE] Output -> Serial Plotter");
    return;
  }
  if (lower == "text") {
    plotterMode = false;
    Serial.println("[MODE] Output -> Serial Monitor (PID Manual)");
    return;
  }
  if (lower == "auto") {
    pidReset();
    portENTER_CRITICAL(&_ctrlMux);
    manualMotorMode = false;
    manualLeftPwm = 0.0f;
    manualRightPwm = 0.0f;
    portEXIT_CRITICAL(&_ctrlMux);
    Serial.println("[MODE] Kembali ke PID + BLE (AUTO)");
    return;
  }
  if (lower == "s") {
    portENTER_CRITICAL(&_ctrlMux);
    manualMotorMode = true;
    manualLeftPwm = 0.0f;
    manualRightPwm = 0.0f;
    portEXIT_CRITICAL(&_ctrlMux);
    Serial.println("[MANUAL] STOP (0, 0)");
    return;
  }
  if (lower.startsWith("ml")) {
    float pwm = constrain(lower.substring(2).toFloat(), -255.0f, 255.0f);
    portENTER_CRITICAL(&_ctrlMux);
    manualMotorMode = true;
    manualLeftPwm = pwm;
    manualRightPwm = 0.0f;
    portEXIT_CRITICAL(&_ctrlMux);
    Serial.printf("[MANUAL] Roda Kiri: %.0f | Kanan: 0\n", pwm);
    return;
  }
  if (lower.startsWith("mr")) {
    float pwm = constrain(lower.substring(2).toFloat(), -255.0f, 255.0f);
    portENTER_CRITICAL(&_ctrlMux);
    manualMotorMode = true;
    manualLeftPwm = 0.0f;
    manualRightPwm = pwm;
    portEXIT_CRITICAL(&_ctrlMux);
    Serial.printf("[MANUAL] Roda Kiri: 0 | Kanan: %.0f\n", pwm);
    return;
  }
  if (lower.startsWith("mb")) {
    float pwm = constrain(lower.substring(2).toFloat(), -255.0f, 255.0f);
    portENTER_CRITICAL(&_ctrlMux);
    manualMotorMode = true;
    manualLeftPwm = pwm;
    manualRightPwm = pwm;
    portEXIT_CRITICAL(&_ctrlMux);
    Serial.printf("[MANUAL] Kedua Roda: %.0f\n", pwm);
    return;
  }
  if (lower.startsWith("dzl")) {
    int minPwm = (int)lower.substring(3).toFloat();
    motorSetDeadzoneLeft(minPwm);
    Serial.printf("[TUNE] Deadzone KIRI = %d\n", minPwm);
    return;
  }
  if (lower.startsWith("dzr")) {
    int minPwm = (int)lower.substring(3).toFloat();
    motorSetDeadzoneRight(minPwm);
    Serial.printf("[TUNE] Deadzone KANAN = %d\n", minPwm);
    return;
  }
  if (lower.startsWith("dz")) {
    int minPwm = (int)lower.substring(2).toFloat();
    motorSetDeadzone(minPwm);
    Serial.printf("[TUNE] Deadzone KIRI & KANAN = %d\n", minPwm);
    return;
  }
  if (lower.startsWith("sl")) {
    float sc = lower.substring(2).toFloat();
    motorSetScaleLeft(sc);
    Serial.printf("[TUNE] Scale KIRI = %.2f\n", sc);
    return;
  }
  if (lower.startsWith("sr")) {
    float sc = lower.substring(2).toFloat();
    motorSetScaleRight(sc);
    Serial.printf("[TUNE] Scale KANAN = %.2f\n", sc);
    return;
  }

  char cmdChar = lower.charAt(0);
  float val = line.substring(1).toFloat();
  PidGains g = pidGetGains();

  switch (cmdChar) {
    case 'p':
      pidSetGains(val, g.ki, g.kd);
      Serial.printf("[TUNE] Kp=%.2f Ki=%.2f Kd=%.2f\n", val, g.ki, g.kd);
      sendPidToPhone();
      break;
    case 'i':
      pidSetGains(g.kp, val, g.kd);
      Serial.printf("[TUNE] Kp=%.2f Ki=%.2f Kd=%.2f\n", g.kp, val, g.kd);
      sendPidToPhone();
      break;
    case 'd':
      pidSetGains(g.kp, g.ki, val);
      Serial.printf("[TUNE] Kp=%.2f Ki=%.2f Kd=%.2f\n", g.kp, g.ki, val);
      sendPidToPhone();
      break;
    case 't':
      portENTER_CRITICAL(&_ctrlMux);
      baseTrimDeg = val;
      portEXIT_CRITICAL(&_ctrlMux);
      Serial.printf("[TUNE] baseTrimDeg = %.2f deg\n", val);
      sendPidToPhone();
      break;
    case 'z':
      pidReset();
      Serial.println("[TUNE] PID integral di-reset");
      break;
    default:
      Serial.println("[TUNE] p<val> | i<val> | d<val> | t<trim> | save | def | plot | text | z");
      break;
  }
}

// ============================================================================
// CORE 0: Remote BLE + Serial Telemetry & Live Tuning
// ============================================================================
inline void remoteTelemetryTask(void* /*pvParameters*/) {
  unsigned long lastPrintMs = 0;
  bool wasBleConnected = false;

  for (;;) {
    remoteUpdate();

    RemoteCommand cmdNow = remoteGetCommand();
    if (cmdNow.connected && !wasBleConnected) {
      vTaskDelay(pdMS_TO_TICKS(300));
      sendPidToPhone();
    }
    wasBleConnected = cmdNow.connected;

    String bleTune;
    if (remotePopTuneCommand(bleTune)) {
      handleBleTuneCommand(bleTune);
    }

    if (Serial.available()) {
      String line = Serial.readStringUntil('\n');
      handleTuningCommand(line);
    }

    unsigned long intervalMs = plotterMode ? 30 : 150;
    if (millis() - lastPrintMs >= intervalMs) {
      lastPrintMs = millis();

      portENTER_CRITICAL(&_ctrlMux);
      TelemetryData t = _telemetry;
      bool isManual = manualMotorMode;
      portEXIT_CRITICAL(&_ctrlMux);

      PidGains g = pidGetGains();

      if (plotterMode) {
        Serial.printf(">RawPitch:%.2f,Pitch:%.2f,Target:%.2f,Gyro:%.2f,P:%.1f,I:%.1f,D:%.1f,BalPWM:%.0f,Kp:%.1f,Ki:%.1f,Kd:%.2f\r\n",
                      t.rawPitch, t.pitch, t.targetPitch, t.gyroRate,
                      t.pTerm, t.iTerm, t.dTerm, t.balPwm,
                      g.kp, g.ki, g.kd);
      } else {
        Serial.printf("Pitch:%+.2f Tgt:%+.2f Gyro:%+.1f | Bal:%+.0f L:%+.0f R:%+.0f | BLE:%s%s%s | PID(%.1f,%.1f,%.2f)\n",
                      t.pitch, t.targetPitch, t.gyroRate,
                      t.balPwm, t.leftPwm, t.rightPwm,
                      cmdNow.connected ? "ON" : "OFF",
                      isManual ? " [MANUAL]" : "",
                      (!isManual && t.fallen) ? " [FALLEN]" : "",
                      g.kp, g.ki, g.kd);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

inline void sbrSetup() {
  Serial.begin(115200);
  delay(1000);

  motorInit();
  motorSetDeadzoneLeft(MOTOR_MIN_PWM_LEFT);
  motorSetDeadzoneRight(MOTOR_MIN_PWM_RIGHT);

  Serial.println("[INIT] Menginisialisasi MPU6050...");
  while (!imuInit(MPU_SDA_PIN, MPU_SCL_PIN)) {
    Serial.println("[INIT] MPU6050 tidak terdeteksi di I2C! Cek kabel SDA(17)/SCL(18).");
    delay(1000);
  }

  Serial.println("[INIT] JANGAN GERAKKAN ROBOT! Kalibrasi MPU6050 (~1 detik)...");
  imuCalibrate(500);

  sbrLoadPidFromFlash();
  remoteInit();

  Serial.printf("[INIT] Sistem siap! Mode: %s | BLE Tuning: %s\n",
                plotterMode ? "SERIAL PLOTTER (>)" : "NORMAL",
                SBR_ALLOW_BLE_PID_TUNE ? "AKTIF" : "TERKUNCI (KONSTAN)");

  xTaskCreatePinnedToCore(controlLoopTask, "PID_200Hz", 4096, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(remoteTelemetryTask, "BLE_Telem", 4096, NULL, 1, NULL, 0);
}

inline void sbrLoop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}
