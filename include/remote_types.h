#pragma once
#include <Arduino.h>

// Standar struktur data yang dibaca oleh sistem PID / motor
struct RemoteCommand {
  float throttle = 0.0f;         // -1.0 (mundur penuh) s/d +1.0 (maju penuh)
  float steering = 0.0f;         // -1.0 (belok kiri)   s/d +1.0 (belok kanan) saat jalan
  float spin = 0.0f;             // -1.0 (putar di tempat CCW/kiri), +1.0 (CW/kanan), 0.0 (diam)
  float tiltAngleDeg = 0.0f;     // Target sudut kemiringan/trim (derajat), misal -10.0 s/d +10.0
  bool connected = false;        // Status koneksi Bluetooth
  unsigned long lastRxMs = 0;    // Waktu terakhir paket masuk (ms)
  unsigned long lastDtMs = 0;    // Selisih waktu antar paket (untuk uji latensi/jitter)
};

// Helper normalisasi & deadzone agar joystick tidak "bocor" di titik tengah
inline float normalizeAxis(int rawVal, int maxAbs = 100, float deadzone = 0.05f) {
  float norm = constrain((float)rawVal / (float)maxAbs, -1.0f, 1.0f);
  return (fabsf(norm) < deadzone) ? 0.0f : norm;
}

// Interface standar remote
void remoteInit();
void remoteUpdate();
RemoteCommand remoteGetCommand();
