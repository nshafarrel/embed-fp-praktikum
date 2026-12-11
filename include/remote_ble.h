#pragma once
#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include "remote_types.h"

// ============================================================================
// Konfigurasi BLE UART (Kompatibel dengan Bluetooth Electronics - mode BLE)
// ============================================================================
#ifndef BLE_DEVICE_NAME
  #define BLE_DEVICE_NAME "TUNGTUNGTURBO"
#endif

#ifndef BLE_FAILSAFE_MS
  #define BLE_FAILSAFE_MS 300
#endif

// Standard HM-10 / Bluetooth Electronics BLE UART Service & Characteristic UUID
#define BLE_UART_SERVICE_UUID "0000FFE0-0000-1000-8000-00805F9B34FB"
#define BLE_UART_CHAR_UUID    "0000FFE1-0000-1000-8000-00805F9B34FB"

static portMUX_TYPE _bleMux = portMUX_INITIALIZER_UNLOCKED;
static RemoteCommand _bleCmd;
static String _bleRxBuffer = "";
static String _blePendingTune = "";
static BLECharacteristic* _bleTxChar = nullptr;
static bool _bleClientConnected = false;
static bool _bleRestartAdvPending = false;
static unsigned long _bleDisconnectMs = 0;

static void _parseBlePacket(const String& pkt) {
  if (pkt.length() == 0) return;

  unsigned long now = millis();

  portENTER_CRITICAL(&_bleMux);
  _bleCmd.lastDtMs = (_bleCmd.lastRxMs == 0) ? 0 : (now - _bleCmd.lastRxMs);
  _bleCmd.lastRxMs = now;
  _bleCmd.connected = true;

  // 1. Joystick Pad: "*X<val>Y<val>#" (misal "*X-50Y80#")
  int xIdx = pkt.indexOf('X');
  int yIdx = pkt.indexOf('Y');
  if (xIdx != -1 && yIdx != -1) {
    int rawX = pkt.substring(xIdx + 1, yIdx).toInt();
    int rawY = pkt.substring(yIdx + 1).toInt();
    _bleCmd.steering = normalizeAxis(rawX, 100);
    _bleCmd.throttle = normalizeAxis(rawY, 100);
    portEXIT_CRITICAL(&_bleMux);
    return;
  }

  // 2. Tombol Spin di tempat: *L# (CCW), *R# (CW), *S# (Stop)
  if (pkt == "L") {
    _bleCmd.spin = -1.0f;
    _bleCmd.throttle = 0.0f;
    _bleCmd.steering = 0.0f;
    portEXIT_CRITICAL(&_bleMux);
    return;
  }
  if (pkt == "R") {
    _bleCmd.spin = +1.0f;
    _bleCmd.throttle = 0.0f;
    _bleCmd.steering = 0.0f;
    portEXIT_CRITICAL(&_bleMux);
    return;
  }
  if (pkt == "S") {
    _bleCmd.spin = 0.0f;
    portEXIT_CRITICAL(&_bleMux);
    return;
  }

  // 3. Slider Sudut Kemiringan (Tilt): "*A<val>#" dalam persepuluh derajat
  if (pkt.charAt(0) == 'A') {
    int rawTenths = pkt.substring(1).toInt();
    _bleCmd.tiltAngleDeg = constrain((float)rawTenths / 10.0f, -10.0f, 10.0f);
    portEXIT_CRITICAL(&_bleMux);
    return;
  }

  // 4. Tombol Reset Sudut Tilt: "*Z#"
  if (pkt == "Z") {
    _bleCmd.tiltAngleDeg = 0.0f;
    portEXIT_CRITICAL(&_bleMux);
    return;
  }

  // 5. Perintah Tuning & Save PID via BLE (*P+#, *P-#, *I+#, *D+#, *T+#, *SAVE#, *DEF#)
  char head = pkt.charAt(0);
  if (pkt == "SAVE" || pkt == "DEF" || head == 'P' || head == 'I' || head == 'D' || head == 'T') {
    _blePendingTune = pkt;
  }

  portEXIT_CRITICAL(&_bleMux);
}

class _SbrBleServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* /*pServer*/) override {
    portENTER_CRITICAL(&_bleMux);
    _bleClientConnected = true;
    _bleCmd.connected = true;
    _bleCmd.lastRxMs = millis();
    portEXIT_CRITICAL(&_bleMux);
  }

  void onDisconnect(BLEServer* /*pServer*/) override {
    portENTER_CRITICAL(&_bleMux);
    _bleClientConnected = false;
    _bleCmd.connected = false;
    _bleCmd.throttle = 0.0f;
    _bleCmd.steering = 0.0f;
    _bleCmd.spin = 0.0f;
    _bleCmd.tiltAngleDeg = 0.0f;
    portEXIT_CRITICAL(&_bleMux);

    _bleRestartAdvPending = true;
    _bleDisconnectMs = millis();
  }
};

class _SbrBleCharCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pCharacteristic) override {
    auto val = pCharacteristic->getValue();
    for (size_t i = 0; i < val.length(); i++) {
      char c = val[i];
      if (c == '*') {
        _bleRxBuffer = "";
      } else if (c == '#') {
        _parseBlePacket(_bleRxBuffer);
        _bleRxBuffer = "";
      } else {
        if (_bleRxBuffer.length() < 32) {
          _bleRxBuffer += c;
        }
      }
    }
  }
};

inline void remoteInit() {
  BLEDevice::init(BLE_DEVICE_NAME);

  BLEServer* pServer = BLEDevice::createServer();
  pServer->setCallbacks(new _SbrBleServerCallbacks());

  BLEService* pService = pServer->createService(BLE_UART_SERVICE_UUID);
  BLECharacteristic* pChar = pService->createCharacteristic(
    BLE_UART_CHAR_UUID,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_WRITE |
    BLECharacteristic::PROPERTY_WRITE_NR |
    BLECharacteristic::PROPERTY_NOTIFY
  );

  pChar->addDescriptor(new BLE2902());
  pChar->setCallbacks(new _SbrBleCharCallbacks());
  _bleTxChar = pChar;

  pService->start();

  BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(BLE_UART_SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);
  BLEDevice::startAdvertising();

  Serial.printf("[BLE] Siap! Scan via Bluetooth Electronics (BLE) -> %s\n", BLE_DEVICE_NAME);
}

inline void remoteUpdate() {
  // Restart advertising setelah 200 ms saat client terputus agar HP bisa konek ulang
  if (_bleRestartAdvPending && (millis() - _bleDisconnectMs >= 200)) {
    _bleRestartAdvPending = false;
    BLEDevice::startAdvertising();
    Serial.println("[BLE] Client terputus -> Advertising diaktifkan kembali");
  }

  // Failsafe timeout untuk joystick jika >300 ms tidak ada paket baru
  portENTER_CRITICAL(&_bleMux);
  bool isConn = _bleClientConnected;
  unsigned long lastRx = _bleCmd.lastRxMs;
  if (isConn && lastRx > 0 && (millis() - lastRx > BLE_FAILSAFE_MS)) {
    _bleCmd.throttle = 0.0f;
    _bleCmd.steering = 0.0f;
  }
  portEXIT_CRITICAL(&_bleMux);
}

inline RemoteCommand remoteGetCommand() {
  RemoteCommand copy;
  portENTER_CRITICAL(&_bleMux);
  copy = _bleCmd;
  portEXIT_CRITICAL(&_bleMux);
  return copy;
}

inline bool remotePopTuneCommand(String& outCmd) {
  bool hasCmd = false;
  portENTER_CRITICAL(&_bleMux);
  if (_blePendingTune.length() > 0) {
    outCmd = _blePendingTune;
    _blePendingTune = "";
    hasCmd = true;
  }
  portEXIT_CRITICAL(&_bleMux);
  return hasCmd;
}

inline void remoteSendText(const char* text) {
  if (!_bleClientConnected || _bleTxChar == nullptr || text == nullptr) return;
  size_t len = strlen(text);
  for (size_t offset = 0; offset < len; offset += 20) {
    size_t chunk = min((size_t)20, len - offset);
    _bleTxChar->setValue((uint8_t*)(text + offset), chunk);
    _bleTxChar->notify();
    delay(5);
  }
}
