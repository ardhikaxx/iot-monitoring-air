/*
 * ============================================================================
 * SISTEM FILTER MULTIMEDIA PORTABLE BERBASIS IoT
 * UNTUK PENGOLAHAN DAN MONITORING KUALITAS AIR SUNGAI
 * ============================================================================
 * Board Arduino IDE : DOIT ESP32 DEVKIT V1 (ESP-32S DOIT CP2102 Type-C 38 Pin)
 * Pustaka Eksternal : OneWire, DallasTemperature, LiquidCrystal_I2C
 * Pustaka Bawaan    : WiFi, WebServer, Preferences, HTTPClient, WiFiClientSecure, Wire
 * ============================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <Wire.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <LiquidCrystal_I2C.h>
#include <math.h>

// ============================================================================
// 1. PEMETAAN GPIO ESP32-32S DOIT CP2102 TYPE-C (38 PIN)
// JANGAN MENGUBAH PIN TANPA MENYESUAIKAN DOKUMENTASI WIRING!
// ============================================================================
constexpr int PIN_TURBIDITY_INLET   = 36; // GPIO36 (VP) - ADC1 Input Only
constexpr int PIN_PH_INLET          = 39; // GPIO39 (VN) - ADC1 Input Only
constexpr int PIN_TURBIDITY_OUTLET  = 34; // GPIO34      - ADC1 Input Only
constexpr int PIN_PH_OUTLET         = 35; // GPIO35      - ADC1 Input Only

constexpr int PIN_DS18B20_ONEWIRE   = 4;  // GPIO4 (OneWire Bus Bersama + 1x Pull-up 4.7 kOhm ke 3.3V)
constexpr int PIN_FLOW_INLET        = 27; // GPIO27 (YF-S201 Pulse Interrupt)

constexpr int PIN_I2C_SDA           = 21; // GPIO21
constexpr int PIN_I2C_SCL           = 22; // GPIO22
constexpr uint8_t LCD_COLS          = 16;
constexpr uint8_t LCD_ROWS          = 2;

constexpr int PIN_RELAY_PUMP_INLET  = 25; // GPIO25 -> IN1 (Pompa INLET)
constexpr int PIN_RELAY_PUMP_OUTLET = 26; // GPIO26 -> IN2 (Pompa OUTLET)
constexpr bool RELAY_ACTIVE_LOW     = true; // Set false jika modul relay aktif HIGH

constexpr int PIN_UV_MOSFET         = 18; // GPIO18 -> Resistor Gate 220 Ohm -> Gate MOSFET (Pull-down 10k)
constexpr int PIN_BOOT_BTN          = 0;  // Tombol BOOT (tahan 3 detik untuk paksa masuk mode Setup AP)

// ============================================================================
// 2. KONFIGURASI JARINGAN, FIREBASE & INTERVAL
// ============================================================================
constexpr char FIRMWARE_VERSION[]   = "3.2.0";
constexpr char DEVICE_ID[]          = "ESP32-32S-DOIT-38PIN";
constexpr char DEVICE_TYPE[]        = "ESP32-32S-DOIT-38PIN";
constexpr char AP_SSID[]            = "FILTER-AIR-ESP32";
constexpr char AP_PASS[]            = "12345678";

constexpr char FIREBASE_HOST[]      = "https://iot-penjernihan-default-rtdb.firebaseio.com";
constexpr char FIREBASE_DOMAIN[]    = "iot-penjernihan-default-rtdb.firebaseio.com";
constexpr char FIREBASE_AUTH[]      = ""; // Isi Database Secret / Token jika RTDB Rules menggunakan auth

constexpr unsigned long SENSOR_READ_INTERVAL_MS    = 1000;
constexpr unsigned long DS18B20_RESCAN_INTERVAL_MS = 10000;
constexpr unsigned long FIREBASE_SEND_INTERVAL_MS  = 3000;
constexpr unsigned long HEARTBEAT_INTERVAL_MS      = 8000;
constexpr unsigned long WIFI_STATUS_INTERVAL_MS    = 30000;
constexpr unsigned long FALLBACK_CTRL_SSE_OK_MS    = 15000;
constexpr unsigned long FALLBACK_CTRL_SSE_DOWN_MS  = 4000;
constexpr unsigned long WIFI_CFG_POLL_INTERVAL_MS  = 8000;
constexpr unsigned long LCD_PAGE_INTERVAL_MS       = 3000;
constexpr unsigned long SERIAL_LOG_INTERVAL_MS     = 3000;
constexpr unsigned long FAILSAFE_TIMEOUT_MS        = 60000;
constexpr unsigned long WIFI_CONNECT_TIMEOUT_MS    = 20000;
constexpr unsigned long SSE_STALE_TIMEOUT_MS       = 45000;

// ============================================================================
// 3. KONFIGURASI KALIBRASI SENSOR
// ============================================================================
// Rasio pembagi tegangan input analog (R1 = 1.8k, R2 = 3.3k -> 3.3 / 5.1 = 0.647)
// Jika output sensor terhubung langsung (<= 3.3V tanpa pembagi), ubah ke 1.0f
constexpr float ADC_VOLTAGE_DIVIDER_RATIO  = 0.647f;
constexpr int   ADC_SAMPLE_COUNT           = 15;
// Ambang batas tegangan pin untuk mendeteksi pin analog kosong/floating (dalam mV pada pin GPIO)
constexpr float ADC_DISCONNECT_MIN_MV      = 200.0f;
constexpr float ADC_FLOATING_MAX_SPREAD_MV = 450.0f;

// pH Meter PH-4502C (Kalibrasi 2 titik: pH = slope * V_sensor + offset)
// Default: V=2.50V -> pH 7.00, slope = -5.70 -> offset = 21.25
constexpr float PH_INLET_SLOPE   = -5.70f;
constexpr float PH_INLET_OFFSET  = 21.25f;
constexpr float PH_OUTLET_SLOPE  = -5.70f;
constexpr float PH_OUTLET_OFFSET = 21.25f;

// Turbidity (Kurva kalibrasi standar DFRobot SEN0189; kalibrasi ulang dengan standar NTU aktual)
constexpr bool  TURB_INLET_CALIBRATED  = true;
constexpr float TURB_INLET_COEFF_A     = -1120.4f;
constexpr float TURB_INLET_COEFF_B     = 5742.3f;
constexpr float TURB_INLET_COEFF_C     = -4352.9f;

constexpr bool  TURB_OUTLET_CALIBRATED = true;
constexpr float TURB_OUTLET_COEFF_A    = -1120.4f;
constexpr float TURB_OUTLET_COEFF_B    = 5742.3f;
constexpr float TURB_OUTLET_COEFF_C    = -4352.9f;

// Alamat ROM DS18B20 (Salin dari Serial Monitor saat boot; semua 0x00 = otomatis index 0 INLET & index 1 OUTLET)
const uint8_t DS18B20_INLET_ROM[8]  = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
const uint8_t DS18B20_OUTLET_ROM[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

// YF-S201 Water Flow Sensor (Datasheet: F = 7.5 * Q L/min -> 450 pulsa per liter)
constexpr float FLOW_PULSES_PER_LITER = 450.0f;

// ============================================================================
// 4. STRUKTUR DATA & OBJEK GLOBAL
// ============================================================================
struct ActuatorState {
  bool pumpInlet;
  bool pumpOutlet;
  bool uvLamp;
  bool failSafeActive;
};

struct FlowData {
  float flowRateLpm;
  float totalVolumeL;
  String status;
};

struct AdcSampleStats {
  float pinMilliVolts;
  float sensorVolts;
  float spreadMilliVolts;
};

struct SensorReading {
  float turbidityNtu;
  float turbidityVoltage;
  float ph;
  float phVoltage;
  float temperatureC;
  String turbidityStatus;
  String phStatus;
  String temperatureStatus;
};

// Aktuator
ActuatorState actuatorState = {false, false, false, false};
bool controlsBootSynced = false;

// Flow Meter
volatile uint32_t flowPulseCount = 0;
portMUX_TYPE flowMux = portMUX_INITIALIZER_UNLOCKED;
unsigned long lastFlowCalcMs = 0;
float currentFlowRateLpm = 0.0f;
float totalVolumeLiters = 0.0f;

// Sensor OneWire & LCD
OneWire oneWire(PIN_DS18B20_ONEWIRE);
DallasTemperature ds18b20(&oneWire);
int dsDeviceCount = 0;
unsigned long lastDsRescanMs = 0;
bool dsFirstReadPending = true;

LiquidCrystal_I2C* lcd = nullptr;
uint8_t detectedLcdAddr = 0x27;
unsigned long lastLcdSwitchMs = 0;
uint8_t lcdCurrentPage = 0;

// WiFi Provisioning (Non-blocking)
Preferences prefs;
WebServer server(80);
String savedSsid = "";
String savedPass = "";
String prevSsid = "";
String prevPass = "";
bool apActive = false;
unsigned long apDisableAtMs = 0;
unsigned long lastStaRetryMs = 0;
String wifiStatusText = "AP_SETUP";
String lastWifiError = "";
String wifiSwitchState = "idle";
String wifiSwitchTarget = "";
String wifiSwitchMessage = "";

// State koneksi WiFi async
bool wifiConnecting = false;
bool wifiConnectFromFirebase = false;
unsigned long wifiConnectStartMs = 0;
String connectingSsid = "";
String connectingPass = "";
bool pendingLocalWifi = false;
unsigned long pendingLocalWifiAtMs = 0;
String pendingSsid = "";
String pendingPass = "";
long long lastProcessedUpdateId = 0;
unsigned long bootBtnPressStartMs = 0;

// Firebase SSE & REST (keep-alive persistent TLS untuk performa cepat ~100ms & hemat RAM)
WiFiClientSecure sseClient;
WiFiClientSecure restClient;
HTTPClient restHttp;
bool firebaseOk = false;
int lastFirebaseHttpCode = 0;
int lastSensorsHttpCode = 0;
bool sseConnected = false;
bool sseHeadersDone = false;
String sseLineBuf = "";
String sseEventName = "";
String sseDataBuf = "";
unsigned long lastSseActivityMs = 0;
unsigned long lastSseAttemptMs = 0;
unsigned long lastFirebaseSuccessMs = 0;

// Timer Loop Utama
unsigned long lastSensorReadMs   = 0;
unsigned long lastFirebaseSendMs = 0;
unsigned long lastHeartbeatMs    = 0;
unsigned long lastWifiStatusMs   = 0;
unsigned long lastFallbackCtrlMs = 0;
unsigned long lastWifiCfgPollMs  = 0;
unsigned long lastSerialLogMs    = 0;

SensorReading latestInlet  = {0, 0, 0, 0, 0, "unavailable", "unavailable", "unavailable"};
SensorReading latestOutlet = {0, 0, 0, 0, 0, "unavailable", "unavailable", "unavailable"};
FlowData latestFlow        = {0, 0, "normal"};

// Deklarasi awal fungsi antar-modul
void firebaseSendDeviceHeartbeat();
void firebaseSendWifiStatus();
void startApMode();

// ============================================================================
// HELPER UTILITAS JSON & FLOAT AMAN
// ============================================================================
float safeFloat(float v) {
  if (isnan(v) || isinf(v)) return 0.0f;
  return v;
}

String jsonEscape(const String& s) {
  String out = "";
  out.reserve(s.length() + 8);
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"') out += "\\\"";
    else if (c == '\\') out += "\\\\";
    else if (c == '\n') out += "\\n";
    else if (c == '\r') out += "\\r";
    else if (c == '\t') out += "\\t";
    else out += c;
  }
  return out;
}

String extractJsonString(const String& json, const String& key) {
  String pattern = "\"" + key + "\"";
  int keyIdx = json.indexOf(pattern);
  if (keyIdx < 0) return "";
  int colonIdx = json.indexOf(':', keyIdx + pattern.length());
  if (colonIdx < 0) return "";
  int firstQuote = json.indexOf('"', colonIdx + 1);
  if (firstQuote < 0) return "";
  String val = "";
  for (int i = firstQuote + 1; i < (int)json.length(); i++) {
    char c = json[i];
    if (c == '\\' && i + 1 < (int)json.length()) {
      char next = json[i + 1];
      if (next == '"' || next == '\\' || next == '/') {
        val += next;
        i++;
      } else if (next == 'n') {
        val += '\n';
        i++;
      } else {
        val += next;
        i++;
      }
    } else if (c == '"') {
      break;
    } else {
      val += c;
    }
  }
  return val;
}

bool extractJsonBool(const String& json, const String& key, bool& outVal) {
  String pattern = "\"" + key + "\"";
  int keyIdx = json.indexOf(pattern);
  if (keyIdx < 0) return false;
  int colonIdx = json.indexOf(':', keyIdx + pattern.length());
  if (colonIdx < 0) return false;
  int p = colonIdx + 1;
  while (p < (int)json.length() && (json[p] == ' ' || json[p] == '\t' || json[p] == '\r' || json[p] == '\n')) p++;
  if (json.startsWith("true", p)) { outVal = true; return true; }
  if (json.startsWith("false", p)) { outVal = false; return true; }
  return false;
}

long long extractJsonInt64(const String& json, const String& key, long long defaultVal = 0) {
  String pattern = "\"" + key + "\"";
  int keyIdx = json.indexOf(pattern);
  if (keyIdx < 0) return defaultVal;
  int colonIdx = json.indexOf(':', keyIdx + pattern.length());
  if (colonIdx < 0) return defaultVal;
  int p = colonIdx + 1;
  while (p < (int)json.length() && (json[p] == ' ' || json[p] == '\t')) p++;
  int start = p;
  if (p < (int)json.length() && json[p] == '-') p++;
  while (p < (int)json.length() && isDigit(json[p])) p++;
  if (p == start) return defaultVal;
  return atoll(json.substring(start, p).c_str());
}

// ============================================================================
// 5. MODUL AKTUATOR (RELAY POMPA & MOSFET UV)
// ============================================================================
void writeRelayPin(int pin, bool on) {
  if (RELAY_ACTIVE_LOW) {
    digitalWrite(pin, on ? LOW : HIGH);
  } else {
    digitalWrite(pin, on ? HIGH : LOW);
  }
}

void actuatorsInit() {
  writeRelayPin(PIN_RELAY_PUMP_INLET, false);
  writeRelayPin(PIN_RELAY_PUMP_OUTLET, false);
  digitalWrite(PIN_UV_MOSFET, LOW);

  pinMode(PIN_RELAY_PUMP_INLET, OUTPUT);
  pinMode(PIN_RELAY_PUMP_OUTLET, OUTPUT);
  pinMode(PIN_UV_MOSFET, OUTPUT);

  writeRelayPin(PIN_RELAY_PUMP_INLET, false);
  writeRelayPin(PIN_RELAY_PUMP_OUTLET, false);
  digitalWrite(PIN_UV_MOSFET, LOW);
  actuatorState = {false, false, false, false};
}

bool setPumpInlet(bool state) {
  bool changed = (actuatorState.pumpInlet != state);
  actuatorState.pumpInlet = state;
  writeRelayPin(PIN_RELAY_PUMP_INLET, state);
  if (changed) Serial.printf("[AKTUATOR] Pompa INLET (GPIO%d): %s\n", PIN_RELAY_PUMP_INLET, state ? "ON" : "OFF");
  return changed;
}

bool setPumpOutlet(bool state) {
  bool changed = (actuatorState.pumpOutlet != state);
  actuatorState.pumpOutlet = state;
  writeRelayPin(PIN_RELAY_PUMP_OUTLET, state);
  if (changed) Serial.printf("[AKTUATOR] Pompa OUTLET (GPIO%d): %s\n", PIN_RELAY_PUMP_OUTLET, state ? "ON" : "OFF");
  return changed;
}

bool setUvLamp(bool state) {
  bool changed = (actuatorState.uvLamp != state);
  actuatorState.uvLamp = state;
  digitalWrite(PIN_UV_MOSFET, state ? HIGH : LOW);
  if (changed) Serial.printf("[AKTUATOR] Lampu UV (GPIO%d): %s\n", PIN_UV_MOSFET, state ? "ON" : "OFF");
  return changed;
}

void actuatorsApplyFailSafe() {
  if (!actuatorState.failSafeActive) {
    actuatorState.failSafeActive = true;
    setPumpInlet(false);
    setPumpOutlet(false);
    setUvLamp(false);
    Serial.println("[FAIL-SAFE] Koneksi Firebase terputus melebihi batas. Semua aktuator dimatikan.");
  }
}

void actuatorsClearFailSafe() {
  actuatorState.failSafeActive = false;
}

// ============================================================================
// 6. MODUL FLOW METER (YF-S201 - GPIO27)
// ============================================================================
void IRAM_ATTR onFlowPulse() {
  portENTER_CRITICAL_ISR(&flowMux);
  flowPulseCount++;
  portEXIT_CRITICAL_ISR(&flowMux);
}

void flowMeterInit() {
  pinMode(PIN_FLOW_INLET, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_FLOW_INLET), onFlowPulse, FALLING);
  lastFlowCalcMs = millis();
}

void flowMeterUpdate() {
  unsigned long now = millis();
  unsigned long elapsedMs = now - lastFlowCalcMs;
  if (elapsedMs < 1000) return;

  uint32_t pulses = 0;
  portENTER_CRITICAL(&flowMux);
  pulses = flowPulseCount;
  flowPulseCount = 0;
  portEXIT_CRITICAL(&flowMux);

  float elapsedSec = elapsedMs / 1000.0f;
  float freqHz = pulses / elapsedSec;
  currentFlowRateLpm = (freqHz * 60.0f) / FLOW_PULSES_PER_LITER;
  totalVolumeLiters += (pulses / FLOW_PULSES_PER_LITER);
  lastFlowCalcMs = now;
}

FlowData getFlowData() {
  return {safeFloat(currentFlowRateLpm), safeFloat(totalVolumeLiters), "normal"};
}

// ============================================================================
// 7. MODUL SENSOR INLET & OUTLET (ADC1 + ONEWIRE DS18B20)
// ============================================================================
bool isRomZero(const uint8_t rom[8]) {
  for (int i = 0; i < 8; i++) {
    if (rom[i] != 0x00) return false;
  }
  return true;
}

void printRomAddress(const uint8_t addr[8]) {
  for (uint8_t i = 0; i < 8; i++) {
    Serial.print("0x");
    if (addr[i] < 16) Serial.print("0");
    Serial.print(addr[i], HEX);
    if (i < 7) Serial.print(", ");
  }
}

void scanDs18b20Bus(bool verbose) {
  ds18b20.begin();
  ds18b20.setResolution(11); // 11-bit (0.125 C, konversi 375 ms < 1000 ms interval)
  ds18b20.setWaitForConversion(false);
  int count = ds18b20.getDeviceCount();
  if (count != dsDeviceCount || verbose) {
    dsDeviceCount = count;
    dsFirstReadPending = true;
    Serial.printf("[DS18B20] Terdeteksi %d sensor pada GPIO%d:\n", dsDeviceCount, PIN_DS18B20_ONEWIRE);
    for (int i = 0; i < dsDeviceCount; i++) {
      uint8_t addr[8];
      if (ds18b20.getAddress(addr, i)) {
        Serial.printf("  Index %d ROM: {", i);
        printRomAddress(addr);
        Serial.println("}");
      }
    }
    if (dsDeviceCount > 0) {
      ds18b20.requestTemperatures();
    }
  }
}

void sensorsInit() {
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  pinMode(PIN_TURBIDITY_INLET, INPUT);
  pinMode(PIN_PH_INLET, INPUT);
  pinMode(PIN_TURBIDITY_OUTLET, INPUT);
  pinMode(PIN_PH_OUTLET, INPUT);

  scanDs18b20Bus(true);
  if (dsDeviceCount > 0) {
    ds18b20.requestTemperatures();
    delay(450); // Tunggu konversi 11-bit pertama selesai saat boot
    dsFirstReadPending = false;
  }
}

AdcSampleStats readFilteredAdc(int pin) {
  uint32_t samples[ADC_SAMPLE_COUNT];
  uint32_t minMv = 0xFFFFFFFF;
  uint32_t maxMv = 0;

  for (int i = 0; i < ADC_SAMPLE_COUNT; i++) {
    uint32_t mv = analogReadMilliVolts(pin);
    samples[i] = mv;
    if (mv < minMv) minMv = mv;
    if (mv > maxMv) maxMv = mv;
    delayMicroseconds(1500); // 15 * 1.5ms = 22.5ms (menutup >1 siklus 50Hz AC)
  }

  for (int i = 1; i < ADC_SAMPLE_COUNT; i++) {
    uint32_t key = samples[i];
    int j = i - 1;
    while (j >= 0 && samples[j] > key) {
      samples[j + 1] = samples[j];
      j--;
    }
    samples[j + 1] = key;
  }

  int mid = ADC_SAMPLE_COUNT / 2;
  uint32_t sum = 0;
  int count = 0;
  for (int i = max(0, mid - 2); i <= min(ADC_SAMPLE_COUNT - 1, mid + 2); i++) {
    sum += samples[i];
    count++;
  }

  float avgPinMv = (float)sum / (float)count;
  float vPin = avgPinMv / 1000.0f;
  float vSensor = vPin / ADC_VOLTAGE_DIVIDER_RATIO;
  return {avgPinMv, vSensor, (float)(maxMv - minMv)};
}

float readDs18b20(const uint8_t targetRom[8], uint8_t fallbackIndex, String& outStatus) {
  if (dsDeviceCount == 0) {
    outStatus = "not_detected";
    return 0.0f;
  }
  float tempC = DEVICE_DISCONNECTED_C;
  if (!isRomZero(targetRom)) {
    tempC = ds18b20.getTempC(targetRom);
  } else if (fallbackIndex < dsDeviceCount) {
    tempC = ds18b20.getTempCByIndex(fallbackIndex);
  } else {
    outStatus = "not_detected";
    return 0.0f;
  }
  if (tempC == DEVICE_DISCONNECTED_C || tempC < -55.0f || tempC > 125.0f) {
    outStatus = "invalid_data";
    return 0.0f;
  }
  if (dsFirstReadPending && fabs(tempC - 85.0f) < 0.01f) {
    outStatus = "unavailable";
    return 0.0f;
  }
  outStatus = "normal";
  return safeFloat(tempC);
}

void evaluateTurbidity(
  int pin,
  bool calibrated,
  float coeffA,
  float coeffB,
  float coeffC,
  float& outNtu,
  float& outVoltage,
  String& outStatus
) {
  AdcSampleStats st = readFilteredAdc(pin);
  outVoltage = safeFloat(st.sensorVolts);

  if (st.pinMilliVolts < ADC_DISCONNECT_MIN_MV || st.spreadMilliVolts > ADC_FLOATING_MAX_SPREAD_MV) {
    outNtu = 0.0f;
    outStatus = "not_detected";
    return;
  }
  if (!calibrated) {
    outNtu = 0.0f;
    outStatus = "uncalibrated";
    return;
  }

  float v = st.sensorVolts;
  float ntu = 0.0f;
  if (v >= 4.20f) {
    ntu = 0.0f;
  } else if (v <= 2.50f) {
    ntu = 3000.0f;
  } else {
    ntu = (coeffA * v * v) + (coeffB * v) + coeffC;
    if (ntu < 0.0f) ntu = 0.0f;
    if (ntu > 3000.0f) ntu = 3000.0f;
  }
  outNtu = safeFloat(ntu);
  outStatus = "normal";
}

void evaluatePh(
  int pin,
  float slope,
  float offset,
  float& outPh,
  float& outVoltage,
  String& outStatus
) {
  AdcSampleStats st = readFilteredAdc(pin);
  outVoltage = safeFloat(st.sensorVolts);

  if (st.pinMilliVolts < ADC_DISCONNECT_MIN_MV || st.spreadMilliVolts > ADC_FLOATING_MAX_SPREAD_MV) {
    outPh = 0.0f;
    outStatus = "not_detected";
    return;
  }

  float phVal = (slope * st.sensorVolts) + offset;
  if (phVal < 0.0f || phVal > 14.0f) {
    outPh = 0.0f;
    outStatus = "invalid_data";
  } else {
    outPh = safeFloat(phVal);
    outStatus = "normal";
  }
}

SensorReading readSensorsInlet() {
  SensorReading r;
  evaluateTurbidity(
    PIN_TURBIDITY_INLET, TURB_INLET_CALIBRATED,
    TURB_INLET_COEFF_A, TURB_INLET_COEFF_B, TURB_INLET_COEFF_C,
    r.turbidityNtu, r.turbidityVoltage, r.turbidityStatus
  );
  evaluatePh(
    PIN_PH_INLET, PH_INLET_SLOPE, PH_INLET_OFFSET,
    r.ph, r.phVoltage, r.phStatus
  );
  r.temperatureC = readDs18b20(DS18B20_INLET_ROM, 0, r.temperatureStatus);
  return r;
}

SensorReading readSensorsOutlet() {
  SensorReading r;
  evaluateTurbidity(
    PIN_TURBIDITY_OUTLET, TURB_OUTLET_CALIBRATED,
    TURB_OUTLET_COEFF_A, TURB_OUTLET_COEFF_B, TURB_OUTLET_COEFF_C,
    r.turbidityNtu, r.turbidityVoltage, r.turbidityStatus
  );
  evaluatePh(
    PIN_PH_OUTLET, PH_OUTLET_SLOPE, PH_OUTLET_OFFSET,
    r.ph, r.phVoltage, r.phStatus
  );
  r.temperatureC = readDs18b20(DS18B20_OUTLET_ROM, 1, r.temperatureStatus);
  return r;
}

// ============================================================================
// 8. MODUL LCD 16x2 I2C (AUTO-DETECT 0x27 / 0x3F PADA GPIO21 & GPIO22)
// ============================================================================
uint8_t scanI2cLcdAddress() {
  const uint8_t preferred[2] = {0x27, 0x3F};
  for (uint8_t i = 0; i < 2; i++) {
    Wire.beginTransmission(preferred[i]);
    if (Wire.endTransmission() == 0) {
      Serial.printf("[LCD] I2C terdeteksi di alamat 0x%02X\n", preferred[i]);
      return preferred[i];
    }
  }
  for (uint8_t addr = 0x20; addr <= 0x3F; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("[LCD] I2C terdeteksi di alamat 0x%02X\n", addr);
      return addr;
    }
  }
  Serial.println("[LCD] Peringatan: LCD I2C tidak merespons, fallback ke 0x27.");
  return 0x27;
}

void lcdPrintPadded(uint8_t row, const String& text) {
  if (!lcd) return;
  String line = text;
  if (line.length() > LCD_COLS) line = line.substring(0, LCD_COLS);
  while (line.length() < LCD_COLS) line += ' ';
  lcd->setCursor(0, row);
  lcd->print(line);
}

void lcdDisplayInit() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  detectedLcdAddr = scanI2cLcdAddress();
  lcd = new LiquidCrystal_I2C(detectedLcdAddr, LCD_COLS, LCD_ROWS);
  lcd->init();
  lcd->backlight();
  lcdPrintPadded(0, "FILTER AIR IOT");
  lcdPrintPadded(1, "Memulai sistem..");
}

void lcdDisplayUpdate() {
  if (!lcd) return;
  unsigned long now = millis();
  if (now - lastLcdSwitchMs < LCD_PAGE_INTERVAL_MS) return;
  lastLcdSwitchMs = now;

  bool wifiOk = (WiFi.status() == WL_CONNECTED);

  switch (lcdCurrentPage) {
    case 0: {
      String t = (latestInlet.turbidityStatus == "normal") ? String(latestInlet.turbidityNtu, 1) + "NTU" : "N/A";
      String p = (latestInlet.phStatus == "normal") ? String(latestInlet.ph, 1) : "N/A";
      String temp = (latestInlet.temperatureStatus == "normal") ? String(latestInlet.temperatureC, 1) + "C" : "--C";
      lcdPrintPadded(0, "IN  T:" + t);
      lcdPrintPadded(1, "pH:" + p + " " + temp);
      break;
    }
    case 1: {
      String t = (latestOutlet.turbidityStatus == "normal") ? String(latestOutlet.turbidityNtu, 1) + "NTU" : "N/A";
      String p = (latestOutlet.phStatus == "normal") ? String(latestOutlet.ph, 1) : "N/A";
      String temp = (latestOutlet.temperatureStatus == "normal") ? String(latestOutlet.temperatureC, 1) + "C" : "--C";
      lcdPrintPadded(0, "OUT T:" + t);
      lcdPrintPadded(1, "pH:" + p + " " + temp);
      break;
    }
    case 2: {
      lcdPrintPadded(0, "Flow:" + String(latestFlow.flowRateLpm, 1) + " L/m");
      lcdPrintPadded(1, "Vol :" + String(latestFlow.totalVolumeL, 1) + " L");
      break;
    }
    case 3: {
      if (!wifiOk && apActive) {
        lcdPrintPadded(0, "WIFI:" + String(AP_SSID));
        lcdPrintPadded(1, "IP: 192.168.4.1");
      } else if (lastSensorsHttpCode == 401) {
        lcdPrintPadded(0, "FB /sensors 401");
        lcdPrintPadded(1, "Cek Rules RTDB!");
      } else {
        String netStr = String("WiFi:") + (wifiOk ? "OK" : "--") + " FB:" + (firebaseOk ? "OK" : "--");
        String actStr = String("P1:") + (actuatorState.pumpInlet ? "1" : "0")
                      + " P2:" + (actuatorState.pumpOutlet ? "1" : "0")
                      + " UV:" + (actuatorState.uvLamp ? "1" : "0");
        lcdPrintPadded(0, netStr);
        lcdPrintPadded(1, actStr);
      }
      break;
    }
  }
  lcdCurrentPage = (lcdCurrentPage + 1) % 4;
}

// ============================================================================
// 9. MODUL WIFI PROVISIONING (AP FILTER-AIR-ESP32 + HTTP API + NVS)
// ============================================================================
void sendCorsHeaders() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
}

void saveWifiPrefs(const String& ssid, const String& pass) {
  prefs.begin("wifi_cfg", false);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  prefs.end();
}

void loadWifiPrefs() {
  prefs.begin("wifi_cfg", true);
  savedSsid = prefs.getString("ssid", "");
  savedPass = prefs.getString("pass", "");
  prefs.end();

  // Fallback otomatis ke namespace lama jika sebelumnya pernah menyimpan kredensial
  if (savedSsid.length() == 0) {
    prefs.begin("aquamonitor", true);
    String legacySsid = prefs.getString("ssid", "");
    String legacyPass = prefs.getString("pass", "");
    prefs.end();
    if (legacySsid.length() > 0) {
      savedSsid = legacySsid;
      savedPass = legacyPass;
      saveWifiPrefs(savedSsid, savedPass);
    }
  }
}

void startApMode() {
  if (apActive) return;
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  apActive = true;
  apDisableAtMs = 0;
  wifiStatusText = "AP_SETUP";
  Serial.printf("[WiFi] Hotspot AP aktif: %s | Pass: %s | IP: %s\n",
                AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str());
}

void stopApMode() {
  if (!apActive) return;
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  apActive = false;
  Serial.println("[WiFi] Hotspot AP dimatikan, beralih penuh ke mode STA.");
}

void beginAsyncWifiConnect(const String& ssid, const String& pass, bool fromFirebase) {
  prevSsid = savedSsid;
  prevPass = savedPass;
  connectingSsid = ssid;
  connectingPass = pass;
  wifiConnectFromFirebase = fromFirebase;
  wifiConnecting = true;
  wifiConnectStartMs = millis();
  lastWifiError = "";
  wifiStatusText = "CONNECTING";
  wifiSwitchState = "connecting";
  wifiSwitchTarget = ssid;
  wifiSwitchMessage = "Menghubungkan ESP32 ke " + ssid + "...";

  Serial.printf("[WiFi] Mencoba terhubung ke \"%s\"...\n", ssid.c_str());
  WiFi.mode(apActive ? WIFI_AP_STA : WIFI_STA);
  WiFi.disconnect(false);
  delay(80);
  WiFi.begin(ssid.c_str(), pass.c_str());
}

String buildWifiNetworksObjectJson() {
  int n = WiFi.scanNetworks();
  String seenSsids[32];
  int seenRssi[32];
  bool seenSec[32];
  int uniqueCount = 0;

  for (int i = 0; i < n && uniqueCount < 32; i++) {
    String s = WiFi.SSID(i);
    if (s.length() == 0) continue;
    int r = WiFi.RSSI(i);
    bool sec = (WiFi.encryptionType(i) != WIFI_AUTH_OPEN);
    int found = -1;
    for (int j = 0; j < uniqueCount; j++) {
      if (seenSsids[j] == s) { found = j; break; }
    }
    if (found >= 0) {
      if (r > seenRssi[found]) {
        seenRssi[found] = r;
        seenSec[found] = sec;
      }
    } else {
      seenSsids[uniqueCount] = s;
      seenRssi[uniqueCount] = r;
      seenSec[uniqueCount] = sec;
      uniqueCount++;
    }
  }
  WiFi.scanDelete();

  String json = "{\"networks\":[";
  for (int i = 0; i < uniqueCount; i++) {
    if (i > 0) json += ",";
    json += "{\"ssid\":\"" + jsonEscape(seenSsids[i]) + "\",";
    json += "\"rssi\":" + String(seenRssi[i]) + ",";
    json += "\"secure\":" + String(seenSec[i] ? "true" : "false") + "}";
  }
  json += "]}";
  return json;
}

void handleHttpOptions() {
  sendCorsHeaders();
  server.send(204);
}

void handleHttpStatus() {
  sendCorsHeaders();
  bool conn = (WiFi.status() == WL_CONNECTED);
  String modeStr = conn ? (apActive ? "AP_STA_CONNECTED" : "STA_CONNECTED") : "AP_SETUP";
  String ipStr = conn ? WiFi.localIP().toString() : "0.0.0.0";
  String ssidStr = conn ? WiFi.SSID() : savedSsid;

  String json = "{";
  json += "\"deviceId\":\"" + String(DEVICE_ID) + "\",";
  json += "\"deviceType\":\"" + String(DEVICE_TYPE) + "\",";
  json += "\"firmware\":\"" + String(FIRMWARE_VERSION) + "\",";
  json += "\"firmwareVersion\":\"" + String(FIRMWARE_VERSION) + "\",";
  json += "\"mode\":\"" + modeStr + "\",";
  json += "\"apSsid\":\"" + String(AP_SSID) + "\",";
  json += "\"apIp\":\"" + WiFi.softAPIP().toString() + "\",";
  json += "\"connected\":" + String(conn ? "true" : "false") + ",";
  json += "\"ssid\":\"" + jsonEscape(ssidStr) + "\",";
  json += "\"ip\":\"" + ipStr + "\",";
  json += "\"ipAddress\":\"" + (conn ? ipStr : WiFi.softAPIP().toString()) + "\",";
  json += "\"rssi\":" + String(conn ? WiFi.RSSI() : -100) + ",";
  json += "\"pump1\":" + String(actuatorState.pumpInlet ? "true" : "false") + ",";
  json += "\"pump2\":" + String(actuatorState.pumpOutlet ? "true" : "false") + ",";
  json += "\"uv\":" + String(actuatorState.uvLamp ? "true" : "false") + ",";
  json += "\"firebaseOk\":" + String(firebaseOk ? "true" : "false") + ",";
  json += "\"firebaseCode\":" + String(lastFirebaseHttpCode) + ",";
  json += "\"sensorsHttpCode\":" + String(lastSensorsHttpCode) + ",";
  json += "\"apActive\":" + String(apActive ? "true" : "false") + ",";
  json += "\"status\":\"" + wifiStatusText + "\",";
  json += "\"lastError\":\"" + jsonEscape(lastWifiError) + "\"";
  json += "}";
  server.send(200, "application/json", json);
}

void handleHttpScan() {
  sendCorsHeaders();
  server.send(200, "application/json", buildWifiNetworksObjectJson());
}

void handleHttpWifiSave() {
  sendCorsHeaders();
  String ssid = "";
  String pass = "";

  String body = server.arg("plain");
  if (body.length() > 0 && body.indexOf('{') >= 0) {
    ssid = extractJsonString(body, "ssid");
    pass = extractJsonString(body, "password");
  }
  if (ssid.length() == 0 && server.hasArg("ssid")) {
    ssid = server.arg("ssid");
    pass = server.hasArg("password") ? server.arg("password") : "";
  }
  ssid.trim();

  if (ssid.length() == 0) {
    server.send(400, "application/json", "{\"ok\":false,\"message\":\"SSID wajib diisi\"}");
    return;
  }

  pendingSsid = ssid;
  pendingPass = pass;
  pendingLocalWifi = true;
  pendingLocalWifiAtMs = millis() + 350;
  lastWifiError = "";

  String resp = "{\"ok\":true,\"message\":\"Menghubungkan ke " + jsonEscape(ssid) + "...\"}";
  server.send(200, "application/json", resp);
}

void resetWifiCredentialsAndStartAp() {
  prefs.begin("wifi_cfg", false);
  prefs.clear();
  prefs.end();
  savedSsid = "";
  savedPass = "";
  prevSsid = "";
  prevPass = "";
  wifiConnecting = false;
  WiFi.disconnect(true);
  startApMode();
}

void handleHttpReset() {
  sendCorsHeaders();
  server.send(200, "application/json", "{\"ok\":true,\"message\":\"Konfigurasi WiFi direset, masuk mode AP\"}");
  delay(200);
  resetWifiCredentialsAndStartAp();
}

void wifiProvisioningInit() {
  pinMode(PIN_BOOT_BTN, INPUT_PULLUP);
  loadWifiPrefs();
  WiFi.setAutoReconnect(true);

  if (savedSsid.length() > 0) {
    beginAsyncWifiConnect(savedSsid, savedPass, false);
  } else {
    startApMode();
  }

  server.on("/", HTTP_GET, handleHttpStatus);
  server.on("/api/status", HTTP_GET, handleHttpStatus);
  server.on("/status", HTTP_GET, handleHttpStatus);
  server.on("/api/scan", HTTP_GET, handleHttpScan);
  server.on("/scan", HTTP_GET, handleHttpScan);
  server.on("/api/wifi", HTTP_POST, handleHttpWifiSave);
  server.on("/wifi", HTTP_POST, handleHttpWifiSave);
  server.on("/api/reset", HTTP_POST, handleHttpReset);
  server.on("/reset", HTTP_POST, handleHttpReset);
  server.on("/api/wifi", HTTP_OPTIONS, handleHttpOptions);
  server.on("/api/status", HTTP_OPTIONS, handleHttpOptions);
  server.on("/api/scan", HTTP_OPTIONS, handleHttpOptions);
  server.begin();
}

void wifiProvisioningLoop() {
  server.handleClient();

  if (digitalRead(PIN_BOOT_BTN) == LOW) {
    if (bootBtnPressStartMs == 0) {
      bootBtnPressStartMs = millis();
    } else if (millis() - bootBtnPressStartMs >= 3000) {
      bootBtnPressStartMs = 0;
      Serial.println("[BOOT] Tombol BOOT ditahan 3 detik -> aktifkan Hotspot AP Setup.");
      startApMode();
    }
  } else {
    bootBtnPressStartMs = 0;
  }

  if (pendingLocalWifi && millis() >= pendingLocalWifiAtMs) {
    pendingLocalWifi = false;
    beginAsyncWifiConnect(pendingSsid, pendingPass, false);
  }

  if (wifiConnecting) {
    if (WiFi.status() == WL_CONNECTED) {
      wifiConnecting = false;
      savedSsid = connectingSsid;
      savedPass = connectingPass;
      saveWifiPrefs(savedSsid, savedPass);
      wifiStatusText = "CONNECTED";
      lastWifiError = "";
      wifiSwitchState = "connected";
      wifiSwitchTarget = savedSsid;
      wifiSwitchMessage = "Terhubung ke " + savedSsid + " (" + WiFi.localIP().toString() + ")";
      Serial.printf("[WiFi] Berhasil terhubung ke \"%s\" | IP: %s | RSSI: %d dBm\n",
                    savedSsid.c_str(), WiFi.localIP().toString().c_str(), WiFi.RSSI());

      if (apActive) {
        apDisableAtMs = millis() + 12000;
      }
      firebaseSendWifiStatus();
      firebaseSendDeviceHeartbeat();
    } else if (millis() - wifiConnectStartMs >= WIFI_CONNECT_TIMEOUT_MS) {
      wifiConnecting = false;
      lastWifiError = "Gagal terhubung ke \"" + connectingSsid + "\". Periksa password atau sinyal 2.4GHz.";
      Serial.printf("[WiFi] Timeout gagal terhubung ke \"%s\".\n", connectingSsid.c_str());

      if (wifiConnectFromFirebase && prevSsid.length() > 0 && prevSsid != connectingSsid) {
        wifiSwitchState = "failed_rollback";
        wifiSwitchTarget = connectingSsid;
        wifiSwitchMessage = "Gagal ke " + connectingSsid + ", kembali ke " + prevSsid;
        savedSsid = prevSsid;
        savedPass = prevPass;
        WiFi.begin(savedSsid.c_str(), savedPass.c_str());
      } else {
        wifiStatusText = "FAILED_AP_FALLBACK";
        wifiSwitchState = "failed_rollback";
        wifiSwitchTarget = connectingSsid;
        wifiSwitchMessage = lastWifiError;
        startApMode();
      }
    }
    return;
  }

  if (WiFi.status() == WL_CONNECTED) {
    wifiStatusText = "CONNECTED";
    if (apActive && apDisableAtMs == 0) {
      apDisableAtMs = millis() + 12000;
    }
    if (apActive && apDisableAtMs > 0 && millis() >= apDisableAtMs) {
      stopApMode();
    }
  } else {
    if (savedSsid.length() > 0 && millis() - lastStaRetryMs > 20000) {
      lastStaRetryMs = millis();
      Serial.printf("[WiFi] Reconnect otomatis ke \"%s\"...\n", savedSsid.c_str());
      WiFi.begin(savedSsid.c_str(), savedPass.c_str());
    }
  }
}

// ============================================================================
// 10. MODUL FIREBASE REALTIME DATABASE (SSE STREAM + KEEP-ALIVE REST)
// ============================================================================
String buildFirebaseUrl(const String& path) {
  String url = String(FIREBASE_HOST) + path + ".json";
  if (strlen(FIREBASE_AUTH) > 0) url += "?auth=" + String(FIREBASE_AUTH);
  return url;
}

int firebaseRequest(const String& method, const String& path, const String& payload, String* responseOut = nullptr) {
  if (WiFi.status() != WL_CONNECTED) return -1;

  restClient.setInsecure();
  restClient.setTimeout(5000);
  restHttp.setTimeout(5000);
  restHttp.setReuse(true); // Keep-alive TLS: ~100ms per request (bukan ~2000ms handshake ulang!)

  if (!restHttp.begin(restClient, buildFirebaseUrl(path))) {
    restHttp.end();
    restClient.stop();
    lastFirebaseHttpCode = -100;
    Serial.printf("[FB] Gagal begin HTTP %s %s\n", method.c_str(), path.c_str());
    return -100;
  }

  int code = -1;
  if (method == "GET") {
    code = restHttp.GET();
  } else if (method == "PATCH") {
    restHttp.addHeader("Content-Type", "application/json");
    code = restHttp.PATCH(payload);
  } else if (method == "PUT") {
    restHttp.addHeader("Content-Type", "application/json");
    code = restHttp.PUT(payload);
  }

  lastFirebaseHttpCode = code;
  if (code >= 200 && code < 300) {
    if (responseOut != nullptr) {
      *responseOut = restHttp.getString();
    } else {
      // Baca body singkat agar socket keep-alive bersih untuk request berikutnya
      restHttp.getString();
    }
    firebaseOk = true;
    lastFirebaseSuccessMs = millis();
    actuatorsClearFailSafe();
  } else {
    String errBody = (code > 0) ? restHttp.getString() : "";
    Serial.printf("[FB] %s %s GAGAL (HTTP %d): %s\n", method.c_str(), path.c_str(), code, errBody.c_str());
    if (code == 401 && path == "/sensors") {
      Serial.println("[FB] PENTING: Node /sensors ditolak (401)! Tambahkan izin \"sensors\" pada Firebase RTDB Rules!");
    }
    if (code < 0) {
      // Reset socket TLS jika terjadi network error/timeout
      restHttp.end();
      restClient.stop();
    }
  }
  return code;
}

void applyControlSnapshotJson(const String& json) {
  bool p1 = false, p2 = false, uv = false;
  bool changed = false;
  if (extractJsonBool(json, "pump1", p1)) changed |= setPumpInlet(p1);
  if (extractJsonBool(json, "pump2", p2)) changed |= setPumpOutlet(p2);
  if (extractJsonBool(json, "uv", uv))    changed |= setUvLamp(uv);
  if (changed) {
    firebaseSendDeviceHeartbeat();
  }
}

void handleSseControlEvent(const String& dataJson) {
  String path = extractJsonString(dataJson, "path");
  bool changed = false;

  if (path == "/pump1") {
    bool v = false;
    if (extractJsonBool(dataJson, "data", v)) changed |= setPumpInlet(v);
  } else if (path == "/pump2") {
    bool v = false;
    if (extractJsonBool(dataJson, "data", v)) changed |= setPumpOutlet(v);
  } else if (path == "/uv") {
    bool v = false;
    if (extractJsonBool(dataJson, "data", v)) changed |= setUvLamp(v);
  } else if (path == "/" || path.length() == 0) {
    bool p1 = false, p2 = false, uv = false;
    if (extractJsonBool(dataJson, "pump1", p1)) changed |= setPumpInlet(p1);
    if (extractJsonBool(dataJson, "pump2", p2)) changed |= setPumpOutlet(p2);
    if (extractJsonBool(dataJson, "uv", uv))    changed |= setUvLamp(uv);
  }

  if (changed) {
    firebaseSendDeviceHeartbeat();
  }
}

void ensureBootControlsReset() {
  if (controlsBootSynced || WiFi.status() != WL_CONNECTED) return;
  int code = firebaseRequest("PATCH", "/controls", "{\"pump1\":false,\"pump2\":false,\"uv\":false}");
  if (code >= 200 && code < 300) {
    controlsBootSynced = true;
    Serial.println("[FB] Startup safety: /controls disinkronkan OFF.");
    firebaseSendDeviceHeartbeat();
  }
}

void connectSseStream() {
  if (WiFi.status() != WL_CONNECTED || !controlsBootSynced) return;
  if (millis() - lastSseAttemptMs < 3000) return;
  lastSseAttemptMs = millis();

  sseClient.stop();
  sseClient.setInsecure();
  sseClient.setTimeout(5000);
  if (!sseClient.connect(FIREBASE_DOMAIN, 443)) {
    sseConnected = false;
    return;
  }

  String req = "GET /controls.json";
  if (strlen(FIREBASE_AUTH) > 0) req += "?auth=" + String(FIREBASE_AUTH);
  req += " HTTP/1.1\r\nHost: " + String(FIREBASE_DOMAIN)
       + "\r\nAccept: text/event-stream\r\nConnection: keep-alive\r\n\r\n";
  sseClient.print(req);

  sseConnected = true;
  sseHeadersDone = false;
  sseLineBuf = "";
  sseEventName = "";
  sseDataBuf = "";
  lastSseActivityMs = millis();
  Serial.println("[FB] SSE stream /controls.json terhubung.");
}

void firebaseManagerLoop() {
  if (WiFi.status() != WL_CONNECTED) {
    sseConnected = false;
    firebaseOk = false;
    return;
  }

  ensureBootControlsReset();
  if (!controlsBootSynced) return;

  if (!sseConnected || !sseClient.connected() || (millis() - lastSseActivityMs > SSE_STALE_TIMEOUT_MS)) {
    connectSseStream();
    return;
  }

  while (sseClient.available()) {
    char c = (char)sseClient.read();
    lastSseActivityMs = millis();
    if (c == '\r') continue;
    if (c == '\n') {
      if (!sseHeadersDone) {
        if (sseLineBuf.length() == 0) sseHeadersDone = true;
      } else if (sseLineBuf.length() == 0) {
        if ((sseEventName == "put" || sseEventName == "patch") && sseDataBuf.length() > 0) {
          firebaseOk = true;
          lastFirebaseSuccessMs = millis();
          actuatorsClearFailSafe();
          handleSseControlEvent(sseDataBuf);
        } else if (sseEventName == "keep-alive") {
          firebaseOk = true;
          lastFirebaseSuccessMs = millis();
          actuatorsClearFailSafe();
        } else if (sseEventName == "cancel" || sseEventName == "auth_revoked") {
          sseClient.stop();
          sseConnected = false;
        }
        sseEventName = "";
        sseDataBuf = "";
      } else if (sseLineBuf.startsWith("event:")) {
        sseEventName = sseLineBuf.substring(6);
        sseEventName.trim();
      } else if (sseLineBuf.startsWith("data:")) {
        sseDataBuf += sseLineBuf.substring(5);
        sseDataBuf.trim();
      }
      sseLineBuf = "";
    } else {
      sseLineBuf += c;
    }
  }
}

void firebaseFallbackPollControls() {
  if (!controlsBootSynced) return;
  String body;
  int code = firebaseRequest("GET", "/controls", "", &body);
  if (code >= 200 && code < 300 && body.length() > 2 && body != "null") {
    applyControlSnapshotJson(body);
  }
}

void firebasePollWifiConfig() {
  String body;
  int code = firebaseRequest("GET", "/wifiConfig", "", &body);
  if (code < 200 || code >= 300 || body.length() < 2 || body == "null") {
    return;
  }

  bool scanReq = false;
  if (extractJsonBool(body, "scanRequest", scanReq) && scanReq) {
    Serial.println("[WiFi-FB] Menerima permintaan scan Wi-Fi dari Firebase...");
    String scanObj = buildWifiNetworksObjectJson();
    scanObj = scanObj.substring(0, scanObj.length() - 1) + ",\"updatedAt\":{\".sv\":\"timestamp\"}}";
    firebaseRequest("PUT", "/wifiScan", scanObj);
    firebaseRequest("PATCH", "/wifiConfig", "{\"scanRequest\":false}");
  }

  bool resetReq = false;
  if (extractJsonBool(body, "resetRequest", resetReq) && resetReq) {
    Serial.println("[WiFi-FB] Menerima permintaan reset Wi-Fi dari Firebase...");
    firebaseRequest("PATCH", "/wifiConfig", "{\"resetRequest\":false}");
    resetWifiCredentialsAndStartAp();
    return;
  }

  long long updId = extractJsonInt64(body, "updateId", 0);
  String targetSsid = extractJsonString(body, "ssid");
  String targetPass = extractJsonString(body, "password");
  if (updId > 0 && updId > lastProcessedUpdateId && targetSsid.length() > 0) {
    lastProcessedUpdateId = updId;
    wifiSwitchState = "connecting";
    wifiSwitchTarget = targetSsid;
    wifiSwitchMessage = "Menghubungkan ESP32 ke " + targetSsid + "...";
    firebaseSendWifiStatus();
    beginAsyncWifiConnect(targetSsid, targetPass, true);
  }
}

void firebaseSendSensorData() {
  String json = "{\"inlet\":{";
  json += "\"turbidity\":" + String(safeFloat(latestInlet.turbidityNtu), 2) + ",";
  json += "\"turbidityVoltage\":" + String(safeFloat(latestInlet.turbidityVoltage), 3) + ",";
  json += "\"ph\":" + String(safeFloat(latestInlet.ph), 2) + ",";
  json += "\"phVoltage\":" + String(safeFloat(latestInlet.phVoltage), 3) + ",";
  json += "\"temperature\":" + String(safeFloat(latestInlet.temperatureC), 2) + ",";
  json += "\"flowRate\":" + String(safeFloat(latestFlow.flowRateLpm), 2) + ",";
  json += "\"totalVolume\":" + String(safeFloat(latestFlow.totalVolumeL), 2) + ",";
  json += "\"turbidityStatus\":\"" + latestInlet.turbidityStatus + "\",";
  json += "\"phStatus\":\"" + latestInlet.phStatus + "\",";
  json += "\"temperatureStatus\":\"" + latestInlet.temperatureStatus + "\",";
  json += "\"flowStatus\":\"" + latestFlow.status + "\"},\"outlet\":{";
  json += "\"turbidity\":" + String(safeFloat(latestOutlet.turbidityNtu), 2) + ",";
  json += "\"turbidityVoltage\":" + String(safeFloat(latestOutlet.turbidityVoltage), 3) + ",";
  json += "\"ph\":" + String(safeFloat(latestOutlet.ph), 2) + ",";
  json += "\"phVoltage\":" + String(safeFloat(latestOutlet.phVoltage), 3) + ",";
  json += "\"temperature\":" + String(safeFloat(latestOutlet.temperatureC), 2) + ",";
  json += "\"turbidityStatus\":\"" + latestOutlet.turbidityStatus + "\",";
  json += "\"phStatus\":\"" + latestOutlet.phStatus + "\",";
  json += "\"temperatureStatus\":\"" + latestOutlet.temperatureStatus + "\"},";
  json += "\"lastUpdate\":{\".sv\":\"timestamp\"}}";

  lastSensorsHttpCode = firebaseRequest("PUT", "/sensors", json);
}

void firebaseSendWifiStatus() {
  bool conn = (WiFi.status() == WL_CONNECTED);
  String ip = conn ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  String ssid = conn ? WiFi.SSID() : savedSsid;
  int32_t rssi = conn ? WiFi.RSSI() : -100;

  String wifiJson = "{";
  wifiJson += "\"connected\":" + String(conn ? "true" : "false") + ",";
  wifiJson += "\"ssid\":\"" + jsonEscape(ssid) + "\",";
  wifiJson += "\"ipAddress\":\"" + ip + "\",";
  wifiJson += "\"rssi\":" + String(rssi) + ",";
  wifiJson += "\"status\":\"" + wifiStatusText + "\",";
  wifiJson += "\"state\":\"" + wifiSwitchState + "\",";
  wifiJson += "\"targetSsid\":\"" + jsonEscape(wifiSwitchTarget) + "\",";
  wifiJson += "\"message\":\"" + jsonEscape(wifiSwitchMessage) + "\",";
  wifiJson += "\"updatedAt\":{\".sv\":\"timestamp\"}}";
  firebaseRequest("PUT", "/wifiStatus", wifiJson);
}

void firebaseSendDeviceHeartbeat() {
  bool conn = (WiFi.status() == WL_CONNECTED);
  String ip = conn ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  String ssid = conn ? WiFi.SSID() : savedSsid;
  int32_t rssi = conn ? WiFi.RSSI() : -100;
  unsigned long uptimeSec = millis() / 1000UL;

  // PUT menggantikan node /device secara bersih (menghapus field usang relay1Pin:16/17 dari versi lama)
  String devJson = "{";
  devJson += "\"status\":\"online\",";
  devJson += "\"deviceId\":\"" + String(DEVICE_ID) + "\",";
  devJson += "\"deviceType\":\"" + String(DEVICE_TYPE) + "\",";
  devJson += "\"ssid\":\"" + jsonEscape(ssid) + "\",";
  devJson += "\"ip\":\"" + ip + "\",";
  devJson += "\"ipAddress\":\"" + ip + "\",";
  devJson += "\"rssi\":" + String(rssi) + ",";
  devJson += "\"uptimeSec\":" + String(uptimeSec) + ",";
  devJson += "\"firmware\":\"" + String(FIRMWARE_VERSION) + "\",";
  devJson += "\"firmwareVersion\":\"" + String(FIRMWARE_VERSION) + "\",";
  devJson += "\"connectionType\":\"WiFi\",";
  devJson += "\"apActive\":" + String(apActive ? "true" : "false") + ",";
  devJson += "\"relay1Pin\":" + String(PIN_RELAY_PUMP_INLET) + ",";
  devJson += "\"relay2Pin\":" + String(PIN_RELAY_PUMP_OUTLET) + ",";
  devJson += "\"uvPin\":" + String(PIN_UV_MOSFET) + ",";
  devJson += "\"sensorsHttpCode\":" + String(lastSensorsHttpCode) + ",";
  devJson += "\"lastSeen\":{\".sv\":\"timestamp\"},";
  devJson += "\"pump1Actual\":" + String(actuatorState.pumpInlet ? "true" : "false") + ",";
  devJson += "\"pump2Actual\":" + String(actuatorState.pumpOutlet ? "true" : "false") + ",";
  devJson += "\"uvActual\":" + String(actuatorState.uvLamp ? "true" : "false") + ",";
  devJson += "\"actuators\":{";
  devJson += "\"pump1\":" + String(actuatorState.pumpInlet ? "true" : "false") + ",";
  devJson += "\"pump2\":" + String(actuatorState.pumpOutlet ? "true" : "false") + ",";
  devJson += "\"uv\":" + String(actuatorState.uvLamp ? "true" : "false") + "}}";

  firebaseRequest("PUT", "/device", devJson);
}

void printSerialDiagnostics() {
  Serial.println("------------------------------------------------------------");
  Serial.printf("[INLET ] Turb: %.2f NTU (%.2fV, %s) | pH: %.2f (%.2fV, %s) | Suhu: %.2f C (%s) | Flow: %.2f L/m | Vol: %.2f L\n",
                latestInlet.turbidityNtu, latestInlet.turbidityVoltage, latestInlet.turbidityStatus.c_str(),
                latestInlet.ph, latestInlet.phVoltage, latestInlet.phStatus.c_str(),
                latestInlet.temperatureC, latestInlet.temperatureStatus.c_str(),
                latestFlow.flowRateLpm, latestFlow.totalVolumeL);
  Serial.printf("[OUTLET] Turb: %.2f NTU (%.2fV, %s) | pH: %.2f (%.2fV, %s) | Suhu: %.2f C (%s)\n",
                latestOutlet.turbidityNtu, latestOutlet.turbidityVoltage, latestOutlet.turbidityStatus.c_str(),
                latestOutlet.ph, latestOutlet.phVoltage, latestOutlet.phStatus.c_str(),
                latestOutlet.temperatureC, latestOutlet.temperatureStatus.c_str());
  Serial.printf("[SISTEM] WiFi:%s (%s) | FB:%s (dev:%d, sens:%d) | SSE:%s | P1:%d P2:%d UV:%d | Heap:%u\n",
                WiFi.status() == WL_CONNECTED ? "OK" : "OFF",
                WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : WiFi.softAPIP().toString().c_str(),
                firebaseOk ? "OK" : "ERR", lastFirebaseHttpCode, lastSensorsHttpCode,
                sseConnected ? "OK" : "WAIT",
                actuatorState.pumpInlet, actuatorState.pumpOutlet, actuatorState.uvLamp,
                ESP.getFreeHeap());
}

// ============================================================================
// 11. SETUP & LOOP UTAMA (NON-BLOCKING)
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== SISTEM FILTER MULTIMEDIA PORTABLE IoT ===");
  Serial.printf("Board: %s | Firmware: v%s\n", DEVICE_TYPE, FIRMWARE_VERSION);

  actuatorsInit();
  lcdDisplayInit();
  sensorsInit();
  flowMeterInit();

  latestInlet  = readSensorsInlet();
  latestOutlet = readSensorsOutlet();
  latestFlow   = getFlowData();
  if (dsDeviceCount > 0) ds18b20.requestTemperatures();

  wifiProvisioningInit();
  lastFirebaseSuccessMs = millis();
}

void loop() {
  unsigned long now = millis();

  wifiProvisioningLoop();
  firebaseManagerLoop();
  flowMeterUpdate();

  // Re-scan OneWire otomatis jika jumlah DS18B20 < 2 (mendukung hot-plug)
  if (dsDeviceCount < 2 && (now - lastDsRescanMs >= DS18B20_RESCAN_INTERVAL_MS)) {
    lastDsRescanMs = now;
    scanDs18b20Bus(false);
  }

  // Baca seluruh sensor setiap 1 detik
  if (now - lastSensorReadMs >= SENSOR_READ_INTERVAL_MS) {
    lastSensorReadMs = now;
    latestInlet  = readSensorsInlet();
    latestOutlet = readSensorsOutlet();
    latestFlow   = getFlowData();
    dsFirstReadPending = false;
    if (dsDeviceCount > 0) ds18b20.requestTemperatures();
  }

  // Perbarui LCD 16x2 secara bergantian
  lcdDisplayUpdate();

  // Log diagnosa berkala ke Serial Monitor
  if (now - lastSerialLogMs >= SERIAL_LOG_INTERVAL_MS) {
    lastSerialLogMs = now;
    printSerialDiagnostics();
  }

  if (WiFi.status() == WL_CONNECTED && !wifiConnecting) {
    // Kirim data sensor realtime ke Firebase setiap 3 detik
    if (now - lastFirebaseSendMs >= FIREBASE_SEND_INTERVAL_MS) {
      lastFirebaseSendMs = now;
      firebaseSendSensorData();
    }

    // Kirim heartbeat perangkat & status aktuator aktual setiap 8 detik
    if (now - lastHeartbeatMs >= HEARTBEAT_INTERVAL_MS) {
      lastHeartbeatMs = now;
      firebaseSendDeviceHeartbeat();
    }

    // Sinkronkan /wifiStatus berkala setiap 30 detik
    if (now - lastWifiStatusMs >= WIFI_STATUS_INTERVAL_MS) {
      lastWifiStatusMs = now;
      firebaseSendWifiStatus();
    }

    // Fallback poll kontrol: 4 detik saat SSE putus, 15 detik saat SSE aktif
    unsigned long ctrlInterval = sseConnected ? FALLBACK_CTRL_SSE_OK_MS : FALLBACK_CTRL_SSE_DOWN_MS;
    if (now - lastFallbackCtrlMs >= ctrlInterval) {
      lastFallbackCtrlMs = now;
      firebaseFallbackPollControls();
    }

    // Cek permintaan scan/ganti/reset Wi-Fi dari Firebase setiap 8 detik
    if (now - lastWifiCfgPollMs >= WIFI_CFG_POLL_INTERVAL_MS) {
      lastWifiCfgPollMs = now;
      firebasePollWifiConfig();
    }
  }

  // Fail-safe: matikan semua aktuator jika komunikasi Firebase putus > 60 detik
  if (now - lastFirebaseSuccessMs > FAILSAFE_TIMEOUT_MS) {
    actuatorsApplyFailSafe();
  }
}
