// ============================================================
// Pond Water Quality Monitor — Arduino Uno R4 WiFi
// Rev 5: Added 12V solenoid auto-fill valve (relay on D5),
//         removed Grove water level sensor
//
// SENSORS (all Grove or Grove-to-I2C, no soldering):
//   pH          — DFRobot SEN0169 (analog A0)
//   Turbidity   — DFRobot SEN0189 (analog A1)
//   TDS         — DFRobot SEN0244 (analog A2)
//   Temperature — DFRobot KIT0021 DS18B20 (digital D4, OneWire)
//   Flow 1      — DIGITEN G3/4" 1-60L/min (digital D3, INT1) — filter output
//   Flow 2      — DIGITEN G3/4" (digital D2, INT0) — aerator
//   Level       — Grove Ultrasonic Ranger (digital D6) — primary level
//   DO          — Atlas EZO-DO (I2C 0x61, isolated carrier)
//   NH3         — Atlas EZO-NH3 (I2C 0x70, isolated carrier)
//   NO3         — Atlas EZO-NO3 (I2C 0x68, isolated carrier)
//
// OUTPUTS:
//   Feeder      — FS90R continuous-rotation servo on D9 (GND/VCC/D9 sockets)
//   Fill valve  — 5V relay on D5 → 12V NC solenoid valve
//                 Relay energised = valve open = water flowing
//                 Relay de-energised = valve closed (failsafe)
//
// NETWORKING:
//   Primary   — W5500 SPI Ethernet (MOSI D11, MISO D12,
//               SCK D13, CS D10) via PubSubClient
//   Failover  — R4 built-in ESP32-S3 WiFi via WiFiS3
//   MQTT client swapped at runtime via PubSubClient::setClient()
//
// POWER:
//   5V  — UCTRONICS 802.3af PoE splitter → USB-C → R4 USB-C port
//   12V — Separate 12V wall adapter → relay NO contact → solenoid
//         12V adapter enters enclosure via its own cable gland
//
// SPI PIN USAGE (W5500):
//   D10 — CS  (chip select)
//   D11 — MOSI
//   D12 — MISO
//   D13 — SCK
//   These Grove shield ports are reserved; do not use for sensors
//
// FLOW SENSORS — both DIGITEN G3/4" 1-60L/min:
//   Flow 1 (D3): filter output pipe — 1.2m integral cable
//   Flow 2 (D2): aerator output pipe — 1.2m integral cable
//   Both: F = 5.5 × Q(L/min) → 330 pulses/litre
//   Single shared constant FLOW_PULSES_PER_L
//
// AUTO-FILL VALVE SAFETY:
//   FILL_LOW_THRESHOLD  — level% below which fill starts
//   FILL_HIGH_THRESHOLD — level% at which fill stops
//   FILL_TIMEOUT_MS     — max continuous fill time before abort + alert
//   FILL_MAX_DAILY_MS   — max cumulative fill time per 24h before alert
//   On timeout or daily limit: valve closes, HA alerted, stays closed
//   until manually re-enabled via pond/fill_enable MQTT command
// ============================================================

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <Ethernet.h>           // W5500 (Ethernet.h v2 supports W5500)
#include <WiFiS3.h>             // R4 built-in ESP32-S3 WiFi
#include <PubSubClient.h>       // MQTT — works over both transports
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Servo.h>
#include <EEPROM.h>             // R4 emulates EEPROM in data flash (settings survive reboot)
#include "web_page.h"
#include "types.h"       // Config / FeedEvent (in a header so Arduino's auto-prototypes can see them)

// ── Network credentials ──────────────────────────────────────
// WiFi and MQTT settings live in secrets.h (same folder as this sketch,
// not committed to git). Copy secrets.h.example to secrets.h and edit it.
#if __has_include("secrets.h")
  #include "secrets.h"
#else
  #error "secrets.h not found - copy secrets.h.example to secrets.h in the sketch folder and fill it in"
#endif

// Static IP (used for both Ethernet and WiFi; only one is active at a time).
// Override any of these in secrets.h if needed.
#ifndef SECRET_STATIC_IP
  #define SECRET_STATIC_IP  192, 168, 1, 63
#endif
#ifndef SECRET_GATEWAY
  #define SECRET_GATEWAY    192, 168, 1, 254
#endif
#ifndef SECRET_DNS
  #define SECRET_DNS        192, 168, 1, 254
#endif
#ifndef SECRET_SUBNET
  #define SECRET_SUBNET     255, 255, 255, 0
#endif
IPAddress STATIC_IP(SECRET_STATIC_IP);
IPAddress STATIC_GW(SECRET_GATEWAY);
IPAddress STATIC_DNS(SECRET_DNS);
IPAddress STATIC_MASK(SECRET_SUBNET);

byte MAC_ADDR[]          = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0x01 };
const char MQTT_BROKER[] = SECRET_MQTT_BROKER;
const int  MQTT_PORT     = SECRET_MQTT_PORT;
const char MQTT_USER[]   = SECRET_MQTT_USER;
const char MQTT_PASS[]   = SECRET_MQTT_PASS;
const char MQTT_CLIENT[] = SECRET_MQTT_CLIENT;
const char WIFI_SSID[]   = SECRET_WIFI_SSID;
const char WIFI_PASS_[]  = SECRET_WIFI_PASS;

// ── Pin assignments ──────────────────────────────────────────
#define PIN_ONE_WIRE     4    // DS18B20 OneWire (no interrupt needed)
#define PIN_FLOW1        3    // DIGITEN G3/4" (INT1)  — filter output
// UNO R4 only supports attachInterrupt() on D2 and D3, so both flow
// sensors must use those pins.
#define PIN_FLOW2        2    // DIGITEN G3/4" (INT0) — aerator output
#define PIN_RELAY_VALVE  5    // 5V relay → 12V solenoid fill valve
#define PIN_ULTRASONIC   6    // Grove Ultrasonic Ranger
#define PIN_SERVO        9    // FS90R continuous-rotation servo
#define PIN_ETH_CS      10    // W5500 chip select (SPI)
// D11 MOSI, D12 MISO, D13 SCK — used by SPI, not addressable as
// Grove ports while W5500 is active

#define PIN_PH_ANALOG    A0
#define PIN_TURB_ANALOG  A1
#define PIN_TDS_ANALOG   A2

// ── Atlas EZO I2C addresses ──────────────────────────────────
#define EZO_DO_ADDR     0x61
#define EZO_NH3_ADDR    0x70
#define EZO_NO3_ADDR    0x68

// ── Timing (ms) ─────────────────────────────────────────────
#define SENSOR_INTERVAL    10000UL
#define FLOW_WINDOW         5000UL
#define PUBLISH_INTERVAL   30000UL
#define NET_RETRY_MS       30000UL   // reconnect attempt interval

// ── Auto-fill valve thresholds and safety limits ─────────────
// Defaults only: the web page can change these and stores them in flash.
#define DEFAULT_FEED_HOURS   12.0f    // hours between automatic feeds
#define DEFAULT_FILL_LOW     40.0f    // % — open valve below this
#define DEFAULT_FILL_HIGH    80.0f    // % — close valve above this
#define FILL_TIMEOUT_MS     600000UL  // 10 min max continuous fill
#define FILL_MAX_DAILY_MS  3600000UL  // 60 min max fill per 24 hours

// ── Flow calibration ─────────────────────────────────────────
// Both sensors: DIGITEN G3/4" 1-60L/min
//   F = 5.5 * Q(L/min) → 5.5 * 60 = 330 pulses/litre
#define FLOW_PULSES_PER_L   330.0f   // DIGITEN G3/4" (both sensors)

// ── Level calibration ────────────────────────────────────────
#define LEVEL_EMPTY_CM     80.0f   // sensor-to-surface at min level
#define LEVEL_FULL_CM      10.0f   // sensor-to-surface at full

// ── pH calibration ───────────────────────────────────────────
#define PH_MIDPOINT_V      2.50f   // voltage at pH 7.00 — calibrate
#define PH_SLOPE_V         0.0592f // V/pH unit at 25°C (Nernst)

// ── Feeder ───────────────────────────────────────────────────
// FS90R is continuous rotation: 90 = stop, 0 = spin one way, 180 = other way.
// If food is pushed the wrong way, swap SERVO_FEED_ANGLE to 180.
#define SERVO_IDLE_ANGLE   90   // stop
#define SERVO_FEED_ANGLE    0   // spin
#define SERVO_FEED_MS     800   // default run time; changeable on the web page

// ── Objects ──────────────────────────────────────────────────
OneWire           oneWire(PIN_ONE_WIRE);
DallasTemperature tempSensor(&oneWire);
Servo             feederServo;

EthernetClient    ethClient;
WiFiClient        wifiClient;
PubSubClient      mqtt(ethClient);   // starts on Ethernet client

// ── Sensor values ────────────────────────────────────────────
float tempC    = 0, phValue = 7.0, doMgL  = 0;
float turbNTU  = 0, tdsPpm  = 0,   nh3MgL = 0, no3MgL = 0;
float flow1LPM = 0, flow2LPM = 0,  levelPct = 0;

// ── Runtime settings (web page, saved in flash) ──────────────
Config cfg = { CFG_MAGIC, DEFAULT_FEED_HOURS, DEFAULT_FILL_LOW, DEFAULT_FILL_HIGH, SERVO_FEED_MS, 0 };

uint32_t feedIntervalMs() { return (uint32_t)(cfg.feedHours * 3600000.0f); }

uint16_t cfgCrc(const Config& c) {
  const uint8_t* p = (const uint8_t*)&c;
  uint16_t s = 0x5A5A;
  for (size_t i = 0; i < offsetof(Config, crc); i++) s = (uint16_t)((s << 1) | (s >> 15)) ^ p[i];
  return s;
}
bool cfgValid(const Config& c) {
  return c.magic == CFG_MAGIC && c.crc == cfgCrc(c) &&
         c.feedHours >= 0.25f && c.feedHours <= 168.0f &&
         c.feedMs >= 100 && c.feedMs <= 5000 &&
         c.fillLow >= 5.0f && c.fillHigh <= 100.0f && c.fillHigh >= c.fillLow + 5.0f;
}
void loadConfig() {
  Config t;
  EEPROM.get(0, t);
  if (cfgValid(t)) { cfg = t; Serial.println(F("[CFG] Loaded settings from flash")); }
  else             { Serial.println(F("[CFG] No valid saved settings - using defaults")); }
}
void saveConfig() {
  cfg.magic = CFG_MAGIC;
  cfg.crc   = cfgCrc(cfg);
  EEPROM.put(0, cfg);
}

// Feed log (RAM only, newest overwrites oldest)
#define FEED_LOG_N 10
FeedEvent feedLog[FEED_LOG_N];
uint8_t  feedLogCount = 0;     // total ever logged since boot
bool     feeding      = false;
const char* fillAlert = "none";
uint8_t  webOn        = 0;     // 0 none, 1 ethernet, 2 wifi (which server is listening)
bool     inWeb        = false;
void serviceWeb();             // forward declaration

bool  feederEnabled  = true;
bool  lastFeedOk     = false;
bool  usingEthernet  = false;

// ── Fill valve state ─────────────────────────────────────────
bool     valveOpen        = false;   // current valve state
bool     fillEnabled      = true;    // can be disabled via MQTT
uint32_t valveOpenedMs    = 0;       // when valve last opened
uint32_t dailyFillMs      = 0;       // cumulative fill time today
uint32_t dailyResetMs     = 0;       // when daily counter last reset

// ── Pulse counters ───────────────────────────────────────────
volatile uint32_t flow1Pulses = 0;
volatile uint32_t flow2Pulses = 0;

// ── Timestamps ───────────────────────────────────────────────
uint32_t lastSensorMs  = 0;
uint32_t lastPublishMs = 0;
uint32_t lastFeedMs    = 0;
uint32_t flowStartMs   = 0;
uint32_t lastNetRetry  = 0;

// ── ISRs ─────────────────────────────────────────────────────
void flow1ISR() { flow1Pulses++; }

void flow2ISR() { flow2Pulses++; }

// ── Grove Ultrasonic Ranger (single-pin protocol) ─────────────
float readUltrasonicCm() {
  pinMode(PIN_ULTRASONIC, OUTPUT);
  digitalWrite(PIN_ULTRASONIC, LOW);  delayMicroseconds(2);
  digitalWrite(PIN_ULTRASONIC, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_ULTRASONIC, LOW);
  pinMode(PIN_ULTRASONIC, INPUT);
  long dur = pulseIn(PIN_ULTRASONIC, HIGH, 30000UL);
  return (dur == 0) ? -1 : dur * 0.0343f / 2.0f;
}

float readLevelPct() {
  float d = readUltrasonicCm();
  if (d < 0) return -1;
  return constrain(
    100.0f * (LEVEL_EMPTY_CM - d) / (LEVEL_EMPTY_CM - LEVEL_FULL_CM),
    0.0f, 100.0f);
}

// ── Valve control ─────────────────────────────────────────────
void openValve() {
  if (valveOpen) return;
  digitalWrite(PIN_RELAY_VALVE, HIGH);
  valveOpen     = true;
  valveOpenedMs = millis();
  mqtt.publish("pond/fill_valve", "1");
  Serial.println(F("Fill valve OPEN"));
}

void closeValve() {
  if (!valveOpen) return;
  digitalWrite(PIN_RELAY_VALVE, LOW);
  // Accumulate fill time before clearing open time
  dailyFillMs += millis() - valveOpenedMs;
  valveOpen    = false;
  mqtt.publish("pond/fill_valve", "0");
  Serial.println(F("Fill valve CLOSED"));
}

void updateFillValve(uint32_t now) {
  // Reset daily accumulator every 24 hours
  if (now - dailyResetMs >= 86400000UL) {
    dailyFillMs  = 0;
    dailyResetMs = now;
  }

  if (!fillEnabled) {
    closeValve();
    return;
  }

  // Safety: timeout — valve has been open too long
  if (valveOpen && (now - valveOpenedMs >= FILL_TIMEOUT_MS)) {
    closeValve();
    fillEnabled = false;   // latch off until re-enabled via MQTT
    fillAlert = "timeout";
    mqtt.publish("pond/fill_alert", "timeout");
    mqtt.publish("pond/fill_enabled", "0");
    Serial.println(F("FILL TIMEOUT — valve latched off, check system"));
    return;
  }

  // Safety: daily limit exceeded
  uint32_t projectedMs = dailyFillMs + (valveOpen ? now - valveOpenedMs : 0);
  if (projectedMs >= FILL_MAX_DAILY_MS) {
    closeValve();
    fillEnabled = false;
    fillAlert = "daily_limit";
    mqtt.publish("pond/fill_alert", "daily_limit");
    mqtt.publish("pond/fill_enabled", "0");
    Serial.println(F("DAILY FILL LIMIT — valve latched off, check system"));
    return;
  }

  // Normal level-based control
  if (!valveOpen && levelPct > 0 && levelPct < cfg.fillLow) {
    openValve();
  } else if (valveOpen && levelPct >= cfg.fillHigh) {
    closeValve();
  }
}



// ── Analog sensors ────────────────────────────────────────────
float readPH() {
  long raw = 0;
  for (int i = 0; i < 10; i++) { raw += analogRead(PIN_PH_ANALOG); delay(10); }
  float v = (raw / 10.0f) * (5.0f / 1023.0f);
  float slope = PH_SLOPE_V * (1.0f + 0.003f * (tempC - 25.0f));
  return constrain(7.0f + (PH_MIDPOINT_V - v) / slope, 0.0f, 14.0f);
}

float readTurbidity() {
  long raw = 0;
  for (int i = 0; i < 10; i++) { raw += analogRead(PIN_TURB_ANALOG); delay(10); }
  float v = (raw / 10.0f) * (5.0f / 1023.0f);
  return max(0.0f, -1120.4f * v * v + 5742.3f * v - 4353.8f);
}

float readTDS() {
  long raw = 0;
  for (int i = 0; i < 10; i++) { raw += analogRead(PIN_TDS_ANALOG); delay(10); }
  float v = (raw / 10.0f) * (5.0f / 1023.0f);
  float cv = v / (1.0f + 0.02f * (tempC - 25.0f));
  return max(0.0f, (133.42f * pow(cv,3) - 255.86f * pow(cv,2) + 857.39f * cv) * 0.5f);
}

// ── Atlas EZO I2C query ───────────────────────────────────────
// Like delay(), but keeps the web page responsive while we wait.
void pauseMs(uint32_t ms) {
  uint32_t t = millis();
  while (millis() - t < ms) { serviceWeb(); delay(2); }
}

String ezoQuery(uint8_t addr, const char* cmd, uint16_t waitMs) {
  Wire.beginTransmission(addr);
  Wire.write(cmd);
  Wire.endTransmission();
  pauseMs(waitMs);
  Wire.requestFrom(addr, (uint8_t)20);
  String r = "";
  uint8_t code = Wire.read();
  if (code == 1) {
    while (Wire.available()) {
      char c = Wire.read();
      if (c == 0) break;
      r += c;
    }
  }
  return r;
}

void readEZOSensors() {
  String tc = "T," + String(tempC, 1);
  ezoQuery(EZO_DO_ADDR,  tc.c_str(), 300);
  String ds = ezoQuery(EZO_DO_ADDR,  "R", 1000); if (ds.length()) doMgL  = ds.toFloat();
  ezoQuery(EZO_NH3_ADDR, tc.c_str(), 300);
  String ns = ezoQuery(EZO_NH3_ADDR, "R", 1800); if (ns.length()) nh3MgL = ns.toFloat();
  String rs = ezoQuery(EZO_NO3_ADDR, "R", 1800); if (rs.length()) no3MgL = rs.toFloat();
}

// ── Flow rate calculation ─────────────────────────────────────
void calculateFlowRates(uint32_t windowMs) {
  noInterrupts();
  uint32_t p1 = flow1Pulses; flow1Pulses = 0;
  uint32_t p2 = flow2Pulses; flow2Pulses = 0;
  interrupts();
  float wm = windowMs / 60000.0f;
  flow1LPM = (p1 / FLOW_PULSES_PER_L) / wm;   // DIGITEN G3/4" — filter
  flow2LPM = (p2 / FLOW_PULSES_PER_L) / wm;   // DIGITEN G3/4" — aerator
}

// ── Feeder ────────────────────────────────────────────────────
void feedRun(uint8_t src) {
  if (feeding) return;
  feeding = true;
  feederServo.write(SERVO_FEED_ANGLE);
  pauseMs(cfg.feedMs);
  feederServo.write(SERVO_IDLE_ANGLE);
  pauseMs(400);
  lastFeedMs = millis();
  lastFeedOk = true;
  feedLog[feedLogCount % FEED_LOG_N] = { lastFeedMs, cfg.feedMs, src };
  feedLogCount++;
  feeding = false;
  Serial.print(F("Feed done (src ")); Serial.print(src); Serial.println(F(")"));
}
void triggerFeed() { feedRun(0); }

// Manual test spin for the web page (dir 1 = feed direction, 0 = reverse to clear a jam)
void jogServo(bool fwd, uint16_t ms) {
  if (feeding) return;
  feeding = true;
  feederServo.write(fwd ? SERVO_FEED_ANGLE : 180 - SERVO_FEED_ANGLE);
  pauseMs(constrain(ms, 50, 3000));
  feederServo.write(SERVO_IDLE_ANGLE);
  feeding = false;
}

// ── Network debug helpers ────────────────────────────────────
#define DEBUG_NET 1   // set to 0 to silence connection debug output
#define MQTT_RETRY_MS 5000UL

const __FlashStringHelper* wifiStatusName(int st) {
  switch (st) {
    case WL_NO_MODULE:       return F("NO_MODULE");
    case WL_IDLE_STATUS:     return F("IDLE");
    case WL_NO_SSID_AVAIL:   return F("NO_SSID_AVAIL (SSID not found)");
    case WL_SCAN_COMPLETED:  return F("SCAN_COMPLETED");
    case WL_CONNECTED:       return F("CONNECTED");
    case WL_CONNECT_FAILED:  return F("CONNECT_FAILED");
    case WL_CONNECTION_LOST: return F("CONNECTION_LOST");
    case WL_DISCONNECTED:    return F("DISCONNECTED");
    default:                 return F("UNKNOWN");
  }
}

const __FlashStringHelper* mqttStateName(int st) {
  switch (st) {
    case -4: return F("CONNECTION_TIMEOUT");
    case -3: return F("CONNECTION_LOST");
    case -2: return F("CONNECT_FAILED (broker unreachable / port closed)");
    case -1: return F("DISCONNECTED");
    case 0:  return F("CONNECTED");
    case 1:  return F("BAD_PROTOCOL");
    case 2:  return F("BAD_CLIENT_ID");
    case 3:  return F("UNAVAILABLE (broker refused)");
    case 4:  return F("BAD_CREDENTIALS (user/pass)");
    case 5:  return F("UNAUTHORIZED");
    default: return F("UNKNOWN");
  }
}

void printMac() {
  for (int i = 0; i < 6; i++) {
    if (MAC_ADDR[i] < 16) Serial.print('0');
    Serial.print(MAC_ADDR[i], HEX);
    if (i < 5) Serial.print(':');
  }
}

// ── Network: try Ethernet first, fall back to WiFi ───────────
bool connectEthernet() {
  Serial.println(F("[ETH] Starting Ethernet (W5500, CS=D10)"));
#if DEBUG_NET
  Serial.print(F("[ETH] MAC ")); printMac(); Serial.println();
#endif
  // NOTE: the Ethernet library only probes the W5500 inside begin(), so
  // hardwareStatus()/linkStatus() are meaningless until after it runs.
  Serial.print(F("[ETH] Static IP ")); Serial.print(STATIC_IP);
  Serial.print(F("  gw ")); Serial.print(STATIC_GW);
  Serial.print(F("  dns ")); Serial.println(STATIC_DNS);
  uint32_t t = millis();
  Ethernet.begin(MAC_ADDR, STATIC_IP, STATIC_DNS, STATIC_GW, STATIC_MASK);  // returns void
  delay(500);   // give the PHY a moment to bring the link up
  bool hwOk   = (Ethernet.hardwareStatus() != EthernetNoHardware);
  bool linkOk = (Ethernet.linkStatus() == LinkON);
#if DEBUG_NET
  Serial.print(F("[ETH] Hardware: "));
  switch (Ethernet.hardwareStatus()) {
    case EthernetNoHardware:
      Serial.println(F("NOT DETECTED - check D10-D13 SPI wiring, W5500 3.3V + GND, CS on D10")); break;
    case EthernetW5100: Serial.println(F("W5100")); break;
    case EthernetW5200: Serial.println(F("W5200")); break;
    case EthernetW5500: Serial.println(F("W5500 detected")); break;
    default:            Serial.println(F("unknown")); break;
  }
  Serial.print(F("[ETH] Link: "));
  Serial.println(linkOk ? F("UP") : F("DOWN - check cable / PoE splitter data port"));
#endif
  if (hwOk && linkOk) {
    Serial.print(F("[ETH] Up in ")); Serial.print(millis() - t); Serial.println(F(" ms"));
    Serial.print(F("[ETH] IP:      ")); Serial.println(Ethernet.localIP());
    Serial.print(F("[ETH] Gateway: ")); Serial.println(Ethernet.gatewayIP());
    Serial.print(F("[ETH] DNS:     ")); Serial.println(Ethernet.dnsServerIP());
    mqtt.setClient(ethClient);
    usingEthernet = true;
    webOn = 0;   // restart the web server on the new link
    return true;
  }
  Serial.println(hwOk ? F("[ETH] FAILED: no link") : F("[ETH] FAILED: no W5500 found"));
  return false;
}

bool connectWiFi() {
  if (WiFi.status() == WL_CONNECTED) return true;
  Serial.print(F("[WIFI] Connecting to SSID \""));
  Serial.print(WIFI_SSID); Serial.println('"');
#if DEBUG_NET
  Serial.print(F("[WIFI] Module firmware: ")); Serial.println(WiFi.firmwareVersion());
  Serial.print(F("[WIFI] Initial status: ")); Serial.println(wifiStatusName(WiFi.status()));
#endif
  Serial.print(F("[WIFI] Static IP ")); Serial.print(STATIC_IP);
  Serial.print(F("  gw ")); Serial.print(STATIC_GW);
  Serial.print(F("  dns ")); Serial.println(STATIC_DNS);
  WiFi.config(STATIC_IP, STATIC_DNS, STATIC_GW, STATIC_MASK);   // must precede begin()
  WiFi.begin(WIFI_SSID, WIFI_PASS_);
  uint32_t t = millis();
  int last = -99;
  while (WiFi.status() != WL_CONNECTED && millis() - t < 15000) {
    int st = WiFi.status();
    if (st != last) {
      Serial.print(F("[WIFI] +")); Serial.print(millis() - t);
      Serial.print(F(" ms status: ")); Serial.println(wifiStatusName(st));
      last = st;
    }
    delay(250);
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print(F("[WIFI] Connected in ")); Serial.print(millis() - t); Serial.println(F(" ms"));
    Serial.print(F("[WIFI] IP:      ")); Serial.println(WiFi.localIP());
    Serial.print(F("[WIFI] Gateway: ")); Serial.println(WiFi.gatewayIP());
    Serial.print(F("[WIFI] RSSI:    ")); Serial.print(WiFi.RSSI()); Serial.println(F(" dBm"));
    mqtt.setClient(wifiClient);
    usingEthernet = false;
    webOn = 0;
    return true;
  }
  Serial.print(F("[WIFI] FAILED after 15 s, final status: "));
  Serial.println(wifiStatusName(WiFi.status()));
  return false;
}

bool connectNetwork() {
  Serial.println(F("[NET] Connecting: Ethernet first, WiFi fallback"));
  if (connectEthernet()) { Serial.println(F("[NET] Transport = ETHERNET")); return true; }
  Serial.println(F("[NET] Ethernet unavailable, trying WiFi"));
  if (connectWiFi())     { Serial.println(F("[NET] Transport = WIFI (failover)")); return true; }
  Serial.println(F("[NET] NO NETWORK - will retry"));
  return false;
}

void publishDiscovery();   // defined below

bool connectMQTT() {
  if (mqtt.connected()) return true;
  static uint32_t lastTry = 0;
  static uint16_t attempts = 0;
  if (attempts > 0 && millis() - lastTry < MQTT_RETRY_MS) return false;  // throttle retries
  lastTry = millis();
  attempts++;

  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  Serial.print(F("[MQTT] Attempt #")); Serial.print(attempts);
  Serial.print(F(" -> ")); Serial.print(MQTT_BROKER); Serial.print(':'); Serial.print(MQTT_PORT);
  Serial.print(F(" via ")); Serial.print(usingEthernet ? F("ethernet") : F("wifi"));
  Serial.print(F(" as \"")); Serial.print(MQTT_CLIENT); Serial.println('"');
#if DEBUG_NET
  // Raw TCP test separates "broker unreachable" from "MQTT login rejected"
  Client& raw = usingEthernet ? (Client&)ethClient : (Client&)wifiClient;
  Serial.print(F("[MQTT] TCP test to broker... "));
  uint32_t tt = millis();
  if (raw.connect(MQTT_BROKER, MQTT_PORT)) {
    Serial.print(F("OK (")); Serial.print(millis() - tt); Serial.println(F(" ms)"));
    raw.stop();
  } else {
    Serial.print(F("FAILED after ")); Serial.print(millis() - tt);
    Serial.println(F(" ms - check broker IP/port, firewall, same subnet"));
  }
#endif
  // Last will: broker publishes "offline" (retained) if we vanish, which
  // marks every Home Assistant entity unavailable.
  if (mqtt.connect(MQTT_CLIENT, MQTT_USER, MQTT_PASS, "pond/status", 0, true, "offline")) {
    Serial.println(F("[MQTT] Connected"));
    mqtt.publish("pond/status", "online", true);
    publishDiscovery();
    mqtt.subscribe("pond/feed");
    mqtt.subscribe("pond/feeder_enable");
    mqtt.subscribe("pond/fill_enable");
    mqtt.subscribe("pond/fill_open");
    mqtt.subscribe("pond/fill_close");
    Serial.println(F("[MQTT] Subscribed to pond/feed, feeder_enable, fill_enable, fill_open, fill_close"));
    if (fillEnabled) mqtt.publish("pond/fill_alert", "none");   // keep a latched alert visible
    attempts = 0;
    return true;
  }
  int st = mqtt.state();
  Serial.print(F("[MQTT] FAILED, state ")); Serial.print(st);
  Serial.print(F(" = ")); Serial.println(mqttStateName(st));
  Serial.print(F("[MQTT] Retrying in ")); Serial.print(MQTT_RETRY_MS / 1000); Serial.println(F(" s"));
  return false;
}

// ── Publish ───────────────────────────────────────────────────
void pub(const char* topic, float val, int dec = 2) {
  char buf[12];
  dtostrf(val, 1, dec, buf);
  mqtt.publish(topic, buf);
}

// ── Home Assistant MQTT auto-discovery ───────────────────────
// Retained config messages under homeassistant/<component>/pond_monitor/<id>/config
// create all entities under one "Pond Monitor" device. Abbreviated keys are
// used to keep each payload small (see HA MQTT discovery docs).
#define HA_PREFIX "homeassistant"

void haPublish(const char* comp, const char* id, const char* name, const char* extra) {
  char topic[96];
  char payload[600];
  snprintf(topic, sizeof(topic), HA_PREFIX "/%s/pond_monitor/%s/config", comp, id);
  int n = snprintf(payload, sizeof(payload),
    "{\"name\":\"%s\",\"uniq_id\":\"pond_monitor_%s\",\"avty_t\":\"pond/status\","
    "\"dev\":{\"ids\":[\"pond_monitor\"],\"name\":\"Pond Monitor\",\"mf\":\"DIY\",\"mdl\":\"Uno R4 WiFi\"},%s}",
    name, id, extra);
  if (n < 0 || n >= (int)sizeof(payload)) {
    Serial.print(F("[HA] payload too long, skipped: ")); Serial.println(id);
    return;
  }
  bool ok = mqtt.publish(topic, payload, true);
#if DEBUG_NET
  Serial.print(F("[HA] ")); Serial.print(topic); Serial.println(ok ? F(" ok") : F(" FAILED"));
#else
  (void)ok;
#endif
}

// Numeric sensor: id doubles as the pond/<id> state topic.
void haSensor(const char* id, const char* name, const char* unit,
              const char* devClass, const char* icon) {
  char extra[260];
  int n = snprintf(extra, sizeof(extra), "\"stat_t\":\"pond/%s\",\"stat_cla\":\"measurement\"", id);
  if (unit[0])     n += snprintf(extra + n, sizeof(extra) - n, ",\"unit_of_meas\":\"%s\"", unit);
  if (devClass[0]) n += snprintf(extra + n, sizeof(extra) - n, ",\"dev_cla\":\"%s\"", devClass);
  if (icon[0])     n += snprintf(extra + n, sizeof(extra) - n, ",\"ic\":\"%s\"", icon);
  haPublish("sensor", id, name, extra);
}

void publishDiscovery() {
  Serial.println(F("[HA] Publishing MQTT discovery"));
  haSensor("temperature",      "Pond Temperature",      "\xC2\xB0" "C", "temperature", "");
  haSensor("ph",               "Pond pH",               "pH",    "",            "mdi:ph");
  haSensor("dissolved_oxygen", "Pond Dissolved Oxygen", "mg/L",  "",            "mdi:water-percent");
  haSensor("turbidity",        "Pond Turbidity",        "NTU",   "",            "mdi:water-opacity");
  haSensor("tds",              "Pond TDS",              "ppm",   "",            "mdi:water-check");
  haSensor("ammonia",          "Pond Ammonia",          "mg/L",  "",            "mdi:molecule");
  haSensor("nitrate",          "Pond Nitrate",          "mg/L",  "",            "mdi:molecule");
  haSensor("flow_filter",      "Pond Filter Flow",      "L/min", "",            "mdi:water-pump");
  haSensor("flow_aerator",     "Pond Aerator Flow",     "L/min", "",            "mdi:air-filter");
  haSensor("level_pct",        "Pond Level",            "%",     "",            "mdi:waves-arrow-up");
  haSensor("fill_daily_secs",  "Pond Fill Time Today",  "s",     "duration",    "mdi:timer-water");

  // Text sensors (no unit / state class)
  haPublish("sensor", "fill_alert", "Pond Fill Alert",
            "\"stat_t\":\"pond/fill_alert\",\"ic\":\"mdi:water-alert\"");
  haPublish("sensor", "transport", "Pond Network Transport",
            "\"stat_t\":\"pond/transport\",\"ic\":\"mdi:ethernet\"");

  // Binary sensors
  haPublish("binary_sensor", "fill_valve", "Pond Fill Valve",
            "\"stat_t\":\"pond/fill_valve\",\"pl_on\":\"1\",\"pl_off\":\"0\",\"dev_cla\":\"opening\"");
  haPublish("binary_sensor", "feeder_last_ok", "Pond Feeder Last Feed OK",
            "\"stat_t\":\"pond/feeder_last_ok\",\"pl_on\":\"1\",\"pl_off\":\"0\",\"ic\":\"mdi:fish\"");

  // Switches
  haPublish("switch", "fill_enable", "Pond Auto Fill",
            "\"cmd_t\":\"pond/fill_enable\",\"stat_t\":\"pond/fill_enabled\","
            "\"pl_on\":\"1\",\"pl_off\":\"0\",\"ic\":\"mdi:water-auto\"");
  haPublish("switch", "feeder_enable", "Pond Auto Feeder",
            "\"cmd_t\":\"pond/feeder_enable\",\"stat_t\":\"pond/feeder_enabled\","
            "\"pl_on\":\"1\",\"pl_off\":\"0\",\"ic\":\"mdi:fish\"");

  // Buttons
  haPublish("button", "feed", "Pond Feed Now",
            "\"cmd_t\":\"pond/feed\",\"pl_prs\":\"1\",\"ic\":\"mdi:food\"");
  haPublish("button", "fill_open", "Pond Open Fill Valve",
            "\"cmd_t\":\"pond/fill_open\",\"pl_prs\":\"1\",\"ic\":\"mdi:valve-open\"");
  haPublish("button", "fill_close", "Pond Close Fill Valve",
            "\"cmd_t\":\"pond/fill_close\",\"pl_prs\":\"1\",\"ic\":\"mdi:valve-closed\"");
}

void publishAllSensors() {
  if (!mqtt.connected()) return;
  pub("pond/temperature",       tempC,    2);
  pub("pond/ph",                phValue,  2);
  pub("pond/dissolved_oxygen",  doMgL,    2);
  pub("pond/turbidity",         turbNTU,  1);
  pub("pond/tds",               tdsPpm,   0);
  pub("pond/ammonia",           nh3MgL,   3);
  pub("pond/nitrate",           no3MgL,   2);
  pub("pond/flow_filter",       flow1LPM, 2);
  pub("pond/flow_aerator",      flow2LPM, 2);
  pub("pond/level_pct",         levelPct, 1);
  mqtt.publish("pond/fill_valve",   valveOpen   ? "1" : "0");
  mqtt.publish("pond/fill_enabled", fillEnabled ? "1" : "0");
  mqtt.publish("pond/feeder_enabled", feederEnabled ? "1" : "0");
  char dfbuf[10]; ltoa(dailyFillMs / 1000UL, dfbuf, 10);
  mqtt.publish("pond/fill_daily_secs", dfbuf);
  mqtt.publish("pond/feeder_last_ok",  lastFeedOk ? "1" : "0");
  mqtt.publish("pond/transport",       usingEthernet ? "ethernet" : "wifi");
}

// ── MQTT incoming callback ────────────────────────────────────
void mqttCallback(char* topic, byte* payload, unsigned int len) {
  String t(topic);
  String p; for (unsigned int i = 0; i < len; i++) p += (char)payload[i];
  if      (t == "pond/feed")           { feedRun(2); }
  else if (t == "pond/feeder_enable")  {
    feederEnabled = (p == "1" || p == "true");
    mqtt.publish("pond/feeder_enabled", feederEnabled ? "1" : "0");
  }
  else if (t == "pond/fill_enable") {
    fillEnabled = (p == "1" || p == "true");
    mqtt.publish("pond/fill_enabled", fillEnabled ? "1" : "0");
    if (!fillEnabled) closeValve();
    else { fillAlert = "none"; mqtt.publish("pond/fill_alert", "none"); }   // re-enabled: clear the alert
  }
  else if (t == "pond/fill_open") {
    // Manual open command — bypasses level thresholds but not safety limits
    if (fillEnabled) openValve();
  }
  else if (t == "pond/fill_close") {
    closeValve();
  }
}

// ── Setup ────────────────────────────────────────────────────
// ============================================================
// WEB SERVER (port 80) — status page + small JSON API
// Listens on whichever link is active (Ethernet or WiFi).
// No password, like the cat feeder: keep it on your LAN only.
//   GET /                  the page (web_page.h)
//   GET /api/status        all readings + settings as JSON
//   GET /api/feed          dispense now
//   GET /api/jog?dir=1&ms=500   test-spin the servo (dir 0 = reverse)
//   GET /api/feeder?enable=1|0  auto-feed on/off
//   GET /api/fill?cmd=open|close|enable|disable
//   GET /api/set?feed_hours=&feed_ms=&fill_low=&fill_high=
// ============================================================
EthernetServer ethWeb(80);
WiFiServer     wifiWeb(80);

String jf(const char* k, float v, uint8_t d) {          // "k":1.23 (no printf-float needed)
  String r = "\""; r += k; r += "\":";
  if (isnan(v) || isinf(v)) { r += "null"; return r; }
  r += String(v, (unsigned int)d);
  return r;
}
String ji(const char* k, long v)        { return String("\"") + k + "\":" + String(v); }
String jb(const char* k, bool v)        { return String("\"") + k + "\":" + (v ? "true" : "false"); }
String js(const char* k, const String& v) { return String("\"") + k + "\":\"" + v + "\""; }

String statusJson() {
  uint32_t now = millis();
  String j; j.reserve(900);
  j += '{';
  j += js("net", usingEthernet ? "eth" : "wifi") + ',';
  j += js("ip", (usingEthernet ? Ethernet.localIP() : WiFi.localIP()).toString()) + ',';
  j += ji("rssi", usingEthernet ? 0 : WiFi.RSSI()) + ',';
  j += jb("mqtt", mqtt.connected()) + ',';
  j += jf("t", tempC, 1) + ',' + jf("ph", phValue, 2) + ',' + jf("do", doMgL, 2) + ',';
  j += jf("ntu", turbNTU, 1) + ',' + jf("tds", tdsPpm, 0) + ',';
  j += jf("nh3", nh3MgL, 3) + ',' + jf("no3", no3MgL, 2) + ',';
  j += jf("ff", flow1LPM, 1) + ',' + jf("fa", flow2LPM, 1) + ',' + jf("lvl", levelPct, 0) + ',';
  j += jb("feeder", feederEnabled) + ',';
  uint32_t el = now - lastFeedMs, iv = feedIntervalMs();
  j += ji("last", feedLogCount ? (long)((now - feedLog[(feedLogCount - 1) % FEED_LOG_N].ms) / 1000) : -1) + ',';
  j += ji("next", el >= iv ? 0 : (long)((iv - el) / 1000)) + ',';
  j += ji("feeds", feedLogCount) + ',';
  j += jb("valve", valveOpen) + ',' + jb("fillen", fillEnabled) + ',';
  j += ji("fdaily", (long)((dailyFillMs + (valveOpen ? now - valveOpenedMs : 0)) / 1000)) + ',';
  j += js("alert", fillAlert) + ',';
  j += jf("hours", cfg.feedHours, 2) + ',' + ji("ms", cfg.feedMs) + ',';
  j += jf("low", cfg.fillLow, 0) + ',' + jf("high", cfg.fillHigh, 0) + ',';
  j += "\"log\":[";
  uint8_t n = feedLogCount < FEED_LOG_N ? feedLogCount : FEED_LOG_N;
  for (uint8_t i = 0; i < n; i++) {                      // newest first
    const FeedEvent& e = feedLog[(feedLogCount - 1 - i) % FEED_LOG_N];
    if (i) j += ',';
    j += '['; j += String((now - e.ms) / 1000); j += ",\"";
    j += (e.src == 0 ? "auto" : e.src == 1 ? "web" : "mqtt");
    j += "\","; j += String(e.dur); j += ']';
  }
  j += "]}";
  return j;
}

bool readLine(Client& c, char* buf, size_t n, uint32_t timeoutMs) {
  size_t i = 0; uint32_t t = millis();
  while (millis() - t < timeoutMs) {
    if (c.available()) {
      char ch = c.read();
      if (ch == '\n') { buf[i] = 0; return true; }
      if (ch != '\r' && i < n - 1) buf[i++] = ch;
    } else if (!c.connected()) break;
  }
  buf[i] = 0;
  return false;
}

// value of key in "a=1&b=2" (no URL-decoding needed: only numbers/words)
bool qGet(const char* q, const char* key, char* out, size_t n) {
  size_t kl = strlen(key);
  while (*q) {
    if (strncmp(q, key, kl) == 0 && q[kl] == '=') {
      q += kl + 1; size_t i = 0;
      while (*q && *q != '&' && i < n - 1) out[i++] = *q++;
      out[i] = 0; return true;
    }
    while (*q && *q != '&') q++;
    if (*q == '&') q++;
  }
  return false;
}

void sendJson(Client& c, int code, const String& body) {
  c.print(code == 200 ? F("HTTP/1.1 200 OK\r\n") : F("HTTP/1.1 400 Bad Request\r\n"));
  c.print(F("Content-Type: application/json\r\nCache-Control: no-store\r\nConnection: close\r\nContent-Length: "));
  c.print(body.length());
  c.print(F("\r\n\r\n"));
  c.print(body);
}
void sendOk(Client& c)                    { sendJson(c, 200, F("{\"ok\":true}")); }
void sendErr(Client& c, const char* why)  { sendJson(c, 400, String("{\"ok\":false,\"error\":\"") + why + "\"}"); }

void handleSet(Client& c, const char* q) {
  Config n = cfg; char v[16];
  if (qGet(q, "feed_hours", v, sizeof v)) n.feedHours = atof(v);
  if (qGet(q, "feed_ms",    v, sizeof v)) n.feedMs    = (uint16_t)constrain(atol(v), 0, 65000);
  if (qGet(q, "fill_low",   v, sizeof v)) n.fillLow   = atof(v);
  if (qGet(q, "fill_high",  v, sizeof v)) n.fillHigh  = atof(v);
  n.magic = CFG_MAGIC; n.crc = cfgCrc(n);
  if (!cfgValid(n)) { sendErr(c, "out of range (fill stop must be 5+ above start)"); return; }
  cfg = n; saveConfig();
  Serial.println(F("[WEB] Settings saved"));
  sendOk(c);
}

void handleRequest(Client& c) {
  char line[160];
  if (!readLine(c, line, sizeof line, 1500)) return;
  char h[96]; while (readLine(c, h, sizeof h, 300) && h[0]) {}   // skip headers
  if (strncmp(line, "GET ", 4) != 0) { sendErr(c, "GET only"); return; }
  char* path = line + 4;
  char* sp = strchr(path, ' '); if (sp) *sp = 0;
  char* q = strchr(path, '?'); if (q) *q++ = 0; else q = (char*)"";
  char v[16];
#if DEBUG_NET
  Serial.print(F("[WEB] GET ")); Serial.print(path); if (*q) { Serial.print('?'); Serial.print(q); } Serial.println();
#endif
  if (!strcmp(path, "/")) {
    c.print(F("HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nConnection: close\r\nContent-Length: "));
    c.print(sizeof(WEB_PAGE) - 1);
    c.print(F("\r\n\r\n"));
    for (size_t i = 0; i < sizeof(WEB_PAGE) - 1; i += 512) {
      size_t n = min((size_t)512, sizeof(WEB_PAGE) - 1 - i);
      c.write((const uint8_t*)WEB_PAGE + i, n);
    }
  }
  else if (!strcmp(path, "/api/status")) { sendJson(c, 200, statusJson()); }
  else if (!strcmp(path, "/api/feed"))   { sendOk(c); c.flush(); feedRun(1); }
  else if (!strcmp(path, "/api/jog")) {
    bool fwd = !(qGet(q, "dir", v, sizeof v) && v[0] == '0');
    uint16_t ms = qGet(q, "ms", v, sizeof v) ? atoi(v) : 500;
    sendOk(c); c.flush(); jogServo(fwd, ms);
  }
  else if (!strcmp(path, "/api/feeder")) {
    if (!qGet(q, "enable", v, sizeof v)) { sendErr(c, "missing enable"); return; }
    feederEnabled = (v[0] == '1');
    mqtt.publish("pond/feeder_enabled", feederEnabled ? "1" : "0");
    sendOk(c);
  }
  else if (!strcmp(path, "/api/fill")) {
    char cmd[12] = "";
    qGet(q, "cmd", cmd, sizeof cmd);
    if (!strcmp(cmd, "open")) {
      if (!fillEnabled) { sendErr(c, "auto-fill is disabled"); return; }
      openValve(); sendOk(c);
    } else if (!strcmp(cmd, "close")) {
      closeValve(); sendOk(c);
    } else if (!strcmp(cmd, "enable")) {
      fillEnabled = true; fillAlert = "none";
      mqtt.publish("pond/fill_enabled", "1"); mqtt.publish("pond/fill_alert", "none"); sendOk(c);
    } else if (!strcmp(cmd, "disable")) {
      fillEnabled = false; closeValve();
      mqtt.publish("pond/fill_enabled", "0"); sendOk(c);
    } else sendErr(c, "bad cmd");
  }
  else if (!strcmp(path, "/api/set")) { handleSet(c, q); }
  else { c.print(F("HTTP/1.1 404 Not Found\r\nConnection: close\r\nContent-Length: 0\r\n\r\n")); }
}

// Called from loop() and from pauseMs(), so the page stays live during slow sensor reads.
void serviceWeb() {
  if (inWeb) return;
  uint8_t want = usingEthernet ? 1 : (WiFi.status() == WL_CONNECTED ? 2 : 0);
  if (want != webOn) {
    if (want == 1) ethWeb.begin();
    else if (want == 2) wifiWeb.begin();
    webOn = want;
    if (want) {
      Serial.print(F("[WEB] Listening on http://"));
      Serial.print(want == 1 ? Ethernet.localIP() : WiFi.localIP());
      Serial.println(F("/"));
    }
  }
  if (webOn == 1) {
    EthernetClient c = ethWeb.available();
    if (c) { inWeb = true; handleRequest(c); c.flush(); c.stop(); inWeb = false; }
  } else if (webOn == 2) {
    WiFiClient c = wifiWeb.available();
    if (c) { inWeb = true; handleRequest(c); c.flush(); c.stop(); inWeb = false; }
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin();

  // R4 ADC: force 10-bit for DFRobot sensor compatibility
  analogReadResolution(10);

  // Flow sensors
  pinMode(PIN_FLOW1, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_FLOW1), flow1ISR, RISING);
  pinMode(PIN_FLOW2, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_FLOW2), flow2ISR, RISING);

  // Servo
  feederServo.attach(PIN_SERVO);
  feederServo.write(SERVO_IDLE_ANGLE);

  // Temperature
  tempSensor.begin();
  tempSensor.setResolution(12);

  // W5500 chip select
  pinMode(PIN_ETH_CS, OUTPUT);
  digitalWrite(PIN_ETH_CS, HIGH);
  Ethernet.init(PIN_ETH_CS);

  // Fill valve relay — default closed (LOW = relay off = valve closed)
  pinMode(PIN_RELAY_VALVE, OUTPUT);
  digitalWrite(PIN_RELAY_VALVE, LOW);
  dailyResetMs = millis();

  loadConfig();

  // Timing init
  flowStartMs   = millis();
  lastSensorMs  = millis() - (SENSOR_INTERVAL / 2);
  lastPublishMs = millis() - (PUBLISH_INTERVAL - 5000UL);
  lastFeedMs    = millis() - (feedIntervalMs() - 60000UL);

  // Network + MQTT
  mqtt.setBufferSize(768);   // discovery payloads exceed PubSubClient's 256-byte default
  mqtt.setCallback(mqttCallback);
  connectNetwork();
  connectMQTT();

  Serial.println(F("Pond Monitor R4 ready."));
}

// ── Main loop ────────────────────────────────────────────────
void loop() {
  uint32_t now = millis();

  // ── Network keep-alive ───────────────────────────────────
  if (usingEthernet) {
    int m = Ethernet.maintain();   // renew DHCP lease if needed
    if (m == 1 || m == 3) Serial.println(F("[ETH] DHCP renew FAILED"));
    else if (m == 2 || m == 4) {
      Serial.print(F("[ETH] DHCP lease renewed/rebound, IP "));
      Serial.println(Ethernet.localIP());
    }
    if (Ethernet.linkStatus() == LinkOFF && now - lastNetRetry > NET_RETRY_MS) {
      lastNetRetry = now;
      Serial.println(F("[NET] Ethernet link lost - trying WiFi fallback"));
      connectWiFi();
    }
  } else {
    if (WiFi.status() != WL_CONNECTED && now - lastNetRetry > NET_RETRY_MS) {
      lastNetRetry = now;
      Serial.print(F("[NET] WiFi status: "));
      Serial.print(wifiStatusName(WiFi.status()));
      Serial.println(F(" - re-running network connect"));
      connectNetwork();    // try Ethernet again first, then WiFi
    }
  }
  static bool wasMqttUp = false;
  bool mqttUp = mqtt.connected();
  if (wasMqttUp && !mqttUp) {
    Serial.print(F("[MQTT] Connection dropped, state "));
    Serial.print(mqtt.state()); Serial.print(F(" = "));
    Serial.println(mqttStateName(mqtt.state()));
  }
  wasMqttUp = mqttUp;
  if (!mqttUp) {
    connectMQTT();                  // throttled internally to every 5 s
    wasMqttUp = mqtt.connected();
  }
  mqtt.loop();
  serviceWeb();

  // ── Flow window ──────────────────────────────────────────
  if (now - flowStartMs >= FLOW_WINDOW) {
    calculateFlowRates(now - flowStartMs);
    flowStartMs = now;
  }

  // ── Sensor read cycle ────────────────────────────────────
  if (now - lastSensorMs >= SENSOR_INTERVAL) {
    lastSensorMs = now;

    tempSensor.requestTemperatures();
    pauseMs(800);
    tempC = tempSensor.getTempCByIndex(0);

    phValue  = readPH();
    turbNTU  = readTurbidity();
    tdsPpm   = readTDS();
    levelPct = readLevelPct();

    readEZOSensors();

    Serial.print(F("T="));    Serial.print(tempC,2);
    Serial.print(F(" pH="));  Serial.print(phValue,2);
    Serial.print(F(" DO="));  Serial.print(doMgL,2);
    Serial.print(F(" NTU=")); Serial.print(turbNTU,1);
    Serial.print(F(" TDS=")); Serial.print(tdsPpm,0);
    Serial.print(F(" NH3=")); Serial.print(nh3MgL,3);
    Serial.print(F(" NO3=")); Serial.print(no3MgL,2);
    Serial.print(F(" F1="));  Serial.print(flow1LPM,2);
    Serial.print(F(" F2="));  Serial.print(flow2LPM,2);
    Serial.print(F(" Lvl=")); Serial.print(levelPct,1);
    Serial.print(F(" Vlv=")); Serial.print(valveOpen ? "OPEN" : "CLOSED");
    Serial.print(F(" net=")); Serial.println(usingEthernet ? "eth" : "wifi");
  }

  // ── MQTT publish ─────────────────────────────────────────
  if (now - lastPublishMs >= PUBLISH_INTERVAL) {
    lastPublishMs = now;
    publishAllSensors();
  }

  // ── Auto feeder ──────────────────────────────────────────
  if (feederEnabled && (now - lastFeedMs >= feedIntervalMs())) {
    triggerFeed();
  }

  // ── Auto-fill valve ──────────────────────────────────────
  updateFillValve(now);

  delay(10);
}

// ============================================================
// HOME ASSISTANT — manual YAML (NOT needed: MQTT auto-discovery above
// creates these entities automatically; kept only as a reference)
// ============================================================
//   - name: "Pond Fill Valve"
//     state_topic: "pond/fill_valve"
//     icon: mdi:valve
//
//   - name: "Pond Fill Enabled"
//     state_topic: "pond/fill_enabled"
//     icon: mdi:water-check
//
//   - name: "Pond Fill Daily Seconds"
//     state_topic: "pond/fill_daily_secs"
//     unit_of_measurement: "s"
//     icon: mdi:timer-water
//
//   - name: "Pond Fill Alert"
//     state_topic: "pond/fill_alert"
//     icon: mdi:water-alert
//
//   - name: "Pond Network Transport"
//     state_topic: "pond/transport"
//     icon: mdi:ethernet
//
// ── Valve control buttons ────────────────────────────────────
//   button:
//     - name: "Open Fill Valve"
//       command_topic: "pond/fill_open"
//       payload_press: "1"
//       icon: mdi:valve-open
//
//     - name: "Close Fill Valve"
//       command_topic: "pond/fill_close"
//       payload_press: "1"
//       icon: mdi:valve-closed
//
//   switch:
//     - name: "Pond Auto Fill"
//       command_topic: "pond/fill_enable"
//       state_topic: "pond/fill_enabled"
//       payload_on: "1"
//       payload_off: "0"
//       icon: mdi:water-auto
//
// ── Example automations ──────────────────────────────────────
//
//   alias: "Pond Fill Timeout Alert"
//   trigger:
//     platform: state
//     entity_id: sensor.pond_fill_alert
//     to: "timeout"
//   action:
//     service: notify.mobile_app
//     data:
//       title: "🚨 Pond Fill Timeout"
//       message: "Fill valve ran >10 min — auto-fill disabled. Check system."
//
//   alias: "Pond Daily Fill Limit Alert"
//   trigger:
//     platform: state
//     entity_id: sensor.pond_fill_alert
//     to: "daily_limit"
//   action:
//     service: notify.mobile_app
//     data:
//       title: "🚨 Pond Fill Daily Limit"
//       message: "Pond filled for >60 min today — auto-fill disabled. Check for leak."
//
//   alias: "Pond Ethernet Failover Alert"
//   trigger:
//     platform: state
//     entity_id: sensor.pond_network_transport
//     to: "wifi"
//   action:
//     service: notify.mobile_app
//     data:
//       title: "ℹ️ Pond Monitor: WiFi failover"
//       message: "Pond monitor switched to WiFi — check Ethernet connection"
// ============================================================

// ============================================================
// REQUIRED LIBRARIES (Arduino IDE Library Manager)
// ============================================================
// Ethernet          — built-in (supports W5500 in v2+)
// WiFiS3            — built-in with Arduino UNO R4 Boards package
// PubSubClient      — by Nick O'Leary (replaces ArduinoMqttClient)
// DallasTemperature — by Miles Burton
// OneWire           — by Jim Studt / Paul Stoffregen
// Servo             — built-in
// ============================================================
