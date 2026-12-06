// ==================================================================
// ESPTracer - main.cpp
//
// One wake cycle, read top to bottom:
//   wake -> BLE key fob scan -> decide state -> (track) -> goToSleep()
// goToSleep() is the ONLY place the device sleeps. Every other function
// simply returns when it is done or when something fails.
//
// States (persist across deep sleep in RTC memory):
//   DISARMED : key fob present. Tracks while the bike is really moving,
//              until parked (PARKED_TIMEOUT_MS) or the fob is missing for
//              FOB_MISSING_SCANS scans in a row (-> ARMED). No alarm.
//   ARMED    : key fob absent. Nothing to do, just sleep.
//   ALARM    : armed + verified motion (or power cut) + no fob. Alarm event
//              first, then positions until no motion for MOTION_TIMEOUT_MS,
//              the fob returns, or STOP_ALARM arrives.
//
// Power modes (vehicle 12V sensed through a divider on VEHICLE_VOLTAGE_PIN):
//
//                | vehicle power        | battery only
//   -------------+----------------------+------------------------------------
//   DISARMED     | position every 10 s  | modem OFF; one report every
//                | (modem always on)    | BATTERY_REPORT_INTERVAL_MS + one
//                |                      | when parked (0 = only when parked)
//   ARMED        | sleep                | sleep
//   ALARM        | position every 10 s  | position every BATTERY_ALARM_INTERVAL_MS
//   power cut    |  -> wakes, no fob -> ALARM ("power_cut")
//   while asleep |
//
// Wake sources:  ext1 = motion sensor (HIGH)
//                ext0 = vehicle power lost (divider pin LOW), only armed
//                       when we go to sleep on vehicle power
//                timer = retry an alarm that could not be delivered, or
//                        otherwise the heartbeat (HEARTBEAT_INTERVAL_H)
//
// Robustness:    a task watchdog restarts the ESP32 if the code is stuck
//                for WDT_TIMEOUT_S; an ALARM in progress resumes after it.
//
// MQTT commands (STOP_ALARM / POWER_OFF / REBOOT / LOCATE) arrive whenever the
// modem is on: continuously in vehicle mode, during the short reports in battery
// mode. They are never queued: a command sent while the device sleeps is lost.
//
// Remote disarm: a RETAINED "ON" / "OFF" on MQTT_TOPIC_DISARM. It is a setting,
// not a command: the device reads it on every connection (also at the heartbeat),
// keeps it in RTC memory, and while it is ON behaves as if the key fob were here.
// Before an alarm event goes out, the device first waits to read it.
// ==================================================================

#include <Arduino.h>
#include "config.h"
#include "utilities.h"
#include "modemManager.h"
#include "mqttManager.h"
#include <BLEDevice.h>
#include "state.h"
#include "driver/rtc_io.h"
#include <esp_task_wdt.h>

// ==================================================================
// SENSOR SELECTION
// If both are enabled, WAKE_PIN temporarily points to SW420_PIN.
// ==================================================================
#define USE_SW420
// #define USE_MPU6050

#ifdef USE_MPU6050
#include <Wire.h>
#endif

#if defined(USE_SW420)
  #define WAKE_PIN SW420_PIN
#elif defined(USE_MPU6050)
  #define WAKE_PIN MOTION_INT_PIN
#else
  #error "You must enable at least one of USE_SW420 / USE_MPU6050"
#endif

// ==================================================================
// Settings. Defaults are here so the file compiles as is;
// any of them can be overridden in config.h.
// ==================================================================

// --- Tracking ---
#ifndef TRACK_INTERVAL_MS
#define TRACK_INTERVAL_MS          10000   // vehicle power: position every 10 s
#endif
#ifndef BATTERY_REPORT_INTERVAL_MS
#define BATTERY_REPORT_INTERVAL_MS 300000  // battery, DISARMED: report every 5 min (0 = only when parked)
#endif
#ifndef BATTERY_ALARM_INTERVAL_MS
#define BATTERY_ALARM_INTERVAL_MS  30000   // battery, ALARM: position every 30 s
#endif
#ifndef GPS_FIX_TIMEOUT_MS
#define GPS_FIX_TIMEOUT_MS         60000   // battery report: max wait for a GPS fix
#endif

// --- Motion ---
#ifndef WAKE_VERIFY_WINDOW_MS
#define WAKE_VERIFY_WINDOW_MS  15000  // after a motion wake: window (from boot) to confirm real motion
#endif
#ifndef WAKE_VERIFY_COUNT
#define WAKE_VERIFY_COUNT      3      // motion events needed in that window (incl. the wake itself)
#endif
#ifndef MOTION_DEBOUNCE_MS
#define MOTION_DEBOUNCE_MS     1000   // ISR debounce
#endif

// --- Key fob ---
#ifndef BLE_SCAN_SECONDS
#define BLE_SCAN_SECONDS       3      // blocking scan length
#endif
#ifndef BLE_RSSI_KEEP
#define BLE_RSSI_KEEP          -95    // DISARMED: fob still counts as present down to this RSSI
#endif
#ifndef FOB_MISSING_SCANS
#define FOB_MISSING_SCANS      2      // DISARMED: consecutive missed scans before arming
#endif

// --- Network ---
#ifndef MQTT_RETRY_INTERVAL_MS
#define MQTT_RETRY_INTERVAL_MS 15000  // reconnect attempt interval while tracking
#endif
#ifndef REMOTE_DISARM_WAIT_MS
#define REMOTE_DISARM_WAIT_MS  3000   // after connecting: max wait for the retained remote-disarm value
#endif
#ifndef MQTT_TOPIC_CONNECTION
#define MQTT_TOPIC_CONNECTION "esptracer/connection"  // retained: online / offline / lost (LWT)
#endif
#ifndef HEARTBEAT_INTERVAL_H
#define HEARTBEAT_INTERVAL_H   12     // while asleep (not in ALARM): wake and report every N hours (0 = off)
#endif
#ifndef WDT_TIMEOUT_S
#define WDT_TIMEOUT_S          180    // reboot if the code is stuck this long (longer than any single modem call)
#endif
#ifndef ALARM_RETRY_INTERVAL_S
#define ALARM_RETRY_INTERVAL_S 60     // if the alarm could not be delivered, retry after this
#endif
#ifndef MQTT_TOPIC_POWER
#define MQTT_TOPIC_POWER "esptracer/power"
#endif

// --- Vehicle power sensing ---
// Divider: 12V --[R1 100k]--+--[R2 27k]-- GND, midpoint -> VEHICLE_VOLTAGE_PIN
// (+ 3.3V zener and 100nF across R2 for protection / noise).
#ifndef VEHICLE_VOLTAGE_PIN
#define VEHICLE_VOLTAGE_PIN    33
#endif
#ifndef VEHICLE_DIVIDER_RATIO
#define VEHICLE_DIVIDER_RATIO  4.7037f  // (R1 + R2) / R2 = 127k / 27k. Calibrate with a multimeter.
#endif
#ifndef VEHICLE_PRESENT_V
#define VEHICLE_PRESENT_V      9.0f     // above this = on vehicle power
#endif
#ifndef POWER_CHECK_INTERVAL_MS
#define POWER_CHECK_INTERVAL_MS 1000
#endif
#ifndef POWER_CHANGE_CONFIRM
#define POWER_CHANGE_CONFIRM   3        // consecutive checks before switching mode (ignores cranking dips)
#endif

#if defined(USE_MPU6050) && (VEHICLE_VOLTAGE_PIN == MOTION_INT_PIN)
  #error "VEHICLE_VOLTAGE_PIN and MOTION_INT_PIN (MPU6050 INT) are the same pin. Move one of them."
#endif
#if (VEHICLE_VOLTAGE_PIN == WAKE_PIN)
  #error "VEHICLE_VOLTAGE_PIN and the motion WAKE_PIN are the same pin."
#endif

// ==================================================================
// Globals
// ==================================================================
RTC_DATA_ATTR int  rtcDeviceState = STATE_DISARMED;
RTC_DATA_ATTR bool powerCutPending = false;  // a power-cut alarm still has to be reported
RTC_DATA_ATTR uint32_t rtcWatchdogResets = 0; // how many times the watchdog / a crash restarted us

// Set by callback() in mqttManager (keep these names; declared extern there)
volatile bool stopAlarmRequested = false;
volatile bool powerOffRequested  = false;
volatile bool locateRequested    = false;
volatile bool remoteDisarmReceived = false;  // set by callback() when the retained value arrives

// Remote disarm (see top). Survives deep sleep; set by callback().
RTC_DATA_ATTR bool rtcRemoteDisarm = false;

BLEScan* pBLEScan = nullptr;
static bool modemPowered    = false;
static bool alarmAnnounced  = false;  // alarm event already sent in this wake cycle

// Motion: the ISR only counts events, everything else happens in normal code
portMUX_TYPE motionMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint16_t motionCountISR = 0;
volatile unsigned long lastMotionISR = 0;

// Consensus filter while tracking
static unsigned long motionWindowStart = 0;
static int motionEventsInWindow = 0;

// ==================================================================
// Forward declarations
// ==================================================================
void goToSleep();
void fullPowerOff();

// ==================================================================
// Watchdog: if the code gets stuck (a modem call that never returns, a
// hang in a library) for WDT_TIMEOUT_S, the ESP32 restarts by itself
// instead of staying frozen with the modem on. Every loop feeds it.
// RTC memory (the state) survives the restart, so an ALARM continues.
// ==================================================================
void watchdogStart() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = WDT_TIMEOUT_S * 1000;
  cfg.idle_core_mask = 0;
  cfg.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) esp_task_wdt_init(&cfg);
#else
  esp_task_wdt_init(WDT_TIMEOUT_S, true);  // also updates it if already running
#endif
  esp_task_wdt_add(NULL);  // watch this task (setup / main flow)
}

inline void feedWatchdog() {
  esp_task_wdt_reset();
}

bool wasCrashReset() {
  esp_reset_reason_t r = esp_reset_reason();
  return r == ESP_RST_TASK_WDT || r == ESP_RST_INT_WDT || r == ESP_RST_WDT || r == ESP_RST_PANIC;
}

const char* stateNameOf(int s) {
  switch (s) {
    case STATE_DISARMED: return "DISARMED";
    case STATE_ARMED:    return "ARMED";
    case STATE_ALARM:    return "ALARM";
    default:             return "UNKNOWN";
  }
}

// ==================================================================
// MPU6050 helpers (kept for the final version of the project)
// ==================================================================
#ifdef USE_MPU6050
void writeMPU(uint8_t reg, uint8_t data) {
  Wire.beginTransmission(0x68);
  Wire.write(reg);
  Wire.write(data);
  Wire.endTransmission();
}

uint8_t readMPU(uint8_t reg) {
  Wire.beginTransmission(0x68);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)0x68, (uint8_t)1);
  if (Wire.available()) return Wire.read();
  return 0;
}

void setupMPUMotionInterrupt() {
  writeMPU(0x6B, 0x00);   // PWR_MGMT_1: exit sleep, internal 8MHz osc
  delay(10);
  writeMPU(0x6C, 0x07);   // PWR_MGMT_2: gyro OFF, accel only
  writeMPU(0x1C, 0x00);   // ACCEL_CONFIG: ±2g
  writeMPU(0x1F, 35);     // MOT_THR (~70mg) - tune empirically
  writeMPU(0x20, 30);     // MOT_DUR (~30ms)
  writeMPU(0x69, 0x15);   // MOT_DETECT_CTRL
  writeMPU(0x37, 0x30);   // INT_PIN_CFG: active-high, push-pull, latch, clear-on-read
  writeMPU(0x6C, 0x87);   // gyro standby | LP_WAKE_CTRL=20Hz
  writeMPU(0x6B, 0x20);   // PWR_MGMT_1: CYCLE=1
  delay(100);
  writeMPU(0x38, 0x40);   // INT_ENABLE: motion interrupt (enabled last)
  readMPU(0x3A);          // clear any pending interrupt
  pinMode(MOTION_INT_PIN, INPUT);
}
#endif

// ==================================================================
// Vehicle power
// ==================================================================
float readVehicleVoltage() {
  uint32_t mv = 0;
  for (int i = 0; i < 8; i++) mv += analogReadMilliVolts(VEHICLE_VOLTAGE_PIN);
  float v = (mv / 8) / 1000.0f * VEHICLE_DIVIDER_RATIO;
  // The ESP32 ADC cannot read close to 0 V (it reports ~0.1-0.15 V even
  // with the pin grounded), so anything this low simply means "no voltage".
  return (v < 1.0f) ? 0.0f : v;
}

bool onVehiclePower() {
  return readVehicleVoltage() > VEHICLE_PRESENT_V;
}

// Retained message on MQTT_TOPIC_POWER, e.g.
// {"source":"vehicle","vehicle_v":12.64,"event":"status"}
// event: status | power_lost | power_restored | power_cut
void publishPower(const char* event) {
  if (!mqttClient.connected()) return;
  float v = readVehicleVoltage();
  char buf[96];
  snprintf(buf, sizeof(buf), "{\"source\":\"%s\",\"vehicle_v\":%.2f,\"event\":\"%s\"}",
           v > VEHICLE_PRESENT_V ? "vehicle" : "battery", v, event);
  mqttClient.publish(MQTT_TOPIC_POWER, buf, true);
  Serial.printf("⚡ Power: %s\n", buf);
}

// ==================================================================
// Motion sensor
// ==================================================================
void setupMotionSensor() {
#ifdef USE_MPU6050
  Wire.begin(21, 22); // SDA, SCL
  setupMPUMotionInterrupt();
#endif
#ifdef USE_SW420
  pinMode(SW420_PIN, INPUT);  // the module drives the line itself, no pull-up
#endif
}

void IRAM_ATTR onMotionISR() {
  unsigned long now = millis();
  portENTER_CRITICAL_ISR(&motionMux);
  // lastMotionISR == 0: don't drop the first event right after boot
  if (lastMotionISR == 0 || now - lastMotionISR > MOTION_DEBOUNCE_MS) {
    motionCountISR++;
    lastMotionISR = now;
  }
  portEXIT_CRITICAL_ISR(&motionMux);
}

// Returns how many motion events happened since the last call, and resets the counter.
uint16_t takeMotionEvents() {
  portENTER_CRITICAL(&motionMux);
  uint16_t c = motionCountISR;
  motionCountISR = 0;
  portEXIT_CRITICAL(&motionMux);

#if defined(USE_MPU6050) && !defined(USE_SW420)
  // MPU INT is latched: clear it, otherwise no new edge -> no new interrupts.
  // Also clear if the pin is HIGH but the ISR debounced the edge away.
  if (c > 0 || digitalRead(WAKE_PIN) == HIGH) readMPU(0x3A);
#endif
  return c;
}

// After a motion wake: is this sustained motion, or an isolated bump?
// Runs with the modem OFF. The window is measured from boot, so the
// BLE scan time already counts toward it.
bool verifyMotionAfterWake() {
  int count = 1 + takeMotionEvents();  // +1 = the pulse that woke us
  while (millis() < WAKE_VERIFY_WINDOW_MS) {
    feedWatchdog();
    count += takeMotionEvents();
    if (count >= WAKE_VERIFY_COUNT) {
      Serial.printf("Motion verified (%d/%d)\n", count, WAKE_VERIFY_COUNT);
      return true;
    }
    delay(50);
  }
  Serial.printf("Only %d/%d motion events -> isolated bump\n", count, WAKE_VERIFY_COUNT);
  return false;
}

// Consensus filter while tracking: true when motion is "real" and continuous.
bool processMotionEvent(unsigned long now) {
  if (now - motionWindowStart > MOTION_WINDOW_MS) {
    motionEventsInWindow = 1;
  } else {
    motionEventsInWindow++;
  }
  motionWindowStart = now;

  if (motionEventsInWindow == MOTION_CONSENSUS_COUNT) {
    Serial.println("Motion confirmed (consensus) - vehicle is moving.");
  }
  if (motionEventsInWindow >= MOTION_CONSENSUS_COUNT) return true;
  Serial.printf("Motion event (%d/%d) - waiting for consensus.\n",
                motionEventsInWindow, MOTION_CONSENSUS_COUNT);
  return false;
}

// ==================================================================
// Wake sources for deep sleep
// ==================================================================

// ext1: motion sensor, wake on HIGH.
void armMotionWake() {
  gpio_num_t pin = static_cast<gpio_num_t>(WAKE_PIN);

#if defined(USE_MPU6050) && !defined(USE_SW420)
  for (int i = 0; i < 5 && digitalRead(WAKE_PIN) == HIGH; i++) {
    readMPU(0x3A);  // clear latched INT
    delay(50);
  }
#else
  // SW-420: wait for the output to return to idle (LOW), max 2 s
  unsigned long t0 = millis();
  while (digitalRead(WAKE_PIN) == HIGH && millis() - t0 < 2000) delay(10);
#endif

  if (digitalRead(WAKE_PIN) == HIGH) {
    Serial.println("WARNING: motion pin still HIGH -> may wake immediately (check sensor/wiring)");
  }

  esp_sleep_enable_ext1_wakeup(1ULL << WAKE_PIN, ESP_EXT1_WAKEUP_ANY_HIGH);
  rtc_gpio_pullup_dis(pin);
  rtc_gpio_pulldown_en(pin);  // pinMode() pulls don't apply in deep sleep
}

// ext0: vehicle power lost -> divider pin goes LOW.
void armPowerCutWake() {
  gpio_num_t pin = static_cast<gpio_num_t>(VEHICLE_VOLTAGE_PIN);
  esp_sleep_enable_ext0_wakeup(pin, 0);
  rtc_gpio_pullup_dis(pin);
  rtc_gpio_pulldown_dis(pin);  // the divider sets the level; a pull would change its ratio
}

// ==================================================================
// BLE key fob
// ==================================================================
void setupBLE() {
  BLEDevice::init("");
  pBLEScan = BLEDevice::getScan();
  pBLEScan->setActiveScan(false);  // passive scan saves power
  pBLEScan->setInterval(100);
  pBLEScan->setWindow(99);
}

// RSSI hysteresis:
//   to DISARM (from ARMED/ALARM) the fob must be close: RSSI > BLE_RSSI
//   to STAY disarmed it only has to be seen at all:   RSSI > BLE_RSSI_KEEP
// so a weak/fluctuating signal in your pocket doesn't arm the bike under you.
int fobThreshold() {
  return (rtcDeviceState == STATE_DISARMED) ? BLE_RSSI_KEEP : BLE_RSSI;
}

// Blocking scan (BLE_SCAN_SECONDS). Returns true if the fob is near enough.
bool scanForKeyFob(int minRssi) {
  bool found = false;

  BLEScanResults results = pBLEScan->start(BLE_SCAN_SECONDS, false);
  int seen = results.getCount();
  for (int i = 0; i < seen; i++) {
    BLEAdvertisedDevice device = results.getDevice(i);
    if (device.getAddress().toString() == KEYFOB_MAC_ADDRESS) {
      Serial.printf("Found key fob with RSSI: %d (needs > %d)\n", device.getRSSI(), minRssi);
      found = device.getRSSI() > minRssi;
      break;
    }
  }
  pBLEScan->clearResults();

  // "devices seen" tells us whether the scan itself works (phones, TVs etc. show up too)
  Serial.printf("%s (%d BLE devices seen)\n",
                found ? "🔵 BLE key fob: found" : "🔴 BLE key fob: not found", seen);
  return found;
}

// ==================================================================
// Connection status for the app (retained on MQTT_TOPIC_CONNECTION):
//   online  : connected now
//   offline : disconnected on purpose (going to sleep, modem off)
//   lost    : the broker lost us without a goodbye (Last Will, set in connectToMQTT)
// ==================================================================
void publishConnection(const char* conn) {
  if (!mqttClient.connected()) return;
  char buf[64];
  snprintf(buf, sizeof(buf), "{\"conn\":\"%s\",\"wdt_resets\":%lu}", conn,
           (unsigned long)rtcWatchdogResets);
  mqttClient.publish(MQTT_TOPIC_CONNECTION, buf, true);
}

// ==================================================================
// Modem / connectivity. Never sleeps by itself: returns false on failure.
// ==================================================================
bool powerUpConnectivity() {
  pinMode(MODEM_DTR_PIN, OUTPUT);
  digitalWrite(MODEM_DTR_PIN, LOW);  // keep the modem out of sleep

  // After a watchdog restart the modem may still be on, and a PWRKEY
  // pulse would then switch it OFF: pulse it only if it doesn't answer.
  if (modem.testAT(1000)) {
    Serial.println("Modem already on.");
  } else {
    modemPowerOn();
    delay(5000);
  }
  modemPowered = true;

  Serial.println("Check modem online.");
  int attempts = 0;
  while (!modem.testAT(1000)) {
    feedWatchdog();
    attempts++;
    if (attempts > 20) {
      Serial.println("Modem not responding -> giving up for this cycle.");
      return false;
    }
    if (attempts % 10 == 0) {
      Serial.println("Modem not responding, restarting modem...");
      modem.restart();
      delay(3000);
    }
    delay(500);
  }
  Serial.println("Modem is online!");

  if (strlen(GSM_PIN) > 0 && modem.getSimStatus() != 3) {
    modem.simUnlock(GSM_PIN);
  }
  delay(500);

  Serial.print("Connecting to APN: ");
  Serial.println(APN);
  int gprsRetries = 0;
  while (!modem.gprsConnect(APN, GPRS_USER, GPRS_PASS)) {
    feedWatchdog();
    gprsRetries++;
    Serial.println("GPRS connect failed, signal quality: " + String(modem.getSignalQuality()));
    checkModemStatus();
    if (gprsRetries >= 5) {
      Serial.println("GPRS failed after 5 attempts -> giving up for this cycle.");
      return false;
    }
    delay(4000);
  }
  Serial.print("GPRS connected, local IP: ");
  Serial.println(modem.getLocalIP());

  GPSTurnOn();
  delay(500);

  // Also sets callback() and subscribes to MQTT_TOPIC_COMMAND
  feedWatchdog();
  if (!connectToMQTT(5)) {
    Serial.println("MQTT unavailable -> giving up for this cycle.");
    return false;
  }
  publishConnection("online");
  return true;
}

void powerDownModem() {
  if (!modemPowered) return;

  modem.gprsDisconnect();
  GPSTurnOff();

  Serial.println("Shutting down modem...");
  modem.poweroff();

  unsigned long t0 = millis();
  while (modem.testAT(500) && millis() - t0 < 10000) {
    feedWatchdog();
    delay(500);
  }

  if (modem.testAT(500)) {
    Serial.println("WARNING: modem still responding after power-off.");
  } else {
    Serial.println("Modem is off.");
  }
  modemPowered = false;
}

// Right after connecting: wait for the retained remote-disarm value and apply it.
// If nothing arrives (no retained value, or it was cleared) it counts as OFF:
// failing towards "armed" is the safe side for an anti-theft device.
void syncRemoteDisarm() {
  unsigned long t0 = millis();
  while (!remoteDisarmReceived && millis() - t0 < REMOTE_DISARM_WAIT_MS) {
    mqttClient.loop();
    delay(20);
  }
  if (!remoteDisarmReceived && rtcRemoteDisarm) {
    Serial.println("No remote-disarm value on the broker -> OFF.");
    rtcRemoteDisarm = false;
  }
  if (rtcRemoteDisarm && rtcDeviceState != STATE_DISARMED) {
    Serial.println("🔓 Remote disarm is ON -> DISARMED, no alarm.");
    rtcDeviceState = STATE_DISARMED;
  }
}

// Modem on + the "hello" messages. Used when continuous tracking starts.
bool startSession() {
  if (!powerUpConnectivity()) return false;
  syncRemoteDisarm();  // BEFORE the alarm event: it may cancel it

  publishStateTopic();
  if (rtcDeviceState == STATE_ALARM && !alarmAnnounced) {
    publishAlarmEvent();  // FIRST the notification, before waiting for a GPS fix
    alarmAnnounced = true;
  }
  publishPower(powerCutPending ? "power_cut" : "status");
  powerCutPending = false;
  publishDeviceStatus(false);
  publishBatteryStatus();
  publishModemStatus();
  return true;
}

// Modem off in the middle of a wake cycle (switching to battery mode,
// end of a battery report). Not "sleeping": that is goToSleep()'s job.
void endSession() {
  if (mqttClient.connected()) {
    publishConnection("offline");
    mqttClient.loop();
    delay(200);
    mqttClient.disconnect();
  }
  powerDownModem();
}

// If the broker dropped us during tracking, try again every MQTT_RETRY_INTERVAL_MS.
void keepMqttAlive(unsigned long now) {
  static unsigned long lastRetry = 0;

  if (mqttClient.connected()) {
    mqttClient.loop();  // must run so commands reach callback()
    return;
  }
  if (now - lastRetry < MQTT_RETRY_INTERVAL_MS) return;
  lastRetry = now;

  Serial.println("MQTT disconnected -> reconnecting...");
  feedWatchdog();
  if (!modem.isGprsConnected()) {
    modem.gprsConnect(APN, GPRS_USER, GPRS_PASS);
  }
  feedWatchdog();
  if (connectToMQTT(1)) {
    publishConnection("online");
    publishStateTopic();  // let the app know where we are after the gap
  }
}

// One GPS read; publishes if there is a fix.
bool sendLocation() {
  float lat = 0, lon = 0, speed = 0, alt = 0, accuracy = 0;
  int   vsat = 0, usat = 0, year = 0, month = 0, day = 0, hour = 0, min = 0, sec = 0;

  if (modem.getGPS(&lat, &lon, &speed, &alt, &vsat, &usat, &accuracy,
                   &year, &month, &day, &hour, &min, &sec)) {
    publishLocation(lat, lon, alt, speed, accuracy);
    return true;
  }
  Serial.println("No GPS fix yet.");
  return false;
}

// Battery mode: modem on -> state, power, battery, one position -> modem off.
void reportOnce(const char* why) {
  Serial.printf("🔋 Battery-mode report (%s)\n", why);

  if (!powerUpConnectivity()) {
    endSession();  // modem may be half-way on: switch it off
    return;
  }
  syncRemoteDisarm();

  publishStateTopic();
  if (rtcDeviceState == STATE_ALARM && !alarmAnnounced) {
    publishAlarmEvent();
    alarmAnnounced = true;
  }
  publishPower(powerCutPending ? "power_cut" : "status");
  powerCutPending = false;
  publishBatteryStatus();

  // Wait for a fix (the GPS remembers satellites for a few hours, so
  // after the first report this is usually quick).
  unsigned long t0 = millis();
  bool sent = false;
  while (!sent && millis() - t0 < GPS_FIX_TIMEOUT_MS) {
    feedWatchdog();
    mqttClient.loop();
    sent = sendLocation();
    if (!sent) delay(2000);
  }
  if (!sent) Serial.println("No GPS fix within timeout, report sent without position.");

  // Give pending commands a moment to arrive
  t0 = millis();
  while (millis() - t0 < 2000) {
    mqttClient.loop();
    delay(20);
  }

  endSession();
}

// ==================================================================
// State decision. Sets rtcDeviceState and says what to do in this wake.
// ==================================================================
enum WakeAction { ACT_SLEEP, ACT_TRACK, ACT_HEARTBEAT };

WakeAction decideState(bool fobPresent, bool motionWake, bool timerWake,
                       bool powerCutWake, bool crashReset) {
  int oldState = rtcDeviceState;
  int newState;
  bool track = false;
  bool heartbeat = false;

  if (powerCutWake) {
    float v = readVehicleVoltage();
    Serial.printf("Power-cut wake, vehicle voltage now %.2f V\n", v);
    if (v > VEHICLE_PRESENT_V) {
      // Glitch (dip that recovered): ignore.
      newState = oldState;
      track = false;
    } else if (fobPresent) {
      // Owner is here (e.g. working on the bike): no alarm.
      newState = STATE_DISARMED;
      track = false;
    } else {
      // Power cut without the owner: very likely theft.
      newState = STATE_ALARM;
      powerCutPending = true;
      track = true;
    }
  } else if (timerWake && oldState != STATE_ALARM) {
    // Heartbeat: one report ("still here, all fine"), no tracking.
    newState = fobPresent ? STATE_DISARMED
             : (oldState == STATE_DISARMED ? STATE_ARMED : oldState);
    heartbeat = true;
  } else if (fobPresent) {
    // Owner is here. Track only if the bike is really moving
    // (power-on / timer wake: track right away).
    newState = STATE_DISARMED;
    track = !motionWake || verifyMotionAfterWake();
  } else if (crashReset && oldState == STATE_ALARM) {
    // The watchdog restarted us in the middle of an alarm: carry on.
    newState = STATE_ALARM;
    track = true;
  } else if (!motionWake && !timerWake) {
    // Power-on / reset without the fob: start armed, never straight to alarm.
    newState = STATE_ARMED;
    track = false;
  } else if (timerWake && oldState == STATE_ALARM) {
    // Retry of an alarm that could not be delivered last time.
    newState = STATE_ALARM;
    track = true;
  } else if (oldState == STATE_DISARMED) {
    // Fob just left (owner walking away): silent arming, no modem.
    newState = STATE_ARMED;
    track = false;
  } else {
    // Already armed and motion without the fob: alarm only if motion is sustained.
    track = verifyMotionAfterWake();
    newState = track ? STATE_ALARM : STATE_ARMED;
  }

  Serial.printf("State: %s -> %s (%s)\n", stateNameOf(oldState), stateNameOf(newState),
                track ? "tracking" : heartbeat ? "heartbeat" : "sleep");
  rtcDeviceState = newState;
  return track ? ACT_TRACK : heartbeat ? ACT_HEARTBEAT : ACT_SLEEP;
}

// ==================================================================
// Tracking (DISARMED or ALARM). Returns when it is time to sleep.
//
// "continuous" = modem stays on and positions go out every few seconds.
// It is used on vehicle power, and in ALARM even on battery.
// Otherwise (battery + DISARMED) the modem is off and reportOnce()
// is called every BATTERY_REPORT_INTERVAL_MS and when parked.
// ==================================================================
static void finishTracking(bool continuous, const char* why) {
  if (continuous) {
    if (mqttClient.connected()) publishStateTopic();  // last position went out seconds ago
  } else {
    reportOnce(why);  // battery mode: one final report with state + position
  }
}

void runTracking() {
  bool vehicle = onVehiclePower();
  bool continuous = vehicle || rtcDeviceState == STATE_ALARM;
  Serial.printf("Power: %s (%.2f V) -> %s mode\n", vehicle ? "vehicle" : "battery",
                readVehicleVoltage(), continuous ? "continuous" : "low-power");

  if (continuous && !startSession()) return;  // ALARM stays ALARM -> retried by timer
  if (continuous && !vehicle && rtcDeviceState != STATE_ALARM) {
    endSession();        // remote disarm cancelled the alarm, and we're on battery:
    continuous = false;  // continue in low-power mode
  }

  unsigned long lastMotion     = millis();
  unsigned long lastSend       = 0;
  bool sendNow                 = true;                          // continuous: first position immediately
  unsigned long lastReport     = millis();                      // battery: first report after the interval
  unsigned long lastBleScan    = millis();
  unsigned long lastPowerCheck = millis();
  int fobMissedScans = 0;
  int powerFlips = 0;
  motionEventsInWindow = 0;
  takeMotionEvents();  // discard events from before tracking started

  while (true) {
    feedWatchdog();
    unsigned long now = millis();

    // --- Power source (debounced, so engine cranking doesn't flip modes) ---
    if (now - lastPowerCheck >= POWER_CHECK_INTERVAL_MS) {
      lastPowerCheck = now;
      bool v = onVehiclePower();
      powerFlips = (v != vehicle) ? powerFlips + 1 : 0;

      if (powerFlips >= POWER_CHANGE_CONFIRM) {
        powerFlips = 0;
        vehicle = v;
        Serial.printf("Power source changed -> %s\n", vehicle ? "vehicle" : "battery");
        publishPower(vehicle ? "power_restored" : "power_lost");  // only if connected

        bool wantContinuous = vehicle || rtcDeviceState == STATE_ALARM;
        if (wantContinuous && !continuous) {
          if (!startSession()) return;
          sendNow = true;
        } else if (!wantContinuous && continuous) {
          endSession();
          lastReport = millis();
        }
        continuous = wantContinuous;
      }
    }

    // --- MQTT (only while the modem is on) ---
    if (continuous) keepMqttAlive(now);

    // --- MQTT commands ---
    if (powerOffRequested) {
      Serial.println("Command POWER_OFF received.");
      fullPowerOff();  // never returns
    }
    if (stopAlarmRequested) {
      stopAlarmRequested = false;
      if (rtcDeviceState == STATE_ALARM) {
        Serial.println("Command STOP_ALARM received -> ARMED.");
        rtcDeviceState = STATE_ARMED;  // next sustained motion -> ALARM again
        if (mqttClient.connected()) publishStateTopic();
        return;
      }
    }
    if (locateRequested) {
      locateRequested = false;
      Serial.println("Command LOCATE received -> position now.");
      sendNow = true;  // low-power mode: the report that received it already sends one
    }
    if (rtcRemoteDisarm && rtcDeviceState == STATE_ALARM) {
      // Remote disarm switched ON during an alarm: same as the fob returning.
      Serial.println("🔓 Remote disarm ON -> DISARMED, tracking continues.");
      rtcDeviceState = STATE_DISARMED;
      fobMissedScans = 0;
      if (mqttClient.connected()) publishStateTopic();
      if (!vehicle && continuous) {
        endSession();
        continuous = false;
        lastReport = millis();
      }
    }

    // --- Motion ---
    if (takeMotionEvents() > 0 && processMotionEvent(now)) {
      lastMotion = now;
    }

    // --- Key fob check (both states) ---
    if (now - lastBleScan >= BLE_RESCAN_INTERVAL_MS) {
      Serial.println("Re-scanning for key fob...");
      bool fob = scanForKeyFob(fobThreshold()) || rtcRemoteDisarm;  // remote disarm = "fob here"
      lastBleScan = millis();

      if (rtcDeviceState == STATE_ALARM && fob) {
        // Owner is back: no more alarm, keep tracking as DISARMED.
        Serial.println("🔑 Key fob returned -> DISARMED, tracking continues.");
        rtcDeviceState = STATE_DISARMED;
        fobMissedScans = 0;
        if (mqttClient.connected()) publishStateTopic();
        if (!vehicle && continuous) {  // battery: drop to low-power tracking
          endSession();
          continuous = false;
          lastReport = millis();
        }
      } else if (rtcDeviceState == STATE_DISARMED) {
        // Owner left: arm after FOB_MISSING_SCANS misses in a row
        // (one missed scan alone can be just a lost advertisement).
        fobMissedScans = fob ? 0 : fobMissedScans + 1;
        if (fobMissedScans >= FOB_MISSING_SCANS) {
          Serial.println("🔴 Key fob gone -> ARMED, stop tracking.");
          rtcDeviceState = STATE_ARMED;  // next sustained motion -> ALARM
          finishTracking(continuous, "armed");
          return;
        }
      }
    }

    // --- Positions ---
    // Refresh the clock: the BLE scan / modem on-off above can take seconds,
    // and a stale 'now' would make the interval math below wrap around.
    now = millis();
    if (continuous) {
      unsigned long interval = vehicle ? TRACK_INTERVAL_MS : BATTERY_ALARM_INTERVAL_MS;
      if (sendNow || now - lastSend >= interval) {
        sendNow = false;
        lastSend = now;
        Serial.printf("[%s] last motion %lu s ago\n",
                      stateNameOf(rtcDeviceState), (now - lastMotion) / 1000);
        sendLocation();
      }
    } else if (BATTERY_REPORT_INTERVAL_MS > 0 && now - lastReport >= BATTERY_REPORT_INTERVAL_MS) {
      Serial.printf("[%s] last motion %lu s ago\n",
                    stateNameOf(rtcDeviceState), (now - lastMotion) / 1000);
      reportOnce("periodic");
      lastReport = millis();
    }

    // --- Stopped moving? ---
    unsigned long timeout = (rtcDeviceState == STATE_ALARM) ? MOTION_TIMEOUT_MS
                                                            : PARKED_TIMEOUT_MS;
    if (millis() - lastMotion > timeout) {
      Serial.println("No motion for " + String(timeout / 1000) + " s -> stop tracking.");
      if (rtcDeviceState == STATE_ALARM) {
        rtcDeviceState = STATE_ARMED;  // stays armed: next sustained motion -> ALARM
      }
      finishTracking(continuous, "parked");
      return;
    }

    delay(20);
  }
}

// ==================================================================
// Sleep
// ==================================================================

// Shared shutdown: last status (only if connected), modem off, serial/BT off.
static void shutdownPeripherals() {
  detachInterrupt(digitalPinToInterrupt(WAKE_PIN));

  if (mqttClient.connected()) {
    publishDeviceStatus(true);  // sleeping = true
    publishBatteryStatus();
    publishConnection("offline");
    mqttClient.loop();
    delay(200);
    mqttClient.disconnect();
  }
  powerDownModem();

  SerialAT.end();
  btStop();
}

// The ONLY place the device goes to sleep (apart from fullPowerOff).
void goToSleep() {
  bool vehicle = onVehiclePower();
  shutdownPeripherals();

  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);  // keep RTC pulls + ext wakes alive

  armMotionWake();
  if (vehicle) {
    armPowerCutWake();  // on battery the pin is already LOW -> would wake immediately
  }

  // Still in ALARM here = the alarm could not be delivered (no network etc.).
  // Retry on a timer too, in case the bike is no longer moving.
  if (rtcDeviceState == STATE_ALARM) {
    Serial.printf("Alarm not delivered -> retry in %d s\n", ALARM_RETRY_INTERVAL_S);
    esp_sleep_enable_timer_wakeup((uint64_t)ALARM_RETRY_INTERVAL_S * 1000000ULL);
  } else if (HEARTBEAT_INTERVAL_H > 0) {
    // Heartbeat: a short "still alive" report every few hours. If the app
    // stops hearing it, the tracker was removed, broken or has no signal.
    Serial.printf("Next heartbeat in %d h\n", HEARTBEAT_INTERVAL_H);
    esp_sleep_enable_timer_wakeup((uint64_t)HEARTBEAT_INTERVAL_H * 3600ULL * 1000000ULL);
  }

  Serial.printf("Sleeping in state %s (%s power)\n", stateNameOf(rtcDeviceState),
                vehicle ? "vehicle" : "battery");
  Serial.flush();
  esp_deep_sleep_start();
}

// Permanent shutdown: no wake source at all. Needs a reset or power cycle
// (on vehicle power: disconnect the supply) to come back.
void fullPowerOff() {
  shutdownPeripherals();
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  Serial.println("FULL power off. Reset or power cycle required.");
  Serial.flush();
  esp_deep_sleep_start();
}

// ==================================================================
// Main
// ==================================================================
void setup() {
  Serial.begin(115200);
  Serial.println("ESPTracer starting...");
  watchdogStart();

  bool crashReset = wasCrashReset();
  if (crashReset) {
    rtcWatchdogResets++;
    Serial.printf("⚠️ Restarted by watchdog/crash (total: %lu)\n",
                  (unsigned long)rtcWatchdogResets);
  }

  pinMode(BOARD_LED_PIN, OUTPUT);
  digitalWrite(BOARD_LED_PIN, HIGH);  // LED off

  analogSetPinAttenuation(VEHICLE_VOLTAGE_PIN, ADC_11db);  // 0 - ~3.1 V range
  setupMotionSensor();
  SerialAT.begin(115200, SERIAL_8N1, MODEM_RX_PIN, MODEM_TX_PIN);

  esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  bool motionWake   = (cause == ESP_SLEEP_WAKEUP_EXT1);
  bool powerCutWake = (cause == ESP_SLEEP_WAKEUP_EXT0);
  bool timerWake    = (cause == ESP_SLEEP_WAKEUP_TIMER);
  Serial.printf("Wakeup cause: %d (%s)\n", cause,
                motionWake ? "motion" : powerCutWake ? "power cut" :
                timerWake ? "timer" : "power-on/reset");

  attachInterrupt(digitalPinToInterrupt(WAKE_PIN), onMotionISR, RISING);

  // BLE first: cheap, and it tells us whether the expensive modem is needed at all
  setupBLE();
  bool fobPresent = scanForKeyFob(fobThreshold());
  if (!fobPresent && rtcRemoteDisarm) {
    Serial.println("🔓 Remote disarm is ON -> treated as key fob present.");
    fobPresent = true;
  }

  switch (decideState(fobPresent, motionWake, timerWake, powerCutWake, crashReset)) {
    case ACT_TRACK:     runTracking();            break;
    case ACT_HEARTBEAT: reportOnce("heartbeat");  break;
    case ACT_SLEEP:                               break;
  }
  goToSleep();
}

void loop() {
  // Never reached: setup() always ends in deep sleep.
}