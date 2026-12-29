#include "connectivity.h"
#include "settings.h"
#include "state.h"
#include "watchdog.h"
#include "vehiclePower.h"
#include "modemManager.h"
#include "mqttManager.h"

#include "driver/gpio.h"

static bool modemPowered = false;

// The modem refused to stay off, so it was left in its own sleep mode
// (radio off, DTR HIGH). Remembered across deep sleep.
RTC_DATA_ATTR static bool modemLeftAsleep = false;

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
// Modem on / off
// ==================================================================
bool powerUpConnectivity() {
  pinMode(MODEM_DTR_PIN, OUTPUT);
  digitalWrite(MODEM_DTR_PIN, LOW);  // keep the modem out of sleep

  // After a watchdog restart the modem may still be on, and a PWRKEY
  // pulse would then switch it OFF: pulse it only if it doesn't answer.
  if (modem.testAT(1000)) {
    Serial.println("Modem already on.");
    modem.sendAT("+CFUN=1");  // radio back on, in case it was left in sleep mode
    modem.waitResponse(10000L);
  } else {
    modemPowerOn();
    delay(5000);
  }
  modemPowered = true;
  modemLeftAsleep = false;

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

  // GPS on right away: it searches for satellites while we wait for the
  // network, GPRS and MQTT, instead of starting only after all of that.
  GPSTurnOn();

  // SIM check: without a SIM there is no point trying GPRS 5 times.
  // Right after the modem boots the SIM can still be initialising, so retry briefly.
  int simStatus = modem.getSimStatus();  // 0 = error / not detected, 1 = ready, 2/3 = locked
  for (int i = 0; i < 5 && simStatus == 0; i++) {
    feedWatchdog();
    delay(1000);
    simStatus = modem.getSimStatus();
  }
  if (simStatus == 0) {
    Serial.println("❌ No SIM card detected (status 0) -> giving up for this cycle.");
    return false;
  }

  if (strlen(GSM_PIN) > 0 && simStatus != 1) {
    modem.simUnlock(GSM_PIN);
  }
  delay(500);

  // Wait for the network first: GPRS can only work once registered.
  Serial.println("Waiting for network...");
  feedWatchdog();
  if (!modem.waitForNetwork(NETWORK_TIMEOUT_MS)) {
    Serial.println("No network registration within " + String(NETWORK_TIMEOUT_MS / 1000) +
                   " s (signal: " +
                   String(modem.getSignalQuality()) + ") -> giving up for this cycle.");
    return false;
  }
  Serial.println("Network registered, signal: " + String(modem.getSignalQuality()));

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

  // Also sets callback() and subscribes to MQTT_TOPIC_COMMAND + MQTT_TOPIC_DISARM
  feedWatchdog();
  if (!connectToMQTT(5)) {
    Serial.println("MQTT unavailable -> giving up for this cycle.");
    return false;
  }
  publishConnection("online");
  return true;
}

// This modem can switch itself back ON a few seconds after AT+CPOWD=1.
// So: switch it off, then watch it for MODEM_OFF_WATCH_MS.
static bool modemStaysOff() {
  // 1. wait until it goes silent
  unsigned long t0 = millis();
  while (modem.testAT(500)) {
    feedWatchdog();
    if (millis() - t0 > 10000) {
      Serial.println("Modem still responding after power-off.");
      return false;
    }
    delay(500);
  }
  // 2. make sure it does not come back
  t0 = millis();
  while (millis() - t0 < MODEM_OFF_WATCH_MS) {
    feedWatchdog();
    delay(1000);
    if (modem.testAT(500)) {
      Serial.printf("Modem came back ON by itself after %lu s.\n", (millis() - t0) / 1000);
      return false;
    }
  }
  return true;
}

void powerDownModem() {
  if (!modemPowered) return;
  modemPowered = false;

  modem.gprsDisconnect();
  GPSTurnOff();

  Serial.println("Shutting down modem (AT command)...");
  modem.poweroff();
  if (modemStaysOff()) {
    Serial.println("Modem is off.");
    return;
  }

  // It is ON right now (it just answered), so a long PWRKEY press turns it off.
  Serial.println("Shutting down modem (PWRKEY)...");
  pinMode(BOARD_PWRKEY_PIN, OUTPUT);
  digitalWrite(BOARD_PWRKEY_PIN, HIGH);  // press
  delay(1500);
  digitalWrite(BOARD_PWRKEY_PIN, LOW);   // release
  if (modemStaysOff()) {
    Serial.println("Modem is off.");
    return;
  }

  // Last resort: leave it on but asleep, radio off.
  Serial.println("Modem won't stay off -> radio off + modem sleep mode.");
  modem.sendAT("+CFUN=0");
  modem.waitResponse(10000L);
  modem.sendAT("+CSCLK=1");              // sleep whenever DTR is HIGH
  modem.waitResponse(2000L);
  pinMode(MODEM_DTR_PIN, OUTPUT);
  digitalWrite(MODEM_DTR_PIN, HIGH);
  modemLeftAsleep = true;
}

// After a reset the modem may still be running from before. Note it, so
// that goToSleep() switches it off even if this cycle never uses it.
void adoptRunningModem() {
  pinMode(MODEM_DTR_PIN, OUTPUT);
  digitalWrite(MODEM_DTR_PIN, LOW);
  delay(100);
  if (modem.testAT(1000)) {
    Serial.println("Modem was still on from before the reset.");
    modemPowered = true;
  }
}

// In deep sleep the ESP32 pins float unless they are held.
//   modem off    : PWRKEY, DTR and TX held LOW
//   modem asleep : PWRKEY LOW, DTR and TX HIGH (keeps it asleep)
// Call after SerialAT.end().
void holdModemPinsForSleep() {
  const int pins[]   = {BOARD_PWRKEY_PIN, MODEM_DTR_PIN, MODEM_TX_PIN};
  const int levels[] = {LOW, modemLeftAsleep ? HIGH : LOW, modemLeftAsleep ? HIGH : LOW};
  for (int i = 0; i < 3; i++) {
    digitalWrite(pins[i], levels[i]);
    pinMode(pins[i], OUTPUT);
    digitalWrite(pins[i], levels[i]);
    gpio_hold_en(static_cast<gpio_num_t>(pins[i]));
  }
  gpio_deep_sleep_hold_en();
  Serial.printf("Modem pins held for sleep (modem %s)\n", modemLeftAsleep ? "asleep" : "off");
}

// At boot: same levels first, then release, so the modem sees no glitch.
void releaseModemPins() {
  gpio_deep_sleep_hold_dis();
  pinMode(BOARD_PWRKEY_PIN, OUTPUT);
  digitalWrite(BOARD_PWRKEY_PIN, LOW);
  pinMode(MODEM_DTR_PIN, OUTPUT);
  digitalWrite(MODEM_DTR_PIN, modemLeftAsleep ? HIGH : LOW);
  gpio_hold_dis(static_cast<gpio_num_t>(BOARD_PWRKEY_PIN));
  gpio_hold_dis(static_cast<gpio_num_t>(MODEM_DTR_PIN));
  gpio_hold_dis(static_cast<gpio_num_t>(MODEM_TX_PIN));
}

// ==================================================================
// Remote disarm
// Right after connecting: wait for the retained remote-disarm value and apply it.
// If nothing arrives (no retained value, or it was cleared) it counts as OFF:
// failing towards "armed" is the safe side for an anti-theft device.
// ==================================================================
static void syncRemoteDisarm() {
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

// ==================================================================
// Sessions
// ==================================================================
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

void endSession() {
  if (mqttClient.connected()) {
    publishConnection("offline");
    mqttClient.loop();
    delay(200);
    mqttClient.disconnect();
  }
  powerDownModem();
}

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

// ==================================================================
// Position / reports
// ==================================================================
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