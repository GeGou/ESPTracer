// ==================================================================
// ESPTracer - main.cpp
//
// The state machine. One wake cycle, read top to bottom:
//   wake -> BLE key fob scan -> decide state -> (track / heartbeat) -> goToSleep()
// goToSleep() is the ONLY place the device sleeps. Every other function
// simply returns when it is done or when something fails.
//
// Modules:
//   settings.h        sensor selection, defaults, sanity checks
//   state.h           device state + shared flags (defined here)
//   watchdog          restart if stuck
//   motionSensor      SW-420 / MPU6050, filtering, motion wake
//   keyFob            BLE key fob scan
//   vehiclePower      12V sensing, power modes, power-cut wake
//   connectivity      modem, network/MQTT session, reports
//   modemManager      (yours) modem power / GPS / status helpers
//   mqttManager       (yours) MQTT connect, callback, publish helpers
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

#include "settings.h"
#include "state.h"
#include "watchdog.h"
#include "motionSensor.h"
#include "keyFob.h"
#include "vehiclePower.h"
#include "connectivity.h"
#include "mqttManager.h"

// ==================================================================
// Shared state (declared in state.h)
// ==================================================================
RTC_DATA_ATTR int      rtcDeviceState    = STATE_DISARMED;
RTC_DATA_ATTR bool     rtcRemoteDisarm   = false;
RTC_DATA_ATTR bool     powerCutPending   = false;
RTC_DATA_ATTR uint32_t rtcWatchdogResets = 0;

bool alarmAnnounced = false;

volatile bool stopAlarmRequested   = false;
volatile bool powerOffRequested    = false;
volatile bool locateRequested      = false;
volatile bool remoteDisarmReceived = false;

const char* stateNameOf(int s) {
  switch (s) {
    case STATE_DISARMED: return "DISARMED";
    case STATE_ARMED:    return "ARMED";
    case STATE_ALARM:    return "ALARM";
    default:             return "UNKNOWN";
  }
}

void goToSleep();
void fullPowerOff();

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
    } else if (fobPresent) {
      // Owner is here (e.g. working on the bike): no alarm.
      newState = STATE_DISARMED;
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
    // (power-on / restart: track right away).
    newState = STATE_DISARMED;
    track = !motionWake || verifyMotionAfterWake();
  } else if (crashReset && oldState == STATE_ALARM) {
    // The watchdog restarted us in the middle of an alarm: carry on.
    newState = STATE_ALARM;
    track = true;
  } else if (!motionWake && !timerWake) {
    // Power-on / reset without the fob: start armed, never straight to alarm.
    newState = STATE_ARMED;
  } else if (timerWake && oldState == STATE_ALARM) {
    // Retry of an alarm that could not be delivered last time.
    newState = STATE_ALARM;
    track = true;
  } else if (oldState == STATE_DISARMED) {
    // Fob just left (owner walking away): silent arming, no modem.
    newState = STATE_ARMED;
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
  bool sendNow                 = true;      // continuous: first position immediately
  unsigned long lastReport     = millis();  // battery: first report after the interval
  unsigned long lastBleScan    = millis();
  unsigned long lastPowerCheck = millis();
  int fobMissedScans = 0;
  int powerFlips = 0;
  resetMotionFilter();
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
  detachMotionInterrupt();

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
  holdModemPinsForSleep();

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
  holdModemPinsForSleep();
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
  releaseModemPins();

  bool crashReset = wasCrashReset();
  if (crashReset) {
    rtcWatchdogResets++;
    Serial.printf("⚠️ Restarted by watchdog/crash (total: %lu)\n",
                  (unsigned long)rtcWatchdogResets);
  }

  pinMode(BOARD_LED_PIN, OUTPUT);
  digitalWrite(BOARD_LED_PIN, HIGH);  // LED off

  setupVehiclePower();
  setupMotionSensor();
  SerialAT.begin(115200, SERIAL_8N1, MODEM_RX_PIN, MODEM_TX_PIN);

  esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  bool motionWake   = (cause == ESP_SLEEP_WAKEUP_EXT1);
  bool powerCutWake = (cause == ESP_SLEEP_WAKEUP_EXT0);
  bool timerWake    = (cause == ESP_SLEEP_WAKEUP_TIMER);
  Serial.printf("Wakeup cause: %d (%s)\n", cause,
                motionWake ? "motion" : powerCutWake ? "power cut" :
                timerWake ? "timer" : "power-on/reset");

  if (!motionWake && !powerCutWake && !timerWake) adoptRunningModem();

  attachMotionInterrupt();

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