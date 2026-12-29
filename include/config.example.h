#pragma once

// ==================================================================
// ESPTracer configuration
// Every setting used by main.cpp lives here. Values marked [TEST]
// can be lowered temporarily to speed up testing.
// ==================================================================

// ------------------------------------------------------------------
// MQTT broker
// ------------------------------------------------------------------
#define MQTT_BROKER   "mqtt_ip" // Replace with your MQTT broker IP or hostname
#define MQTT_PORT     1883      // Replace with your MQTT port number
#define MQTT_USERNAME "mqtt_username"   // Replace with your MQTT username
#define MQTT_PASSWORD "mqtt_password"   // Replace with your MQTT password

// Topics
#define MQTT_TOPIC_LOC     "esptracer/location"
#define MQTT_TOPIC_KEYFOB  "esptracer/keyfob"
#define MQTT_TOPIC_BAT     "esptracer/battery"
#define MQTT_TOPIC_MODEM   "esptracer/modem"
#define MQTT_TOPIC_STATUS  "esptracer/status"
#define MQTT_TOPIC_COMMAND "esptracer/command"
#define MQTT_TOPIC_ALARM   "esptracer/alarm"   // not retained -- immediate ALARM notification
#define MQTT_TOPIC_STATE   "esptracer/state"   // retained -- DISARMED / ARMED / ALARM
#define MQTT_TOPIC_POWER   "esptracer/power"   // retained -- power source, vehicle voltage, power events
#define MQTT_TOPIC_CONNECTION "esptracer/connection" // retained -- online / offline / lost (Last Will)
#define MQTT_TOPIC_DISARM  "esptracer/disarm"  // retained, written BY YOU -- "ON" / "OFF" remote disarm

#define MQTT_RETRY_INTERVAL_MS 15000           // reconnect attempt interval while tracking
#define REMOTE_DISARM_WAIT_MS  3000            // after connecting: max wait for the retained remote-disarm value

// ------------------------------------------------------------------
// Cellular (GPRS)
// ------------------------------------------------------------------
#define APN       "apn"
#define GPRS_USER ""      // if required
#define GPRS_PASS ""      // if required
#define GSM_PIN   ""      // SIM PIN, empty if none

// ------------------------------------------------------------------
// Key fob (BLE)
// ------------------------------------------------------------------
#define KEYFOB_MAC_ADDRESS "ff:ff:ff:ff:ff:ff"  // lowercase, as shown by nRF Connect

#define BLE_RSSI            -75     // to DISARM: fob must be closer than this
#define BLE_RSSI_KEEP       -95     // to STAY disarmed: fob only has to be seen
#define BLE_SCAN_SECONDS    3       // length of one scan
#define BLE_RESCAN_INTERVAL_MS 30000 // rescan while tracking
#define FOB_MISSING_SCANS   2       // DISARMED: missed scans in a row before arming

// ------------------------------------------------------------------
// Motion detection
// ------------------------------------------------------------------
#define WAKE_VERIFY_WINDOW_MS  15000  // after a motion wake: window to confirm real motion
#define WAKE_VERIFY_COUNT      3      // events needed in that window (incl. the wake itself)
#define MOTION_DEBOUNCE_MS     1000   // ignore events closer than this
#define MOTION_WINDOW_MS       5000   // consensus: max gap between events while tracking
#define MOTION_CONSENSUS_COUNT 3      // consensus: events in a row = "really moving"

// ------------------------------------------------------------------
// Tracking timing
// ------------------------------------------------------------------
#define TRACK_INTERVAL_MS          10000                     // vehicle power: position every 10 s
#define BATTERY_ALARM_INTERVAL_MS  30000                     // battery + ALARM: position every 30 s
#define BATTERY_REPORT_INTERVAL_MS (5UL * 60UL * 1000UL)     // battery + DISARMED: report every 5 min (0 = only when parked)  [TEST: 60000]
#define GPS_FIX_TIMEOUT_MS         60000                     // battery report: max wait for a GPS fix

#define PARKED_TIMEOUT_MS (3UL * 60UL * 1000UL)  // DISARMED: no motion this long = parked, stop tracking  [TEST: 60000]
#define MOTION_TIMEOUT_MS (2UL * 60UL * 1000UL)  // ALARM: no motion this long = end of alarm tracking     [TEST: 60000]
#define ALARM_RETRY_INTERVAL_S 60                // alarm not delivered (no network): retry after this
#define HEARTBEAT_INTERVAL_H   12                // asleep (not ALARM): "still alive" report every N hours (0 = off)  [TEST: 0 or 1]

// ------------------------------------------------------------------
// Robustness
// ------------------------------------------------------------------
#define NETWORK_TIMEOUT_MS  120000UL    // nework registration: max wait after modem power-up
#define WDT_TIMEOUT_S 300   // watchdog: restart if the code is stuck this long

// ------------------------------------------------------------------
// Vehicle power sensing (divider 100k / 27k on VEHICLE_VOLTAGE_PIN)
// ------------------------------------------------------------------
#define VEHICLE_VOLTAGE_PIN     33
#define VEHICLE_DIVIDER_RATIO   4.7037f  // (100k + 27k) / 27k -- calibrate against a multimeter
#define VEHICLE_PRESENT_V       9.0f     // above this = on vehicle power
#define POWER_CHECK_INTERVAL_MS 1000
#define POWER_CHANGE_CONFIRM    3        // checks in a row before switching mode (ignores cranking dips)