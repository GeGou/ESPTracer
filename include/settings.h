#pragma once
// ==================================================================
// settings.h -- sensor selection, default values and sanity checks.
// Every .cpp of the tracker includes this instead of config.h directly.
// Your values go in config.h; anything missing there falls back to the
// defaults below.
// ==================================================================

#include <Arduino.h>
#include "config.h"
#include "utilities.h"

// ------------------------------------------------------------------
// SENSOR SELECTION
// If both are enabled, WAKE_PIN temporarily points to SW420_PIN.
// ------------------------------------------------------------------
#define USE_SW420
// #define USE_MPU6050

#if defined(USE_SW420)
  #define WAKE_PIN SW420_PIN
#elif defined(USE_MPU6050)
  #define WAKE_PIN MOTION_INT_PIN
#else
  #error "You must enable at least one of USE_SW420 / USE_MPU6050"
#endif

// ------------------------------------------------------------------
// Tracking
// ------------------------------------------------------------------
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
#define GPS_FIX_TIMEOUT_MS         120000  // battery report: max wait for a GPS fix (cold start can take 1-2 min)
#endif

// ------------------------------------------------------------------
// Motion
// ------------------------------------------------------------------
#ifndef WAKE_VERIFY_WINDOW_MS
#define WAKE_VERIFY_WINDOW_MS  15000  // after a motion wake: window (from boot) to confirm real motion
#endif
#ifndef WAKE_VERIFY_COUNT
#define WAKE_VERIFY_COUNT      3      // motion events needed in that window (incl. the wake itself)
#endif
#ifndef MOTION_DEBOUNCE_MS
#define MOTION_DEBOUNCE_MS     1000   // ISR debounce
#endif

// ------------------------------------------------------------------
// Key fob
// ------------------------------------------------------------------
#ifndef BLE_SCAN_SECONDS
#define BLE_SCAN_SECONDS       3      // blocking scan length
#endif
#ifndef BLE_RSSI_KEEP
#define BLE_RSSI_KEEP          -95    // DISARMED: fob still counts as present down to this RSSI
#endif
#ifndef FOB_MISSING_SCANS
#define FOB_MISSING_SCANS      2      // DISARMED: consecutive missed scans before arming
#endif

// ------------------------------------------------------------------
// Network
// ------------------------------------------------------------------
#ifndef MODEM_OFF_WATCH_MS
#define MODEM_OFF_WATCH_MS     15000UL   // after power-off: watch this long that the modem stays off
#endif
#ifndef NETWORK_TIMEOUT_MS
#define NETWORK_TIMEOUT_MS     120000UL  // after modem power-up: max wait for network registration
#endif
#ifndef MQTT_RETRY_INTERVAL_MS
#define MQTT_RETRY_INTERVAL_MS 15000  // reconnect attempt interval while tracking
#endif
#ifndef REMOTE_DISARM_WAIT_MS
#define REMOTE_DISARM_WAIT_MS  3000   // after connecting: max wait for the retained remote-disarm value
#endif
#ifndef MQTT_TOPIC_CONNECTION
#define MQTT_TOPIC_CONNECTION "esptracer/connection"  // retained: online / offline / lost (LWT)
#endif
#ifndef MQTT_TOPIC_POWER
#define MQTT_TOPIC_POWER "esptracer/power"
#endif
#ifndef HEARTBEAT_INTERVAL_H
#define HEARTBEAT_INTERVAL_H   12     // while asleep (not in ALARM): wake and report every N hours (0 = off)
#endif
#ifndef ALARM_RETRY_INTERVAL_S
#define ALARM_RETRY_INTERVAL_S 60     // if the alarm could not be delivered, retry after this
#endif

// ------------------------------------------------------------------
// Robustness
// ------------------------------------------------------------------
#ifndef WDT_TIMEOUT_S
#define WDT_TIMEOUT_S          300    // reboot if the code is stuck this long (longer than any single modem call)
#endif

// ------------------------------------------------------------------
// Vehicle power sensing
// Divider: 12V --[R1 100k]--+--[R2 27k]-- GND, midpoint -> VEHICLE_VOLTAGE_PIN
// (+ 3.3V zener and 100nF across R2 for protection / noise).
// ------------------------------------------------------------------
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

// ------------------------------------------------------------------
// Sanity checks
// ------------------------------------------------------------------
#if defined(USE_MPU6050) && (VEHICLE_VOLTAGE_PIN == MOTION_INT_PIN)
  #error "VEHICLE_VOLTAGE_PIN and MOTION_INT_PIN (MPU6050 INT) are the same pin. Move one of them."
#endif
#if (VEHICLE_VOLTAGE_PIN == WAKE_PIN)
  #error "VEHICLE_VOLTAGE_PIN and the motion WAKE_PIN are the same pin."
#endif