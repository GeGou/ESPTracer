#pragma once
// ==================================================================
// keyFob.h -- BLE key fob detection.
// Later the own rolling-code beacon will replace what is inside
// keyFob.cpp; the calls below stay the same.
// ==================================================================

#include <Arduino.h>

void setupBLE();

// RSSI hysteresis:
//   to DISARM (from ARMED/ALARM) the fob must be close: RSSI > BLE_RSSI
//   to STAY disarmed it only has to be seen at all:   RSSI > BLE_RSSI_KEEP
int fobThreshold();

// Blocking scan (BLE_SCAN_SECONDS). True if the fob is seen above minRssi.
bool scanForKeyFob(int minRssi);
