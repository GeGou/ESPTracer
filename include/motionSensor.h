#pragma once
// ==================================================================
// motionSensor.h -- SW-420 or MPU6050 (selected in settings.h).
// The interrupt only counts events; filtering happens in normal code.
// ==================================================================

#include <Arduino.h>

void setupMotionSensor();       // pin / I2C setup, once per boot
void attachMotionInterrupt();   // start counting motion events while awake
void detachMotionInterrupt();   // before deep sleep

// How many motion events happened since the last call (resets the counter).
uint16_t takeMotionEvents();

// After a motion wake: sustained motion (true) or an isolated bump (false)?
// Needs WAKE_VERIFY_COUNT events within WAKE_VERIFY_WINDOW_MS from boot.
bool verifyMotionAfterWake();

// Consensus filter while tracking: true when motion is "real" and continuous.
void resetMotionFilter();
bool processMotionEvent(unsigned long now);

// Deep sleep: wake on motion (ext1, HIGH).
void armMotionWake();
