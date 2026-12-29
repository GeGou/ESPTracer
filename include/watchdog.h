#pragma once
// ==================================================================
// watchdog.h -- if the code gets stuck (a modem call that never returns,
// a hang in a library) for WDT_TIMEOUT_S, the ESP32 restarts by itself
// instead of staying frozen with the modem on. Every loop feeds it.
// RTC memory (the state) survives the restart, so an ALARM continues.
// ==================================================================

#include <Arduino.h>
#include <esp_task_wdt.h>

void watchdogStart();                                  // call first thing in setup()
inline void feedWatchdog() { esp_task_wdt_reset(); }   // "still alive", in every loop
bool wasCrashReset();                                  // true if this boot is a watchdog / crash restart
