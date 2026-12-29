#pragma once
// ==================================================================
// state.h -- the device state and the flags shared between modules.
// All of them are defined in main.cpp.
// ==================================================================

#include <Arduino.h>

enum DeviceState {
    STATE_DISARMED = 0,
    STATE_ARMED = 1,
    STATE_ALARM = 2
};

const char* stateNameOf(int s);

// --- Kept in RTC memory (survive deep sleep and watchdog restarts) ---
extern int      rtcDeviceState;     // DISARMED / ARMED / ALARM
extern bool     rtcRemoteDisarm;    // remote disarm (MQTT_TOPIC_DISARM), set by callback()
extern bool     powerCutPending;    // a power-cut alarm still has to be reported
extern uint32_t rtcWatchdogResets;  // how many times the watchdog / a crash restarted us

// --- This wake cycle only ---
extern bool alarmAnnounced;         // alarm event already sent

// --- MQTT commands (MQTT_TOPIC_COMMAND), set by callback(), handled in main.cpp ---
extern volatile bool stopAlarmRequested;
extern volatile bool powerOffRequested;
extern volatile bool locateRequested;
extern volatile bool remoteDisarmReceived;  // the retained remote-disarm value has arrived
