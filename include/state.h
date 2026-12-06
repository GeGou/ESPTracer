#pragma once

enum DeviceState {
    STATE_DISARMED = 0,
    STATE_ARMED = 1,
    STATE_ALARM = 2
};

const char* stateNameOf(int s);

extern int rtcDeviceState; // reads/writes the state itself from elsewhere

// MQTT commands (via MQTT_TOPIC_COMMAND) -- set by callback(), handled in
// main.cpp. They work whenever the modem is on (tracking or a battery report).
extern volatile bool stopAlarmRequested;
extern volatile bool powerOffRequested;
extern volatile bool locateRequested;

// Remote disarm (via the retained MQTT_TOPIC_DISARM). Kept in RTC memory.
extern bool rtcRemoteDisarm;
extern volatile bool remoteDisarmReceived;