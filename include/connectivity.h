#pragma once
// ==================================================================
// connectivity.h -- modem on/off, network + MQTT session, reports.
// Nothing here ever goes to sleep: on failure it returns false and
// main.cpp decides what to do.
// ==================================================================

#include <Arduino.h>

// Modem + GPRS + GPS + MQTT. False if any step fails (bounded retries).
bool powerUpConnectivity();
void powerDownModem();      // off, and checks that it STAYS off
void adoptRunningModem();   // after a reset: is the modem still on from before?

// Deep sleep: keep the modem's control pins at a fixed level.
void holdModemPinsForSleep();
void releaseModemPins();

// Continuous tracking: modem on + "hello" messages (state, alarm event
// first if in ALARM, power, status, battery, modem). Applies remote disarm.
bool startSession();

// Modem off in the middle of a wake cycle (not "sleeping").
void endSession();

// While tracking: MQTT loop, and reconnect if the broker dropped us.
void keepMqttAlive(unsigned long now);

// One GPS read; publishes if there is a fix.
bool sendLocation();

// Battery mode: modem on -> state, power, battery, one position -> modem off.
void reportOnce(const char* why);

// Retained on MQTT_TOPIC_CONNECTION: online / offline (lost = Last Will).
void publishConnection(const char* conn);