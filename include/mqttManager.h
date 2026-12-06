#pragma once
#include <Arduino.h>

void callback(char* topic, byte* payload, unsigned int length);
bool connectToMQTT(int maxAttempts = 5);
void publishLocation(float lat, float lng, float alt=0, float speed=0, float accuracy=0);
void publishBatteryStatus();
void publishModemStatus();
void publishDeviceStatus(bool sleeping);
void publishAlarmEvent();
void publishStateTopic();

// Read battery voltage
float ReadBatteryVoltage();

// Convert voltage to percentage
int BatteryPercent(float voltage);

// Flush MQTT messages and wait for them to be sent
void mqttFlush(uint32_t timeout_ms=1000); 