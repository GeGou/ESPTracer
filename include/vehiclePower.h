#pragma once
// ==================================================================
// vehiclePower.h -- the vehicle's 12V, measured through a divider on
// VEHICLE_VOLTAGE_PIN: which power mode we are in, power-cut wake.
// ==================================================================

#include <Arduino.h>

void  setupVehiclePower();   // ADC setup, once per boot
float readVehicleVoltage();  // volts at the vehicle battery (0 = none)
bool  onVehiclePower();      // above VEHICLE_PRESENT_V

// Retained message on MQTT_TOPIC_POWER, e.g.
// {"source":"vehicle","vehicle_v":12.64,"event":"status"}
// event: status | power_lost | power_restored | power_cut
void publishPower(const char* event);

// Deep sleep: wake when the vehicle power is lost (ext0, divider pin LOW).
void armPowerCutWake();
