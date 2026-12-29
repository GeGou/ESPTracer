#include "vehiclePower.h"
#include "settings.h"
#include "driver/rtc_io.h"

void setupVehiclePower() {
  analogSetPinAttenuation(VEHICLE_VOLTAGE_PIN, ADC_11db);  // 0 - ~3.1 V range
}

float readVehicleVoltage() {
  uint32_t mv = 0;
  for (int i = 0; i < 8; i++) mv += analogReadMilliVolts(VEHICLE_VOLTAGE_PIN);
  float v = (mv / 8) / 1000.0f * VEHICLE_DIVIDER_RATIO;
  // The ESP32 ADC cannot read close to 0 V (it reports ~0.1-0.15 V even
  // with the pin grounded), so anything this low simply means "no voltage".
  return (v < 1.0f) ? 0.0f : v;
}

bool onVehiclePower() {
  return readVehicleVoltage() > VEHICLE_PRESENT_V;
}

void publishPower(const char* event) {
  if (!mqttClient.connected()) return;
  float v = readVehicleVoltage();
  char buf[96];
  snprintf(buf, sizeof(buf), "{\"source\":\"%s\",\"vehicle_v\":%.2f,\"event\":\"%s\"}",
           v > VEHICLE_PRESENT_V ? "vehicle" : "battery", v, event);
  mqttClient.publish(MQTT_TOPIC_POWER, buf, true);
  Serial.printf("⚡ Power: %s\n", buf);
}

void armPowerCutWake() {
  gpio_num_t pin = static_cast<gpio_num_t>(VEHICLE_VOLTAGE_PIN);
  esp_sleep_enable_ext0_wakeup(pin, 0);
  rtc_gpio_pullup_dis(pin);
  rtc_gpio_pulldown_dis(pin);  // the divider sets the level; a pull would change its ratio
}
