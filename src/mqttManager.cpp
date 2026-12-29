#include <Arduino.h>
#include <mqttManager.h>
#include "settings.h"   // config.h + utilities.h + defaults
#include "state.h"
#include <esp_task_wdt.h>

// retain=true is used for topics that represent the current state of the device
//(e.g., location, battery status, device status, modem status).

TinyGsm modem(SerialAT);
TinyGsmClient client(modem);

PubSubClient mqttClient(client);

// Commands that arrive in the first moments after subscribing are the
// broker's RETAINED copies, not something just sent. Executing those would
// replay an old command at every connection (a retained "reboot" = endless
// reboots), so they are ignored. Commands must be published NOT retained.
static const unsigned long COMMAND_IGNORE_AFTER_SUBSCRIBE_MS = 1500;
static unsigned long commandsIgnoreUntil = 0;

void callback(char* topic, byte* payload, unsigned int length) {
  String message;
  for (unsigned int i = 0; i < length; i++) {
    message += (char)payload[i];
  }
  message.trim();
  String t(topic);

  // Remote disarm: a retained setting, read at every connection.
  // "ON" = behave as if the key fob were here; anything else (incl. empty) = OFF.
  if (t == MQTT_TOPIC_DISARM) {
    bool on = message.equalsIgnoreCase("on");
    if (on != rtcRemoteDisarm || !remoteDisarmReceived) {
      Serial.println(String("Remote disarm: ") + (on ? "ON" : "OFF"));
    }
    rtcRemoteDisarm = on;
    remoteDisarmReceived = true;
    return;
  }

  // Commands: only live ones, never queued or retained.
  if (t == MQTT_TOPIC_COMMAND) {
    if ((long)(millis() - commandsIgnoreUntil) < 0) {
      Serial.println("Command ignored (retained copy?): " + message);
      return;
    }
    if (message.equalsIgnoreCase("reboot")) {
      Serial.println("Reboot command received via MQTT.");
      mqttFlush();
      ESP.restart();
    }
    else if (message.equalsIgnoreCase("power_off")) {
      Serial.println("Power off command received via MQTT.");
      powerOffRequested = true;
    }
    else if (message.equalsIgnoreCase("stop_alarm")) {
      Serial.println("Stop alarm command received via MQTT.");
      stopAlarmRequested = true;
    }
    else if (message.equalsIgnoreCase("locate")) {
      Serial.println("Locate command received via MQTT.");
      locateRequested = true;
    }
    else {
      Serial.println("Unknown command: " + message);
    }
  }
}

bool connectToMQTT(int maxAttempts) {
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setCallback(callback);

  // Unique client ID: two devices with the same ID kick each other off the broker
  String clientId = "ESPTracer-" + String((uint32_t)ESP.getEfuseMac(), HEX);

  for (int i = 1; i <= maxAttempts; i++) {
    esp_task_wdt_reset();   // feed the watchdog: each attempt can take a while
    Serial.printf("MQTT connect attempt %d/%d...\n", i, maxAttempts);
    // Last Will: if we vanish without a goodbye, the broker publishes "lost" (retained)
    if (mqttClient.connect(clientId.c_str(), MQTT_USERNAME, MQTT_PASSWORD,
                           MQTT_TOPIC_CONNECTION, 1, true, "{\"conn\":\"lost\"}")) {
      Serial.println("Connected to MQTT broker");
      remoteDisarmReceived = false;
      commandsIgnoreUntil = millis() + COMMAND_IGNORE_AFTER_SUBSCRIBE_MS;
      mqttClient.subscribe(MQTT_TOPIC_COMMAND);
      mqttClient.subscribe(MQTT_TOPIC_DISARM);  // the broker sends its retained value right away
      return true;
    }
    Serial.printf("⚠️ MQTT failed, state=%d\n", mqttClient.state());
    if (i < maxAttempts) delay(2000);
  }
  return false;
}

void publishLocation(float lat, float lng, float alt, float speed, float accuracy) {
  String payload = "{\"latitude\":" + String(lat, 6) + ",\"longitude\":" + String(lng, 6) + ",\"altitude\":" +
    String(alt, 2) + ",\"speed\":" + String(speed, 2) + ",\"gps_accuracy\":" + String(accuracy, 2) + "}";
  if (!mqttClient.publish(MQTT_TOPIC_LOC, payload.c_str(), true)) { // retained
    Serial.println("⚠️  Failed to publish location data!");
  } else {
    Serial.println("📡 Sent: " + payload);
  }
}

void publishBatteryStatus() {
  float voltage = ReadBatteryVoltage();
  int percent = BatteryPercent(voltage);

  String payload = "{\"battery\": " + String(voltage, 2) + ", \"batteryLevel\": " + String(percent) + "}";
  if (!mqttClient.publish(MQTT_TOPIC_BAT, payload.c_str(), true)) { // retained
    Serial.println("⚠️  Failed to publish battery status!");
  } else {
    Serial.println("Battery voltage: " + String(voltage, 2) + " V (" + String(percent) + "%)");
  }
}

void publishDeviceStatus(bool sleeping) {
  String payload = "{\"sleeping\": " + String(sleeping ? "true" : "false") + "}";
  if (!mqttClient.publish(MQTT_TOPIC_STATUS, payload.c_str(), true)) { // retained
    Serial.println("⚠️  Failed to publish device status!");
  } else {
    if (sleeping) {
      Serial.println("🔵 Device status: sleeping");
    } else {
      Serial.println("🟢 Device status: awake");
    }
  }

  mqttFlush(); // give time for the message to be sent before sleeping
}

void publishModemStatus() {
  String modemInfo = modem.getModemInfo();
  String signalQuality = String(modem.getSignalQuality());

  String payload = "{\"modemInfo\": \"" + modemInfo + "\", \"signalQuality\": " + signalQuality + "}";
  if (!mqttClient.publish(MQTT_TOPIC_MODEM, payload.c_str(), true)) { // retained
    Serial.println("⚠️  Failed to publish modem status!");
  } else {
    // Serial.println("Modem Info: " + modemInfo);
    Serial.println("Signal Quality: " + signalQuality);
  }
}

// Publish an alarm event to the MQTT topic (not retained, because we want to notify only when the event occurs)
void publishAlarmEvent() {
  String payload = "{\"event\":\"ALARM_TRIGGERED\",\"uptime_ms\":" + String(millis()) + "}";
  if (!mqttClient.publish(MQTT_TOPIC_ALARM, payload.c_str(), false)) { // Not retained, because we want to notify only when the event occurs
    Serial.println("⚠️  Failed to publish alarm event!");
  } else {
    mqttFlush();
    Serial.println("🚨 Alarm event δημοσιεύτηκε: " + String(MQTT_TOPIC_ALARM));
  }
}

// Publish the current device state (DISARMED, ARMED, ALARM) to the MQTT topic
void publishStateTopic() {
  if (!mqttClient.publish(MQTT_TOPIC_STATE, stateNameOf(rtcDeviceState), true)) { // retained
    Serial.println("⚠️  Failed to publish state topic!");
  } else {
    mqttFlush();
    Serial.println("State topic ενημερώθηκε: " + String(MQTT_TOPIC_STATE) + " = " + String(stateNameOf(rtcDeviceState)));
  }
}

// Read battery voltage
float ReadBatteryVoltage() {
  analogSetAttenuation(ADC_ATTEN);
  analogReadResolution(ADC_RES);

  uint32_t raw_mv = analogReadMilliVolts(BOARD_BAT_ADC_PIN);  // mV
  float voltage = (raw_mv / 1000.0) * VOLTAGE_DIVIDER; // convert to volts

  // sanity check
  if (voltage < 2.5 || voltage > 5.0) return 0;
  return voltage;
}

// Convert voltage to percentage
int BatteryPercent(float voltage) {
  if (voltage <= 3.4) return 0;
  if (voltage >= 4.2) return 100;
  return (int)(((voltage - 3.4) / (4.2 - 3.4)) * 100);
}

// Added void mqttFlush() after publish, because on a cellular connection (via modem/AT),
// packet transmission has high latency and sleepNow() would immediately
// proceed to gprsDisconnect() before the message had actually finished sending.

// Flush MQTT messages for a specified duration (default 500 ms)
void mqttFlush(uint32_t ms) {
  uint32_t start = millis();
  while (millis() - start < ms) {
      mqttClient.loop();
      delay(10);
  }
}
