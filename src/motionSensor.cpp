#include "motionSensor.h"
#include "settings.h"
#include "watchdog.h"
#include "driver/rtc_io.h"

#ifdef USE_MPU6050
#include <Wire.h>
#endif

// The ISR only counts events, everything else happens in normal code
static portMUX_TYPE motionMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint16_t motionCountISR = 0;
static volatile unsigned long lastMotionISR = 0;

// Consensus filter while tracking
static unsigned long motionWindowStart = 0;
static int motionEventsInWindow = 0;

// ==================================================================
// MPU6050 helpers (kept for the final version of the project)
// ==================================================================
#ifdef USE_MPU6050
static void writeMPU(uint8_t reg, uint8_t data) {
  Wire.beginTransmission(0x68);
  Wire.write(reg);
  Wire.write(data);
  Wire.endTransmission();
}

static uint8_t readMPU(uint8_t reg) {
  Wire.beginTransmission(0x68);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)0x68, (uint8_t)1);
  if (Wire.available()) return Wire.read();
  return 0;
}

static void setupMPUMotionInterrupt() {
  writeMPU(0x6B, 0x00);   // PWR_MGMT_1: exit sleep, internal 8MHz osc
  delay(10);
  writeMPU(0x6C, 0x07);   // PWR_MGMT_2: gyro OFF, accel only
  writeMPU(0x1C, 0x00);   // ACCEL_CONFIG: ±2g
  writeMPU(0x1F, 35);     // MOT_THR (~70mg) - tune empirically
  writeMPU(0x20, 30);     // MOT_DUR (~30ms)
  writeMPU(0x69, 0x15);   // MOT_DETECT_CTRL
  writeMPU(0x37, 0x30);   // INT_PIN_CFG: active-high, push-pull, latch, clear-on-read
  writeMPU(0x6C, 0x87);   // gyro standby | LP_WAKE_CTRL=20Hz
  writeMPU(0x6B, 0x20);   // PWR_MGMT_1: CYCLE=1
  delay(100);
  writeMPU(0x38, 0x40);   // INT_ENABLE: motion interrupt (enabled last)
  readMPU(0x3A);          // clear any pending interrupt
  pinMode(MOTION_INT_PIN, INPUT);
}
#endif

// ==================================================================
// Setup / interrupt
// ==================================================================
void setupMotionSensor() {
#ifdef USE_MPU6050
  Wire.begin(21, 22); // SDA, SCL
  setupMPUMotionInterrupt();
#endif
#ifdef USE_SW420
  pinMode(SW420_PIN, INPUT);  // the module drives the line itself, no pull-up
#endif
}

static void IRAM_ATTR onMotionISR() {
  unsigned long now = millis();
  portENTER_CRITICAL_ISR(&motionMux);
  // lastMotionISR == 0: don't drop the first event right after boot
  if (lastMotionISR == 0 || now - lastMotionISR > MOTION_DEBOUNCE_MS) {
    motionCountISR++;
    lastMotionISR = now;
  }
  portEXIT_CRITICAL_ISR(&motionMux);
}

void attachMotionInterrupt() {
  attachInterrupt(digitalPinToInterrupt(WAKE_PIN), onMotionISR, RISING);
}

void detachMotionInterrupt() {
  detachInterrupt(digitalPinToInterrupt(WAKE_PIN));
}

uint16_t takeMotionEvents() {
  portENTER_CRITICAL(&motionMux);
  uint16_t c = motionCountISR;
  motionCountISR = 0;
  portEXIT_CRITICAL(&motionMux);

#if defined(USE_MPU6050) && !defined(USE_SW420)
  // MPU INT is latched: clear it, otherwise no new edge -> no new interrupts.
  // Also clear if the pin is HIGH but the ISR debounced the edge away.
  if (c > 0 || digitalRead(WAKE_PIN) == HIGH) readMPU(0x3A);
#endif
  return c;
}

// ==================================================================
// Filtering
// ==================================================================
bool verifyMotionAfterWake() {
  int count = 1 + takeMotionEvents();  // +1 = the pulse that woke us
  while (millis() < WAKE_VERIFY_WINDOW_MS) {
    feedWatchdog();
    count += takeMotionEvents();
    if (count >= WAKE_VERIFY_COUNT) {
      Serial.printf("Motion verified (%d/%d)\n", count, WAKE_VERIFY_COUNT);
      return true;
    }
    delay(50);
  }
  Serial.printf("Only %d/%d motion events -> isolated bump\n", count, WAKE_VERIFY_COUNT);
  return false;
}

void resetMotionFilter() {
  motionEventsInWindow = 0;
}

bool processMotionEvent(unsigned long now) {
  if (now - motionWindowStart > MOTION_WINDOW_MS) {
    motionEventsInWindow = 1;
  } else {
    motionEventsInWindow++;
  }
  motionWindowStart = now;

  if (motionEventsInWindow == MOTION_CONSENSUS_COUNT) {
    Serial.println("Motion confirmed (consensus) - vehicle is moving.");
  }
  if (motionEventsInWindow >= MOTION_CONSENSUS_COUNT) return true;
  Serial.printf("Motion event (%d/%d) - waiting for consensus.\n",
                motionEventsInWindow, MOTION_CONSENSUS_COUNT);
  return false;
}

// ==================================================================
// Deep sleep wake
// ==================================================================
void armMotionWake() {
  gpio_num_t pin = static_cast<gpio_num_t>(WAKE_PIN);

#if defined(USE_MPU6050) && !defined(USE_SW420)
  for (int i = 0; i < 5 && digitalRead(WAKE_PIN) == HIGH; i++) {
    readMPU(0x3A);  // clear latched INT
    delay(50);
  }
#else
  // SW-420: wait for the output to return to idle (LOW), max 2 s
  unsigned long t0 = millis();
  while (digitalRead(WAKE_PIN) == HIGH && millis() - t0 < 2000) delay(10);
#endif

  if (digitalRead(WAKE_PIN) == HIGH) {
    Serial.println("WARNING: motion pin still HIGH -> may wake immediately (check sensor/wiring)");
  }

  esp_sleep_enable_ext1_wakeup(1ULL << WAKE_PIN, ESP_EXT1_WAKEUP_ANY_HIGH);
  rtc_gpio_pullup_dis(pin);
  rtc_gpio_pulldown_en(pin);  // pinMode() pulls don't apply in deep sleep
}
