#include "BeaconRing.h"

#include <Arduino.h>
#include <Preferences.h>
#include <string.h>
#include "soc/gpio_reg.h"
#include "soc/soc.h"

namespace beacon {
namespace {

constexpr uint8_t SENSOR_PINS[SENSOR_COUNT] = {32, 33, 34, 35, 36, 39, 25, 26};
constexpr uint32_t QUIET_US = 6000;
constexpr uint32_t MAX_FRAME_US = 20000;  // includes final quiet interval
constexpr uint32_t STALE_MS = 200;
constexpr uint32_t REPORT_MS = 250;

Window window;
Calibration calibration;
Reading latest = {};
float gain[SENSOR_COUNT];
bool recording = false;
uint32_t lastFrameMs = 0;
bool seekingQuiet = false;
bool timingQuiet = false;
uint32_t highSinceUs = 0;
TaskHandle_t receiverTask;

void IRAM_ATTR onCarrierDetected() {
  BaseType_t wake = pdFALSE;
  vTaskNotifyGiveFromISR(receiverTask, &wake);
  if (wake) portYIELD_FROM_ISR();
}

// Read the two GPIO banks back to back, once per sample for all eight inputs.
uint32_t readLowBits() {
  uint32_t in[] = {REG_READ(GPIO_IN_REG), REG_READ(GPIO_IN1_REG)};
  uint32_t bits = 0;
  for (size_t i = 0; i < SENSOR_COUNT; ++i) {
    uint8_t pin = SENSOR_PINS[i];
    if (!(in[pin / 32] & (1u << (pin % 32)))) bits |= 1u << i;
  }
  return bits;
}

// The caller already observed the first LOW sample. Convert counts to time
// using the measured sampling rate over this burst, as in the two-sensor test.
bool measureFrame(uint32_t bits, float raw[]) {
  uint32_t count[SENSOR_COUNT] = {};
  uint32_t samples = 0;
  uint32_t start = micros();
  uint32_t lastLow = start;
  while (true) {
    uint32_t now = micros();
    uint32_t elapsed = now - start;
    if (elapsed >= MAX_FRAME_US) return false;
    if (bits) lastLow = now;
    else if (now - lastLow >= QUIET_US) {
      float usPerSample = static_cast<float>(elapsed) / samples;
      for (size_t i = 0; i < SENSOR_COUNT; ++i) raw[i] = count[i] * usPerSample;
      return true;
    }
    for (size_t i = 0; i < SENSOR_COUNT; ++i) count[i] += (bits >> i) & 1u;
    ++samples;
    bits = readLowBits();
  }
}

void loadGains() {
  for (float &g : gain) g = 1.0f;
  Preferences prefs;
  if (!prefs.begin("ir-ring", true)) return;
  float stored[SENSOR_COUNT];
  bool valid = prefs.getBytesLength("gains") == sizeof(stored) &&
               prefs.getBytes("gains", stored, sizeof(stored)) == sizeof(stored);
  prefs.end();
  if (!valid) return;
  for (float value : stored) if (!isfinite(value) || value <= 0) return;
  memcpy(gain, stored, sizeof(gain));
}

// A single NVS blob commits all eight gains together. Keep the working
// set intact if flash is unavailable or the write fails.
bool saveGains(const float values[]) {
  Preferences prefs;
  if (!prefs.begin("ir-ring", false)) return false;
  bool saved = prefs.putBytes("gains", values, sizeof(gain)) == sizeof(gain);
  prefs.end();
  if (saved) memcpy(gain, values, sizeof(gain));
  return saved;
}

void printGains() {
  Serial.print("Ring gains (sensors 0..7):");
  for (float value : gain) Serial.printf(" %.3f", value);
  Serial.println();
}

void handleSerial() {
  while (Serial.available()) {
    char cmd = Serial.read();
    if (cmd == 'c' || cmd == 'C') {
      clear();
      if (!recording) {
        recording = true;
        calibration.clear();
        Serial.println("Calibration started. Turn the robot slowly through 360 degrees with the beacon fixed, then send c.");
      } else {
        float values[SENSOR_COUNT];
        recording = false;
        if (!calibration.gains(values)) {
          Serial.printf("Calibration failed after %u bursts. Need at least %u bursts and a signal on all eight sensors. Send c to retry.\n",
                        (unsigned)calibration.count(), (unsigned)CAL_FRAMES);
        } else if (saveGains(values)) {
          Serial.println("Full-turn calibration saved.");
        } else {
          Serial.println("Calibration save failed. Previous gains retained.");
        }
        printGains();
      }
    } else if (cmd == 'r' || cmd == 'R') {
      recording = false;
      clear();
      float unity[SENSOR_COUNT];
      for (float &value : unity) value = 1.0f;
      Serial.println(saveGains(unity) ? "Calibration reset." : "Reset failed. Previous gains retained.");
      printGains();
    }
  }
}

void sampleRing() {
  uint32_t bits = readLowBits();
  if (seekingQuiet) {
    // A stuck LOW must not be chopped into a series of apparently good bursts.
    if (bits) timingQuiet = false;
    else if (!timingQuiet) {
      timingQuiet = true;
      highSinceUs = micros();
    } else if (micros() - highSinceUs >= QUIET_US) {
      seekingQuiet = false;
    }
    return;
  }
  if (!bits) return;

  float raw[SENSOR_COUNT];
  if (!measureFrame(bits, raw)) {
    clear();
    seekingQuiet = true;
    timingQuiet = false;
    return;
  }
  if (recording) calibration.add(raw);
  else {
    latest = window.push(raw, gain);
    lastFrameMs = millis();
  }
}

void report() {
  static uint32_t lastReportMs = 0;
  if (millis() - lastReportMs < REPORT_MS) return;
  lastReportMs = millis();
  if (recording) Serial.printf("Calibrating: %u bursts\n", (unsigned)calibration.count());
  else if (latest.clearDirection)
    Serial.printf("Heading %+.1f deg, confidence %.3f, total %.0f us\n",
                  latest.headingDeg, latest.confidence, latest.totalUs);
  else Serial.printf("No clear direction, confidence %.3f, total %.0f us\n", latest.confidence, latest.totalUs);
}

void expireOldFrame() {
  if (millis() - lastFrameMs >= STALE_MS && latest.totalUs > 0) clear();
}

}  // namespace

void begin() {
  receiverTask = xTaskGetCurrentTaskHandle();
  for (uint8_t pin : SENSOR_PINS) {
    pinMode(pin, INPUT);
    attachInterrupt(digitalPinToInterrupt(pin), onCarrierDetected, FALLING);
  }
  loadGains();
  Serial.println("IR ring: c starts/finishes full-turn calibration; r resets gains.");
  printGains();
}

void clear() {
  window.clear();
  latest = {};
}

const Reading &reading() {
  expireOldFrame();
  return latest;
}

void poll() {
  handleSerial();
  expireOldFrame();
  sampleRing();
  report();
}

bool calibrating() { return recording; }

void waitForInput() {
  // Wake promptly for sub-millisecond marks while still servicing commands,
  // signal expiry and stuck inputs even when the ring produces no edges.
  ulTaskNotifyTake(pdTRUE, 1);
}

}  // namespace beacon
