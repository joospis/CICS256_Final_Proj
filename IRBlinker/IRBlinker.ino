// 38 kHz IR beacon for ESP32. Each frame contains six 600 us carrier marks.
// The receiver's 6 ms quiet threshold groups them into one measurement.
//
// The LEDC (PWM) peripheral generates the 38 kHz carrier in hardware; the loop
// just switches it on and off. Output pin -> 470R..1k -> 2N2222 base.
// Emitter to GND. +9 V -> 56 ohm -> 3x TSAL6200 -> collector.

#include <Arduino.h>

const int      OUT_PIN    = 15;      // any output-capable GPIO (avoid 34-39, which are input-only)
const uint32_t CARRIER_HZ = 38000;   // TSSP4038 centre frequency
const uint8_t  RES_BITS   = 8;       // duty resolution: 0..255
const uint32_t DUTY_ON    = 1u << (RES_BITS - 1);  // 50 %
const uint8_t  MARKS_PER_FRAME = 6;
const uint32_t MARK_US         = 600;
const uint32_t SPACE_US        = 600;  // silence between marks in one frame
const uint32_t FRAME_GAP_MS    = 40;   // silence between frames

void setCarrier(uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(OUT_PIN, duty);
#else
  ledcWrite(0, duty);
#endif
}

void setup() {
  setCpuFrequencyMhz(80);            // saves power; LEDC timing is unaffected

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(OUT_PIN, CARRIER_HZ, RES_BITS);         // core 3.x API
#else
  ledcSetup(0, CARRIER_HZ, RES_BITS);                // core 2.x API
  ledcAttachPin(OUT_PIN, 0);
#endif

  setCarrier(0);
}

void loop() {
  for (uint8_t i = 0; i < MARKS_PER_FRAME; ++i) {
    setCarrier(DUTY_ON);
    delayMicroseconds(MARK_US);
    setCarrier(0);
    if (i + 1 < MARKS_PER_FRAME) delayMicroseconds(SPACE_US);
  }
  delay(FRAME_GAP_MS);
}
