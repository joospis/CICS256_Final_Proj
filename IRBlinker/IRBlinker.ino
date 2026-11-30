// 38 kHz IR beacon, pulsed at ~1.2 kHz, for ESP32 (Arduino core).
//
// The LEDC (PWM) peripheral generates the 38 kHz carrier in hardware; the loop
// just switches it on and off. Output pin -> 470R..1k -> 2N2222 base.
// Emitter to GND. +9 V -> 56 ohm -> 3x TSAL6200 -> collector.

#include <Arduino.h>

const int      OUT_PIN    = 15;      // any output-capable GPIO (avoid 34-39, which are input-only)
const uint32_t CARRIER_HZ = 38000;   // TSSP4038 centre frequency
const uint8_t  RES_BITS   = 8;       // duty resolution: 0..255
const uint32_t DUTY_ON    = 1u << (RES_BITS - 1);  // 50 %
const uint32_t BURST_US   = 417;     // carrier on  (set to 0 for a continuous carrier)
const uint32_t GAP_US     = 417;     // carrier off -> ~1.2 kHz pattern

void setup() {
  setCpuFrequencyMhz(80);            // saves power; LEDC timing is unaffected

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(OUT_PIN, CARRIER_HZ, RES_BITS);         // core 3.x API
  #define CARRIER(d) ledcWrite(OUT_PIN, (d))
#else
  ledcSetup(0, CARRIER_HZ, RES_BITS);                // core 2.x API
  ledcAttachPin(OUT_PIN, 0);
  #define CARRIER(d) ledcWrite(0, (d))
#endif

  CARRIER(BURST_US == 0 ? DUTY_ON : 0);
}

void loop() {
  if (BURST_US == 0) return;         // continuous carrier: nothing to do
  CARRIER(DUTY_ON);
  delay(BURST_US);// delayMicroseconds(BURST_US);
  CARRIER(0);
  delay(GAP_US); //delayMicroseconds(GAP_US);
}
