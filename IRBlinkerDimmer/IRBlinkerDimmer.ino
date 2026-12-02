// Multi-brightness 38 kHz IR beacon, for ESP32 (Arduino core).
//
// The blinker circuit has three brightness branches, each switched by its own
// GPIO (only one is ever on). Every cycle sends the same short burst pattern at
// each level, brightest first, in fixed time slots:
//
//   |<- slot 1: bright ->|<- slot 2 ->|<- slot 3: dim ->|<-------- idle -------->|
//    4 x (417 us on / 417 us off), then a gap, per slot      15 ms
//   |<----------------------------- 30 ms cycle (~33 Hz) ----------------------->|
//
// IRSeekerWiFi measures each slot separately and steers by the slot in which
// the FEWEST of its receivers were activated: up close the bright slots flood
// the whole ring, the dim one only reaches the receivers facing the beacon.
// The timing constants below MUST match IRSeekerWiFi.
//
// Efficiency vs. the old IRBlinker (continuous 417/417 us pattern):
//   - The LED is driven only 3 x 1.67 ms per 30 ms cycle (~17 % of the time
//     instead of ~50 %), so about 1/3 of the LED energy.
//   - The 15 ms idle uses delay(), letting the CPU sit idle instead of spinning.
//   - CPU at 80 MHz, radios never started. LEDC makes the carrier in hardware.
//
// TEST_STEP_HZ > 0 replaces all this with the visible-LED test: each level held
// steady HIGH in turn, stepping at that rate (e.g. 3).

#include <Arduino.h>

// Brightness branch pins, BRIGHTEST FIRST. Reorder if your circuit differs: the
// seeker assumes slot 1 is the brightest (it's what it triggers on).
const uint8_t  LEVEL_PINS[]    = {33, 32, 27};
const size_t   NUM_LEVELS      = sizeof(LEVEL_PINS) / sizeof(LEVEL_PINS[0]);

// Protocol (must match IRSeekerWiFi)
const uint32_t CARRIER_HZ      = 38000;
const uint32_t BURST_US        = 417;    // carrier on, then off, per burst
const uint32_t BURSTS_PER_SLOT = 4;
const uint32_t SLOT_PERIOD_US  = 5000;   // slot start to slot start
const uint32_t IDLE_MS         = 15;     // silence after the last slot (seeker needs >= 8 ms)

const float    TEST_STEP_HZ    = 0;      // 0 = beacon; e.g. 3 = visible red-LED level test

const uint8_t  RES_BITS        = 8;
const uint32_t DUTY_ON         = 1u << (RES_BITS - 1);  // 50 %

// One LEDC channel per pin, all at 38 kHz; a level's carrier is on while its duty is DUTY_ON.
inline void carrier(size_t level, bool on) { ledcWrite(level, on ? DUTY_ON : 0); }

void allOff() { for (size_t L = 0; L < NUM_LEVELS; L++) carrier(L, false); }

void sendSlot(size_t level) {
  uint32_t start = micros();
  for (uint32_t b = 0; b < BURSTS_PER_SLOT; b++) {
    carrier(level, true);
    delayMicroseconds(BURST_US);
    carrier(level, false);
    delayMicroseconds(BURST_US);
  }
  // pad to the slot period from the slot's own start, so timing doesn't drift
  uint32_t used = micros() - start;
  if (used < SLOT_PERIOD_US) delayMicroseconds(SLOT_PERIOD_US - used);
}

void setup() {
  setCpuFrequencyMhz(80);   // LEDC timing is unaffected
  Serial.begin(115200);

  for (size_t L = 0; L < NUM_LEVELS; L++) {
    pinMode(LEVEL_PINS[L], OUTPUT);
    digitalWrite(LEVEL_PINS[L], LOW);
    if (TEST_STEP_HZ <= 0) {
      ledcSetup(L, CARRIER_HZ, RES_BITS);
      ledcAttachPin(LEVEL_PINS[L], L);
      ledcWrite(L, 0);
    }
  }

  delay(300);
  if (TEST_STEP_HZ > 0)
    Serial.printf("\nIR dimmer TEST: stepping %u levels at %.1f Hz (steady HIGH)\n",
                  (unsigned)NUM_LEVELS, TEST_STEP_HZ);
  else
    Serial.printf("\nIR dimmer beacon: %u levels, %u bursts/slot, %u us slots, %u ms idle\n",
                  (unsigned)NUM_LEVELS, (unsigned)BURSTS_PER_SLOT, (unsigned)SLOT_PERIOD_US,
                  (unsigned)IDLE_MS);
}

void loop() {
  if (TEST_STEP_HZ > 0) {
    static size_t level = 0;
    for (size_t L = 0; L < NUM_LEVELS; L++) digitalWrite(LEVEL_PINS[L], L == level ? HIGH : LOW);
    Serial.printf("level %u  (GPIO %u)\n", (unsigned)(level + 1), LEVEL_PINS[level]);
    delay((uint32_t)(1000.0f / TEST_STEP_HZ));
    level = (level + 1) % NUM_LEVELS;
    return;
  }

  for (size_t L = 0; L < NUM_LEVELS; L++) sendSlot(L);
  allOff();
  delay(IDLE_MS);
}
