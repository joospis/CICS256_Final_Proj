// TSSP4038 relative signal-strength test, for ESP32 (Arduino core).
//
// Test emitter: Apple/iPod IR remote with PLAY held down. The remote speaks
// NEC at 38 kHz: one ~67 ms frame on the first press, then a short "repeat"
// frame (9 ms burst, 2.25 ms gap, 0.56 ms burst) every ~108 ms while held.
//
// The TSSP4038 output is active LOW while it receives the carrier, and the
// LOW time shrinks as the signal gets weaker (the output starts later, ends
// sooner, and drops pulses). Total LOW time per frame = that sensor's strength.
//
// The sensors are only ~1 inch apart, so the real difference between them is
// tiny and easily buried by noise and by small sensitivity differences
// between parts. To pull it out:
//   1. All sensors are latched in the SAME register read, so every sample
//      compares them at the identical instant (no digitalRead skew).
//   2. Each frame is turned into a normalized difference
//      d = (S1 - S2) / (S1 + S2), which cancels changes in the remote's
//      overall brightness/distance from frame to frame.
//   3. d is averaged over a rolling window of the last ROLLING_FRAMES frames,
//      and the standard error of that average says whether the difference
//      is real or just noise.
//   4. A calibration step removes the fixed sensitivity mismatch between
//      the two sensors (stored in flash, survives reboots).
//
// Serial commands (type in the monitor and press Enter):
//   c  calibrate: hold the remote dead-center / equidistant to both sensors,
//      then send 'c'. It averages CAL_FRAMES frames and equalizes the sensors.
//   r  reset calibration to 1.0 / 1.0
//
// Wiring (each sensor): Vs -> 3.3 V, GND -> GND, OUT -> GPIO.
// Vishay recommends 100 ohm in series with Vs + 0.1 uF from Vs to GND.

#include <Arduino.h>
#include <Preferences.h>
#include "soc/gpio_reg.h"
#include "soc/soc.h"

const uint8_t  SENSOR_PINS[]   = {32, 33};   // sensor 1, sensor 2
const size_t   NUM_SENSORS     = sizeof(SENSOR_PINS) / sizeof(SENSOR_PINS[0]);

const uint32_t WAIT_MS         = 300;     // no frame for this long -> "no signal"
const uint32_t QUIET_US        = 6000;    // all HIGH this long = frame over (NEC gaps are <= 4.5 ms)
const uint32_t MAX_FRAME_US    = 100000;  // safety cap on one frame
const float    MIN_FRAME_US    = 200.0f;  // frames weaker than this on both sensors are ignored

const size_t   ROLLING_FRAMES  = 20;      // ~2 s of frames in the rolling average
const size_t   MIN_FRAMES      = 5;       // need this many before calling a winner
const float    CONFIDENCE_Z    = 2.0f;    // |mean| must be this many standard errors from 0
const size_t   CAL_FRAMES      = 40;      // frames averaged during calibration

// ---------------------------------------------------------------------------

Preferences prefs;
float gain[NUM_SENSORS];                  // per-sensor calibration multiplier

// Rolling window (ring buffer) of per-frame values.
float  diffHist[ROLLING_FRAMES];                  // normalized difference d per frame
float  rawHist[ROLLING_FRAMES][NUM_SENSORS];      // calibrated LOW time per frame (for display)
size_t histCount = 0;
size_t histHead  = 0;

void clearHistory() {
  histCount = 0;
  histHead = 0;
}

// Calibration accumulation.
bool   calibrating = false;
size_t calCount    = 0;
double calSum[NUM_SENSORS];

// Fast GPIO: which input register and bit each sensor lives in.
uint8_t  sensorReg[NUM_SENSORS];          // 0 = GPIO_IN_REG (0-31), 1 = GPIO_IN1_REG (32-39)
uint32_t sensorMask[NUM_SENSORS];

// Read every sensor at the same instant. Bit i of the result = sensor i is LOW.
inline uint32_t readLowBits() {
  uint32_t in[2] = { REG_READ(GPIO_IN_REG), REG_READ(GPIO_IN1_REG) };
  uint32_t bits = 0;
  for (size_t i = 0; i < NUM_SENSORS; i++)
    if (!(in[sensorReg[i]] & sensorMask[i])) bits |= 1u << i;
  return bits;
}

// Wait for a frame to start on any sensor, then sample all sensors until the
// frame ends. Reject a missing quiet boundary (e.g. a stuck-LOW output).
bool measureFrame(float lowUs[]) {
  static bool needQuiet = false;
  uint32_t waitStart = millis();
  uint32_t lastActive = micros();
  while (true) {
    uint32_t bits = readLowBits();
    if (bits) {
      if (!needQuiet) break;
      lastActive = micros();
    } else if (micros() - lastActive >= QUIET_US) {
      needQuiet = false;
    }
    if (millis() - waitStart > WAIT_MS) return false;
  }

  uint32_t lowCount[NUM_SENSORS] = {0};
  uint32_t samples = 0;
  uint32_t start   = micros();
  uint32_t lastLow = start;
  uint32_t now     = start;

  while (now - lastLow < QUIET_US && now - start < MAX_FRAME_US) {
    uint32_t bits = readLowBits();
    for (size_t i = 0; i < NUM_SENSORS; i++) lowCount[i] += (bits >> i) & 1u;
    samples++;
    now = micros();
    if (bits) lastLow = now;
  }

  if (now - start >= MAX_FRAME_US) {
    needQuiet = true;
    return false;
  }

  float usPerSample = samples ? (float)(now - start) / samples : 0.0f;
  for (size_t i = 0; i < NUM_SENSORS; i++) lowUs[i] = lowCount[i] * usPerSample;
  return true;
}

void loadCalibration() {
  prefs.begin("irtest", true);
  for (size_t i = 0; i < NUM_SENSORS; i++) {
    char key[4] = {'g', char('0' + i), 0};
    gain[i] = prefs.getFloat(key, 1.0f);
  }
  prefs.end();
}

void saveCalibration() {
  prefs.begin("irtest", false);
  for (size_t i = 0; i < NUM_SENSORS; i++) {
    char key[4] = {'g', char('0' + i), 0};
    prefs.putFloat(key, gain[i]);
  }
  prefs.end();
}

void printGains() {
  Serial.print("Calibration gains:");
  for (size_t i = 0; i < NUM_SENSORS; i++) Serial.printf("  S%u=%.4f", (unsigned)(i + 1), gain[i]);
  Serial.println();
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'c' || c == 'C') {
      calibrating = true;
      calCount = 0;
      for (size_t i = 0; i < NUM_SENSORS; i++) calSum[i] = 0;
      Serial.printf(">> Calibrating: hold PLAY with the remote centered between the sensors (%u frames)...\n",
                    (unsigned)CAL_FRAMES);
    } else if (c == 'r' || c == 'R') {
      calibrating = false;
      for (size_t i = 0; i < NUM_SENSORS; i++) gain[i] = 1.0f;
      saveCalibration();
      clearHistory();
      Serial.println(">> Calibration reset.");
      printGains();
    }
  }
}

// Called with UNcalibrated LOW times while calibrating.
void calibrationStep(const float raw[]) {
  for (size_t i = 0; i < NUM_SENSORS; i++) calSum[i] += raw[i];
  calCount++;
  if (calCount % 10 == 0) Serial.printf(">> %u / %u\n", (unsigned)calCount, (unsigned)CAL_FRAMES);
  if (calCount < CAL_FRAMES) return;

  double overall = 0;
  for (size_t i = 0; i < NUM_SENSORS; i++) overall += calSum[i];
  overall /= NUM_SENSORS;

  bool ok = true;
  for (size_t i = 0; i < NUM_SENSORS; i++) if (calSum[i] <= 0) ok = false;

  if (ok) {
    for (size_t i = 0; i < NUM_SENSORS; i++) gain[i] = overall / calSum[i];
    saveCalibration();
    Serial.println(">> Calibration done and saved.");
  } else {
    Serial.println(">> Calibration FAILED: a sensor saw nothing. Check wiring / aim and retry.");
  }
  printGains();
  calibrating = false;
  clearHistory();
}

void setup() {
  Serial.begin(115200);
  for (size_t i = 0; i < NUM_SENSORS; i++) {
    pinMode(SENSOR_PINS[i], INPUT_PULLUP);    // TSSP has its own pull-up; this is harmless backup
    sensorReg[i]  = SENSOR_PINS[i] < 32 ? 0 : 1;
    sensorMask[i] = 1u << (SENSOR_PINS[i] % 32);
  }
  loadCalibration();
  delay(500);
  Serial.println("TSSP4038 strength test (hold PLAY on the remote): S1 = GPIO32, S2 = GPIO33");
  Serial.println("Send 'c' to calibrate (remote centered), 'r' to reset calibration.");
  printGains();
}

void loop() {
  handleSerial();

  float raw[NUM_SENSORS];
  if (!measureFrame(raw)) {
    clearHistory();
    if (!calibrating) Serial.println("no complete frame");
    return;
  }

  if (calibrating) {
    if (raw[0] + raw[1] >= MIN_FRAME_US) calibrationStep(raw);
    return;
  }

  float cal[NUM_SENSORS];
  float total = 0;
  for (size_t i = 0; i < NUM_SENSORS; i++) { cal[i] = raw[i] * gain[i]; total += cal[i]; }
  if (total < MIN_FRAME_US) return;           // too weak to trust, skip

  // Push this frame into the rolling window.
  diffHist[histHead] = (cal[0] - cal[1]) / (cal[0] + cal[1]);
  for (size_t i = 0; i < NUM_SENSORS; i++) rawHist[histHead][i] = cal[i];
  histHead = (histHead + 1) % ROLLING_FRAMES;
  if (histCount < ROLLING_FRAMES) histCount++;

  // Rolling mean + standard error of d (window is small; just recompute).
  float sumD = 0, avg[NUM_SENSORS] = {0};
  for (size_t k = 0; k < histCount; k++) {
    sumD  += diffHist[k];
    for (size_t i = 0; i < NUM_SENSORS; i++) avg[i] += rawHist[k][i];
  }
  float n    = (float)histCount;
  float mean = sumD / n;
  for (size_t i = 0; i < NUM_SENSORS; i++) avg[i] /= n;

  float sumSquaredError = 0;
  for (size_t k = 0; k < histCount; k++) {
    float error = diffHist[k] - mean;
    sumSquaredError += error * error;
  }
  float sem = histCount > 1 ? sqrtf(sumSquaredError / (n * (n - 1))) : 0.0f;
  float z = sem > 0 ? mean / sem : (mean == 0 ? 0 : copysignf(INFINITY, mean));

  // share: 1.00 = all on S1, 0.50 = equal, 0.00 = all on S2
  float share = 0.5f + 0.5f * mean;

  const char* verdict;
  if (histCount < MIN_FRAMES)        verdict = "collecting...";
  else if (fabsf(z) < CONFIDENCE_Z)  verdict = "about equal (not significant)";
  else if (mean > 0)                 verdict = "S1 stronger";
  else                               verdict = "S2 stronger";

  Serial.printf("S1: %6.0f us  S2: %6.0f us  | diff %+6.2f%% +/- %.2f%%  share %.3f  z %+5.1f  [%2u]  -> %s\n",
                avg[0], avg[1], mean * 100.0f, sem * 100.0f, share, z,
                (unsigned)histCount, verdict);
}
