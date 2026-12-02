// 8 x TSSP4038 receiver ring: test suite, for ESP32 (Arduino core).
//
// Test emitter: Apple/iPod IR remote with PLAY held down (NEC, 38 kHz, one
// short repeat frame every ~108 ms while held).
//
// Method (same as IRSensorTest, see FOR_MAX.md):
//   - Each receiver's strength = total time its output is LOW during one frame.
//     All 8 are latched in the same register read so they're compared on the
//     identical instant.
//   - Strengths are multiplied by per-receiver calibration gains (in flash).
//   - Direction = weighted vector sum of the receivers' facing angles, after
//     subtracting the weakest receiver (the signal every receiver sees),
//     normalized per frame, averaged over a rolling window as (x, y).
//
// Serial commands (type a letter + Enter in the monitor):
//   h  live heading         (default)  heading, uncertainty, confidence, nearest receiver
//   b  live bars                       every receiver's strength as % of the strongest
//   t  guided test                     aim at R1..R8 in turn -> PASS/FAIL table
//   c  calibrate                       walk the remote in a circle -> equalize receivers
//   i  idle check                      remote OFF: finds stuck-LOW / floating receivers
//   g  show calibration gains
//   r  reset calibration gains to 1.0
//   x  pause live output
//   ?  help
//
// Pinout: see sensor-pinout-table.png in the project root.

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include "soc/gpio_reg.h"
#include "soc/soc.h"

// ---------------------------------------------------------------------------
// Ring layout. angleDeg = direction the receiver faces, 0 = robot front,
// increasing CLOCKWISE seen from above. R5 faces the front and R1 the back
// (found on the assembled robot). If the guided test ('t') shows the strongest
// receiver consistently off by a fixed amount, or mirrored, fix the angles here.
// ---------------------------------------------------------------------------
struct Receiver { const char* name; uint8_t pin; float angleDeg; };

const Receiver RING[] = {
  {"R1", 32, 180.0f},
  {"R2", 33, 225.0f},
  {"R3", 34, 270.0f},
  {"R4", 35, 315.0f},
  {"R5", 36,   0.0f},
  {"R6", 39,  45.0f},
  {"R7", 25,  90.0f},
  {"R8", 26, 135.0f},
};
const size_t N = sizeof(RING) / sizeof(RING[0]);

// Frame detection (matched to the NEC remote)
const uint32_t WAIT_MS        = 300;     // no frame for this long -> no signal
const uint32_t QUIET_US       = 6000;    // all HIGH this long = frame over (NEC gaps <= 4.5 ms)
const uint32_t MAX_FRAME_US   = 100000;  // safety cap on one frame
const float    MIN_TOTAL_US   = 300.0f;  // frames weaker than this (sum of all receivers) are ignored

// Live display
const size_t   ROLLING_FRAMES = 10;      // ~1 s window for live heading/bars
const size_t   MIN_FRAMES     = 3;       // frames needed before showing a heading
const float    MIN_CONFIDENCE = 0.05f;   // vector length below this = no clear direction
const float    MAX_UNCERT_DEG = 15.0f;   // heading uncertainty above this = uncertain

// Guided test
const size_t   TEST_FRAMES     = 20;     // frames averaged per receiver
const uint32_t TEST_TIMEOUT_MS = 8000;   // give up on a receiver after this long
const float    PASS_ERR_DEG    = 22.5f;  // half the receiver spacing

// Calibration
const uint32_t CAL_MS   = 20000;         // length of the calibration sweep
const float    GAIN_MIN = 0.33f;         // gains outside this range mean a weak/blocked receiver
const float    GAIN_MAX = 3.0f;

// Idle check
const uint32_t IDLE_MS       = 500;
const float    IDLE_MAX_LOW  = 0.01f;    // > 1 % LOW with no remote = problem

const size_t   ROLL_CAP = 32;            // capacity of the rolling buffer (>= TEST_FRAMES)

static const char* DIR_NAMES[8] = {"front", "front-right", "right", "back-right",
                                   "back", "back-left", "left", "front-left"};

// ---------------------------------------------------------------------------

Preferences prefs;
float    gain[N];
float    cosA[N], sinA[N];
uint8_t  rxReg[N];        // 0 = GPIO_IN_REG (0-31), 1 = GPIO_IN1_REG (32-39)
uint32_t rxMask[N];

enum FrameResult { FRAME_NONE, FRAME_WEAK, FRAME_OK };
enum Mode { MODE_PAUSED, MODE_HEADING, MODE_BARS };
Mode mode = MODE_HEADING;

struct Frame {
  float s[N];   // calibrated LOW time per receiver, us
  float total;
  float x, y;   // normalized direction vector for this frame
};

struct Stats {
  size_t n;
  float  avgS[N];
  float  total;
  float  headingDeg;     // -180..180, 0 = front, + = clockwise
  float  uncertDeg;      // approx. standard error of the heading
  float  confidence;     // length of the averaged unit-weighted vector, 0..1
  int    strongest;      // index of the receiver with the highest average strength
};

struct Rolling {
  Frame  buf[ROLL_CAP];
  size_t window = ROLLING_FRAMES;
  size_t count = 0, head = 0;

  void clear() { count = head = 0; }
  void push(const Frame& f) {
    buf[head] = f;
    head = (head + 1) % window;
    if (count < window) count++;
  }

  Stats stats() const {
    Stats st = {};
    st.n = count;
    st.strongest = -1;
    if (!count) return st;

    float sx = 0, sy = 0, sxx = 0, syy = 0;
    for (size_t k = 0; k < count; k++) {
      const Frame& f = buf[k];
      sx += f.x;  sxx += f.x * f.x;
      sy += f.y;  syy += f.y * f.y;
      st.total += f.total;
      for (size_t i = 0; i < N; i++) st.avgS[i] += f.s[i];
    }
    float n = (float)count;
    float mx = sx / n, my = sy / n;
    st.total /= n;
    for (size_t i = 0; i < N; i++) st.avgS[i] /= n;

    st.headingDeg = (float)(atan2f(my, mx) * RAD_TO_DEG);
    st.confidence = sqrtf(mx * mx + my * my);

    float varX = count > 1 ? max(0.0f, (sxx - n * mx * mx) / (n - 1)) : 0;
    float varY = count > 1 ? max(0.0f, (syy - n * my * my) / (n - 1)) : 0;
    float semR = sqrtf((varX + varY) / n);
    st.uncertDeg = st.confidence > 1e-4f ? min(180.0f, (float)(semR / st.confidence * RAD_TO_DEG)) : 180.0f;

    float best = -1;
    for (size_t i = 0; i < N; i++)
      if (st.avgS[i] > best) { best = st.avgS[i]; st.strongest = i; }
    return st;
  }
};

Rolling live;

// ---------------------------------------------------------------------------
// Low-level measurement
// ---------------------------------------------------------------------------

// Bit i set = receiver i is LOW (receiving), all read at the same instant.
inline uint32_t readLowBits() {
  uint32_t in[2] = { REG_READ(GPIO_IN_REG), REG_READ(GPIO_IN1_REG) };
  uint32_t bits = 0;
  for (size_t i = 0; i < N; i++)
    if (!(in[rxReg[i]] & rxMask[i])) bits |= 1u << i;
  return bits;
}

// Wait for a frame on any receiver, sample all until it ends. Raw (uncalibrated) us.
bool measureFrame(float lowUs[]) {
  uint32_t waitStart = millis();
  while (!readLowBits()) {
    if (millis() - waitStart > WAIT_MS) return false;
  }

  uint32_t lowCount[N] = {0};
  uint32_t samples = 0;
  uint32_t start = micros(), lastLow = start, now = start;

  while (now - lastLow < QUIET_US && now - start < MAX_FRAME_US) {
    uint32_t bits = readLowBits();
    for (size_t i = 0; i < N; i++) lowCount[i] += (bits >> i) & 1u;
    samples++;
    now = micros();
    if (bits) lastLow = now;
  }

  float usPerSample = samples ? (float)(now - start) / samples : 0.0f;
  for (size_t i = 0; i < N; i++) lowUs[i] = lowCount[i] * usPerSample;
  return true;
}

FrameResult readFrame(Frame& f) {
  float raw[N];
  if (!measureFrame(raw)) return FRAME_NONE;

  f.total = 0;
  for (size_t i = 0; i < N; i++) { f.s[i] = raw[i] * gain[i]; f.total += f.s[i]; }
  if (f.total < MIN_TOTAL_US) return FRAME_WEAK;

  // The TSSP outputs are on/off, so at short range or with reflections every
  // receiver sees nearly the same LOW time. That common part points nowhere
  // (8 evenly spaced unit vectors sum to zero) but it makes the normalized
  // vector tiny, so confidence reads ~0 even when the heading is right.
  // Subtract the weakest receiver first: the heading is unchanged, and the
  // vector length now measures how directional the *differences* are.
  float floorUs = f.s[0];
  for (size_t i = 1; i < N; i++) floorUs = min(floorUs, f.s[i]);
  float contrast = f.total - N * floorUs;

  f.x = f.y = 0;
  if (contrast > 1.0f) {   // all receivers identical -> this frame has no direction
    for (size_t i = 0; i < N; i++) {
      float w = (f.s[i] - floorUs) / contrast;
      f.x += w * cosA[i];
      f.y += w * sinA[i];
    }
  }
  return FRAME_OK;
}

float wrap180(float deg) {
  while (deg > 180.0f)   deg -= 360.0f;
  while (deg <= -180.0f) deg += 360.0f;
  return deg;
}

const char* dirName(float headingDeg) {
  int sector = (int)lroundf(wrap180(headingDeg) / 45.0f);
  return DIR_NAMES[(sector + 8) % 8];
}

int nearestReceiver(float headingDeg) {
  int best = 0;
  float bestErr = 999;
  for (size_t i = 0; i < N; i++) {
    float e = fabsf(wrap180(headingDeg - RING[i].angleDeg));
    if (e < bestErr) { bestErr = e; best = i; }
  }
  return best;
}

// ---------------------------------------------------------------------------
// Serial helpers
// ---------------------------------------------------------------------------

void drainSerial() {
  delay(30);
  while (Serial.available()) Serial.read();
}

// Blocks until a line is entered. Returns its first non-space char, or '\n' for a bare Enter.
char waitKey() {
  drainSerial();
  while (true) {
    while (!Serial.available()) delay(5);
    char c = Serial.read();
    if (c == ' ' || c == '\t') continue;
    drainSerial();
    return (c == '\r') ? '\n' : (char)tolower(c);
  }
}

// ---------------------------------------------------------------------------
// Calibration storage
// ---------------------------------------------------------------------------

void gainKey(size_t i, char* key) { key[0] = 'g'; key[1] = char('0' + i); key[2] = 0; }

void loadGains() {
  prefs.begin("irring", true);
  for (size_t i = 0; i < N; i++) { char k[4]; gainKey(i, k); gain[i] = prefs.getFloat(k, 1.0f); }
  prefs.end();
}

void saveGains() {
  prefs.begin("irring", false);
  for (size_t i = 0; i < N; i++) { char k[4]; gainKey(i, k); prefs.putFloat(k, gain[i]); }
  prefs.end();
}

void printGains() {
  Serial.print("Gains:");
  for (size_t i = 0; i < N; i++) Serial.printf("  %s=%.3f", RING[i].name, gain[i]);
  Serial.println();
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

// Remote OFF. Any receiver that reads LOW is floating, unpowered, or seeing
// ambient IR (sunlight, lamps).
bool runIdleCheck() {
  Serial.println("\n=== Idle check: do NOT press the remote ===");
  delay(300);

  uint32_t lowCount[N] = {0}, samples = 0;
  uint32_t start = millis();
  while (millis() - start < IDLE_MS) {
    uint32_t bits = readLowBits();
    for (size_t i = 0; i < N; i++) lowCount[i] += (bits >> i) & 1u;
    samples++;
  }

  bool allOk = true;
  for (size_t i = 0; i < N; i++) {
    float frac = samples ? (float)lowCount[i] / samples : 0;
    bool ok = frac <= IDLE_MAX_LOW;
    allOk &= ok;
    Serial.printf("  %s (GPIO%2u): LOW %5.1f%%  %s\n", RING[i].name, RING[i].pin, frac * 100.0f,
                  ok ? "OK" : (frac > 0.95f ? "FAIL - stuck LOW (wiring / no power / no pull-up?)"
                                            : "FAIL - noisy (ambient IR? floating input?)"));
  }
  Serial.println(allOk ? "Idle check: PASS" : "Idle check: FAIL");
  return allOk;
}

// Aim the remote at each receiver in turn; checks the strongest receiver and
// the computed heading against that receiver's configured angle.
void runGuidedTest() {
  struct Result { bool done, got; int strongest; float heading, err, uncert, conf; };
  static Result res[N];
  static Rolling r;
  r.window = TEST_FRAMES;

  Serial.println("\n=== Guided ring test ===");
  Serial.println("Stand ~1 m away, remote at sensor height. For each receiver, aim straight at it");
  Serial.println("from the direction it faces, hold PLAY, then press Enter. (s = skip, q = quit)");

  for (size_t k = 0; k < N; k++) res[k] = {};

  for (size_t k = 0; k < N; k++) {
    Serial.printf("\n[%u/%u] Aim at %s (faces %.0f deg, %s). Hold PLAY + Enter > ",
                  (unsigned)(k + 1), (unsigned)N, RING[k].name, RING[k].angleDeg, dirName(RING[k].angleDeg));
    char c = waitKey();
    if (c == 'q') { Serial.println("quit"); break; }
    res[k].done = true;
    if (c == 's') { Serial.println("skipped"); continue; }

    r.clear();
    uint32_t t0 = millis();
    while (r.count < TEST_FRAMES && millis() - t0 < TEST_TIMEOUT_MS) {
      Frame f;
      if (readFrame(f) == FRAME_OK) { r.push(f); Serial.print('.'); }
    }
    Serial.println();

    if (r.count < MIN_FRAMES) {
      Serial.println("  no signal - is PLAY held and the remote aimed at the ring?");
      continue;
    }

    Stats st = r.stats();
    res[k].got       = true;
    res[k].strongest = st.strongest;
    res[k].heading   = st.headingDeg;
    res[k].err       = wrap180(st.headingDeg - RING[k].angleDeg);
    res[k].uncert    = st.uncertDeg;
    res[k].conf      = st.confidence;

    bool pass = st.strongest == (int)k && fabsf(res[k].err) <= PASS_ERR_DEG;
    Serial.printf("  heading %+7.1f deg (err %+6.1f)  strongest %s  -> %s\n",
                  st.headingDeg, res[k].err, RING[st.strongest].name, pass ? "PASS" : "FAIL");
  }

  // Summary
  Serial.println("\n=== Guided test summary ===");
  Serial.println("Recv  Expect   Measured    Error  +/-    Conf  Strongest  Result");
  size_t tested = 0, passed = 0;
  float sumAbs = 0, maxAbs = 0, sumErr = 0;
  for (size_t k = 0; k < N; k++) {
    if (!res[k].done) continue;
    if (!res[k].got) {
      Serial.printf("%-4s  %6.0f   %-8s                                 %s\n",
                    RING[k].name, RING[k].angleDeg, "-", "NO DATA");
      continue;
    }
    bool pass = res[k].strongest == (int)k && fabsf(res[k].err) <= PASS_ERR_DEG;
    tested++;
    passed += pass;
    sumAbs += fabsf(res[k].err);
    sumErr += res[k].err;
    maxAbs = max(maxAbs, fabsf(res[k].err));
    Serial.printf("%-4s  %6.0f   %+8.1f  %+7.1f  %4.1f  %5.2f   %-9s  %s\n",
                  RING[k].name, RING[k].angleDeg, res[k].heading, res[k].err, res[k].uncert,
                  res[k].conf, RING[res[k].strongest].name, pass ? "PASS" : "FAIL");
  }

  if (tested) {
    Serial.printf("\nPassed %u / %u   mean |err| %.1f deg   max |err| %.1f deg   mean err %+.1f deg\n",
                  (unsigned)passed, (unsigned)tested, sumAbs / tested, maxAbs, sumErr / tested);
    float bias = sumErr / tested;
    if (fabsf(bias) > PASS_ERR_DEG)
      Serial.println("Hint: errors share a large offset -> the ring is rotated; shift angleDeg in RING[].");
    if (passed < tested)
      Serial.println("Hint: if 'Strongest' is a different receiver than expected, check the wiring vs the "
                     "pinout table, or the ring order/direction in RING[] (it may be counter-clockwise).");
    Serial.println(passed == tested ? "Guided test: PASS" : "Guided test: FAIL");
  } else {
    Serial.println("No receivers tested.");
  }
}

// Every receiver should see the same total signal if the remote circles the
// ring at a constant distance. gain[i] = average / receiver i.
void runCalibration() {
  Serial.println("\n=== Calibration ===");
  Serial.printf("Hold PLAY and walk the remote in a slow, full circle around the ring at a constant\n"
                "distance (~1 m), aimed at the center, for %u s. (Or keep the remote still and spin\n"
                "the robot in place.) Press Enter to start, q to cancel > ", (unsigned)(CAL_MS / 1000));
  if (waitKey() == 'q') { Serial.println("cancelled"); return; }
  Serial.println("GO");

  double sum[N] = {0};
  uint32_t frames = 0, t0 = millis(), lastPrint = 0;
  while (millis() - t0 < CAL_MS) {
    float raw[N];
    if (measureFrame(raw)) {
      for (size_t i = 0; i < N; i++) sum[i] += raw[i];
      frames++;
    }
    uint32_t sec = (millis() - t0) / 1000;
    if (sec != lastPrint && sec % 2 == 0) {
      lastPrint = sec;
      Serial.printf("  %2u s  (%u frames)\n", (unsigned)sec, (unsigned)frames);
    }
  }

  bool ok = frames >= 20;
  for (size_t i = 0; i < N; i++) {
    if (sum[i] <= 0) {
      Serial.printf("  %s saw nothing - check wiring, or the sweep missed it.\n", RING[i].name);
      ok = false;
    }
  }
  if (!ok) { Serial.println("Calibration FAILED - gains unchanged."); return; }

  double avg = 0;
  for (size_t i = 0; i < N; i++) avg += sum[i];
  avg /= N;

  for (size_t i = 0; i < N; i++) {
    float g = avg / sum[i];
    if (g < GAIN_MIN || g > GAIN_MAX)
      Serial.printf("  WARNING: %s gain %.2f is out of range [%.2f, %.2f] - receiver %s; clamped.\n",
                    RING[i].name, g, GAIN_MIN, GAIN_MAX, g > 1 ? "weak/blocked" : "unusually strong");
    gain[i] = constrain(g, GAIN_MIN, GAIN_MAX);
  }
  saveGains();
  Serial.printf("Calibration done (%u frames), saved.\n", (unsigned)frames);
  printGains();
}

// ---------------------------------------------------------------------------
// Live modes
// ---------------------------------------------------------------------------

bool silent = false;   // already printed "no signal" for this silence

void liveStep() {
  Frame f;
  FrameResult fr = readFrame(f);
  if (fr == FRAME_NONE) {
    live.clear();
    if (!silent) { Serial.println("no signal"); silent = true; }
    return;
  }
  if (fr == FRAME_WEAK) return;
  silent = false;
  live.push(f);

  Stats st = live.stats();
  if (st.n < MIN_FRAMES) return;

  if (mode == MODE_BARS) {
    float mx = st.avgS[st.strongest];
    for (size_t i = 0; i < N; i++)
      Serial.printf("%s %3.0f  ", RING[i].name, mx > 0 ? 100.0f * st.avgS[i] / mx : 0.0f);
    Serial.printf("| strongest %s  total %6.0f us\n", RING[st.strongest].name, st.total);
    return;
  }

  bool sure = st.confidence >= MIN_CONFIDENCE && st.uncertDeg <= MAX_UNCERT_DEG;
  Serial.printf("heading %+7.1f deg +/- %4.1f  conf %.2f  %-11s nearest %s  strongest %s  [%2u]%s\n",
                st.headingDeg, st.uncertDeg, st.confidence, dirName(st.headingDeg),
                RING[nearestReceiver(st.headingDeg)].name, RING[st.strongest].name,
                (unsigned)st.n, sure ? "" : "  (uncertain)");
}

void printHelp() {
  Serial.println("\nCommands: h heading | b bars | t guided test | c calibrate | i idle check");
  Serial.println("          g gains   | r reset gains | x pause | ? help");
}

void handleSerial() {
  if (!Serial.available()) return;
  char c = tolower(Serial.read());
  if (c == '\r' || c == '\n' || c == ' ') return;
  drainSerial();

  switch (c) {
    case 'h': mode = MODE_HEADING; live.clear(); Serial.println(">> live heading"); break;
    case 'b': mode = MODE_BARS;    live.clear(); Serial.println(">> live bars");    break;
    case 'x': mode = MODE_PAUSED;  Serial.println(">> paused (h / b to resume)");    break;
    case 't': runGuidedTest();  live.clear(); break;
    case 'c': runCalibration(); live.clear(); break;
    case 'i': runIdleCheck();   break;
    case 'g': printGains();     break;
    case 'r':
      for (size_t i = 0; i < N; i++) gain[i] = 1.0f;
      saveGains();
      Serial.println(">> gains reset");
      printGains();
      break;
    case '?': printHelp(); break;
    default:  Serial.printf(">> unknown command '%c'\n", c); printHelp(); break;
  }
}

// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);
  for (size_t i = 0; i < N; i++) {
    // GPIO 34-39 are input-only with no internal pull-up; the TSSP4038 drives its own.
    pinMode(RING[i].pin, RING[i].pin >= 34 ? INPUT : INPUT_PULLUP);
    rxReg[i]  = RING[i].pin < 32 ? 0 : 1;
    rxMask[i] = 1u << (RING[i].pin % 32);
    cosA[i]   = cosf(RING[i].angleDeg * DEG_TO_RAD);
    sinA[i]   = sinf(RING[i].angleDeg * DEG_TO_RAD);
  }
  live.window = ROLLING_FRAMES;
  loadGains();

  delay(500);
  Serial.println("\n8-receiver TSSP4038 ring test (iPod remote, hold PLAY)");
  printGains();
  runIdleCheck();
  printHelp();
  Serial.println(">> live heading");
}

void loop() {
  handleSerial();
  if (mode != MODE_PAUSED) liveStep();
  else delay(20);
}
