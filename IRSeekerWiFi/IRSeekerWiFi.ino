// IR seeker: Wi-Fi controller + 8 x TSSP4038 ring, for ESP32 (Arduino core).
//
// Combines WiFiController (access point, web page, DRV8833 motors) with
// IRRingTest (heading from the receiver ring). The web page has:
//   - Manual / Seek mode. Seek turns the robot toward the IR source and drives at it.
//   - A compass showing the measured heading.
//   - A terminal mirroring the serial output. You can type the IRRingTest commands
//     there (or in the serial monitor): h b t c i g r x ?
//
// Connect to Wi-Fi "RobotCar" (password robot1234) and open http://192.168.4.1
//
// Cores: the IR sampling + seek controller run in loop() on core 1 (busy-polls the
// receivers); the web server runs in its own task on core 0 next to the Wi-Fi stack,
// so the page stays responsive while a frame is being measured.
//
// Calibration gains are shared with IRRingTest (same flash namespace), so a
// calibration done in either sketch is used by both.
//
// Emitter: IRBlinkerDimmer. Every cycle it sends the same short 38 kHz burst
// pattern at each of its brightness levels, brightest first, in fixed time slots:
//
//   |<-- slot 1 (bright) -->|<-- slot 2 -->|<-- slot 3 (dim) -->|<--- idle --->|
//     4 bursts, then a gap     same, dimmer   same, dimmest        15 ms
//
// The receiver measures every receiver's LOW time in each slot, then uses ONLY the
// slot in which the FEWEST receivers were activated (at least one). Up close the
// bright slots light up the whole ring through reflections; the dim slot only
// reaches the receivers that actually face the beacon, so that's the one that
// carries direction. Far away only the bright slot gets through and it's used.

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <math.h>
#include <stdarg.h>
#include "soc/gpio_reg.h"
#include "soc/soc.h"
#include "index_html.h"

// ===========================================================================
// Motors (same pins as WiFiController)
// ===========================================================================
const int PIN_IN1 = 18;  // Left motor  A
const int PIN_IN2 = 19;  // Left motor  B
const int PIN_IN3 = 22;  // Right motor A
const int PIN_IN4 = 23;  // Right motor B

// On the current robot the motors are on each other's driver pins (left wheel
// on IN3/IN4, right wheel on IN1/IN2) and the right wheel is wired reversed.
// SWAP_SIDES applies first; INVERT_* refer to the physical left/right wheel.
const bool SWAP_SIDES   = true;
const bool INVERT_LEFT  = false;
const bool INVERT_RIGHT = true;

const char *AP_SSID = "RobotCar";
const char *AP_PASS = "robot1234";

const unsigned long COMMAND_TIMEOUT_MS = 600;   // manual: stop if button presses stop arriving
const unsigned long CLIENT_TIMEOUT_MS  = 1000;  // seek: stop if the page stops polling

// ===========================================================================
// Seek controller
// heading h: 0 = straight ahead, + = source is to the right (clockwise),
// - = to the left. Range -180..180.
//   |h| <= dead zone     : drive straight at the drive-speed slider (dead zone set on the page)
//   |h| <= ARC_MAX_DEG   : drive forward on an arc; the inner wheel slows but
//                          never drops below MIN_PWM (so it can't stall and pivot)
//   |h| >  ARC_MAX_DEG   : turn in place at the turn-speed slider
// Anti-overshoot: readings taken while spinning lag and smear, so when a spin
// ends (target reached, or the sign of h flips = overshoot) the robot stops for
// SETTLE_MS with the motors BRAKED (not coasting, so inertia doesn't carry it on)
// and throws the old readings away before deciding again.
// An uncertain heading stops the robot instead of repeating the last command.
// ===========================================================================
const float    ARC_MAX_DEG     = 30.0f;
const float    ARC_INNER_MIN   = 0.5f;    // inner wheel at the edge of the arc zone = 50 % of the outer
const int      MIN_PWM         = 90;      // inner wheel on an arc never goes below this (N20 stalls)
const uint32_t SETTLE_MS       = 250;
const size_t   CONTROL_FRAMES  = 4;       // newest ~0.12 s only, so the heading doesn't lag the robot
const uint32_t SIGNAL_LOST_MS  = 400;     // no frame for this long = no signal
const float    STEER_MAX_UNCERT_DEG = 30.0f; // the CONTROL_FRAMES must agree this well to steer

// ===========================================================================
// Ring layout (from IRRingTest). 0 = robot front, increasing CLOCKWISE seen
// from above. R5 faces the front and R1 the back.
// ===========================================================================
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

// Beacon protocol: MUST match IRBlinkerDimmer
const size_t   NUM_LEVELS      = 3;      // brightness slots per cycle, brightest first
const uint32_t BEACON_BURST_US = 417;    // carrier on (and off) time of one burst
const uint32_t BURSTS_PER_SLOT = 4;
const uint32_t SLOT_PERIOD_US  = 5000;   // slot start to slot start
const uint32_t SLOT_ON_US      = BURSTS_PER_SLOT * BEACON_BURST_US;   // carrier-on time per slot

// Receiving
const uint32_t SLOT_EARLY_US   = 800;    // slot i window = [i*P - 800, (i+1)*P - 800) after the trigger
const uint32_t ARM_QUIET_US    = 8000;   // silence needed before a trigger (longer than any in-cycle gap)
const uint32_t WAIT_MS         = 100;    // one cycle is ~30 ms; nothing for this long = no signal
const float    ACTIVE_FRAC     = 0.3f;
static_assert(NUM_LEVELS == 3, "HeadingState::counts and the /poll JSON assume 3 levels");   // receiver "activated" in a slot if LOW >= 30 % of SLOT_ON_US

const size_t   ROLLING_FRAMES = 15;      // terminal heading/bars window (~0.45 s)
const size_t   MIN_FRAMES     = 3;
const float    MIN_CONFIDENCE = 0.05f;
const float    MAX_UNCERT_DEG = 15.0f;
const uint32_t LIVE_PRINT_MS  = 250;     // throttle live terminal lines

const size_t   TEST_FRAMES     = 20;
const uint32_t TEST_TIMEOUT_MS = 8000;
const float    PASS_ERR_DEG    = 22.5f;

const uint32_t CAL_MS   = 20000;
const float    GAIN_MIN = 0.33f;
const float    GAIN_MAX = 3.0f;

const uint32_t IDLE_MS       = 500;
const float    IDLE_MAX_LOW  = 0.01f;

const size_t   ROLL_CAP = 32;

static const char* DIR_NAMES[8] = {"front", "front-right", "right", "back-right",
                                   "back", "back-left", "left", "front-left"};

// ===========================================================================
// Shared state between cores
// ===========================================================================
WebServer server(80);
SemaphoreHandle_t motorMutex;
SemaphoreHandle_t logMutex;
QueueHandle_t keyQueue;               // first char of each command line ('\n' = bare Enter)
portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;

volatile bool seekMode = false;
volatile const char* seekAction = "off";   // what the seek controller is doing, for the page
// Set from the page sliders (defaults here)
volatile int   driveSpeed  = 185;   // forward speed, also manual Fwd/Back
volatile int   turnSpeed   = 170;   // in-place turn speed, also manual Left/Right
volatile float deadZoneDeg = 5.0f;  // |heading| below this = drive straight
volatile unsigned long lastCommandMs = 0;  // manual button heartbeat
volatile unsigned long lastClientMs  = 0;  // any page poll
int motorL = 0, motorR = 0;                // guarded by motorMutex
bool braked = false;                       // guarded by motorMutex
uint32_t bootId;

struct HeadingState {
  bool     valid;        // a frame has been seen since the last silence
  bool     good;         // the latest heading is steady enough to steer by
  uint32_t lastFrameMs;  // last frame of any quality
  uint32_t lastGoodMs;   // last steerable heading
  float    heading, uncert, conf, total;
  int      strongest;
  size_t   n;
  int      level;               // beacon slot used by the latest frame, 0 = brightest
  uint8_t  counts[3];           // receivers activated in each slot (NUM_LEVELS, declared below)
};
HeadingState hstate = {};  // guarded by stateMux

// Seek controller actions (declared up here for the Arduino prototype generator)
enum SeekAct { ACT_NONE, ACT_STRAIGHT, ACT_ARC, ACT_SPIN, ACT_SETTLE, ACT_UNSURE, ACT_LOST };

// --- Ring measurement types and state (from IRRingTest) ---
Preferences prefs;
float    gain[N];
float    cosA[N], sinA[N];
uint8_t  rxReg[N];
uint32_t rxMask[N];

enum FrameResult { FRAME_NONE, FRAME_WEAK, FRAME_OK };
enum Mode { MODE_PAUSED, MODE_HEADING, MODE_BARS };
Mode mode = MODE_HEADING;

struct Frame {
  float   s[N];                 // calibrated LOW time per receiver in the chosen slot, us
  float   total;
  float   x, y;                 // normalized direction vector
  int8_t  level;                // chosen slot, 0 = brightest
  uint8_t counts[NUM_LEVELS];   // receivers activated in each slot
};

struct Stats {
  size_t n;
  float  avgS[N];
  float  total;
  float  headingDeg, uncertDeg, confidence;
  int    strongest;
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

Rolling live;   // terminal display
Rolling ctl;    // seek controller

// ===========================================================================
// Log: everything printed goes to Serial and to a ring buffer the page reads
// ===========================================================================
const size_t LOG_SIZE = 16384;
char     logBuf[LOG_SIZE];
uint32_t logEnd = 0;   // total bytes ever written; buffer holds the last LOG_SIZE

void logWrite(const char* s, size_t len) {
  Serial.write((const uint8_t*)s, len);
  xSemaphoreTake(logMutex, portMAX_DELAY);
  for (size_t i = 0; i < len; i++) logBuf[(logEnd + i) % LOG_SIZE] = s[i];
  logEnd += len;
  xSemaphoreGive(logMutex);
}

void logf(const char* fmt, ...) {
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n > 0) logWrite(buf, min((size_t)n, sizeof(buf) - 1));
}

void logln(const char* s = "") { logf("%s\n", s); }

// ===========================================================================
// Motor control (DRV8833, 20 kHz LEDC PWM)
// ===========================================================================
const int PWM_FREQ = 20000;
const int PWM_BITS = 8;
const int PWM_PINS[4] = {PIN_IN1, PIN_IN2, PIN_IN3, PIN_IN4};

void setupPwm() {
  for (int ch = 0; ch < 4; ch++) {
    ledcSetup(ch, PWM_FREQ, PWM_BITS);
    ledcAttachPin(PWM_PINS[ch], ch);
    ledcWrite(ch, 0);
  }
}

void setMotor(int chA, int chB, int speed, bool invert) {
  if (invert) speed = -speed;
  speed = constrain(speed, -255, 255);
  ledcWrite(chA, speed > 0 ? speed : 0);
  ledcWrite(chB, speed < 0 ? -speed : 0);
}

void drive(int left, int right) {
  xSemaphoreTake(motorMutex, portMAX_DELAY);
  if (braked || left != motorL || right != motorR) {
    braked = false;
    const int lA = SWAP_SIDES ? 2 : 0, rA = SWAP_SIDES ? 0 : 2;   // LEDC channel pairs
    setMotor(lA, lA + 1, left,  INVERT_LEFT);
    setMotor(rA, rA + 1, right, INVERT_RIGHT);
    motorL = left;
    motorR = right;
  }
  xSemaphoreGive(motorMutex);
}

void stopMotors() { drive(0, 0); }

// DRV8833 brake: both inputs high shorts each motor, stopping it much faster than coasting.
void brakeMotors() {
  xSemaphoreTake(motorMutex, portMAX_DELAY);
  for (int ch = 0; ch < 4; ch++) ledcWrite(ch, 255);
  motorL = motorR = 0;
  braked = true;
  xSemaphoreGive(motorMutex);
}

void setSeek(bool on, const char* why) {
  if (seekMode == on) return;
  seekMode = on;
  stopMotors();
  logf(">> %s mode%s%s\n", on ? "SEEK" : "MANUAL", why ? " - " : "", why ? why : "");
}

// ===========================================================================
// Ring measurement (from IRRingTest)
// ===========================================================================

inline uint32_t readLowBits() {
  uint32_t in[2] = { REG_READ(GPIO_IN_REG), REG_READ(GPIO_IN1_REG) };
  uint32_t bits = 0;
  for (size_t i = 0; i < N; i++)
    if (!(in[rxReg[i]] & rxMask[i])) bits |= 1u << i;
  return bits;
}

// One beacon cycle: LOW time (raw us) of every receiver in every brightness slot.
// The trigger is the first LOW on any receiver after ARM_QUIET_US of silence, i.e.
// the start of the first slot anyone can see (normally the brightest).
bool measureFrame(float lowUs[][N]) {
  uint32_t t0 = millis();

  uint32_t quietStart = micros();
  while (true) {
    if (readLowBits()) quietStart = micros();
    else if (micros() - quietStart >= ARM_QUIET_US) break;
    if (millis() - t0 > WAIT_MS) return false;
  }
  while (!readLowBits()) {
    if (millis() - t0 > WAIT_MS) return false;
  }

  uint32_t lowCount[NUM_LEVELS][N] = {};
  uint32_t samples[NUM_LEVELS] = {};
  const uint32_t windowUs = NUM_LEVELS * SLOT_PERIOD_US - SLOT_EARLY_US;
  uint32_t start = micros(), t;
  while ((t = micros() - start) < windowUs) {
    uint32_t bits = readLowBits();
    size_t slot = min((size_t)((t + SLOT_EARLY_US) / SLOT_PERIOD_US), NUM_LEVELS - 1);
    for (size_t i = 0; i < N; i++) lowCount[slot][i] += (bits >> i) & 1u;
    samples[slot]++;
  }

  for (size_t L = 0; L < NUM_LEVELS; L++) {
    float slotUs = (L == 0) ? SLOT_PERIOD_US - SLOT_EARLY_US : SLOT_PERIOD_US;
    float usPerSample = samples[L] ? slotUs / samples[L] : 0.0f;
    for (size_t i = 0; i < N; i++) lowUs[L][i] = lowCount[L][i] * usPerSample;
  }
  return true;
}

// The slot with the fewest activated receivers (at least one); ties go to the
// dimmer slot. g = gains, or nullptr for raw. Returns -1 if nothing was activated.
int pickLevel(const float lowUs[][N], const float* g, uint8_t counts[]) {
  const float activeUs = ACTIVE_FRAC * SLOT_ON_US;
  int best = -1;
  uint8_t bestCount = 255;
  for (size_t L = 0; L < NUM_LEVELS; L++) {
    uint8_t c = 0;
    for (size_t i = 0; i < N; i++) c += lowUs[L][i] * (g ? g[i] : 1.0f) >= activeUs;
    counts[L] = c;
    if (c > 0 && c <= bestCount) { best = L; bestCount = c; }
  }
  return best;
}

FrameResult readFrame(Frame& f) {
  float raw[NUM_LEVELS][N];
  if (!measureFrame(raw)) return FRAME_NONE;

  f.level = pickLevel(raw, gain, f.counts);
  if (f.level < 0) return FRAME_WEAK;   // only glitches, no receiver properly activated

  f.total = 0;
  for (size_t i = 0; i < N; i++) { f.s[i] = raw[f.level][i] * gain[i]; f.total += f.s[i]; }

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

// ===========================================================================
// Command input: from the serial monitor and the web terminal
// ===========================================================================
void pushKey(char c) { xQueueSend(keyQueue, &c, 0); }

// Serial lines -> first non-space char of each line (or '\n' for a bare Enter)
void pollSerial() {
  static bool linePushed = false, lastWasCR = false;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' && lastWasCR) { lastWasCR = false; continue; }
    lastWasCR = (c == '\r');
    if (c == '\r' || c == '\n') {
      if (!linePushed) pushKey('\n');
      linePushed = false;
    } else if (c != ' ' && c != '\t' && !linePushed) {
      pushKey((char)tolower(c));
      linePushed = true;
    }
  }
}

void flushKeys() {
  pollSerial();
  xQueueReset(keyQueue);
}

char waitKey() {
  flushKeys();
  char c;
  while (true) {
    pollSerial();
    if (xQueueReceive(keyQueue, &c, pdMS_TO_TICKS(10)) == pdTRUE) return c;
  }
}

// ===========================================================================
// Calibration storage (shared with IRRingTest)
// ===========================================================================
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
  logf("Gains:");
  for (size_t i = 0; i < N; i++) logf("  %s=%.3f", RING[i].name, gain[i]);
  logln();
}

// ===========================================================================
// Tests (from IRRingTest). These block loop(), so seek is switched off first.
// ===========================================================================
bool runIdleCheck() {
  logln("\n=== Idle check: beacon OFF ===");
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
    logf("  %s (GPIO%2u): LOW %5.1f%%  %s\n", RING[i].name, RING[i].pin, frac * 100.0f,
         ok ? "OK" : (frac > 0.95f ? "FAIL - stuck LOW (wiring / no power / no pull-up?)"
                                   : "FAIL - noisy (ambient IR? floating input?)"));
  }
  logln(allOk ? "Idle check: PASS" : "Idle check: FAIL");
  return allOk;
}

void runGuidedTest() {
  struct Result { bool done, got; int strongest; float heading, err, uncert, conf; };
  static Result res[N];
  static Rolling r;
  r.window = TEST_FRAMES;

  logln("\n=== Guided ring test ===");
  logln("Stand ~1 m away, beacon at sensor height. For each receiver, aim straight at it");
  logln("from the direction it faces, then press Enter. (s = skip, q = quit)");

  for (size_t k = 0; k < N; k++) res[k] = {};

  for (size_t k = 0; k < N; k++) {
    logf("\n[%u/%u] Aim at %s (faces %.0f deg, %s). Enter > ",
         (unsigned)(k + 1), (unsigned)N, RING[k].name, RING[k].angleDeg, dirName(RING[k].angleDeg));
    char c = waitKey();
    if (c == 'q') { logln("quit"); break; }
    res[k].done = true;
    if (c == 's') { logln("skipped"); continue; }

    r.clear();
    uint32_t t0 = millis();
    while (r.count < TEST_FRAMES && millis() - t0 < TEST_TIMEOUT_MS) {
      Frame f;
      if (readFrame(f) == FRAME_OK) { r.push(f); logf("."); }
    }
    logln();

    if (r.count < MIN_FRAMES) {
      logln("  no signal - is the beacon on and aimed at the ring?");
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
    logf("  heading %+7.1f deg (err %+6.1f)  strongest %s  -> %s\n",
         st.headingDeg, res[k].err, RING[st.strongest].name, pass ? "PASS" : "FAIL");
  }

  logln("\n=== Guided test summary ===");
  logln("Recv  Expect   Measured    Error  +/-    Conf  Strongest  Result");
  size_t tested = 0, passed = 0;
  float sumAbs = 0, maxAbs = 0, sumErr = 0;
  for (size_t k = 0; k < N; k++) {
    if (!res[k].done) continue;
    if (!res[k].got) {
      logf("%-4s  %6.0f   %-8s                                 %s\n",
           RING[k].name, RING[k].angleDeg, "-", "NO DATA");
      continue;
    }
    bool pass = res[k].strongest == (int)k && fabsf(res[k].err) <= PASS_ERR_DEG;
    tested++;
    passed += pass;
    sumAbs += fabsf(res[k].err);
    sumErr += res[k].err;
    maxAbs = max(maxAbs, fabsf(res[k].err));
    logf("%-4s  %6.0f   %+8.1f  %+7.1f  %4.1f  %5.2f   %-9s  %s\n",
         RING[k].name, RING[k].angleDeg, res[k].heading, res[k].err, res[k].uncert,
         res[k].conf, RING[res[k].strongest].name, pass ? "PASS" : "FAIL");
  }

  if (tested) {
    logf("\nPassed %u / %u   mean |err| %.1f deg   max |err| %.1f deg   mean err %+.1f deg\n",
         (unsigned)passed, (unsigned)tested, sumAbs / tested, maxAbs, sumErr / tested);
    float bias = sumErr / tested;
    if (fabsf(bias) > PASS_ERR_DEG)
      logln("Hint: errors share a large offset -> the ring is rotated; shift angleDeg in RING[].");
    if (passed < tested)
      logln("Hint: if 'Strongest' is a different receiver than expected, check the wiring vs the "
            "pinout table, or the ring order/direction in RING[] (it may be counter-clockwise).");
    logln(passed == tested ? "Guided test: PASS" : "Guided test: FAIL");
  } else {
    logln("No receivers tested.");
  }
}

void runCalibration() {
  logln("\n=== Calibration ===");
  logf("With the beacon on, walk it in a slow, full circle around the ring at a constant\n"
       "distance (~1 m), aimed at the center, for %u s. (Or keep the beacon still and spin\n"
       "the robot in place.) Press Enter to start, q to cancel > ", (unsigned)(CAL_MS / 1000));
  if (waitKey() == 'q') { logln("cancelled"); return; }
  logln("GO");

  double sum[N] = {0};
  uint32_t frames = 0, t0 = millis(), lastPrint = 0;
  while (millis() - t0 < CAL_MS) {
    float raw[NUM_LEVELS][N];
    uint8_t counts[NUM_LEVELS];
    int L;
    if (measureFrame(raw) && (L = pickLevel(raw, nullptr, counts)) >= 0) {
      for (size_t i = 0; i < N; i++) sum[i] += raw[L][i];
      frames++;
    }
    uint32_t sec = (millis() - t0) / 1000;
    if (sec != lastPrint && sec % 2 == 0) {
      lastPrint = sec;
      logf("  %2u s  (%u frames)\n", (unsigned)sec, (unsigned)frames);
    }
  }

  bool ok = frames >= 20;
  for (size_t i = 0; i < N; i++) {
    if (sum[i] <= 0) {
      logf("  %s saw nothing - check wiring, or the sweep missed it.\n", RING[i].name);
      ok = false;
    }
  }
  if (!ok) { logln("Calibration FAILED - gains unchanged."); return; }

  double avg = 0;
  for (size_t i = 0; i < N; i++) avg += sum[i];
  avg /= N;

  for (size_t i = 0; i < N; i++) {
    float g = avg / sum[i];
    if (g < GAIN_MIN || g > GAIN_MAX)
      logf("  WARNING: %s gain %.2f is out of range [%.2f, %.2f] - receiver %s; clamped.\n",
           RING[i].name, g, GAIN_MIN, GAIN_MAX, g > 1 ? "weak/blocked" : "unusually strong");
    gain[i] = constrain(g, GAIN_MIN, GAIN_MAX);
  }
  saveGains();
  logf("Calibration done (%u frames), saved.\n", (unsigned)frames);
  printGains();
}

// ===========================================================================
// Live sensing + seek control (loop, core 1)
// ===========================================================================
bool silent = false;
uint32_t lastLivePrint = 0;

void publishHeading(bool valid, bool good, const Stats* st, const Frame* f) {
  uint32_t now = millis();
  portENTER_CRITICAL(&stateMux);
  hstate.valid = valid;
  hstate.good  = valid && good;
  if (valid) {
    hstate.lastFrameMs = now;
    if (good) hstate.lastGoodMs = now;
    hstate.heading   = st->headingDeg;
    hstate.uncert    = st->uncertDeg;
    hstate.conf      = st->confidence;
    hstate.total     = st->total;
    hstate.strongest = st->strongest;
    hstate.n         = st->n;
    hstate.level     = f->level;
    for (size_t L = 0; L < NUM_LEVELS; L++) hstate.counts[L] = f->counts[L];
  }
  portEXIT_CRITICAL(&stateMux);
}

// ---- Seek controller (core 1 only, except seekAction which the page reads) ----
const char* ACT_NAMES[] = {"idle", "straight", "arc", "turn in place", "settling",
                           "stopped - heading uncertain", "stopped - no signal"};
SeekAct  act = ACT_NONE;
int      spinSign = 0;            // +1 turning right, -1 left, 0 not spinning
uint32_t settleUntil = 0;

void setAct(SeekAct a, float h) {
  seekAction = ACT_NAMES[a];
  if (a == act) return;
  act = a;
  if (a == ACT_SETTLE || a == ACT_UNSURE || a == ACT_LOST) logf("seek: %s\n", ACT_NAMES[a]);
  else logf("seek: %s (heading %+.0f)\n", ACT_NAMES[a], h);
}

void seekReset() {
  act = ACT_NONE;
  spinSign = 0;
  settleUntil = 0;
  seekAction = seekMode ? "idle" : "off";
}

void startSettle(float h) {
  brakeMotors();
  spinSign = 0;
  settleUntil = millis() + SETTLE_MS;
  ctl.clear();                     // readings taken while turning are stale
  setAct(ACT_SETTLE, h);
}

// Turn toward the source, drive forward once roughly facing it.
void seekDrive(float h) {
  float a = fabsf(h);
  int   sign = h > 0 ? 1 : -1;     // +1 = source on the right
  int   base = driveSpeed;
  float dz   = constrain((float)deadZoneDeg, 0.0f, ARC_MAX_DEG - 5.0f);

  if (a > ARC_MAX_DEG) {
    // Overshot past the front. (Ignore sign flips near +/-180: with the source straight
    // behind, noise flips h between +179 and -179 and that isn't an overshoot.)
    if (spinSign && sign != spinSign && a < 90.0f) { startSettle(h); return; }
    if (spinSign && sign != spinSign) sign = spinSign;   // keep turning the same way
    int spin = turnSpeed;
    drive(sign * spin, -sign * spin);   // right: left wheel fwd, right wheel back
    spinSign = sign;
    setAct(ACT_SPIN, h);
    return;
  }

  if (spinSign) { startSettle(h); return; }   // just finished a turn: stop and re-measure

  if (a <= dz) {
    drive(base, base);
    setAct(ACT_STRAIGHT, h);
    return;
  }

  float k = (a - dz) / (ARC_MAX_DEG - dz);   // 0..1
  int inner = max(min(MIN_PWM, base), (int)(base * (1.0f - k * (1.0f - ARC_INNER_MIN))));
  if (sign > 0) drive(base, inner);   // source on the right -> slow the right wheel
  else          drive(inner, base);
  setAct(ACT_ARC, h);
}

void senseStep() {
  Frame f;
  FrameResult fr = readFrame(f);

  if (fr == FRAME_OK) {
    silent = false;
    live.push(f);
    ctl.push(f);
  } else if (fr == FRAME_NONE) {
    live.clear();
    ctl.clear();
    if (!silent && mode != MODE_PAUSED) { logln("no signal"); silent = true; }
  }

  // Controller
  Stats cs = ctl.stats();
  bool good = cs.n >= 2 && cs.confidence >= MIN_CONFIDENCE && cs.uncertDeg <= STEER_MAX_UNCERT_DEG;
  if (fr == FRAME_OK)        publishHeading(true, good, &cs, &f);
  else if (fr == FRAME_NONE) publishHeading(false, false, (const Stats*)nullptr, (const Frame*)nullptr);

  static bool wasSeek = false;
  if (seekMode != wasSeek) { wasSeek = seekMode; seekReset(); }
  if (seekMode) {
    if (settleUntil && (int32_t)(millis() - settleUntil) < 0) {
      // standing still, collecting fresh readings
    } else {
      settleUntil = 0;
      if (fr == FRAME_NONE)  { stopMotors(); spinSign = 0; setAct(ACT_LOST, 0); }
      else if (good)         seekDrive(cs.headingDeg);
      else if (fr == FRAME_OK && cs.n >= CONTROL_FRAMES) {
        brakeMotors(); spinSign = 0; setAct(ACT_UNSURE, cs.headingDeg);
      }
    }
  }

  // Terminal output
  if (fr != FRAME_OK || mode == MODE_PAUSED) return;
  Stats st = live.stats();
  if (st.n < MIN_FRAMES || millis() - lastLivePrint < LIVE_PRINT_MS) return;
  lastLivePrint = millis();

  if (mode == MODE_BARS) {
    char line[200];
    int p = 0;
    float mx = st.avgS[st.strongest];
    for (size_t i = 0; i < N; i++)
      p += snprintf(line + p, sizeof(line) - p, "%s %3.0f  ", RING[i].name,
                    mx > 0 ? 100.0f * st.avgS[i] / mx : 0.0f);
    logf("%s| strongest %s  lvl %d  act %u/%u/%u\n", line, RING[st.strongest].name,
         f.level + 1, f.counts[0], f.counts[1], f.counts[2]);
    return;
  }

  bool sure = st.confidence >= MIN_CONFIDENCE && st.uncertDeg <= MAX_UNCERT_DEG;
  logf("heading %+7.1f deg +/- %4.1f  conf %.2f  %-11s nearest %s  strongest %s  lvl %d  act %u/%u/%u%s\n",
       st.headingDeg, st.uncertDeg, st.confidence, dirName(st.headingDeg),
       RING[nearestReceiver(st.headingDeg)].name, RING[st.strongest].name,
       f.level + 1, f.counts[0], f.counts[1], f.counts[2], sure ? "" : "  (uncertain)");
}

void printHelp() {
  logln("\nCommands: h heading | b bars | t guided test | c calibrate | i idle check");
  logln("          g gains   | r reset gains | x pause | ? help");
}

// Blocking tests: make sure nothing is driving while they run
void beginBlockingTest() {
  setSeek(false, "running a test");
  stopMotors();
}

void handleKeys() {
  pollSerial();
  char c;
  while (xQueueReceive(keyQueue, &c, 0) == pdTRUE) {
    if (c == '\n') continue;
    switch (c) {
      case 'h': mode = MODE_HEADING; live.clear(); logln(">> live heading"); break;
      case 'b': mode = MODE_BARS;    live.clear(); logln(">> live bars");    break;
      case 'x': mode = MODE_PAUSED;  logln(">> paused (h / b to resume)");    break;
      case 't': beginBlockingTest(); runGuidedTest();  live.clear(); ctl.clear(); break;
      case 'c': beginBlockingTest(); runCalibration(); live.clear(); ctl.clear(); break;
      case 'i': beginBlockingTest(); runIdleCheck();   break;
      case 'g': printGains(); break;
      case 'r':
        for (size_t i = 0; i < N; i++) gain[i] = 1.0f;
        saveGains();
        logln(">> gains reset");
        printGains();
        break;
      case '?': printHelp(); break;
      default:  logf(">> unknown command '%c'\n", c); printHelp(); break;
    }
  }
}

// ===========================================================================
// Web page
// ===========================================================================

void appendJsonString(String& out, const char* s, size_t len) {
  out += '"';
  for (size_t i = 0; i < len; i++) {
    char c = s[i];
    switch (c) {
      case '"':  out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n";  break;
      case '\r': break;
      case '\t': out += "\\t";  break;
      default:
        if ((uint8_t)c < 0x20) { char b[8]; snprintf(b, sizeof(b), "\\u%04x", c); out += b; }
        else out += c;
    }
  }
  out += '"';
}

void handleRoot() { server.send_P(200, "text/html", INDEX_HTML); }

void handleCmd() {
  String d = server.arg("d");
  int s = server.hasArg("s") ? constrain(server.arg("s").toInt(), 0, 255) : 200;

  if (d != "s") setSeek(false, "manual drive");
  if (d == "f")      drive( s,  s);
  else if (d == "b") drive(-s, -s);
  else if (d == "l") drive(-s,  s);
  else if (d == "r") drive( s, -s);
  else               stopMotors();

  lastCommandMs = lastClientMs = millis();
  server.send(200, "text/plain", "ok");
}

void handleMode() {
  lastClientMs = millis();
  setSeek(server.arg("m") == "seek", "from web page");
  server.send(200, "text/plain", "ok");
}

// /set?drive=..&turn=..&dz=..  (any subset)
void handleSet() {
  if (server.hasArg("drive")) driveSpeed  = constrain(server.arg("drive").toInt(), 0, 255);
  if (server.hasArg("turn"))  turnSpeed   = constrain(server.arg("turn").toInt(), 0, 255);
  if (server.hasArg("dz"))    deadZoneDeg = constrain(server.arg("dz").toFloat(), 0.0f, ARC_MAX_DEG - 5.0f);
  server.send(200, "text/plain", "ok");
}

void handleTerm() {
  String c = server.arg("c");
  logf("> %s\n", c.c_str());
  c.trim();
  pushKey(c.length() ? (char)tolower(c[0]) : '\n');
  server.send(200, "text/plain", "ok");
}

void handlePoll() {
  lastClientMs = millis();
  const size_t CHUNK = 4096;

  uint32_t from = server.hasArg("from") ? (uint32_t)strtoul(server.arg("from").c_str(), nullptr, 10) : 0;
  static char chunk[CHUNK];
  size_t len;
  uint32_t end;
  xSemaphoreTake(logMutex, portMAX_DELAY);
  end = logEnd;
  if (from > end) from = 0;                               // robot rebooted since the page last read
  if (end - from > LOG_SIZE) from = end - LOG_SIZE;       // fell too far behind
  len = min((size_t)(end - from), CHUNK);
  for (size_t i = 0; i < len; i++) chunk[i] = logBuf[(from + i) % LOG_SIZE];
  xSemaphoreGive(logMutex);

  HeadingState hs;
  portENTER_CRITICAL(&stateMux);
  hs = hstate;
  portEXIT_CRITICAL(&stateMux);
  uint32_t now = millis();
  bool sig  = hs.valid && now - hs.lastFrameMs < SIGNAL_LOST_MS;
  bool good = sig && hs.good;
  long age  = hs.lastFrameMs ? (long)(now - hs.lastFrameMs) : -1;   // -1 = never seen

  int l, r;
  xSemaphoreTake(motorMutex, portMAX_DELAY);
  l = motorL; r = motorR;
  xSemaphoreGive(motorMutex);

  String out;
  out.reserve(len + 400);
  char buf[384];
  snprintf(buf, sizeof(buf),
           "{\"boot\":%u,\"next\":%u,\"more\":%s,\"seek\":%s,\"sig\":%s,\"good\":%s,\"age\":%ld,\"act\":\"%s\",\"h\":%.1f,\"u\":%.1f,"
           "\"cf\":%.2f,\"tot\":%.0f,\"st\":\"%s\",\"L\":%d,\"R\":%d,"
           "\"drv\":%d,\"trn\":%d,\"dz\":%.0f,\"lv\":%d,\"cn\":[%u,%u,%u],\"log\":",
           (unsigned)bootId, (unsigned)(from + len), (from + len < end) ? "true" : "false",
           seekMode ? "true" : "false", sig ? "true" : "false", good ? "true" : "false", age, (const char*)seekAction, hs.heading, hs.uncert, hs.conf,
           hs.total, hs.strongest >= 0 ? RING[hs.strongest].name : "-", l, r,
           (int)driveSpeed, (int)turnSpeed, (float)deadZoneDeg,
           hs.level + 1, hs.counts[0], hs.counts[1], hs.counts[2]);
  out += buf;
  appendJsonString(out, chunk, len);
  out += '}';
  server.send(200, "application/json", out);
}

void webTask(void*) {
  server.on("/", handleRoot);
  server.on("/cmd", handleCmd);
  server.on("/mode", handleMode);
  server.on("/set", handleSet);
  server.on("/term", handleTerm);
  server.on("/poll", handlePoll);
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();

  unsigned long lastStatus = 0;
  while (true) {
    server.handleClient();
    unsigned long now = millis();

    // Safety: manual mode stops when button presses stop arriving;
    // seek mode stops when the page stops polling.
    if (!seekMode) {
      int l, r;
      xSemaphoreTake(motorMutex, portMAX_DELAY);
      l = motorL; r = motorR;
      xSemaphoreGive(motorMutex);
      if ((l || r) && now - lastCommandMs > COMMAND_TIMEOUT_MS) stopMotors();
    } else if (now - lastClientMs > CLIENT_TIMEOUT_MS) {
      setSeek(false, "lost contact with the web page");
    }

    if (now - lastStatus > 30000) {
      lastStatus = now;
      Serial.printf("AP \"%s\" up, %d client(s) connected\n", AP_SSID, WiFi.softAPgetStationNum());
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// ===========================================================================
void setup() {
  Serial.begin(115200);
  motorMutex = xSemaphoreCreateMutex();
  logMutex   = xSemaphoreCreateMutex();
  keyQueue   = xQueueCreate(16, sizeof(char));
  bootId     = esp_random() & 0x7fffffff;

  setupPwm();
  stopMotors();

  for (size_t i = 0; i < N; i++) {
    pinMode(RING[i].pin, RING[i].pin >= 34 ? INPUT : INPUT_PULLUP);
    rxReg[i]  = RING[i].pin < 32 ? 0 : 1;
    rxMask[i] = 1u << (RING[i].pin % 32);
    cosA[i]   = cosf(RING[i].angleDeg * DEG_TO_RAD);
    sinA[i]   = sinf(RING[i].angleDeg * DEG_TO_RAD);
  }
  live.window = ROLLING_FRAMES;
  ctl.window  = CONTROL_FRAMES;
  loadGains();

  delay(500);
  logf("\nIR seeker boot. Reset reason: %d (1=power on, 15=brownout)\n", (int)esp_reset_reason());

  WiFi.persistent(false);
  WiFi.disconnect(true);
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);   // no modem power-save: avoids GPIO36/39 glitches and keeps latency low
  if (WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 4))
    logf("Access point \"%s\" up. Open http://%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
  else
    logln("ERROR: softAP failed to start");

  xTaskCreatePinnedToCore(webTask, "web", 8192, nullptr, 1, nullptr, 0);

  printGains();
  runIdleCheck();
  printHelp();
  logln(">> live heading   (seek mode is OFF until you press 'Seek IR' on the page)");
}

void loop() {
  handleKeys();
  senseStep();
}
