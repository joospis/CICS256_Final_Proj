// TSSP4038 receiver test: two receivers, Apple (NEC) IR remote as the source.
//
// Runs on the robot's ESP32. Each receiver output gets its own edge interrupt,
// the edges are timed, and every burst of edges is decoded as an NEC frame.
// Both receivers are decoded independently, so you can compare them side by side
// on the same button presses.
//
// Wiring (per receiver, TSSP4038 pins seen from the front/dome: 1 OUT, 2 GND, 3 VS):
//   VS  -> 100 ohm -> 3V3, with 0.1 uF from VS to GND   (power from 3V3, NOT 5 V:
//          the output has an internal pull-up to VS, so 5 V would reach the GPIO)
//   GND -> GND
//   OUT -> GPIO 32 (receiver A) or GPIO 33 (receiver B)
//
// Serial monitor at 115200. Keys:  s = print summary now,  r = reset counters,
//                                  v = toggle raw timing dump of bad frames.
//
// Note: the TSSP4038 is a presence sensor (no AGC), not a data receiver like the
// TSOP family. NEC bursts (>= 562 us, ~21 carrier cycles) are long enough for it,
// but its pulse widths are less exact, so the timing windows below are wide.

#include <Arduino.h>
#include "soc/gpio_reg.h"

// ---------------- settings ----------------
const uint8_t  RX_PINS[]       = {32, 33};
const char*    RX_NAMES[]      = {"A", "B"};
const int      NUM_RX          = 2;
const int      LED_PIN         = 2;        // on-board LED, flashes on every good frame
const uint32_t FRAME_GAP_US    = 12000;    // silence that ends a frame (longest NEC space inside a frame is 4.5 ms)
const uint32_t MATCH_WINDOW_US = 30000;    // A and B frames this close together count as "the same press"
const uint32_t SUMMARY_MS      = 5000;     // auto summary interval (only when something happened)

// NEC timing windows in microseconds (nominal value in comments)
#define IN(d, lo, hi) ((d) >= (lo) && (d) <= (hi))
const uint16_t LEAD_MARK_MIN  = 7000,  LEAD_MARK_MAX  = 11000;  // 9000
const uint16_t LEAD_SPACE_MIN = 3500,  LEAD_SPACE_MAX = 5500;   // 4500
const uint16_t REP_SPACE_MIN  = 1700,  REP_SPACE_MAX  = 2900;   // 2250 (repeat frame)
const uint16_t MARK_MIN       = 250,   MARK_MAX       = 1000;   // 562
const uint16_t SPACE0_MIN     = 250,   SPACE0_MAX     = 1000;   // 562
const uint16_t SPACE1_MIN     = 1200,  SPACE1_MAX     = 2300;   // 1687
const uint16_t NOISE_MARK_US  = 5000;  // a frame whose first mark is shorter than this is noise, not a remote

// ---------------- receiver state ----------------
const int RING    = 512;   // edges buffered between ISR and loop()
const int MAX_DUR = 80;    // a full NEC frame is 67 mark/space durations

enum Kind : uint8_t { K_NONE, K_DATA, K_REPEAT, K_BAD, K_NOISE };
struct Result { Kind kind; uint32_t value; char why[40]; };

struct Receiver {
  uint8_t pin;
  const char* name;

  // ISR -> loop ring buffer
  volatile uint32_t edgeT[RING];
  volatile uint8_t  edgeLvl[RING];
  volatile uint16_t head, tail;
  volatile uint32_t ringOverflows;

  // frame being assembled
  uint16_t dur[MAX_DUR];
  uint8_t  n;
  bool     inFrame;
  uint32_t frameStart, lastT;
  uint8_t  lastLevel;

  // last decode, for A/B matching
  Kind     lastKind;
  uint32_t lastValue, lastTime;
  bool     lastMatched;
  uint32_t lastData;       // last DATA value, so repeats can name the held key

  // stats
  uint32_t edges, frames, data, repeats, bad, noise, glitches;
  uint32_t sumLeadMark, sumLeadSpace, sumMark, sumSpace0, sumSpace1;
  uint32_t nLead, nMark, nSpace0, nSpace1;
  uint16_t keyCount[256];
};

Receiver rx[NUM_RX];
uint32_t bothCount = 0;
uint32_t statsResetMs = 0, lastSummaryMs = 0;
bool     activitySinceSummary = false;
bool     verbose = false;
uint32_t ledOffAt = 0;

// ---------------- ISR ----------------
static inline uint8_t IRAM_ATTR readPin(uint8_t pin) {
  return pin < 32 ? (REG_READ(GPIO_IN_REG) >> pin) & 1
                  : (REG_READ(GPIO_IN1_REG) >> (pin - 32)) & 1;
}

void IRAM_ATTR onEdge(void* arg) {
  Receiver* r = (Receiver*)arg;
  uint32_t t = micros();
  uint16_t h = r->head, next = (h + 1) % RING;
  if (next == r->tail) { r->ringOverflows++; return; }
  r->edgeT[h]   = t;
  r->edgeLvl[h] = readPin(r->pin);
  r->head = next;
}

// ---------------- Apple remote key names ----------------
// Apple remotes send NEC with address 0x87EE, then a command byte, then a remote ID
// byte (instead of the inverted command). The command's lowest bit varies between
// remotes, so it is ignored here. Names are best-effort; the raw byte is always shown.
const uint16_t APPLE_ADDR = 0x87EE;

const char* appleKey(uint8_t cmd) {
  switch (cmd >> 1) {
    case 0x01: return "Menu";
    case 0x02: return "Play/Pause";
    case 0x03: return "Right/Next";
    case 0x04: return "Left/Prev";
    case 0x05: return "Up/Vol+";
    case 0x06: return "Down/Vol-";
    case 0x2E: return "Center";
    case 0x2F: return "Play/Pause (alu)";
    default:   return "?";
  }
}

void printFrameValue(uint32_t v) {
  uint16_t addr = v & 0xFFFF;
  uint8_t  cmd  = (v >> 16) & 0xFF;
  uint8_t  b3   = (v >> 24) & 0xFF;
  if (addr == APPLE_ADDR) {
    Serial.printf("addr=0x%04X (Apple) cmd=0x%02X id=0x%02X  -> %s", addr, cmd, b3, appleKey(cmd));
  } else if ((uint8_t)~cmd == b3) {
    Serial.printf("addr=0x%04X cmd=0x%02X (standard NEC, not Apple)", addr, cmd);
  } else {
    Serial.printf("addr=0x%04X cmd=0x%02X b3=0x%02X (not Apple)", addr, cmd, b3);
  }
}

// ---------------- NEC decoder ----------------

Result decodeNEC(Receiver& r) {
  Result res = {K_BAD, 0, ""};
  const uint16_t* d = r.dur;
  uint8_t n = r.n;

  if (n < 3 || d[0] < NOISE_MARK_US) {
    res.kind = K_NOISE;
    snprintf(res.why, sizeof res.why, "%u durations, first mark %u us", n, n ? d[0] : 0);
    return res;
  }
  if (!IN(d[0], LEAD_MARK_MIN, LEAD_MARK_MAX)) {
    snprintf(res.why, sizeof res.why, "leader mark %u us", d[0]); return res;
  }
  if (IN(d[1], REP_SPACE_MIN, REP_SPACE_MAX) && IN(d[2], MARK_MIN, MARK_MAX)) {
    res.kind = K_REPEAT; return res;
  }
  if (!IN(d[1], LEAD_SPACE_MIN, LEAD_SPACE_MAX)) {
    snprintf(res.why, sizeof res.why, "leader space %u us", d[1]); return res;
  }
  if (n < 67) {
    snprintf(res.why, sizeof res.why, "frame cut short: %u of 32 bits", (n - 2) / 2); return res;
  }

  uint32_t v = 0, sM = 0, s0 = 0, s1 = 0, c0 = 0, c1 = 0;
  for (int i = 0; i < 32; i++) {
    uint16_t m = d[2 + 2 * i], s = d[3 + 2 * i];
    if (!IN(m, MARK_MIN, MARK_MAX)) { snprintf(res.why, sizeof res.why, "bit %d mark %u us", i, m); return res; }
    sM += m;
    if (IN(s, SPACE0_MIN, SPACE0_MAX))      { s0 += s; c0++; }
    else if (IN(s, SPACE1_MIN, SPACE1_MAX)) { s1 += s; c1++; v |= 1UL << i; }
    else { snprintf(res.why, sizeof res.why, "bit %d space %u us", i, s); return res; }
  }
  if (!IN(d[66], MARK_MIN, MARK_MAX)) { snprintf(res.why, sizeof res.why, "stop mark %u us", d[66]); return res; }

  // good frame: keep timing averages so the two receivers' pulse shapes can be compared
  r.sumLeadMark += d[0]; r.sumLeadSpace += d[1]; r.nLead++;
  r.sumMark += sM; r.nMark += 32;
  r.sumSpace0 += s0; r.nSpace0 += c0;
  r.sumSpace1 += s1; r.nSpace1 += c1;

  res.kind = K_DATA; res.value = v;
  return res;
}

// ---------------- frame handling ----------------
void endFrame(Receiver& r) {
  r.inFrame = false;
  r.frames++;
  activitySinceSummary = true;

  Result res = decodeNEC(r);

  switch (res.kind) {
    case K_NOISE:
      r.noise++;
      if (verbose) Serial.printf("[%s] noise (%s)\n", r.name, res.why);
      return;
    case K_BAD:
      r.bad++;
      Serial.printf("[%s] BAD    %s  (%u durations)\n", r.name, res.why, r.n);
      if (verbose) {
        Serial.print("       raw us (mark,space,...):");
        for (int i = 0; i < r.n; i++) Serial.printf(" %u", r.dur[i]);
        Serial.println();
      }
      return;
    case K_DATA:
      r.data++;
      r.lastData = res.value;
      r.keyCount[(res.value >> 16) & 0xFF]++;
      Serial.printf("[%s] DATA   ", r.name);
      printFrameValue(res.value);
      Serial.printf("   lead %u/%u us\n", r.dur[0], r.dur[1]);
      digitalWrite(LED_PIN, HIGH);
      ledOffAt = millis() + 60;
      break;
    case K_REPEAT:
      r.repeats++;
      res.value = r.lastData;  // repeats carry no data; match them by "same held key"
      Serial.printf("[%s] REPEAT (holding %s)\n", r.name,
                    r.lastData ? appleKey((r.lastData >> 16) & 0xFF) : "?");
      break;
    default: return;
  }

  // Did the other receiver decode the same frame at (nearly) the same time?
  r.lastMatched = false;
  for (int i = 0; i < NUM_RX; i++) {
    Receiver& o = rx[i];
    if (&o == &r) continue;
    if (!o.lastMatched && o.lastKind == res.kind && o.lastValue == res.value &&
        (uint32_t)(r.frameStart - o.lastTime) < MATCH_WINDOW_US) {
      bothCount++;
      o.lastMatched = true;
      r.lastMatched = true;
      break;
    }
  }
  r.lastKind = res.kind;
  r.lastValue = res.value;
  r.lastTime = r.frameStart;
}

void startFrame(Receiver& r, uint32_t t) {
  r.inFrame = true;
  r.n = 0;
  r.frameStart = r.lastT = t;
  r.lastLevel = LOW;
}

// Output is active LOW: LOW = carrier present ("mark"), HIGH = no carrier ("space").
void handleEdge(Receiver& r, uint32_t t, uint8_t level) {
  r.edges++;
  if (!r.inFrame) {
    if (level == LOW) startFrame(r, t);
    return;
  }
  if (level == r.lastLevel) { r.glitches++; return; }   // an edge was missed or was too short to read
  uint32_t d = t - r.lastT;
  if (level == LOW && d > FRAME_GAP_US) {               // long silence, then a new mark: new frame
    endFrame(r);
    startFrame(r, t);
    return;
  }
  if (r.n < MAX_DUR) r.dur[r.n++] = d > 65535 ? 65535 : d;
  r.lastT = t;
  r.lastLevel = level;
}

void service(Receiver& r) {
  while (r.tail != r.head) {
    uint16_t i = r.tail;
    uint32_t t = r.edgeT[i];
    uint8_t  l = r.edgeLvl[i];
    r.tail = (i + 1) % RING;
    handleEdge(r, t, l);
  }
  if (r.inFrame && r.lastLevel == HIGH && (uint32_t)(micros() - r.lastT) > FRAME_GAP_US) endFrame(r);
  // stuck LOW for a long time = continuous carrier or bad wiring; close the frame so it gets reported
  if (r.inFrame && r.lastLevel == LOW && (uint32_t)(micros() - r.lastT) > 200000) {
    if (r.n < MAX_DUR) r.dur[r.n++] = 65535;
    endFrame(r);
  }
}

// ---------------- reporting ----------------
void resetStats() {
  for (int i = 0; i < NUM_RX; i++) {
    Receiver& r = rx[i];
    r.edges = r.frames = r.data = r.repeats = r.bad = r.noise = r.glitches = 0;
    r.ringOverflows = 0;
    r.sumLeadMark = r.sumLeadSpace = r.sumMark = r.sumSpace0 = r.sumSpace1 = 0;
    r.nLead = r.nMark = r.nSpace0 = r.nSpace1 = 0;
    r.lastKind = K_NONE;
    memset(r.keyCount, 0, sizeof r.keyCount);
  }
  bothCount = 0;
  statsResetMs = millis();
  activitySinceSummary = false;
  Serial.println("\n-- counters reset --\n");
}

static uint32_t avg(uint32_t sum, uint32_t n) { return n ? sum / n : 0; }

void printSummary() {
  Serial.printf("\n==== Summary (%.1f s since reset) ====\n", (millis() - statsResetMs) / 1000.0);
  Serial.println("  rx  pin  idle   edges  frames  DATA  REPEAT  BAD  noise  glitch  ovf");
  for (int i = 0; i < NUM_RX; i++) {
    Receiver& r = rx[i];
    Serial.printf("  %-3s %-4u %-5s %6lu  %6lu  %4lu  %6lu  %3lu  %5lu  %6lu  %3lu\n",
                  r.name, r.pin, digitalRead(r.pin) ? "HIGH" : "LOW!",
                  r.edges, r.frames, r.data, r.repeats, r.bad, r.noise, r.glitches, r.ringOverflows);
  }

  uint32_t good[NUM_RX];
  for (int i = 0; i < NUM_RX; i++) good[i] = rx[i].data + rx[i].repeats;
  Serial.printf("  Same frame decoded by both: %lu   (%s only: %lu, %s only: %lu)\n",
                bothCount, rx[0].name, good[0] - bothCount, rx[1].name, good[1] - bothCount);
  uint32_t totalPresses = good[0] + good[1] - bothCount;  // frames seen by at least one receiver
  if (totalPresses) {
    for (int i = 0; i < NUM_RX; i++)
      Serial.printf("  %s caught %lu of %lu frames seen by either receiver (%lu%%)\n",
                    rx[i].name, good[i], totalPresses, 100 * good[i] / totalPresses);
  }

  Serial.println("  Avg timing of good frames (nominal: lead 9000/4500, mark 562, space0 562, space1 1687 us):");
  for (int i = 0; i < NUM_RX; i++) {
    Receiver& r = rx[i];
    if (!r.nLead) { Serial.printf("    %s: no good frames yet\n", r.name); continue; }
    Serial.printf("    %s: lead %lu/%lu  mark %lu  space0 %lu  space1 %lu\n", r.name,
                  avg(r.sumLeadMark, r.nLead), avg(r.sumLeadSpace, r.nLead),
                  avg(r.sumMark, r.nMark), avg(r.sumSpace0, r.nSpace0), avg(r.sumSpace1, r.nSpace1));
  }

  Serial.println("  Keys (DATA frames per command byte):");
  for (int i = 0; i < NUM_RX; i++) {
    Receiver& r = rx[i];
    Serial.printf("    %s:", r.name);
    bool any = false;
    for (int c = 0; c < 256; c++) {
      if (!r.keyCount[c]) continue;
      Serial.printf("  0x%02X %s x%u", c, appleKey(c), r.keyCount[c]);
      any = true;
    }
    Serial.println(any ? "" : "  (none)");
  }
  Serial.println("==============================\n");
  activitySinceSummary = false;
  lastSummaryMs = millis();
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  delay(300);
  pinMode(LED_PIN, OUTPUT);

  Serial.println("\n\nTSSP4038 receiver test (NEC / Apple remote)");
  Serial.println("Keys: s = summary, r = reset counters, v = toggle raw dump of bad frames\n");

  for (int i = 0; i < NUM_RX; i++) {
    Receiver& r = rx[i];
    r.pin = RX_PINS[i];
    r.name = RX_NAMES[i];
    r.head = r.tail = 0;
    r.inFrame = false;
    pinMode(r.pin, INPUT_PULLUP);  // TSSP4038 has its own pull-up; this just keeps an unplugged pin HIGH
  }
  delay(50);

  // Wiring check: with no IR present the output must idle HIGH.
  for (int i = 0; i < NUM_RX; i++) {
    Receiver& r = rx[i];
    int lows = 0;
    for (int k = 0; k < 100; k++) { lows += !digitalRead(r.pin); delayMicroseconds(500); }
    if (lows == 0)       Serial.printf("Receiver %s (GPIO %u): idles HIGH - OK\n", r.name, r.pin);
    else if (lows < 100) Serial.printf("Receiver %s (GPIO %u): output toggling with no remote pressed (%d%% LOW) - IR noise nearby?\n", r.name, r.pin, lows);
    else                 Serial.printf("Receiver %s (GPIO %u): stuck LOW - check wiring/power, or a 38 kHz source is on\n", r.name, r.pin);
  }
  Serial.println("\nPoint the remote at the receivers and press buttons.\n");

  resetStats();
  for (int i = 0; i < NUM_RX; i++) attachInterruptArg(rx[i].pin, onEdge, &rx[i], CHANGE);
}

void loop() {
  for (int i = 0; i < NUM_RX; i++) service(rx[i]);

  if (ledOffAt && (int32_t)(millis() - ledOffAt) >= 0) { digitalWrite(LED_PIN, LOW); ledOffAt = 0; }

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 's') printSummary();
    else if (c == 'r') resetStats();
    else if (c == 'v') { verbose = !verbose; Serial.printf("raw dump %s\n", verbose ? "ON" : "OFF"); }
  }

  if (activitySinceSummary && millis() - lastSummaryMs > SUMMARY_MS) printSummary();
}
