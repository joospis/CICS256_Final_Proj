#include <Arduino.h>
#include <WiFi.h>
#include <atomic>
#include <WebServer.h>
#include "BeaconRing.h"
#include "FollowDrive.h"

// ---------------------------------------------------------------------------
// Pin map: ESP32 GPIO -> DRV8833 inputs
//   Motor A (left wheel)  -> DRV8833 OUT1/OUT2, driven by IN1/IN2
//   Motor B (right wheel) -> DRV8833 OUT3/OUT4, driven by IN3/IN4
// These GPIOs are safe as outputs (not strapping pins, not input-only).
// ---------------------------------------------------------------------------
const int PIN_IN1 = 18;  // Left motor  A
const int PIN_IN2 = 19;  // Left motor  B
const int PIN_IN3 = 22;  // Right motor A
const int PIN_IN4 = 23;  // Right motor B

// Flip these if a wheel spins the wrong way (or swap that motor's wires).
const bool INVERT_LEFT  = false;
const bool INVERT_RIGHT = false;

// Access point settings (password must be >= 8 chars)
const char *AP_SSID = "RobotCar";
const char *AP_PASS = "robot1234";

// Stop the motors if the browser stops sending commands (lost Wi-Fi, etc.)
const unsigned long COMMAND_TIMEOUT_MS = 600;

WebServer server(80);
bool moving = false;
struct DriveCommand {
  unsigned long receivedMs;
  bool follow;
  int speed;
  WheelSpeeds wheels;
};

QueueHandle_t commands;
DriveCommand active = {};
std::atomic<bool> calibrationLock(false);

// ---------------------------------------------------------------------------
// Motor control
// DRV8833 truth table per motor:
//   xIN1 = PWM, xIN2 = 0   -> forward
//   xIN1 = 0,   xIN2 = PWM -> reverse
//   both 0                 -> coast
// speed: -255 .. 255
// ---------------------------------------------------------------------------
// One LEDC PWM channel per pin. 20 kHz is above hearing range (no motor whine)
// and within the DRV8833's 50 kHz limit.
const int PWM_FREQ = 20000;
const int PWM_BITS = 8;  // duty 0..255
const int PWM_PINS[4] = {PIN_IN1, PIN_IN2, PIN_IN3, PIN_IN4};

void setupPwm() {
  for (int ch = 0; ch < 4; ch++) {
    ledcSetup(ch, PWM_FREQ, PWM_BITS);
    ledcAttachPin(PWM_PINS[ch], ch);
    ledcWrite(ch, 0);
  }
}

// chA/chB are the LEDC channels for the motor's two inputs
void setMotor(int chA, int chB, int speed, bool invert) {
  if (invert) speed = -speed;
  speed = constrain(speed, -255, 255);
  ledcWrite(chA, speed > 0 ? speed : 0);
  ledcWrite(chB, speed < 0 ? -speed : 0);
}

void drive(int left, int right) {
  setMotor(0, 1, left, INVERT_LEFT);    // IN1, IN2
  setMotor(2, 3, right, INVERT_RIGHT);  // IN3, IN4
  moving = (left != 0 || right != 0);
}

void stopMotors() { drive(0, 0); }

// ---------------------------------------------------------------------------
// Web page
// ---------------------------------------------------------------------------
const char INDEX_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
<title>Robot Controller</title>
<style>
  body { font-family: sans-serif; background:#1e1f24; color:#eee; text-align:center;
         margin:0; padding:16px; user-select:none; -webkit-user-select:none; touch-action:none; }
  h1 { font-size:1.4em; margin:8px 0 16px; }
  .pad { display:grid; grid-template-columns:repeat(3, 90px); grid-template-rows:repeat(3, 90px);
         gap:10px; justify-content:center; margin:0 auto 20px; }
  button { font-size:1.1em; border:none; border-radius:14px; background:#3b6fd8; color:#fff; }
  button:active, button.on { background:#6c9cff; }
  #stop { background:#c0392b; }
  #f { grid-column:2; grid-row:1; }
  #l { grid-column:1; grid-row:2; }
  #stop { grid-column:2; grid-row:2; }
  #r { grid-column:3; grid-row:2; }
  #b { grid-column:2; grid-row:3; }
  input[type=range] { width:260px; }
  #status { margin-top:14px; color:#aaa; }
</style>
</head>
<body>
<h1>Robot Controller</h1>
<div class="pad">
  <button id="f" data-d="f">&#9650;<br>Fwd</button>
  <button id="l" data-d="l">&#10226;<br>Left</button>
  <button id="stop" data-d="s">STOP</button>
  <button id="r" data-d="r">&#10227;<br>Right</button>
  <button id="b" data-d="b">&#9660;<br>Back</button>
</div>
<p><button type="button" data-d="follow" style="padding:12px 18px">Hold to follow beacon</button></p>
<div>Speed: <span id="sv">200</span></div>
<input id="speed" type="range" min="80" max="255" value="200">
<div id="status">Ready</div>
<script>
  const speedEl = document.getElementById('speed');
  const sv = document.getElementById('sv');
  const statusEl = document.getElementById('status');
  let dir = 's', timer = null;

  speedEl.oninput = () => sv.textContent = speedEl.value;

  function send(d) {
    fetch('/cmd?d=' + d + '&s=' + speedEl.value, {cache: 'no-store'})
      .then(r => r.text()).then(t => statusEl.textContent = t)
      .catch(() => statusEl.textContent = 'Connection lost');
  }
  function start(d) {
    if (dir === d) return;
    dir = d; send(d);
    clearInterval(timer);
    // Resend while held so the robot's safety timeout doesn't stop it
    if (d !== 's') timer = setInterval(() => send(dir), 200);
  }
  function stop() { clearInterval(timer); timer = null; dir = 's'; send('s'); }

  document.querySelectorAll('button').forEach(btn => {
    const d = btn.dataset.d;
    btn.addEventListener('pointerdown', e => { e.preventDefault(); btn.classList.add('on'); d === 's' ? stop() : start(d); });
    ['pointerup', 'pointerleave', 'pointercancel'].forEach(ev =>
      btn.addEventListener(ev, () => { if (btn.classList.contains('on')) { btn.classList.remove('on'); stop(); } }));
  });

  // Keyboard: arrows or WASD, space to stop
  const keys = { ArrowUp:'f', w:'f', ArrowDown:'b', s:'b', ArrowLeft:'l', a:'l', ArrowRight:'r', d:'r' };
  document.addEventListener('keydown', e => {
    if (e.key === ' ') { stop(); return; }
    const d = keys[e.key]; if (d) { e.preventDefault(); start(d); }
  });
  document.addEventListener('keyup', e => { if (keys[e.key]) stop(); });
  window.addEventListener('blur', stop);
</script>
</body>
</html>
)HTML";

void handleRoot() { server.send_P(200, "text/html", INDEX_HTML); }

void handleCmd() {
  String d = server.arg("d");
  int s = server.hasArg("s") ? constrain(server.arg("s").toInt(), 0, 255) : 200;
  DriveCommand cmd = {millis(), false, s, {0, 0}};
  const char *label;
  if (calibrationLock.load()) label = "Calibrating: rotate the chassis by hand";
  else if (d == "follow") { cmd.follow = true; label = "Following when direction is clear"; }
  else if (d == "f") { cmd.wheels = { s,  s}; label = "Forward"; }
  else if (d == "b") { cmd.wheels = {-s, -s}; label = "Backward"; }
  else if (d == "l") { cmd.wheels = {-s,  s}; label = "Rotate left"; }
  else if (d == "r") { cmd.wheels = { s, -s}; label = "Rotate right"; }
  else label = "Stopped";

  xQueueOverwrite(commands, &cmd);
  server.send(200, "text/plain", label);
}

// WebServer can block on a slow client. Only the control loop owns the ring
// and motor outputs, so it can stop the wheels while HTTP is waiting.
void serveController(void *) {
  for (;;) {
    server.handleClient();
    delay(1);
  }
}

// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);

  setupPwm();
  stopMotors();
  beacon::begin();

  delay(500);
  Serial.println();
  Serial.printf("Boot. Reset reason: %d (1=power on, 15=brownout)\n", (int)esp_reset_reason());

  WiFi.persistent(false);   // ignore any old Wi-Fi config saved in flash
  WiFi.disconnect(true);
  WiFi.mode(WIFI_AP);
  // SSID, password, channel 1, not hidden, max 4 clients
  bool ok = WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 4);
  if (!ok) {
    Serial.println("ERROR: softAP failed to start (password must be 8-63 chars)");
  } else {
    Serial.printf("Access point \"%s\" started on channel 1. Open http://", AP_SSID);
    Serial.println(WiFi.softAPIP());  // default 192.168.4.1
  }

  server.on("/", handleRoot);
  server.on("/cmd", handleCmd);
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  commands = xQueueCreate(1, sizeof(DriveCommand));
  server.begin();
  if (!commands || xTaskCreatePinnedToCore(serveController, "robot-http", 8192,
                                           nullptr, 1, nullptr, 0) != pdPASS) {
    Serial.println("Controller unavailable: could not start HTTP command handling.");
  }
}

void loop() {
  beacon::poll();
  bool locked = beacon::calibrating();
  calibrationLock.store(locked);
  DriveCommand next;
  bool received = commands && xQueueReceive(commands, &next, 0) == pdTRUE;
  if (received) {
    if (next.follow && !active.follow) beacon::clear();
    active = next;
  }

  if (locked || millis() - active.receivedMs > COMMAND_TIMEOUT_MS) {
    active.follow = false;
    if (moving) stopMotors();
  } else if (active.follow) {
    const beacon::Reading &target = beacon::reading();
    if (target.clearDirection) {
      WheelSpeeds speeds = followHeading(target.headingDeg, active.speed);
      drive(speeds.left, speeds.right);
    } else if (moving) {
      stopMotors();
    }
  } else if (received) {
    drive(active.wheels.left, active.wheels.right);
  }

  // Heartbeat so you can confirm in the Serial Monitor that the AP is alive
  static unsigned long lastStatus = 0;
  if (millis() - lastStatus > 5000) {
    lastStatus = millis();
    Serial.printf("AP \"%s\" up, %d client(s) connected\n", AP_SSID, WiFi.softAPgetStationNum());
  }
  beacon::waitForInput();
}
