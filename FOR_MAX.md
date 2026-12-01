# IR Beacon Direction Sensing — How It Works

The beacon runs on one ESP32 and the robot controller runs on a second classic ESP32. For a two-sensor bench setup, flash `IRSensorTest` in place of the robot controller.

## Run the robot

From the repository root, use PlatformIO to build each firmware. Plug in one board at a time and add `-t upload` to the corresponding command to flash it.

```sh
pio run -d IRBlinker        # emitter board, LED driver on GPIO 15
pio run -d WiFiController   # robot with the eight-sensor ring and DRV8833
pio run -d IRSensorTest     # optional two-sensor bench test
```

1. Wire the ring in the order below and place the beacon where the sensors can see it. Open the robot's serial monitor at 115200 baud. Calibrate the ring with one full turn as described below.
2. Connect to the robot's `RobotCar` Wi-Fi network with password `robot1234` and open `http://192.168.4.1/`. Set the speed and hold **Hold to follow beacon**. The arrow buttons and WASD keys still drive manually.
3. With the wheels lifted, move the beacon from front to left to right. Check for approximately 0°, +90°, and −90° on serial and the matching wheel response. Cover the beacon, release the button, and disconnect the controller in turn to check each stop condition before running on the floor. If a wheel turns backward on a forward command, set the corresponding `INVERT_LEFT` or `INVERT_RIGHT` in the controller sketch.

To run the direction, calibration and wheel-mixing checks on a computer:

```sh
c++ -std=c++11 tests/beacon_direction.cpp -o /tmp/beacon-test && /tmp/beacon-test
```

## 1. What the sensor actually tells us

The TSSP4038 has no analog output. Its OUT pin goes **LOW while it receives 38 kHz IR** and HIGH otherwise. The useful detail is that **the LOW time depends on signal strength**: with a weak signal the output goes LOW later, comes back HIGH sooner, and drops pulses. So:

> **Strength of a sensor = total time its output is LOW during one IR burst.**

That gives us a number from a digital pin with no ADC.

## 2. Measuring one burst (frame)

The project beacon sends a frame roughly every 46.6 ms. The iPod remote with PLAY held sends an NEC repeat frame every ~108 ms. For each burst, `measureFrame()`:

1. Waits until **any** sensor goes LOW (start of the burst).
2. Reads `GPIO_IN_REG` and `GPIO_IN1_REG` back to back once per sample. Inputs in each bank share a snapshot, with only the register-read interval between banks.
3. Stops once every sensor has been HIGH for `QUIET_US` (6 ms), which means the burst is over.
4. Converts each sensor's LOW-sample count into microseconds.

Each complete burst gives one strength value per sensor. A stuck-LOW input causes the receiver to discard the frame and wait for a quiet interval.

## 3. Why we need more than the raw numbers

Neighbouring sensors get very similar signals (in the test they're ~1 inch apart), so the real difference is small. Three things would swamp it:

| Problem | Fix in the code |
|---|---|
| The beacon looks brighter or dimmer from burst to burst (distance, angle, battery) | **Normalize every burst**: compare sensors as a fraction of the total, not as absolute µs |
| Random noise between bursts | **Rolling average** over the last `ROLLING_FRAMES` (20 ≈ 2 s) bursts |
| Each TSSP4038 is slightly more or less sensitive than the others | **Calibration gains** per sensor, saved to flash with `Preferences` |

On top of that, the code computes the **standard error** of the rolling average and only names a winner when the difference is at least `CONFIDENCE_Z` (2) standard errors from zero. A small but steady difference counts; a noisy one doesn't.

### Calibration (test sketch)
Hold the remote centered between the sensors, then send `c` over serial. It averages 40 bursts and sets `gain[i] = average_of_all / average_of_sensor_i`, so the sensors read equal when the signal really is equal. Send `r` to reset.

## 4. Extending to 8 sensors

### Layout
Mount the eight sensors at 45° intervals, numbered counterclockwise as seen from above. Sensor 0 faces front, sensor 2 faces left, sensor 4 faces back, and sensor 6 faces right. **Most of the direction information comes from the sensors facing different ways**, not from their spacing. Put an **opaque wall between neighbours** (`ir_sensor_mount`) so each one mostly sees its own sector. That makes the differences much larger than in the side-by-side test.

### Pins
Wire OUT for sensors 0 through 7 to **GPIO 32, 33, 34, 35, 36, 39, 25, 26**, respectively. Connect each sensor's Vs to 3.3 V and GND to the robot ground. The DRV8833 uses GPIO 18/19 for the left wheel and 22/23 for the right.
- 34–39 are input-only (fine for this) and have **no internal pull-up**. The TSSP4038 has its own pull-up on OUT, but add an external 10 kΩ pull-up to 3.3 V if a pin reads unreliably.
- Avoid 6–11 (flash) and the strapping pins 0, 2, 12, 15.

### Per-burst processing
The robot computes a **weighted vector sum** for each completed frame:

```
for each burst:
    s[i]  = lowTime[i] * gain[i]                 // calibrated strength
    total = Σ s[i]
    x = Σ (s[i] / total) * cos(θᵢ)               // normalized, like d in the test
    y = Σ (s[i] / total) * sin(θᵢ)
    push (x, y) into the rolling window

rolling-average x and y separately, then:
    heading    = atan2(avg_y, avg_x)             // direction to beacon, -180..180°
    confidence = sqrt(avg_x² + avg_y²)           // 0 = no clear direction, larger = clearer
```

Why average **x and y** and not the angle itself? If you average angles directly, 179° and −179° give 0° (the wrong way). Averaging the vector components avoids that.

The rolling window holds eight frames. Steering requires at least five frames, a resultant magnitude of at least 0.03, and a magnitude at least two standard errors above zero. The standard error combines the variation of both vector components. A frame with less than 200 µs of total calibrated LOW time clears the window. After 200 ms without a frame, the controller discards the old estimate.

### Calibrating 8 sensors

With the beacon fixed, send `c` in the robot serial monitor. Rotate the robot by hand at a steady rate through one full 360° turn about its center, keeping the beacon at the same distance. Send `c` again as the robot returns to its starting orientation. The controller needs at least 40 usable frames and some exposure on every sensor. It saves all eight `overall_mean / sensor_mean` gains together in flash. A failed calibration retains the previous gains. Send `r` to cancel and restore unity gains.

### Using it for driving

While follow is held, a heading near zero drives straight. A positive heading slows the left wheel and a negative heading slows the right. At 75° or more from the front the robot pivots in place. The slider caps wheel speed. A weak, expired, or inconclusive reading stops follow motion. After a stop due to signal loss, the robot can reacquire the beacon while the button is still held. Releasing the button stops the robot. If browser commands cease, the 600 ms command timeout disarms follow even when the wheels are already stopped. Calibration holds both wheels stopped.

The serial monitor shows heading when available, confidence (mean vector length), and total calibrated LOW time from the latest burst. Total strength can rise as the beacon gets closer and can saturate at short range. It is a relative measurement.

## 5. Beacon timing

`IRBlinker` uses hardware PWM for the 38 kHz carrier. A frame contains six 600 µs marks separated by five 600 µs spaces, followed by 40 ms of silence. That gives a nominal 6.6 ms frame and about 21 frames per second. The receiver's 6 ms quiet interval lies between the 0.6 ms internal gap and the 40 ms inter-frame gap. The ring's 20 ms frame cap leaves room for both the marks and trailing quiet.

## 6. Tuning knobs

Ring estimation and calibration constants live in `WiFiController/BeaconDirection.h`, capture timing in `WiFiController/BeaconRing.cpp`, and steering gain in `WiFiController/FollowDrive.h`. The bench sketch keeps its own constants near the top of `IRSensorTest.ino`.

| Constant | Meaning |
|---|---|
| `ROLLING_FRAMES` | Bursts averaged; more = smoother, slower |
| `MIN_FRAMES` | Bursts needed before reporting a direction |
| `CONFIDENCE_Z` | How many standard errors a difference needs to count |
| `CAL_FRAMES` | Bursts averaged during calibration |
| `QUIET_US` / `MAX_FRAME_US` | Burst boundary detection; match these to the beacon |
| `MIN_FRAME_US` | Bursts weaker than this are ignored |
