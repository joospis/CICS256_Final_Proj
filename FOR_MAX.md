# IR Beacon Direction Sensing — How It Works

This explains the `IRSensorTest/` sketch (2 × TSSP4038 on GPIO 32/33) and how the same approach extends to the 8-sensor ring in the final robot.

## 1. What the sensor actually tells us

The TSSP4038 has no analog output. Its OUT pin goes **LOW while it receives 38 kHz IR** and HIGH otherwise. The useful detail is that **the LOW time depends on signal strength**: with a weak signal the output goes LOW later, comes back HIGH sooner, and drops pulses. So:

> **Strength of a sensor = total time its output is LOW during one IR burst.**

That gives us a number from a digital pin with no ADC.

## 2. Measuring one burst (frame)

The emitter sends bursts with silence in between. (The iPod remote with PLAY held sends an NEC repeat frame every ~108 ms; our own beacon will have its own pattern.) For each burst, `measureFrame()`:

1. Waits until **any** sensor goes LOW (start of the burst).
2. Samples **all sensors at the same instant** by reading the GPIO input registers directly (`GPIO_IN_REG` and `GPIO_IN1_REG`), not with `digitalRead()` one pin at a time. Every sensor is compared on exactly the same slice of signal.
3. Stops once every sensor has been HIGH for `QUIET_US` (6 ms), which means the burst is over.
4. Converts each sensor's LOW-sample count into microseconds.

Result: one strength value per sensor per burst, about 9 per second with the remote.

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

> **Implemented in `IRRingTest/`**: the vector-sum heading, spin/circle calibration, and a guided pass/fail test of every receiver with the iPod remote. Wiring is in `sensor-pinout-table.png` (R1–R8 = GPIO 32, 33, 34, 35, 36, 39, 25, 26). On the robot **R5 faces the front and R1 the back**, numbered clockwise.

### Layout
Put the 8 sensors in a ring at 45° spacing: sensor *i* faces angle θᵢ = i × 45°, with sensor 0 facing the robot's front. **Most of the direction information comes from the sensors facing different ways**, not from their spacing. Put an **opaque wall between neighbours** (`ir_sensor_mount`) so each one mostly sees its own sector. That makes the differences much larger than in the side-by-side test.

### Pins
The ESP32 has enough free input pins. Suggested: **32, 33, 34, 35, 36, 39, 25, 26**.
- 34–39 are input-only (fine for this) and have **no internal pull-up**. The TSSP4038 has its own pull-up on OUT, but add an external 10 kΩ pull-up to 3.3 V if a pin reads unreliably.
- Avoid 6–11 (flash) and the strapping pins 0, 2, 12, 15.
- `readLowBits()` already handles pins in both registers, so just extend `SENSOR_PINS[]`.

### Per-burst processing
The `measureFrame()` / calibration / rolling-window code is written for `NUM_SENSORS` and works with 8 as-is. The part that changes is the final comparison, which in the test sketch only looks at S1 vs S2. For 8 sensors, use a **weighted vector sum**:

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

Simpler alternative if the vector sum is jittery: take the strongest sensor, then fit a parabola through it and its two neighbours to get a sub-45° offset. The vector sum is usually smoother.

Apply the same significance check to the vector: if `confidence` isn't clearly above its noise (or `total` is tiny), report "no clear direction" and don't steer on it.

### Calibrating 8 sensors
"Centered between all sensors" doesn't exist for a ring. Instead, **spin the robot slowly through a full 360° in place with the beacon fixed** while recording. Every sensor gets the same exposure, so averaging each one over the spin and using the same `gain[i] = overall / mean_i` formula equalizes them. Store the gains in `Preferences` as the test sketch does.

### Using it for driving
- `heading` ≈ 0° → drive straight; positive/negative → turn toward it (simple P-controller on heading).
- The rolling window adds lag (20 bursts ≈ 2 s with the remote). On the moving robot, use a **shorter window** (5–10 bursts) or a faster beacon so it reacts quickly enough.
- `total` (overall strength) rises as you get closer. That's useful for "am I near the beacon?", but it saturates up close.

## 5. The beacon (`IRBlinker`)

- `IRBlinker.ino` sends 417 µs bursts with 417 µs gaps (~1.2 kHz pattern, ~16 carrier cycles per burst), which suits the TSSP4038. It used to call `delay()` (milliseconds) by mistake, which sent 417 ms of continuous carrier; that's fixed.
- With 417 µs gaps, `measureFrame()` (`QUIET_US` = 6 ms) sees the beacon as one never-ending frame and cuts it at `MAX_FRAME_US`. That still works (every sensor is measured over the same window), but for cleaner frames either add a longer pause every N bursts (e.g. 20 bursts, then 10 ms off) or measure over a fixed time window instead.
- If you change the beacon's timing, check that `QUIET_US` is **longer than the longest gap inside a burst** and **shorter than the silence between bursts**, and keep `MAX_FRAME_US` above the burst length.

## 6. Tuning knobs (top of the sketch)

| Constant | Meaning |
|---|---|
| `ROLLING_FRAMES` | Bursts averaged; more = smoother, slower |
| `MIN_FRAMES` | Bursts needed before reporting a direction |
| `CONFIDENCE_Z` | How many standard errors a difference needs to count |
| `CAL_FRAMES` | Bursts averaged during calibration |
| `QUIET_US` / `MAX_FRAME_US` | Burst boundary detection; match these to the beacon |
| `MIN_FRAME_US` | Bursts weaker than this are ignored |
