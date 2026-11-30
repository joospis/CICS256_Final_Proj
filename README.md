# IR Beacon Tracking Robot

CICS 256 final project: a small two-wheeled robot that finds and follows an infrared (IR) beacon.

The beacon gives off 38 kHz modulated IR light. IR receivers (TSSP4038) on the robot pick up that signal so the robot can tell where the beacon is and drive toward it. Both the beacon and the robot run on ESP32 boards.

## Architecture

```mermaid
flowchart LR
    subgraph Beacon["IR Beacon — IRBlinker/"]
        B_ESP["ESP32<br/>LEDC 38 kHz carrier<br/>burst on/off loop"]
        Q["2N2222<br/>transistor"]
        LEDS["3× TSAL6200<br/>IR LEDs (+9 V)"]
        B_ESP -->|GPIO 15| Q --> LEDS
    end

    subgraph Robot["Robot"]
        RX["TSSP4038<br/>IR receivers"]
        R_ESP["ESP32<br/>tracking firmware<br/>(not written yet)"]
        DRV["DRV8833<br/>motor driver"]
        ML["Left N20 motor"]
        MR["Right N20 motor"]
        R_ESP -->|"20 kHz PWM<br/>GPIO 18, 19"| DRV
        R_ESP -->|"20 kHz PWM<br/>GPIO 22, 23"| DRV
        DRV --> ML
        DRV --> MR
    end

    LEDS -. "38 kHz IR bursts" .-> RX
    RX -. "beacon direction" .-> R_ESP
```

This is the planned final product. Solid arrows are parts that have been built and tested. Dotted arrows depend on the tracking firmware, which hasn't been written yet.

[WiFiController/](WiFiController/) isn't part of the final product. It's a test program that runs on the robot's ESP32 so you can drive the robot from a browser and check that the motors and DRV8833 work.

## Repository layout

| Path | What it is |
|---|---|
| [IRBlinker/](IRBlinker/) | Firmware for the **IR beacon**. Makes a 38 kHz IR carrier that switches on and off in bursts. |
| [IRReceiverTest/](IRReceiverTest/) | **Test program only.** Runs on the robot's ESP32 and checks two TSSP4038 receivers against an Apple (NEC) IR remote. |
| [WiFiController/](WiFiController/) | **Test program only, not part of the final product.** Runs on the robot's ESP32 and lets you drive it from a browser over Wi-Fi to check that the drivetrain works. |
| [CAD Models/](CAD%20Models/) | STL files for the 3D-printed parts: chassis, lid, wheels, motor mounts, spacers, and the IR sensor mount. |

Each firmware folder is its own PlatformIO project (`platformio.ini`, target `esp32dev`, Arduino framework).

## Hardware

### Beacon (IRBlinker)

- ESP32 dev board
- 3× TSAL6200 IR LEDs in series, with a 56 Ω resistor, powered from +9 V
- 2N2222 NPN transistor used as a low-side switch:
  - GPIO 15 → 470 Ω–1 kΩ resistor → base
  - Emitter → GND
  - +9 V → 56 Ω → 3× TSAL6200 → collector

### Robot

- ESP32 dev board
- DRV8833 dual H-bridge motor driver
- 2× N20 gear motors (left and right wheels), plus a caster
- TSSP4038 38 kHz IR receivers on the printed sensor mount

| ESP32 GPIO | DRV8833 input | Function |
|---|---|---|
| 18 | IN1 | Left motor, forward PWM |
| 19 | IN2 | Left motor, reverse PWM |
| 22 | IN3 | Right motor, forward PWM |
| 23 | IN4 | Right motor, reverse PWM |

This pin mapping comes from the WiFiController test program. The tracking firmware should use the same pins. If a wheel spins the wrong way, set `INVERT_LEFT` / `INVERT_RIGHT` in [WifiController.ino](WiFiController/WifiController.ino), or swap that motor's two wires.

## Firmware

### IRBlinker: the beacon

[IRBlinker.ino](IRBlinker/IRBlinker.ino) uses the ESP32's LEDC (PWM) hardware to make a 38 kHz, 50 % duty carrier on GPIO 15. The main loop turns the carrier on and off in bursts. Set `BURST_US` to `0` if you want a carrier that stays on.

Settings you can change at the top of the file:

| Constant | Default | Meaning |
|---|---|---|
| `OUT_PIN` | `15` | Output GPIO. Don't use 34–39, which are input-only. |
| `CARRIER_HZ` | `38000` | Carrier frequency. Matches the TSSP4038. |
| `BURST_US` | `417` | How long the carrier stays on. Set to `0` for a continuous carrier. |
| `GAP_US` | `417` | How long the carrier stays off. |

The code works with both ESP32 Arduino core 2.x (`ledcSetup` / `ledcAttachPin`) and core 3.x (`ledcAttach`). The CPU runs at 80 MHz to save power. This doesn't change LEDC timing.

### WiFiController: drivetrain test (not part of the final product)

[WifiController.ino](WiFiController/WifiController.ino) is only for testing. It turns the robot into a Wi-Fi access point with a web page for driving it, so you can check the motors before the tracking firmware exists. Its motor code (DRV8833 PWM setup and `drive(left, right)`) can be reused in the tracking firmware.

1. Flash the firmware and power the robot.
2. Join the Wi-Fi network **`RobotCar`** (password `robot1234`).
3. Open **http://192.168.4.1** in a browser.
4. Hold the on-screen buttons to drive, or use the arrow keys or WASD. Space stops the robot. A slider sets the speed (80–255).

Details:

- Motor PWM runs at 20 kHz. That's above the range of human hearing, so the motors don't whine, and it's under the DRV8833's 50 kHz limit.
- Left and right turns spin the robot in place: one wheel goes forward and the other goes backward.
- **Safety timeout:** the robot stops if no command arrives for 600 ms. While you hold a button, the browser resends the command every 200 ms.
- The Serial Monitor (115200 baud) prints the reset reason at boot and a heartbeat every 5 s with the number of connected clients. Reset reason 15 means a brownout, which usually points to the motors pulling the supply voltage down.

The HTTP API is `GET /cmd?d=<f|b|l|r|s>&s=<0-255>`. It replies with a plain-text status such as `Forward` or `Stopped`.

### IRReceiverTest: TSSP4038 receiver test (not part of the final product)

[IRReceiverTest.ino](IRReceiverTest/IRReceiverTest.ino) checks that two TSSP4038 receivers work. It uses an Apple IR remote (NEC protocol, 38 kHz) as the signal source. Both receivers are read at once with edge interrupts and their frames are decoded on their own, so the two receivers see the exact same button presses and can be compared directly. No IR library is needed.

**Wiring** (TSSP4038 pins, looking at the dome: 1 = OUT, 2 = GND, 3 = VS):

| TSSP4038 | Receiver A | Receiver B |
|---|---|---|
| VS | 3V3 through 100 Ω, plus 0.1 µF to GND | same |
| GND | GND | GND |
| OUT | GPIO 32 | GPIO 33 |

Power the receivers from **3V3, not 5 V**. The output has a pull-up to VS, so 5 V would reach the ESP32 pin.

**What it prints** (Serial Monitor, 115200 baud):

- At boot: an idle check for each receiver. It should say `idles HIGH - OK`. `stuck LOW` means bad wiring or a 38 kHz source is on nearby (for example the beacon).
- For each frame: `DATA` (a full button code, with the key name), `REPEAT` (button held down), or `BAD` (the reason, such as which bit had the wrong timing).
- Every 5 s after activity: a table of counts per receiver, how many frames **both** receivers decoded, each receiver's catch rate, average pulse timing compared with the NEC nominal values, and a count for each key.
- Keys: `s` prints the summary now, `r` resets the counters, `v` turns on a raw timing dump of bad frames.

**Test procedure.** Press `r` before each step and write down the summary afterwards.

| # | Step | Pass if |
|---|---|---|
| 1 | Flash, open the monitor, don't press anything | Both receivers say `idles HIGH - OK` |
| 2 | Ambient noise: leave it alone for 30 s with room lights on (try near a window too) | 0 `BAD`, close to 0 `noise` |
| 3 | Functional: at about 1 m, aimed between the receivers, press each button 5 times | Every press shows a `DATA` line on **both** A and B with the right key name |
| 4 | Hold Play/Pause for 2 s | A stream of `REPEAT` lines on both |
| 5 | Range: press Play/Pause 10 times at 0.5, 1, 2, 3 and 5 m, on axis | At least 9/10 `DATA` per receiver out to 3 m. Write down where each one starts to drop out |
| 6 | Angle: at 1 m, press 10 times at 0°, 30°, 60° and 90° off each receiver's axis | Note the catch rate at each angle. This shows the field of view the tracking firmware will get |
| 7 | Swap: move receiver A's OUT wire to GPIO 33 and B's to 32, then repeat step 5 at the distance where they differed | The difference follows the receiver, not the pin |

How to read the results:

- If one receiver has a much lower catch rate or many more `BAD` frames, it is weaker, damaged, or badly placed. Compare its average timing with the other one's.
- `BAD` frames that only happen at long range are normal, because the signal is near the receiver's limit.
- Some `glitch` counts are fine. A large `ovf` count means the loop couldn't keep up and the counts can't be trusted.
- The TSSP4038 is a presence sensor without AGC, not a data receiver like the TSOP family. Decoding NEC is just a strict way to measure its sensitivity and timing. The robot itself only needs to know whether the 38 kHz carrier is there.
- Key names for the Apple remote are a best guess. The raw command byte is always printed too.

## Building and flashing

You need [PlatformIO](https://platformio.org/). The VS Code extension is recommended in each project's `.vscode/extensions.json`.

```bash
cd IRBlinker          # or WiFiController, IRReceiverTest
pio run -t upload     # build and flash
pio device monitor    # serial monitor at 115200 baud
```

You can also open either folder as a PlatformIO project in VS Code and use the Upload button.

## 3D-printed parts

All files are in [CAD Models/](CAD%20Models/):

| File | Part |
|---|---|
| `chasis.stl` | Main chassis |
| `chasis_lid.stl` | Chassis lid |
| `chasis_caster_spacer.stl` | Spacer for the caster |
| `chasis_motor_mount_spacer.stl` | Spacer for the motor mounts |
| `chasis_rod_flange.stl` | Rod flange |
| `n20_mount_updated.stl` | Mount for the N20 gear motors |
| `Wheel.stl` | Drive wheel |
| `ir_sensor_mount.stl` | Mount for the IR receivers |
| `shom.stl` | Extra part |

## Known issues and next steps

- **Beacon timing:** the burst loop in `IRBlinker.ino` calls `delay()`, which counts in milliseconds. The constants are in microseconds, so the beacon actually pulses at about 1.2 **Hz**, not the 1.2 kHz the comments describe. To get the intended timing, switch to the `delayMicroseconds()` calls that are commented out in the same lines.
- `IRBlinker/platformio.ini` lists `Adafruit NeoPixel` as a dependency, but the code doesn't use it.
- `WifiController.ino` (test program) only uses the core 2.x LEDC API. It won't compile on ESP32 Arduino core 3.x unless you add the same `#if ESP_ARDUINO_VERSION_MAJOR` switch that IRBlinker uses.
- **Not written yet:** firmware that reads the TSSP4038 receivers, works out which direction the beacon is in, and steers the motors toward it.
