# ESP-NOW Control of Distributed Sound-Responsive Modules

## Overview

This repository contains Arduino firmware for a distributed system made up of one central controller and multiple motorized modules. The controller sends operating modes and configuration parameters over ESP-NOW. Each module drives a motor through a worm transmission, uses a Hall sensor as its closed (home) reference, and processes an INMP441 microphone locally to support sound-responsive opening and closing.

The controller configuration addresses nine modules, labeled `a1`–`a3`, `b1`–`b3`, and `c1`–`c3`. It supports individual commands, commands to all configured modules, and semicolon-separated command batches. The firmware does not configure an access point or an Internet connection.

Features:

- **Hall-referenced positioning.** Any opening from 0 % to 100 % can be commanded.
- **Soft-start and soft-stop motion.** PWM is ramped up and down.
- **Stall and sensor-fault protection.** Timeouts are followed by a latched fault.
- **Staged actuation.** A controller-side queue limits concurrent motors and spaces their starts.

The microphone algorithm compares sound amplitude with an estimated background level and applies consecutive-frame thresholds. It does not recognize words, identify speakers, or measure source distance. The code variable names refer to "speech", but other loud, sustained sounds may also trigger a module.

## Source Files

| File | Device | Purpose |
| --- | --- | --- |
| `main/main.ino` | Central controller | Parses serial commands, maps module names to MAC addresses, stages motion commands, and sends modes and parameters through ESP-NOW. |
| `sub/sub.ino` | Each module | Receives commands, runs positioning and ramped motor motion, monitors the Hall sensor for homing and faults, and performs local audio processing. |

These are separate firmware programs and must be uploaded to separate devices. Every module runs the same `sub.ino`. The controller selects a module by its MAC address.

**Build both programs from the same release.** They share the ESP-NOW packet layout, and a module silently ignores packets of the wrong size.

## System Architecture

```text
Computer / Serial Monitor (115200 baud)
                  |
                  v
       Central controller: main.ino
       (command parser + staging queue)
                  |
         ESP-NOW control packets
                  |
       +----------+----------+
       v          v          v
      a1 ...     b1 ...     c1 ...
          Module firmware: sub.ino
                  |
       +----------+-----------+
       |          |           |
   INMP441    Hall sensor   Motor driver
 microphone  home reference    |
                         Motor + worm drive
```

Audio stays on the module. The firmware sends no audio, module-state telemetry, or motion-completion acknowledgments back to the controller. The controller therefore *estimates* which modules are moving (see [Staged Actuation](#staged-actuation)).

## Hardware and Software Requirements

### Hardware

- One ESP32-family development board for the controller.
- One ESP32-family board per module. The active pin definitions target the Adafruit ESP32-S3 Feather.
- One INMP441 I2S microphone per module.
- One Hall sensor per module, with an active-low output and a magnet positioned at the closed/home location.
- One motor and a compatible motor driver per module, using the `AIN1`, `AIN2`, `PWMA`, and `STBY` control inputs. The prototype uses a TB6612FNG driver and a MOT-RB37GM-150 gearmotor driving a single-start worm and 20-tooth worm gear.
- Appropriate power supplies, USB programming connections, and wiring.

The GPIO mapping below depends on the board and must not be assumed compatible with every ESP32 board. The wiring diagram shows the Adafruit HUZZAH32 ESP32 Feather pinout, which is included in `sub.ino` as commented-out definitions. Power the motor through its driver and an appropriate supply, and establish a common signal ground with the module board.

### Software

- An Arduino-compatible development environment with an ESP32 board package.
- The headers used by the firmware: `Arduino.h`, `WiFi.h`, `esp_now.h`, `driver/i2s.h`, `esp_idf_version.h`, and `math.h`.
- A serial terminal supporting 115200 baud and newline-terminated input.

The module uses the Arduino-ESP32 3.x PWM calls `ledcAttach(pin, frequency, resolution)` and `ledcWrite(pin, duty)`, as well as `portENTER_CRITICAL` / `portEXIT_CRITICAL`. The controller's send callback uses `const wifi_tx_info_t *`, and the module's receive callback uses `const esp_now_recv_info_t *`. The module also uses the legacy `driver/i2s.h` API. Select a board-package version that supports all of these signatures.

## Module Wiring

The following values are the active definitions in `sub.ino`. Commented-out alternative pin assignments are not used.

| Component signal | Firmware definition | GPIO | Function |
| --- | --- | --- | --- |
| Motor-driver AIN1 | `AIN1` | 5 | Direction control |
| Motor-driver AIN2 | `AIN2` | 11 | Direction control |
| Motor-driver PWMA | `PWMA` | 8 | PWM output, 1000 Hz, 8-bit resolution |
| Motor-driver STBY | `STBY` | 12 | Set HIGH during initialization |
| Hall-sensor output | `HALL_PIN` | 10 | `INPUT_PULLUP`; LOW indicates the closed/home position |
| INMP441 WS / LRCLK | `I2S_WS` | 13 | I2S word select |
| INMP441 DOUT | `I2S_SD` | 6 | I2S data input to the ESP32 |
| INMP441 SCK / BCLK | `I2S_SCK` | 9 | I2S bit clock |

The microphone is configured for the left I2S channel, so set the microphone's channel-select connection accordingly. Supply and ground connections must follow the actual component and board specifications. They are not defined by these GPIO assignments.

## Setup and First Run

1. **Prepare separate sketches.** Keep `main.ino` and `sub.ino` in separate sketch folders named `main/` and `sub/`.
2. **Check wiring and motion direction.** Confirm the active GPIO definitions and the Hall sensor's active-low behavior. Confirm that the firmware's forward direction closes the mechanism and reverse opens it, and that the mechanism can reach the Hall sensor.
3. **Upload `sub.ino` to each module.** Select the correct board and port. Open its serial output at 115200 baud and record the printed module MAC address.
4. **Configure the controller.** Replace the entries in `moduleAddresses` in `main.ino` with the actual module MAC addresses, keeping them in the same order as `moduleNames`. If using more or fewer than nine modules, update both arrays consistently. `submoduleCount` is calculated from the address array, and up to 16 modules are supported.
5. **Review the parameters.** Adjust the motion, staging, and audio defaults described below for the mechanism, power supply, and acoustic environment before uploading `main.ino`. At minimum:
   - measure the full-stroke time and set `openDurationMs`;
   - measure the lowest duty that still turns the motor under load and set `MIN_DUTY` in `sub.ino`;
   - measure per-motor current and set `maxConcurrentMotors`.
6. **Upload `main.ino` to the controller.** Open its Serial Monitor at **115200 baud** and select **Newline** as the line ending.
7. **Establish the home reference.** Send `a1 1` to close the first module until its Hall sensor triggers, and repeat for the other modules (or send `all 1`, which is staged). A module whose position is unknown also homes automatically before its first open or position command.
8. **Test manual, position, and automatic operation.**
   - Send `a1 2` to open the first module, then `a1 4 50` to move it to 50 %, then `a1 1` to close it.
   - Send `a1 3` to begin microphone calibration and automatic operation. Keep the environment representative of background noise during calibration.

Both sides use Wi-Fi station mode. The controller sets the peer channel to `0`, and neither file explicitly selects a radio channel, so make sure the devices operate on the same Wi-Fi channel.

**Startup behavior:** the module initializes its hardware, stops the motor, and waits in mode `0`. It does not move at power-up. If the Hall sensor is active at startup, the position is set to 0 %. Otherwise the position is *unknown*, and the next open or position command homes first.

## Serial Commands

Enter commands on the controller's serial port. Module names, `all`, `help`, `status`, and `clear` are case-insensitive. Use a space between the target and the mode, a space before the percentage in mode 4, and semicolons between commands in a batch.

| Command | Effect |
| --- | --- |
| `help` | Print command syntax and mode descriptions. |
| `status` | Print the staging queue, estimated moving modules, last commanded positions, and current settings. |
| `clear` | Empty the staging queue. Motions already sent are not stopped. |
| `a1 1` | Close `a1` to its Hall reference. Also clears a latched fault on `a1`. |
| `a1 2` | Open `a1` to 100 %. |
| `a1 3` | Start calibration and microphone-responsive operation on `a1`. |
| `a1 4 50` | Move `a1` to 50 % open (any integer from 0 to 100). |
| `all 1`, `all 2`, `all 4 30` | Queue the motion for every configured module (staged). |
| `all 3` | Start microphone mode on every module, each with its own start-delay slot. |
| `1`, `2`, or `3` | Shortcut for the corresponding `all` command. |
| `a1 2; b2 1; c3 4 60; a3 3` | Batch of commands, processed in order. |

Motion commands (modes 1, 2, and 4) are **queued** and released by the staging rules below. A batch therefore returns immediately, and its motions start over time. Commands for the same module always keep their order. Mode 3 is sent immediately, and it removes any queued motions for that module.

`queued` means that the ESP-NOW send call returned successfully. `Delivery status: success` reports the transport callback's result, and it does not confirm that the motor completed its action. The final `commands accepted` count reflects command parsing, not verified delivery or actuation.

## Operating Modes

| Mode | Behavior |
| --- | --- |
| `0` | Internal startup/idle state. The serial interface does not accept it as a command. |
| `1` — Close | Clears any latched fault, then homes: soft start, cruise, slow approach, and stop when the Hall sensor goes LOW. Sets the position to 0 %. |
| `2` — Open | Moves to 100 % (same as `4 100`). |
| `3` — Microphone | Resets audio-detection state and calibrates the background level. It then opens to `micOpenPercent` during sustained above-threshold sound and closes (homes) after sustained inactivity. |
| `4` — Position | Moves to `targetPercent` (0 to 100). A target of 0 % homes to the Hall sensor. |

Manual modes remain active until another mode is applied. Re-entering mode `3` restarts calibration. Entering microphone mode does not immediately move the mechanism.

### Hall-Referenced Positioning

- The module keeps an estimated opening, `positionFrac`, from 0.0 (closed) to 1.0 (open). The Hall sensor provides the 0 % reference.
- `openDurationMs` is the full-speed drive time for a 0 → 100 % stroke. Travel is accounted as the time integral of `duty / motorSpeed`, so ramped segments count proportionally.
- A move to 0 % always drives to the Hall sensor, which resets any accumulated error. If the Hall sensor triggers early while closing to an intermediate target, the module stops and re-references to 0 %.
- Between Hall references, positioning is **open-loop**. It assumes motor speed is proportional to duty.

### Motion Profile

- **Soft start:** duty rises linearly from `MIN_DUTY` to `motorSpeed` over `rampMs`.
- **Soft stop:** duty falls along a linear-deceleration profile chosen to end at the target.
- **Homing approach:** when the position is known, duty drops to `MIN_DUTY` for the last `APPROACH_MS` (1.5 s at full speed) of estimated travel. When the position is unknown, homing ramps up and cruises until the sensor triggers.
- The motor stops (coasts) at the end of each move. The worm transmission resists back-driving, so no holding current is applied.

### Fault Protection

| Condition | Detection | Response |
| --- | --- | --- |
| Hall sensor not reached during homing (stall, jam, sensor or wiring fault) | Homing exceeds `homeTimeoutFactor × openDurationMs + rampMs + 3 × APPROACH_MS` (36 s with defaults) | Motor stopped, `motorFault` latched, position set to unknown |
| Magnet does not leave the Hall sensor when opening from home (stall or jam) | Hall still active 3 s (`HALL_RELEASE_MS`) after the open starts | Motor stopped, `motorFault` latched, position set to unknown |

While `motorFault` is latched, the module refuses all motion, including sound-triggered motion. Sending mode 1 to that module clears the fault and retries homing. Faults are printed on the module's serial port only. They are not reported to the controller.

The TB6612FNG provides no current sensing, so protection is based on timeouts and the Hall sensor, not on measured current.

## Staged Actuation

Staging limits simultaneous motor current and keeps start-up current peaks from coinciding.

**Commanded motion (modes 1, 2, 4).** The controller holds motions in a queue (up to 64 entries) and releases at most one per loop iteration, and only when all of the following hold:

1. fewer than `maxConcurrentMotors` modules are estimated to be moving;
2. at least `minStartSpacingMs` has passed since the last motor start;
3. the target module is not estimated to be moving.

Because modules send no completion message, the controller estimates each motion as `1.25 × (travel fraction × openDurationMs + rampMs)`. Travel is computed from the last commanded position. If the last position is unknown, a full homing plus the move is assumed. Use `status` to inspect the estimates.

With the defaults (`maxConcurrentMotors = 3`, `minStartSpacingMs = 1500`, `openDurationMs = 20000`), `all 2` from closed opens `a1`–`a3`, then `b1`–`b3`, then `c1`–`c3`, about 27 s apart. That is roughly 80 s in total. Raise `maxConcurrentMotors` if the power budget allows it:

```text
maxConcurrentMotors = floor((usable current − start-up current) / running current) + 1
usable current      = supply rating × (1 − margin) − other loads on the motor rail
```

`calculations/power_budget.xlsx` evaluates this. With a 2 A supply, a 20 % margin, 0.15 A running current, and a 1.17 A start-up current, the limit is 3, which matches the default.

**Microphone mode (3).** Modules act autonomously and may hear the same sound. Module *i* (in `moduleNames` order) receives `startDelayMs = i × micStageDelayMs` and waits that long before starting any sound-triggered motion. With the defaults, the offsets range from 0 to 4 s. This spreads start-up peaks, but it does **not** cap the number of modules running at once in microphone mode.

## Configuration Parameters

Every packet carries the controller's current parameter values. The module applies them before executing the mode, so the controller defaults replace the module's local defaults whenever a command arrives.

### Sent to modules

| Parameter | `main.ino` value | `sub.ino` initial value | Meaning |
| --- | --- | --- | --- |
| `motorSpeed` | `200` | `200` | Cruise PWM duty (8-bit). The module clamps it to `MIN_DUTY`–255. This is not a measured speed. |
| `openDurationMs` | `20000` | `5000` | Full-speed drive time for 0 → 100 %. The module enforces a minimum of 1000 ms. |
| `rampMs` | `1500` | `1500` | Soft-start and soft-stop ramp length. Limited to half of `openDurationMs`. |
| `homeTimeoutFactor` | `1.5` | `1.5` | Homing-timeout multiplier, clamped to 1.1–3.0. |
| `targetPercent` | per command | — | Mode 4 target. In mode 3 it carries `micOpenPercent`. |
| `startDelayMs` | `index × micStageDelayMs` in mode 3, otherwise `0` | `0` | Staged-start delay before sound-triggered motion. |
| `calibrationTimeMs` | `2000` | `2000` | Background calibration duration on entering microphone mode. |
| `nearSpeechThreshold` | `1.5` | `3.0` | Threshold on the ratio of current RMS to background baseline. |
| `enterActiveFrames` | `15` | `15` | Consecutive stable-active updates needed to enter the active state. |
| `exitActiveFrames` | `500` | `60` | Consecutive stable-inactive updates needed to leave the active state. |

### Controller only (`main.ino`)

| Parameter | Default | Meaning |
| --- | --- | --- |
| `micOpenPercent` | `100` | Opening used by microphone mode. |
| `maxConcurrentMotors` | `3` | Maximum modules estimated to be moving at once (commanded motion). |
| `minStartSpacingMs` | `1500` | Minimum time between successive motor starts. Kept at or above `rampMs`, so only one motor is in its start-up transient at a time. |
| `micStageDelayMs` | `500` | Per-module start-delay slot in microphone mode. |

### Module constants (`sub.ino`)

| Constant | Value | Meaning |
| --- | --- | --- |
| `MIN_DUTY` | `70` | Lowest duty applied while moving. Set it to the lowest duty that still turns the motor under load. |
| `APPROACH_MS` | `1500` | Full-speed-equivalent travel driven at `MIN_DUTY` before reaching home. |
| `HALL_RELEASE_MS` | `3000` | Time allowed for the magnet to leave the Hall sensor when opening. |
| `MOTION_STEP_MS` | `5` | Control-loop period during motion. |

To change the transmitted parameters, edit the global values in `main.ino` and re-upload the controller firmware. The serial interface changes targets, modes, and positions only. The controller uses one common parameter set for all modules.

## Local Audio Processing

1. **Acquisition:** sample the left I2S channel at 16 kHz into a buffer of up to 512 32-bit words.
2. **Amplitude estimation:** shift samples right by 8 bits, estimate and subtract the DC offset, and calculate the root-mean-square (RMS) amplitude.
3. **Startup calibration:** initialize the background baseline from the RMS value, then update it with an exponential moving average (coefficient `0.05`) whenever the current RMS is below twice the baseline.
4. **Relative-amplitude detection:** compute `gain = RMS / (baseline + 1e-6)` and compare it with `nearSpeechThreshold`. Detection returns false when the baseline is at most `1.0`.
5. **Short-term stabilization:** six consecutive above-threshold updates set the stable detection state, and six below-threshold updates clear it.
6. **Activity persistence:** `enterActiveFrames` stable-active updates activate the state, and `exitActiveFrames` stable-inactive updates deactivate it.
7. **Actuation:** when activity becomes active, wait `startDelayMs`, then move to `micOpenPercent`. When it becomes inactive, wait `startDelayMs`, then home. Nothing moves if the module is already in the requested state or a fault is latched.
8. **Post-motion flush:** after each motion, clear the I2S DMA buffer and the short-term counters so that audio captured during motor noise is not counted as speech.

During normal detection, the baseline adapts (coefficient `0.01`) only when the instantaneous sound is not classified as near speech and the RMS is below `1.2 × baseline`.

A full 512-sample buffer corresponds to 32 ms of audio. However, the detection loop also includes a 50 ms delay, I2S reads, processing, serial output, and blocking motor motion. Frame-count parameters therefore must not be read as exact wall-clock response times.

## ESP-NOW Packet Format

Both programs declare the same structure and transfer its raw in-memory bytes:

```cpp
typedef struct struct_message {
  int mode;
  int motorSpeed;
  unsigned long openDurationMs;
  unsigned long calibrationTimeMs;
  float nearSpeechThreshold;
  int enterActiveFrames;
  int exitActiveFrames;
  int targetPercent;
  unsigned long rampMs;
  unsigned long startDelayMs;
  float homeTimeoutFactor;
} struct_message;
```

Keep the field order, types, and layout identical on both devices. The module accepts a packet only when its length matches `sizeof(struct_message)`, so a controller and module built with different structures will not communicate, and no error is reported.

The receive callback copies the packet into a separate buffer inside a critical section and sets a flag. The main loop takes a copy, applies the parameters, and executes the mode. Peers are configured with `encrypt = false`. The receiver does not check the sender's MAC address, and the implementation has no application-level acknowledgments, retries, or sequence numbers.

## Demonstration Check

Use the following functional check after assembly:

1. Confirm each module's MAC address and its name-to-address mapping.
2. Verify that startup leaves the motor stationary and reports the position (0 % on the Hall sensor, otherwise unknown).
3. Close one module and confirm that it slows near home and stops at the Hall sensor.
4. Open it (`a1 2`) and confirm that `openDurationMs` matches the full mechanical stroke and that the motion ramps up and down.
5. Command `a1 4 50` several times, from home and from 100 %, and record the actual opening each time.
6. Disconnect the Hall sensor, send `a1 1`, and confirm that the module stops at the timeout and refuses further motion until the sensor is reconnected and `a1 1` is sent again.
7. Send `all 2` and use `status` to confirm the staged release. Measure supply current during the first wave.
8. Enter microphone mode, observe the calibration output, and test sustained sound followed by inactivity. Confirm the staggered start across modules.
9. Record the board model, board-package version, wiring, tuned parameters, and observed behavior used for the demonstration.

The module prints calibration and runtime diagnostics, including RMS, baseline, gain, detection flags, counters, estimated position, and fault state. These help diagnose microphone input and tune the thresholds.

## Troubleshooting

| Symptom | Items to check |
| --- | --- |
| Controller reports delivery failure | Module power, configured MAC address, matching radio channel, and wireless conditions. |
| Delivery succeeds but nothing happens | Both devices must be built from the same release (packet size). Then check the module serial log, driver power and wiring, latched fault, and whether a previous motion is still running. |
| Command seems delayed | It is waiting in the staging queue. Check `status`, `maxConcurrentMotors`, and `minStartSpacingMs`. |
| Module reports `MOTOR FAULT` during homing | Hall-sensor wiring, active-low output, magnet position, closing direction, mechanical jam, and whether `openDurationMs` is too short for the real stroke. Send mode 1 to retry. |
| Module reports `MOTOR FAULT` when opening | Motor not turning, mechanism jammed at home, or magnet too strong or too close to the sensor. |
| Motor hums but does not move at start or near home | Raise `MIN_DUTY`. |
| Intermediate positions drift | Re-measure `openDurationMs` and `MIN_DUTY`. Home more often (any move to 0 %). |
| Microphone mode never activates | Left-channel selection, I2S pins, baseline value, calibration environment, threshold, and activity frame counts. |
| Module responds to incidental noise | Relative-amplitude threshold, entry persistence, and background conditions during calibration. |
| Commands are rejected | Newline line ending, target spelling, a space before the mode, modes 1–4 only, and a 0–100 percentage for mode 4 only. |
| Compilation fails around PWM, I2S, ESP-NOW callbacks, or `portENTER_CRITICAL` | Board selection and whether the installed ESP32 board package supports the exact API signatures used. |
