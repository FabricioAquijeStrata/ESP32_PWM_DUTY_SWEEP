# ESP32 Duty-Sweep PWM Builder

A PlatformIO / Arduino firmware for the **ESP32-WROOM-32E DevKit** that outputs a
fixed **500 Hz** PWM square wave and continuously sweeps its **duty cycle** in a
looping triangle pattern (ramps up to `max`, back down to `min`, and repeats —
bouncing between the two rails, never dropping to 0% at the loop boundary).

Everything is **configurable at runtime over serial** (115200 baud) — no
reflashing needed to change the sweep range, speed, step size, or output pin.

The 500 Hz carrier is generated entirely by the ESP32 **LEDC** hardware
peripheral. The firmware only updates the duty register live, so the carrier
frequency is never disturbed while the duty ramps. The sweep is stepped with a
non-blocking `millis()` scheduler (no `delay()`), so serial stays responsive at
all times.

---

## ⚠️ Hardware note: 3.3 V logic vs. 5 V target — READ THIS

The ESP32 GPIO drives **0–3.3 V logic only**. The target **Caterpillar joystick
PWM input expects 0–5 V**.

**The GPIO alone cannot produce 5 V.** This is *not* solved in software — duty
cycle changes the pulse width, not the voltage level. To reach a true 0–5 V
swing you **must** add an output stage between the ESP32 and the joystick:

- a **logic-level shifter** (e.g. a 3.3 V → 5 V level-shift module), **or**
- a **MOSFET / transistor buffer** stage driven from a 5 V rail, **or**
- a logic gate / buffer IC powered at 5 V.

Without one of these, the joystick will see at most ~3.3 V high level, which may
read low/incorrectly. Do not expect 5 V on the bare GPIO.

---

## Wiring

| ESP32 pin            | Connects to                                  |
|----------------------|----------------------------------------------|
| **GPIO 18** (default)| PWM input of your **level shifter / buffer** |
| **GND**              | Common ground with the buffer **and** joystick |
| Buffer 5 V output    | Joystick PWM input                           |
| Buffer VCC           | Your 5 V rail                                 |

- Default output is **GPIO 18**. Change it at runtime with `set pin <gpio>`.
- Keep grounds common between the ESP32, the buffer stage, and the joystick.
- Avoid pins 6–11 (on-module flash), and input-only pins 34/35/36/39 — the
  firmware rejects these in `set pin`.

---

## Serial command protocol

- **Baud: 115200**, line-based — type a command and press **Enter**.
- Verbs are case-insensitive. Every successful change echoes an `OK: ...`
  confirmation; bad input prints `ERR: ...` and the firmware keeps running.

There are **two sweep modes**, selected with `mode`:

- **`mode duty`** (default) — the **duty cycle** ramps between `min`/`max` while
  the carrier frequency is held fixed at `freq`.
- **`mode freq`** — the **carrier frequency** ramps between `fmin`/`fmax` while
  the duty is held fixed at `duty`.

Both ramp as a bouncing triangle and share `period` (one full up+down) and `pin`.
Switching mode stops the sweep; issue `start` (or click RUN) to begin the new mode.

| Command            | Description                                              | Valid range            |
|--------------------|----------------------------------------------------------|------------------------|
| `mode duty\|freq`  | Choose what to sweep (stops the sweep)                   | —                      |
| **DUTY mode**      |                                                          |                        |
| `set min <pct>`    | Duty low rail                                            | 0–100, must be `< max` |
| `set max <pct>`    | Duty high rail                                           | 0–100, must be `> min` |
| `set step <pct>`   | Duty increment per step                                  | `> 0`, `<= (max-min)`  |
| `set freq <hz>`    | Fixed carrier; resolution auto-adjusts (see below)       | 100–5000 Hz            |
| **FREQ mode**      |                                                          |                        |
| `set fmin <hz>`    | Frequency low rail                                       | 100–5000, `< fmax`     |
| `set fmax <hz>`    | Frequency high rail                                      | 100–5000, `> fmin`     |
| `set fstep <hz>`   | Frequency increment per step                             | `> 0`, `<= (fmax-fmin)`|
| `set duty <pct>`   | Fixed duty held during the frequency sweep               | 0–100                  |
| **Shared**         |                                                          |                        |
| `set period <ms>`  | Time for one full up+down sweep; dwell/step is derived    | `> 0`                  |
| `set pin <gpio>`   | Output GPIO (LEDC re-attaches live)                       | output-capable GPIO    |
| `start`            | Begin sweeping the active quantity                       | —                      |
| `stop`             | Halt sweep, drive output to 0%                           | —                      |
| `pause` / `resume` | Freeze where we are / continue                           | —                      |
| `hold <pct>`       | Freeze output at a fixed duty (testing)                  | 0–100                  |
| `status`           | Print all params + current state (% and counts)         | —                      |
| `help`             | Print the command list                                   | —                      |

### Defaults at boot
Mode `duty`, `pin=18`, `min=60%`, `max=90%`, `step=1%`, `freq=500 Hz`,
`period=30000 ms` → 30 steps per leg, **500 ms dwell per step**. (Freq-mode
defaults: `fmin=200`, `fmax=2000`, `fstep=50`, `duty=50%`.) Output starts
**STOPPED** (0%); issue `start` to begin.

---

## Carrier frequency / resolution choice

- **Carrier: 500 Hz default, adjustable 100–5000 Hz** via `set freq`.
- **Duty resolution: auto-selected for frequency accuracy** — the firmware picks
  the *highest* LEDC resolution (10–17 bits) that still lands the carrier on the
  requested frequency:

  > LEDC derives the carrier from an 80 MHz clock through a **Q10.8 fractional
  > divider** (8 fractional bits) and a `2^bits` counter:
  > `freq = 80e6 / (divider × 2^bits)`. Because the divider granularity is only
  > 1/256, maxing out the resolution can *miss* the target: at 17-bit, 500 Hz
  > wants divider 312.5, rounds to 313, and emits **499 Hz**. The firmware
  > instead takes the highest resolution whose achievable frequency is within
  > **0.5 Hz** of the best the 10–17 bit window can reach — so 500 Hz drops to
  > 16-bit, where the divider is exactly 625/256 and the scope reads a true
  > **500 Hz**.

  | Frequency | Auto resolution | Counts / 1% duty | Actual carrier |
  |-----------|-----------------|------------------|----------------|
  | 100 Hz    | 17-bit          | ~1310            | 99.97 Hz       |
  | 440 Hz    | 17-bit          | ~1310            | 440.14 Hz      |
  | 500 Hz    | 16-bit          | ~655             | 500.00 Hz      |
  | 1000 Hz   | 15-bit          | ~328             | 1000.00 Hz     |
  | 2500 Hz   | 14-bit          | ~164             | 2500.00 Hz     |
  | 5000 Hz   | 13-bit          | ~82              | 5000.00 Hz     |

  Across 100–5000 Hz the resolution stays ≥ 10-bit (the floor), so 1% (and far
  smaller) steps always resolve cleanly. Percent → counts mapping:
  `counts = round(pct/100 * (2^bits − 1))`. `status` reports both the live
  resolution and the **actual** emitted carrier (`set` vs `actual` Hz).

See the commented derivation and `computeResolution()` in
`src/SweepController.h` / `.cpp`.

---

## Project structure

```
.
├── platformio.ini          # ESP32 / Arduino env, 115200 monitor
├── README.md
├── src/
│   ├── main.cpp             # setup()/loop() glue, non-blocking
│   ├── SweepController.h/.cpp   # LEDC carrier + triangle-sweep state machine
│   └── CommandParser.h/.cpp     # robust non-blocking serial command parser
└── gui/
    ├── duty_sweep_gui.py    # Tkinter control panel + waveform preview
    └── requirements.txt     # pyserial
```

---

## Build / upload / monitor

Requires [PlatformIO](https://platformio.org/) (`pio` CLI or the VS Code extension).

```sh
# Compile
pio run

# Compile + flash to a connected ESP32
pio run -t upload

# Open the serial monitor (115200 baud)
pio device monitor
```

On Windows, if the upload port isn't auto-detected, list ports with
`pio device list` and add `upload_port` / `monitor_port` to `platformio.ini`.

---

## GUI control panel (`gui/duty_sweep_gui.py`)

A self-contained desktop app to drive the board without typing serial commands.
It lets you dial in the frequency, duty min/max, step, period and pin, **preview
the resulting waveform locally**, and then commit with **RUN**.

```sh
pip install -r gui/requirements.txt     # one-time: installs pyserial
python gui/duty_sweep_gui.py
```

**Workflow:**
1. Pick the serial port (e.g. COM15) and click **Connect**.
2. Choose **Duty cycle** or **Frequency** sweep mode (radio buttons); the matching
   parameter fields appear.
3. Edit the parameters — the **waveform preview updates live** as you type:
   - *Duty mode:* top plot = duty triangle over one period; bottom = carrier
     square wave at the fixed frequency/duty.
   - *Frequency mode:* top plot = frequency triangle over one period; bottom = a
     **chirp** square wave whose rate ramps `fmin`→`fmax` at the fixed duty.
   An info line shows the resolution and dwell the firmware will use (mirrors the
   firmware math exactly).
4. Click **RUN** to push the whole config (including the mode) to the board and
   start sweeping. Use **Stop / Pause / Resume / Hold / Status** for live control.

Notes:
- The preview is purely local simulation — it never touches the serial port, so
  you can experiment freely before committing.
- **RUN** sends the full config in a safe order (it momentarily relaxes the lower
  rail so any new min/max pair validates regardless of the board's current
  values), then `start`. **Send config (no start)** does the same without starting.
- Tkinter ships with Python; only `pyserial` is required. Without it the app
  still runs in **preview-only** mode (no serial).

## Example command sequences

**Narrow-band quick test (65–75%, fast 4 s sweep):**
```
set min 65
set max 75
set period 4000
start
status
```

**Freeze at a fixed duty for measurement, then resume sweeping:**
```
hold 70
status
start
```

**Move the output to GPIO 25 and slow the sweep down:**
```
set pin 25
set period 20000
start
```

**Frequency sweep — chirp 300→1500 Hz at a fixed 40% duty over 8 s:**
```
mode freq
set duty 40
set fmin 300
set fmax 1500
set fstep 100
set period 8000
start
```

**Robustness — these print `ERR:` and do NOT crash the firmware:**
```
set min abc        ERR: 'abc' is not a valid number for min
set max 50         ERR: max must be > min   (if min >= 50)
foo                ERR: unknown command 'foo' (type 'help')
set                ERR: 'set' needs a field (min/max/step/period/pin)
```

---

## Notes

- `stop` drives the output to 0%; `pause`/`hold` keep a live level. The sweep
  itself never steps below `min`, so during `start`/`run` it never reaches 0%.
- Changing `pin` at runtime detaches LEDC from the old pin and re-attaches it to
  the new one, re-asserting the current duty — no reflash, no glitch in config.
