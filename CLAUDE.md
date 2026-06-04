# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

PlatformIO/Arduino firmware for an **ESP32-WROOM-32E DevKit** that emits a PWM
square wave whose duty cycle *or* carrier frequency sweeps in a looping triangle,
plus a **Python/Tkinter GUI** (`gui/`) that previews the waveform locally and
drives the board over serial. End use: feeding a Caterpillar joystick PWM input.

## Commands

```sh
# Firmware (run from the repo root)
pio run                 # compile
pio run -t upload       # compile + flash (upload_port=COM15 is pinned in platformio.ini)
pio device monitor      # serial monitor @ 115200

# GUI
pip install -r gui/requirements.txt   # one-time: pyserial (tkinter ships with Python)
python gui/duty_sweep_gui.py
```

The board enumerates on **COM15** (CP210x bridge) — both `upload_port` and
`monitor_port` are hardcoded in `platformio.ini`. If it moves, run
`pio device list` and update both. There is no test suite; verification is done
on hardware (scope the GPIO) or via a scripted pyserial round-trip.

## Architecture

Three firmware translation units under `src/`, plus a standalone GUI:

- **`SweepController` (`.h`/`.cpp`)** — owns the LEDC peripheral and the sweep
  state machine. Two orthogonal axes:
  - `State`: STOPPED / RUNNING / PAUSED / HOLD.
  - `Mode`: DUTY (duty ramps min↔max, carrier fixed at `freqHz_`) or FREQ
    (carrier ramps fmin↔fmax, duty fixed at `dutyFixed_`). Both share `periodMs_`.
  - `update(nowMs)` is the non-blocking heartbeat: it triangle-steps the active
    quantity when the per-step dwell has elapsed. `dwellMs()` derives dwell from
    `period / (2 * stepsPerLeg)`.
  - All hardware writes funnel through two chokepoints: `applyDutyPercent()`
    (duty% → LEDC counts → `ledcWrite`) and `reconfigureCarrier()` (freq →
    `computeResolution` → `ledcSetup`). In FREQ mode every step calls
    `reconfigureCarrier` then re-asserts duty.
- **`CommandParser` (`.h`/`.cpp`)** — non-blocking, line-buffered serial protocol.
  `poll()` accumulates bytes until newline (bounded buffer, over-long lines
  rejected without overflow); `dispatch()` tokenizes and calls validated setters.
  Malformed input prints `ERR: ...` and the firmware keeps running; success prints
  `OK: ...`.
- **`main.cpp`** — thin glue: `loop()` is just `parser.poll()` + `sweep.update(millis())`.
- **`gui/duty_sweep_gui.py`** — Tkinter control panel. Pure-Canvas waveform preview
  (no matplotlib/numpy). Background thread reads serial into a queue drained by an
  `after()` poll. RUN pushes the full config then `start`.

## Critical invariants when editing

- **The GUI mirrors firmware math.** `compute_resolution()` and `dwell_ms()` in
  `duty_sweep_gui.py`, and the constants `MIN_FREQ_HZ`/`MAX_FREQ_HZ`/`LEDC_CLK_HZ`/
  `RES_BITS_MIN`/`RES_BITS_MAX`, are deliberate copies of
  `SweepController::computeResolution`/`dwellMs` and the header constants. **If you
  change one side, change the other**, or the preview lies.
- **LEDC resolution is derived, not fixed.** `computeResolution()` picks the highest
  bits in [10,17] where `2^bits <= 80MHz/freq`. Don't reintroduce a hardcoded
  resolution — duty→counts mapping uses `maxDutyCounts() = (1<<resBits_)-1`, which
  changes with frequency.
- **min < max is enforced at all times** by the setters. Because of this, pushing a
  new min/max pair from the GUI uses a relax-then-set order (set the lower rail to
  the floor first, then max, then min). Preserve this ordering in `_send_config`.
- **Non-blocking is a hard requirement.** No `delay()` in the sweep path (the only
  `delay()` is a one-time port-settle in `setup()`). Step timing must stay on
  `millis()`; do not move LEDC writes into an ISR.
- **GPIO allow-list.** `setPin` rejects non-output pins via `isOutputCapableGpio`
  (excludes flash 6–11 and input-only 34/35/36/39). Keep that guard.

## Hardware note (documented, not coded)

The ESP32 GPIO is **0–3.3 V logic**; the joystick PWM input wants **0–5 V**. A
level shifter / MOSFET buffer is required downstream — the GPIO cannot source 5 V.
This is intentionally a wiring concern, never faked in software.

## Verifying changes

Prefer a scripted serial round-trip over manual monitoring, e.g. open `COM15` at
115200 with pyserial, sleep ~2 s for boot, send commands, read back the `OK:`/
`status` echoes. The firmware's `status` dump is the source of truth for live state.
