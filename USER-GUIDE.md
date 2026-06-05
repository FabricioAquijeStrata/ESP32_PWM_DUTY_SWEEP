# Duty Sweep Builder — User Guide

A step-by-step guide to operating the ESP32 PWM sweep generator, both from the
**GUI control panel** and from the **serial command line**. For build/flash
details and architecture see `README.md` and `CLAUDE.md`.

---

## 1. What the device does

It produces a PWM square wave on one ESP32 GPIO and **sweeps it in a repeating
triangle** — ramping up to a high rail, back down to a low rail, and bouncing
between the two forever. There are two sweep modes:

| Mode | What ramps | What stays fixed |
|------|------------|------------------|
| **Duty** (default) | Duty cycle (`min` ↔ `max`) | Carrier frequency |
| **Frequency** | Carrier frequency (`fmin` ↔ `fmax`) | Duty cycle |

The carrier never glitches to 0% at the loop boundary — it bounces off the rails.

---

## 2. ⚠️ Wiring — read before connecting the joystick

The ESP32 output is **0–3.3 V logic only**. The Caterpillar joystick PWM input
expects **0–5 V**. You **must** put a **level shifter or MOSFET/transistor buffer**
between the ESP32 GPIO and the joystick — the GPIO cannot reach 5 V on its own.

```
ESP32 GPIO 18 ──> [level shifter / buffer @ 5V] ──> joystick PWM input
        GND  ─────────── common ground ───────────  joystick GND
```

- Default output pin is **GPIO 18** (changeable).
- Keep all grounds common.
- Probe the GPIO with a scope/logic analyzer to confirm the waveform.

---

## 3. Quick start (GUI)

1. Plug in the ESP32 (it should appear as **COM15**).
2. Install the one dependency and launch the panel:
   ```sh
   pip install -r gui/requirements.txt
   python gui/duty_sweep_gui.py
   ```
3. Select the port (**COM15**) and click **Connect**.
4. Pick **Duty cycle** or **Frequency** sweep mode.
5. Edit the parameters — the **preview updates live** (no signal is sent yet).
6. Click **▶ RUN** to send the configuration and start sweeping.
7. Use **Stop / Pause / Resume / Hold / Status** as needed.

> The preview is a *simulation* — it never touches the hardware. Dial everything
> in, confirm the shape, then commit with RUN.

### Reading the preview

- **Duty mode:** top = duty-% triangle over one sweep period (with the step
  staircase); bottom = the carrier square wave at the fixed frequency/duty.
- **Frequency mode:** top = frequency triangle over one period; bottom = a
  **chirp** square wave that speeds up `fmin`→`fmax` at the fixed duty.
- The info line under the plot shows the LEDC resolution and the per-step dwell
  the firmware will actually use.

### Buttons

| Button | Effect |
|--------|--------|
| **RUN** | Push the whole config (mode + all params) to the board, then `start`. |
| **Send config (no start)** | Push the config but don't start sweeping. |
| **Stop** | Halt and drive the output to 0%. |
| **Pause / Resume** | Freeze in place / continue. |
| **Hold at __ %** | Freeze the output at a fixed duty (handy for measurement). |
| **Status** | Print the board's full live state to the log. |

---

## 4. Parameters explained

**Duty mode**
- **Duty min / max (%)** — the low and high rails of the duty sweep (`min < max`).
- **Duty step (%)** — how much the duty changes each step (e.g. 1%). Must be
  `> 0` and `≤ (max − min)`.
- **Carrier (Hz)** — the fixed frequency of the square wave, 100–5000 Hz.

**Frequency mode**
- **Freq min / max (Hz)** — the rails of the frequency sweep, 100–5000 Hz
  (`fmin < fmax`).
- **Freq step (Hz)** — frequency change per step. Must be `> 0` and `≤ (fmax − fmin)`.
- **Fixed duty (%)** — the duty held constant while the frequency sweeps.

**Shared**
- **Sweep period (ms)** — time for one full up-and-down sweep. The firmware derives
  the per-step dwell as `period / (2 × steps-per-leg)`.
- **GPIO pin** — output pin. Avoid 6–11 (flash) and 34/35/36/39 (input-only); the
  firmware rejects those.

### About frequency & resolution
The duty resolution is chosen automatically for *frequency accuracy*: the firmware
uses the highest LEDC resolution (10–17-bit) that still lands the carrier on the
frequency you asked for. The LEDC divider has limited granularity, so maxing out
the resolution can be off by ~1 Hz (e.g. 500 Hz at 17-bit actually emits 499 Hz);
the firmware backs off one bit when that gets the carrier on target (500 Hz runs
at 16-bit and reads a true 500 Hz). Across 100–5000 Hz the resolution stays
≥ 10-bit, so 1% duty steps are always clean. You don't set this — `Status` reports
both the resolution and the **actual** emitted carrier.

---

## 5. Serial command line (alternative to the GUI)

Connect any terminal to **COM15 @ 115200**, or use `pio device monitor`. Type a
command and press Enter. Commands are case-insensitive; the board echoes `OK: …`
on success and `ERR: …` on bad input (it never crashes on garbage). Type `help`
for the full list, `status` for current state.

**Example — narrow duty band, fast 4 s sweep:**
```
mode duty
set min 65
set max 75
set freq 500
set period 4000
start
```

**Example — frequency chirp 300→1500 Hz at 40% duty over 8 s:**
```
mode freq
set duty 40
set fmin 300
set fmax 1500
set fstep 100
set period 8000
start
```

**Freeze for measurement, then resume:**
```
hold 70
status
start
```

---

## 6. Troubleshooting

| Symptom | Likely cause / fix |
|---------|--------------------|
| GUI shows "pyserial not installed" | Run `pip install -r gui/requirements.txt`. The GUI still previews without it, but can't connect. |
| Can't connect / no COM15 | Check the USB cable and CP210x driver; click **Refresh**; confirm with `pio device list`. |
| `ERR: min must be < max` etc. | A parameter violates a rule — fix the value. The GUI validates before sending too. |
| Output only reaches ~3.3 V | Expected — add the level shifter/buffer (see §2). The GPIO can't drive 5 V. |
| Switched mode but nothing sweeps | Changing mode stops the sweep on purpose. Click **RUN** (or send `start`). |
| Duty briefly glitches when frequency steps | Expected in frequency mode — each step reprograms the LEDC timer. |
