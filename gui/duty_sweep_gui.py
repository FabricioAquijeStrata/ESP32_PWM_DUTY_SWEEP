#!/usr/bin/env python3
"""
Duty Sweep Builder - desktop control panel.

A self-contained Tkinter GUI for the ESP32 Duty-Sweep PWM firmware. It supports
both firmware sweep modes:

  - DUTY mode: duty cycle ramps between min/max while the carrier stays fixed.
  - FREQ mode: the carrier frequency ramps between fmin/fmax while the duty is
    held at a fixed value.

You can:
  - pick the mode and dial in its parameters,
  - SIMULATE the resulting waveform locally (the preview never touches the serial
    port - tweak freely, then commit with RUN),
  - connect to the board over serial and drive it (RUN / STOP / PAUSE / RESUME /
    HOLD / STATUS), watching the firmware's OK:/ERR: replies in a log.

Only dependency beyond the Python standard library is pyserial (for the serial
link). The waveform preview is drawn on a plain Tk Canvas, so no matplotlib /
numpy is needed. If pyserial is missing the GUI still runs in preview-only mode.

Run:  python duty_sweep_gui.py
"""

import math
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox

# pyserial is optional: without it, the GUI is preview-only.
try:
    import serial
    import serial.tools.list_ports as list_ports
    SERIAL_AVAILABLE = True
except Exception:  # pragma: no cover - depends on host env
    SERIAL_AVAILABLE = False

# --- Must mirror the firmware constants in src/SweepController.h ---------------
BAUD = 115200
MIN_FREQ_HZ = 100
MAX_FREQ_HZ = 5000
LEDC_CLK_HZ = 80_000_000
RES_BITS_MIN = 10
RES_BITS_MAX = 17
RES_FREQ_TOL_HZ = 0.5


def achievable_freq(freq_hz, bits):
    """Frequency the LEDC hardware actually emits for (freq_hz, bits).

    Mirrors SweepController::achievableFreq: the timer divider is Q10.8, so the
    register value N = round(ideal) is clamped to [256, 2^18 - 1] (divider in
    [1.0, ~1024))."""
    if freq_hz <= 0:
        freq_hz = 1
    ideal = LEDC_CLK_HZ * 256 / (freq_hz * (1 << bits))
    n = int(ideal + 0.5)                       # round half up, like C lround
    n = max(256, min(n, (1 << 18) - 1))
    return LEDC_CLK_HZ * 256 / (n * (1 << bits))


def compute_resolution(freq_hz):
    """LEDC resolution (bits) chosen at freq_hz, clamped [10, 17].

    Identical algorithm to SweepController::computeResolution: highest resolution
    whose achievable carrier is within RES_FREQ_TOL_HZ of the closest the window
    can reach, so the preview reports exactly what the firmware will choose."""
    if freq_hz <= 0:
        freq_hz = 1
    best_err = min(abs(achievable_freq(freq_hz, b) - freq_hz)
                   for b in range(RES_BITS_MIN, RES_BITS_MAX + 1))
    chosen = RES_BITS_MIN
    for b in range(RES_BITS_MIN, RES_BITS_MAX + 1):
        if abs(achievable_freq(freq_hz, b) - freq_hz) <= best_err + RES_FREQ_TOL_HZ:
            chosen = b
    return chosen


def dwell_ms(lo, hi, step, period_ms):
    """Per-step dwell, mirroring SweepController::dwellMs() for either mode."""
    span = hi - lo
    steps_per_leg = max(1, round(span / step)) if step > 0 else 1
    return max(1, int(period_ms) // (2 * steps_per_leg))


class DutySweepGUI(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Duty Sweep Builder - control panel")
        self.geometry("980x680")
        self.minsize(880, 600)

        self.ser = None                     # serial.Serial when connected
        self.reader_thread = None
        self.reader_stop = threading.Event()
        self.rx_queue = queue.Queue()       # lines received from the board

        # Parameter variables (StringVar so we can validate text input safely).
        self.var_mode = tk.StringVar(value="duty")    # "duty" | "freq"
        self.var_port = tk.StringVar()
        # Duty-mode params:
        self.var_freq = tk.StringVar(value="500")     # fixed carrier
        self.var_min = tk.StringVar(value="60")
        self.var_max = tk.StringVar(value="90")
        self.var_step = tk.StringVar(value="1")
        # Freq-mode params:
        self.var_fmin = tk.StringVar(value="200")
        self.var_fmax = tk.StringVar(value="2000")
        self.var_fstep = tk.StringVar(value="50")
        self.var_dutyfixed = tk.StringVar(value="50")  # fixed duty during freq sweep
        # Shared:
        self.var_period = tk.StringVar(value="30000")
        self.var_pin = tk.StringVar(value="18")
        self.var_hold = tk.StringVar(value="75")
        self.var_status = tk.StringVar(value="Disconnected")

        self._build_ui()
        self._refresh_ports()
        self._on_mode_change()
        self._redraw_preview()

        # Re-draw the preview whenever any parameter changes.
        for v in (self.var_freq, self.var_min, self.var_max, self.var_step,
                  self.var_fmin, self.var_fmax, self.var_fstep,
                  self.var_dutyfixed, self.var_period):
            v.trace_add("write", lambda *_: self._redraw_preview())

        self.after(50, self._drain_rx)              # poll incoming serial lines
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    # ------------------------------------------------------------------ UI ----
    def _build_ui(self):
        root = ttk.Frame(self, padding=8)
        root.pack(fill="both", expand=True)
        root.columnconfigure(1, weight=1)
        root.rowconfigure(0, weight=1)

        # ---- Left: controls --------------------------------------------------
        left = ttk.Frame(root)
        left.grid(row=0, column=0, sticky="ns", padx=(0, 8))

        # Connection box
        conn = ttk.LabelFrame(left, text="Connection", padding=8)
        conn.pack(fill="x", pady=(0, 6))
        ttk.Label(conn, text="Port").grid(row=0, column=0, sticky="w")
        self.port_combo = ttk.Combobox(conn, textvariable=self.var_port,
                                       width=14, state="readonly")
        self.port_combo.grid(row=0, column=1, sticky="ew", padx=4)
        ttk.Button(conn, text="Refresh", command=self._refresh_ports).grid(
            row=0, column=2, padx=2)
        self.btn_connect = ttk.Button(conn, text="Connect",
                                      command=self._toggle_connect)
        self.btn_connect.grid(row=1, column=0, columnspan=3, sticky="ew", pady=(6, 0))
        if not SERIAL_AVAILABLE:
            self.btn_connect.state(["disabled"])
            ttk.Label(conn, text="pyserial not installed -\npreview-only mode",
                      foreground="#b00").grid(row=2, column=0, columnspan=3,
                                              sticky="w", pady=(6, 0))

        # Mode selector
        modef = ttk.LabelFrame(left, text="Sweep mode", padding=8)
        modef.pack(fill="x", pady=(0, 6))
        self._mode_frame = modef
        ttk.Radiobutton(modef, text="Duty cycle", value="duty",
                        variable=self.var_mode,
                        command=self._on_mode_change).pack(side="left", padx=4)
        ttk.Radiobutton(modef, text="Frequency", value="freq",
                        variable=self.var_mode,
                        command=self._on_mode_change).pack(side="left", padx=4)

        # Duty-mode parameters
        self.duty_frame = ttk.LabelFrame(left, text="Duty sweep (fixed carrier)",
                                         padding=8)
        self.duty_frame.columnconfigure(1, weight=1)

        def prow(parent, r, label, var, hint):
            ttk.Label(parent, text=label).grid(row=r, column=0, sticky="w")
            ttk.Entry(parent, textvariable=var, width=10).grid(
                row=r, column=1, sticky="ew", padx=4, pady=2)
            ttk.Label(parent, text=hint, foreground="#666").grid(
                row=r, column=2, sticky="w")

        prow(self.duty_frame, 0, "Duty min (%)", self.var_min, "0-100, < max")
        prow(self.duty_frame, 1, "Duty max (%)", self.var_max, "0-100, > min")
        prow(self.duty_frame, 2, "Duty step (%)", self.var_step, "> 0")
        prow(self.duty_frame, 3, "Carrier (Hz)", self.var_freq,
             f"{MIN_FREQ_HZ}-{MAX_FREQ_HZ}")

        # Freq-mode parameters
        self.freq_frame = ttk.LabelFrame(left, text="Frequency sweep (fixed duty)",
                                         padding=8)
        self.freq_frame.columnconfigure(1, weight=1)
        prow(self.freq_frame, 0, "Freq min (Hz)", self.var_fmin,
             f"{MIN_FREQ_HZ}-{MAX_FREQ_HZ}, < max")
        prow(self.freq_frame, 1, "Freq max (Hz)", self.var_fmax,
             f"{MIN_FREQ_HZ}-{MAX_FREQ_HZ}, > min")
        prow(self.freq_frame, 2, "Freq step (Hz)", self.var_fstep, "> 0")
        prow(self.freq_frame, 3, "Fixed duty (%)", self.var_dutyfixed, "0-100")

        # Shared parameters
        shared = ttk.LabelFrame(left, text="Shared", padding=8)
        shared.pack(fill="x", pady=(6, 6))
        shared.columnconfigure(1, weight=1)
        prow(shared, 0, "Sweep period (ms)", self.var_period, "full up+down")
        prow(shared, 1, "GPIO pin", self.var_pin, "out-capable")

        # Action buttons
        actions = ttk.LabelFrame(left, text="Actions", padding=8)
        actions.pack(fill="x")
        self.btn_run = ttk.Button(actions, text="▶  RUN  (send config + start)",
                                  command=self._run)
        self.btn_run.pack(fill="x", pady=2)
        ttk.Button(actions, text="Send config (no start)",
                   command=self._send_config).pack(fill="x", pady=2)
        rowf = ttk.Frame(actions)
        rowf.pack(fill="x", pady=2)
        ttk.Button(rowf, text="Stop", command=lambda: self._send("stop")).pack(
            side="left", expand=True, fill="x", padx=1)
        ttk.Button(rowf, text="Pause", command=lambda: self._send("pause")).pack(
            side="left", expand=True, fill="x", padx=1)
        ttk.Button(rowf, text="Resume", command=lambda: self._send("resume")).pack(
            side="left", expand=True, fill="x", padx=1)
        holdf = ttk.Frame(actions)
        holdf.pack(fill="x", pady=2)
        ttk.Button(holdf, text="Hold at", command=self._hold).pack(
            side="left", padx=(0, 4))
        ttk.Entry(holdf, textvariable=self.var_hold, width=6).pack(side="left")
        ttk.Label(holdf, text="%").pack(side="left")
        ttk.Button(holdf, text="Status", command=lambda: self._send("status")).pack(
            side="right")

        # ---- Right: preview + log -------------------------------------------
        right = ttk.Frame(root)
        right.grid(row=0, column=1, sticky="nsew")
        right.rowconfigure(0, weight=3)
        right.rowconfigure(2, weight=2)
        right.columnconfigure(0, weight=1)

        prev = ttk.LabelFrame(right, text="Waveform preview (simulated)", padding=4)
        prev.grid(row=0, column=0, sticky="nsew")
        prev.rowconfigure(0, weight=1)
        prev.columnconfigure(0, weight=1)
        self.canvas = tk.Canvas(prev, background="#0d1117", highlightthickness=0)
        self.canvas.grid(row=0, column=0, sticky="nsew")
        self.canvas.bind("<Configure>", lambda e: self._redraw_preview())

        self.info = ttk.Label(right, text="", foreground="#333")
        self.info.grid(row=1, column=0, sticky="w", pady=(4, 2))

        logf = ttk.LabelFrame(right, text="Serial log", padding=4)
        logf.grid(row=2, column=0, sticky="nsew")
        logf.rowconfigure(0, weight=1)
        logf.columnconfigure(0, weight=1)
        self.log = tk.Text(logf, height=8, wrap="none", background="#111",
                           foreground="#cfc", insertbackground="#cfc")
        self.log.grid(row=0, column=0, sticky="nsew")
        sb = ttk.Scrollbar(logf, command=self.log.yview)
        sb.grid(row=0, column=1, sticky="ns")
        self.log.configure(yscrollcommand=sb.set)

        # Status bar
        ttk.Label(self, textvariable=self.var_status, relief="sunken",
                  anchor="w", padding=2).pack(fill="x", side="bottom")

    def _on_mode_change(self):
        """Show only the active mode's parameter frame, then redraw. Both frames
        live just after the mode selector; we re-pack the active one before the
        shared frame so ordering stays stable."""
        if self.var_mode.get() == "duty":
            self.freq_frame.pack_forget()
            self.duty_frame.pack(fill="x", pady=(0, 6), after=self._mode_frame)
        else:
            self.duty_frame.pack_forget()
            self.freq_frame.pack(fill="x", pady=(0, 6), after=self._mode_frame)
        self._redraw_preview()

    # -------------------------------------------------------------- serial ----
    def _refresh_ports(self):
        ports = []
        if SERIAL_AVAILABLE:
            ports = [p.device for p in list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and not self.var_port.get():
            self.var_port.set(ports[0])

    def _toggle_connect(self):
        if self.ser and self.ser.is_open:
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        port = self.var_port.get()
        if not port:
            messagebox.showwarning("No port", "Select a serial port first.")
            return
        try:
            self.ser = serial.Serial(port, BAUD, timeout=0.1)
        except Exception as exc:
            messagebox.showerror("Connect failed", str(exc))
            self.ser = None
            return
        self.reader_stop.clear()
        self.reader_thread = threading.Thread(target=self._reader, daemon=True)
        self.reader_thread.start()
        self.btn_connect.configure(text="Disconnect")
        self.var_status.set(f"Connected to {port} @ {BAUD}")
        self._log(f"--- connected to {port} ---")

    def _disconnect(self):
        self.reader_stop.set()
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.btn_connect.configure(text="Connect")
        self.var_status.set("Disconnected")
        self._log("--- disconnected ---")

    def _reader(self):
        """Background thread: push complete lines onto rx_queue."""
        buf = b""
        while not self.reader_stop.is_set() and self.ser and self.ser.is_open:
            try:
                data = self.ser.read(256)
            except Exception:
                break
            if data:
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    self.rx_queue.put(line.decode(errors="replace").rstrip("\r"))

    def _drain_rx(self):
        try:
            while True:
                line = self.rx_queue.get_nowait()
                self._log(line)
        except queue.Empty:
            pass
        self.after(50, self._drain_rx)

    def _send(self, cmd):
        """Send one command line to the board (if connected)."""
        if not (self.ser and self.ser.is_open):
            self._log(f"(not connected) would send: {cmd}")
            return False
        try:
            self.ser.write((cmd + "\n").encode())
            self._log(f">> {cmd}")
            time.sleep(0.02)            # let the firmware echo before the next line
            return True
        except Exception as exc:
            self._log(f"!! send failed: {exc}")
            return False

    # ----------------------------------------------------------- commands ----
    def _read_params(self):
        """Validate the fields for the active mode. Return a dict or None."""
        mode = self.var_mode.get()
        try:
            period = int(float(self.var_period.get()))
            pin = int(float(self.var_pin.get()))
            if mode == "duty":
                freq = int(float(self.var_freq.get()))
                dmin = float(self.var_min.get())
                dmax = float(self.var_max.get())
                step = float(self.var_step.get())
            else:
                fmin = int(float(self.var_fmin.get()))
                fmax = int(float(self.var_fmax.get()))
                fstep = int(float(self.var_fstep.get()))
                dutyfixed = float(self.var_dutyfixed.get())
        except ValueError:
            messagebox.showerror("Invalid input", "All fields must be numbers.")
            return None

        errs = []
        if period <= 0:
            errs.append("period must be > 0 ms")
        if mode == "duty":
            if not (MIN_FREQ_HZ <= freq <= MAX_FREQ_HZ):
                errs.append(f"carrier must be {MIN_FREQ_HZ}-{MAX_FREQ_HZ} Hz")
            if not (0 <= dmin <= 100) or not (0 <= dmax <= 100):
                errs.append("duty min/max must be 0-100%")
            if dmin >= dmax:
                errs.append("duty min must be < max")
            if step <= 0:
                errs.append("step must be > 0")
            elif step > (dmax - dmin):
                errs.append("step must be <= (max - min)")
            if errs:
                messagebox.showerror("Invalid parameters", "\n".join(errs))
                return None
            return dict(mode="duty", freq=freq, dmin=dmin, dmax=dmax,
                        step=step, period=period, pin=pin)
        else:
            if not (MIN_FREQ_HZ <= fmin <= MAX_FREQ_HZ) or \
               not (MIN_FREQ_HZ <= fmax <= MAX_FREQ_HZ):
                errs.append(f"freq rails must be {MIN_FREQ_HZ}-{MAX_FREQ_HZ} Hz")
            if fmin >= fmax:
                errs.append("freq min must be < max")
            if fstep <= 0:
                errs.append("freq step must be > 0")
            elif fstep > (fmax - fmin):
                errs.append("freq step must be <= (fmax - fmin)")
            if not (0 <= dutyfixed <= 100):
                errs.append("fixed duty must be 0-100%")
            if errs:
                messagebox.showerror("Invalid parameters", "\n".join(errs))
                return None
            return dict(mode="freq", fmin=fmin, fmax=fmax, fstep=fstep,
                        dutyfixed=dutyfixed, period=period, pin=pin)

    def _send_config(self, then_start=False):
        p = self._read_params()
        if p is None:
            return
        self._send("set pin {}".format(p["pin"]))
        if p["mode"] == "duty":
            self._send("mode duty")
            self._send(f"set freq {p['freq']}")
            # Relax the lower rail first so any new max/min pair validates.
            self._send("set min 0")
            self._send(f"set max {p['dmax']:g}")
            self._send(f"set min {p['dmin']:g}")
            self._send(f"set step {p['step']:g}")
        else:
            self._send("mode freq")
            self._send(f"set duty {p['dutyfixed']:g}")
            self._send(f"set fmin {MIN_FREQ_HZ}")     # relax lower rail
            self._send(f"set fmax {p['fmax']}")
            self._send(f"set fmin {p['fmin']}")
            self._send(f"set fstep {p['fstep']}")
        self._send(f"set period {p['period']}")
        if then_start:
            self._send("start")

    def _run(self):
        self._send_config(then_start=True)

    def _hold(self):
        try:
            v = float(self.var_hold.get())
        except ValueError:
            messagebox.showerror("Invalid input", "Hold value must be a number.")
            return
        if not (0 <= v <= 100):
            messagebox.showerror("Invalid input", "Hold value must be 0-100%.")
            return
        self._send(f"hold {v:g}")

    # ------------------------------------------------------------ preview ----
    def _redraw_preview(self):
        c = self.canvas
        c.delete("all")
        w = c.winfo_width()
        h = c.winfo_height()
        if w < 50 or h < 50:
            return

        def fnum(var, default):
            try:
                return float(var.get())
            except ValueError:
                return default

        period = fnum(self.var_period, 30000)
        gap = 28
        top_h = int(h * 0.55)

        if self.var_mode.get() == "duty":
            dmin = fnum(self.var_min, 60)
            dmax = fnum(self.var_max, 90)
            step = fnum(self.var_step, 1)
            freq = fnum(self.var_freq, 500)
            self._draw_envelope(c, 8, 8, w - 16, top_h - 16, dmin, dmax, step,
                                "Duty cycle vs time (sweep envelope)", "%",
                                0, 100)
            self._draw_carrier(c, 8, top_h + gap, w - 16, h - top_h - gap - 8,
                               freq, dmax)
            res = compute_resolution(int(freq)) if freq > 0 else RES_BITS_MIN
            dwell = dwell_ms(dmin, dmax, step if step > 0 else 1, period)
            steps = max(1, round((dmax - dmin) / step)) if step > 0 else 0
            self.info.configure(
                text=(f"DUTY sweep  |  carrier {int(freq)} Hz -> {res}-bit "
                      f"({(1 << res) - 1} counts)  |  {steps} steps/leg, "
                      f"dwell {dwell} ms  |  period {period:g} ms"))
        else:
            fmin = fnum(self.var_fmin, 200)
            fmax = fnum(self.var_fmax, 2000)
            fstep = fnum(self.var_fstep, 50)
            duty = fnum(self.var_dutyfixed, 50)
            # Pad the envelope's y-range a touch beyond the rails for headroom.
            pad = max(1.0, (fmax - fmin) * 0.1)
            self._draw_envelope(c, 8, 8, w - 16, top_h - 16, fmin, fmax, fstep,
                                "Carrier frequency vs time (sweep envelope)", "Hz",
                                max(0, fmin - pad), fmax + pad)
            self._draw_chirp(c, 8, top_h + gap, w - 16, h - top_h - gap - 8,
                             fmin, fmax, duty)
            r_lo = compute_resolution(int(fmin)) if fmin > 0 else RES_BITS_MIN
            r_hi = compute_resolution(int(fmax)) if fmax > 0 else RES_BITS_MIN
            dwell = dwell_ms(fmin, fmax, fstep if fstep > 0 else 1, period)
            steps = max(1, round((fmax - fmin) / fstep)) if fstep > 0 else 0
            self.info.configure(
                text=(f"FREQ sweep  |  {int(fmin)}-{int(fmax)} Hz, {duty:g}% duty  "
                      f"|  resolution {r_hi}..{r_lo}-bit  |  {steps} steps/leg, "
                      f"dwell {dwell} ms  |  period {period:g} ms"))

    def _draw_axes(self, c, x, y, w, h, title):
        c.create_rectangle(x, y, x + w, y + h, outline="#30363d")
        c.create_text(x + 6, y + 2, text=title, anchor="nw",
                      fill="#8b949e", font=("Segoe UI", 8))

    def _draw_envelope(self, c, x, y, w, h, lo, hi, step, title, unit, ymin, ymax):
        """Generic triangle envelope: value ramps lo->hi->lo over one period."""
        self._draw_axes(c, x, y, w, h, title)
        pad = 34
        px, py = x + pad, y + 16
        pw, ph = w - pad - 8, h - 16 - pad
        if ymax <= ymin:
            ymax = ymin + 1

        def sx(frac):
            return px + frac * pw

        def sy(val):
            return py + (1 - (val - ymin) / (ymax - ymin)) * ph

        # Gridlines + labels at lo and hi rails.
        for v in (lo, hi):
            yy = sy(v)
            c.create_line(px, yy, px + pw, yy, fill="#1f6feb", dash=(2, 2))
            c.create_text(px - 4, yy, text=f"{v:g}{unit}", anchor="e",
                          fill="#8b949e", font=("Segoe UI", 7))

        # Quantized triangle so the staircase is visible with few steps.
        steps = max(1, round((hi - lo) / step)) if step > 0 else 1
        pts = []
        for i in range(steps + 1):                       # up leg
            val = lo + i * (hi - lo) / steps
            pts.append((sx(0.5 * i / steps), sy(val)))
        for i in range(1, steps + 1):                    # down leg
            val = hi - i * (hi - lo) / steps
            pts.append((sx(0.5 + 0.5 * i / steps), sy(val)))
        flat = [coord for p in pts for coord in p]
        if len(flat) >= 4:
            c.create_line(*flat, fill="#3fb950", width=2)
        c.create_text(px + pw, y + h - 4, text="t (one period)", anchor="se",
                      fill="#8b949e", font=("Segoe UI", 7))

    def _draw_carrier(self, c, x, y, w, h, freq, duty):
        """Square wave at a single fixed frequency (duty-mode carrier preview)."""
        self._draw_axes(c, x, y, w, h,
                        f"Carrier square wave @ {int(freq)} Hz, {duty:g}% duty")
        pad = 34
        px, py = x + pad, y + 14
        pw, ph = w - pad - 8, h - 14 - 18
        hi, lo = py, py + ph
        c.create_text(px - 4, hi, text="3.3V", anchor="e", fill="#8b949e",
                      font=("Segoe UI", 7))
        c.create_text(px - 4, lo, text="0V", anchor="e", fill="#8b949e",
                      font=("Segoe UI", 7))

        cycles = 4
        duty_frac = min(max(duty / 100.0, 0.0), 1.0)
        seg = pw / cycles
        pts = [(px, lo)]
        xx = px
        for _ in range(cycles):
            high_w = seg * duty_frac
            pts += [(xx, hi), (xx + high_w, hi), (xx + high_w, lo), (xx + seg, lo)]
            xx += seg
        c.create_line(*[v for p in pts for v in p], fill="#f0883e", width=2)
        c.create_text(px + pw, y + h - 4, text=f"{cycles} cycles", anchor="se",
                      fill="#8b949e", font=("Segoe UI", 7))

    def _draw_chirp(self, c, x, y, w, h, fmin, fmax, duty):
        """Chirp square wave: instantaneous frequency ramps fmin->fmax across the
        width at the fixed duty - a visual stand-in for the frequency sweep."""
        self._draw_axes(c, x, y, w, h,
                        f"Carrier (chirp {int(fmin)}->{int(fmax)} Hz, {duty:g}% duty)")
        pad = 34
        px, py = x + pad, y + 14
        pw, ph = w - pad - 8, h - 14 - 18
        hi, lo = py, py + ph
        c.create_text(px - 4, hi, text="3.3V", anchor="e", fill="#8b949e",
                      font=("Segoe UI", 7))
        c.create_text(px - 4, lo, text="0V", anchor="e", fill="#8b949e",
                      font=("Segoe UI", 7))

        duty_frac = min(max(duty / 100.0, 0.0), 1.0)
        favg = max(1.0, (fmin + fmax) / 2.0)
        target_cycles = 14.0                 # how many cycles to show across width
        k = target_cycles / favg             # phase scale so total cycles ~= target

        n = 600
        phase = 0.0
        pts = []
        prev_level = None
        for i in range(n + 1):
            u = i / n
            f = fmin + (fmax - fmin) * u
            phase += f * k / n
            level = hi if (phase - math.floor(phase)) < duty_frac else lo
            xx = px + u * pw
            if prev_level is None:
                pts.append((xx, level))
            elif level != prev_level:
                pts.append((xx, prev_level))     # vertical edge
                pts.append((xx, level))
            else:
                pts.append((xx, level))
            prev_level = level
        c.create_line(*[v for p in pts for v in p], fill="#f0883e", width=2)
        c.create_text(px + pw, y + h - 4, text="faster ->", anchor="se",
                      fill="#8b949e", font=("Segoe UI", 7))

    # --------------------------------------------------------------- misc ----
    def _log(self, text):
        self.log.insert("end", text + "\n")
        self.log.see("end")

    def _on_close(self):
        self._disconnect()
        self.destroy()


if __name__ == "__main__":
    DutySweepGUI().mainloop()
