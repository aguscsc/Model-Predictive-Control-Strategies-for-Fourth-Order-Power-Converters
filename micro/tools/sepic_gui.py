#!/usr/bin/python3
"""
sepic_gui.py -- graphical front end for the sepic_duty firmware.

    /usr/bin/python3 micro/tools/sepic_gui.py            (port found by id)
    /usr/bin/python3 micro/tools/sepic_gui.py --port /dev/ttyUSB0

It sends the SAME serial commands as the terminal (miniterm) and saves captures
exactly like sepic_capture.py (it calls its save_capture()), so both ways of
working stay interchangeable. Close the terminal first: one program per port.

What it does:
  - polls the board twice a second ('m' measurements, 'k' status) and shows
    mode, vo, currents, duty, Kalman estimates, ISR time, ADC errors
  - buttons for duty (set / +-1 % / ramp in steps / 0), MPC on, PI on, off,
    clear fault, zero currents, reset filter
  - captures: normal ('x'), duty step ('xs'), fetch the 'on' / 'pi' recording,
    triggered ('xt': arm, perturb whenever you like, the board keeps ~5 ms
    before and ~15 ms after the iL1/iL2 jump; fetched automatically);
    saved to micro/data/noise and plotted in the "Last capture" tab
  - trends of the last 2 minutes, and a console that shows the board's text
    and accepts any command (the terminal is still there when you need it)

Closing the window does NOT change the duty: the board keeps running.
"""

import argparse
import collections
import datetime as dt
import math
import pathlib
import queue
import re
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

import numpy as np
import serial
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import sepic_capture as sc  # noqa: E402  (same folder: default_port, save_capture, DEFAULT_OUT)

POLL_MS = 500          # one poll command every 0.5 s, alternating 'm' and 'k'
TREND_S = 120.0        # seconds of history in the trends tab
RAMP_STEP = 10.0       # % per step when ramping the duty by hand
RAMP_PAUSE_MS = 700    # pause between ramp steps

MODE_COLORS = {"manual": "#6b7280", "MPC": "#15803d", "PI": "#1d4ed8", "FAULT": "#b91c1c", "?": "#6b7280"}

RE_M = re.compile(r"D=\s*(-?[\d.]+)%\s+iL1=\s*(-?[\d.]+) A\s+iL2=\s*(-?[\d.]+) A\s+vCs=\s*(-?[\d.]+) V\s+vo\s*=\s*(-?[\d.]+) V")
RE_K1 = re.compile(r"mode=(\w+)\s+applied duty=\s*(-?[\d.]+) %\s+adcTimeouts=(\d+)\s+adcOverflows=(\d+)")
RE_K2 = re.compile(r"vCs\^=\s*(-?[\d.]+) V\s+w=\[\s*(-?[\d.]+) V,\s*(-?[\d.]+) A,\s*(-?[\d.]+) A\]")
RE_K3 = re.compile(r"innov mean \[mA mA mV\]=\[([^\]]*)\]\s+rms=\[([^\]]*)\]\s+expected=\[([^\]]*)\]")
RE_K4 = re.compile(r"ISR takes\s+(-?[\d.]+) us \(max\s+(-?[\d.]+).*resets=(\d+)")
RE_STAMP = re.compile(r"params (.+)$")


# ----------------------------------------------------------------------------
# serial link: a reader thread turns the byte stream into events for the GUI
# ----------------------------------------------------------------------------
class Link:
    def __init__(self, port, baud, events):
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.events = events
        self.lock = threading.Lock()
        self.alive = True
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def send(self, text):
        with self.lock:
            self.ser.write((text + "\r").encode("ascii"))
            self.ser.flush()

    def close(self):
        self.alive = False
        try:
            self.ser.close()
        except Exception:
            pass

    def _reader(self):
        header, rows, in_cap, in_data, stamp = {}, [], False, False, None
        while self.alive:
            try:
                raw = self.ser.readline()
            except Exception as e:                       # unplugged, port closed
                if self.alive:
                    self.events.put(("error", str(e)))
                return
            if not raw:
                continue
            line = raw.decode("ascii", errors="replace").strip()
            # the firmware echoes what we type after its "> " prompt
            while line.startswith(">"):
                line = line[1:].strip()
            if not line:
                continue
            if line == "CAP_BEGIN":
                header, rows, in_cap, in_data = {}, [], True, False
                stamp = dt.datetime.now()
                self.events.put(("cap_start", None))
                continue
            if in_cap:
                if line == "CAP_END":
                    in_cap = False
                    self.events.put(("capture", (header, rows, stamp)))
                elif line == "DATA":
                    in_data = True
                elif in_data:
                    rows.append(line.split(","))
                    if len(rows) % 200 == 0:
                        self.events.put(("cap_progress", len(rows)))
                else:
                    k, _, v = line.partition("=")
                    header[k] = v
                continue
            self.events.put(("line", line))


# ----------------------------------------------------------------------------
# the window
# ----------------------------------------------------------------------------
class App:
    def __init__(self, root, port, baud, out):
        self.root, self.port_default, self.baud, self.out = root, port, baud, pathlib.Path(out)
        self.events = queue.Queue()
        self.link = None
        self.capturing = False
        self.trig_armed = False
        self.poll_toggle = False
        self.ramp_job = None
        self.last_user_cmd = 0.0
        self.echo = collections.deque(maxlen=8)        # commands sent, to drop the board's echo
        self.st = {}                                    # latest parsed values
        self.tr = {k: [] for k in ("t", "vo", "il1", "il2", "duty", "mode")}
        self.t0 = time.monotonic()

        root.title("SEPIC MPC — sepic_duty")
        root.geometry("1280x900")
        root.minsize(1080, 860)
        style = ttk.Style(root)
        if "clam" in style.theme_names():
            style.theme_use("clam")
        style.configure("Big.TLabel", font=("TkDefaultFont", 20, "bold"))
        style.configure("Val.TLabel", font=("TkFixedFont", 12))
        style.configure("Stop.TButton", foreground="white", background="#b91c1c")
        style.map("Stop.TButton", background=[("active", "#991b1b")])

        self._build()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.after(50, self._pump)
        root.after(POLL_MS, self._poll)
        root.after(1000, self._refresh_trends)

    # ------------------------------------------------------------------ layout
    def _build(self):
        top = ttk.Frame(self.root, padding=6)
        top.pack(fill="x")
        ttk.Label(top, text="Port").pack(side="left")
        self.port_var = tk.StringVar(value=self.port_default)
        ttk.Entry(top, textvariable=self.port_var, width=58).pack(side="left", padx=4)
        self.conn_btn = ttk.Button(top, text="Connect", command=self.toggle_connect)
        self.conn_btn.pack(side="left")
        self.conn_lbl = ttk.Label(top, text="disconnected", foreground="#b91c1c")
        self.conn_lbl.pack(side="left", padx=8)
        self.stamp_lbl = ttk.Label(top, text="", foreground="#6b7280")
        self.stamp_lbl.pack(side="right")

        body = ttk.Frame(self.root)
        body.pack(fill="both", expand=True)
        left = ttk.Frame(body, padding=6)
        left.pack(side="left", fill="y")
        right = ttk.Notebook(body)
        right.pack(side="left", fill="both", expand=True, padx=4, pady=4)

        # --- mode banner
        self.mode_lbl = tk.Label(left, text="—", font=("TkDefaultFont", 22, "bold"), fg="white",
                                 bg=MODE_COLORS["?"], width=14, pady=6)
        self.mode_lbl.pack(fill="x")
        self.fault_lbl = tk.Label(left, text="", fg="#b91c1c", wraplength=330, justify="left")
        self.fault_lbl.pack(fill="x", pady=(2, 4))

        # --- readouts
        ro = ttk.LabelFrame(left, text="Measurements / estimates", padding=6)
        ro.pack(fill="x")
        self.vals = {}
        rows = [("vo", "vo"), ("iL1", "iL1"), ("iL2", "iL2"), ("duty", "applied duty"),
                ("vcs", "vCs estimate"), ("w1", "ŵ vL1"), ("w2", "ŵ iCs"), ("w3", "ŵ iload"),
                ("innov", "innov rms / exp"), ("isr", "ISR (max)"), ("adc", "ADC errors")]
        for r, (key, label) in enumerate(rows):
            ttk.Label(ro, text=label).grid(row=r, column=0, sticky="w")
            v = ttk.Label(ro, text="—", style="Val.TLabel")
            v.grid(row=r, column=1, sticky="e", padx=(12, 0))
            self.vals[key] = v
        ro.columnconfigure(1, weight=1)

        # --- duty
        du = ttk.LabelFrame(left, text="Duty (manual)", padding=6)
        du.pack(fill="x", pady=(6, 0))
        self.duty_var = tk.StringVar(value="30")
        e = ttk.Entry(du, textvariable=self.duty_var, width=7)
        e.grid(row=0, column=0)
        e.bind("<Return>", lambda _e: self.set_duty())
        ttk.Label(du, text="%").grid(row=0, column=1, sticky="w")
        ttk.Button(du, text="Set", command=self.set_duty).grid(row=0, column=2, padx=2)
        ttk.Button(du, text="Ramp to", command=self.ramp_duty).grid(row=0, column=3, padx=2)
        ttk.Button(du, text="−1 %", command=lambda: self.nudge(-1)).grid(row=1, column=0, pady=3)
        ttk.Button(du, text="+1 %", command=lambda: self.nudge(+1)).grid(row=1, column=2, pady=3)
        ttk.Button(du, text="DUTY 0", style="Stop.TButton", command=self.stop).grid(row=1, column=3, pady=3, sticky="ew")
        ttk.Label(du, text="Ramp: steps of 10 % from the present duty.\nSetting a duty turns MPC / PI off.",
                  foreground="#6b7280").grid(row=2, column=0, columnspan=4, sticky="w")

        # --- controllers
        co = ttk.LabelFrame(left, text="Controller", padding=6)
        co.pack(fill="x", pady=(6, 0))
        ttk.Button(co, text="MPC on", command=lambda: self.cmd("on")).grid(row=0, column=0, sticky="ew", padx=2)
        ttk.Button(co, text="PI on", command=lambda: self.cmd("pi")).grid(row=0, column=1, sticky="ew", padx=2)
        ttk.Button(co, text="Off (hold duty)", command=lambda: self.cmd("off")).grid(row=0, column=2, sticky="ew", padx=2)
        ttk.Button(co, text="Clear fault", command=lambda: self.cmd("clr")).grid(row=1, column=0, sticky="ew", padx=2, pady=3)
        ttk.Button(co, text="Zero currents (z)", command=self.zero).grid(row=1, column=1, sticky="ew", padx=2, pady=3)
        ttk.Button(co, text="Reset filter (r)", command=lambda: self.cmd("r")).grid(row=1, column=2, sticky="ew", padx=2, pady=3)
        self.dith_btn = ttk.Button(co, text="Duty dither: ON (dith)", command=lambda: self.cmd("dith"))
        self.dith_btn.grid(row=2, column=0, columnspan=3, sticky="ew", padx=2)
        for c in range(3):
            co.columnconfigure(c, weight=1)

        # --- capture
        ca = ttk.LabelFrame(left, text="Capture (20 ms, saved to micro/data/noise)", padding=6)
        ca.pack(fill="x", pady=(6, 0))
        self.vin_var, self.load_var, self.note_var = tk.StringVar(value="12"), tk.StringVar(value="40"), tk.StringVar()
        ttk.Label(ca, text="Vin [V]").grid(row=0, column=0, sticky="w")
        ttk.Entry(ca, textvariable=self.vin_var, width=6).grid(row=0, column=1, sticky="w")
        ttk.Label(ca, text="Load [Ω]").grid(row=0, column=2, sticky="w")
        ttk.Entry(ca, textvariable=self.load_var, width=6).grid(row=0, column=3, sticky="w")
        ttk.Label(ca, text="Note").grid(row=1, column=0, sticky="w")
        ttk.Entry(ca, textvariable=self.note_var).grid(row=1, column=1, columnspan=3, sticky="ew", pady=2)
        ttk.Button(ca, text="Capture (x)", command=lambda: self.capture("x")).grid(row=2, column=0, columnspan=2, sticky="ew", padx=2)
        ttk.Button(ca, text="Step capture (xs)", command=lambda: self.capture("xs")).grid(row=2, column=2, columnspan=2, sticky="ew", padx=2)
        ttk.Button(ca, text="Fetch on/pi recording", command=lambda: self.capture("x")).grid(row=3, column=0, columnspan=2, sticky="ew", padx=2, pady=3)
        self.trig_btn = ttk.Button(ca, text="Arm trigger (xt)", command=self.arm_trigger)
        self.trig_btn.grid(row=3, column=2, columnspan=2, sticky="ew", padx=2, pady=3)
        self.trig_var, self.autofetch = tk.StringVar(value="40"), tk.BooleanVar(value=True)
        ttk.Label(ca, text="Trigger [mA]").grid(row=4, column=0, sticky="w")
        ttk.Entry(ca, textvariable=self.trig_var, width=6).grid(row=4, column=1, sticky="w")
        ttk.Checkbutton(ca, text="auto-fetch", variable=self.autofetch).grid(row=4, column=2, columnspan=2, sticky="w")
        self.cap_lbl = ttk.Label(ca, text="", foreground="#6b7280", wraplength=330)
        self.cap_lbl.grid(row=5, column=0, columnspan=4, sticky="w")
        ca.columnconfigure(3, weight=1)

        # --- right side: trends, last capture, console
        tf = ttk.Frame(right)
        right.add(tf, text="Trends")
        self.fig_t = Figure(figsize=(8, 6), dpi=90)
        self.ax_vo, self.ax_i, self.ax_d = self.fig_t.subplots(3, 1, sharex=True)
        self.fig_t.subplots_adjust(left=0.09, right=0.98, top=0.97, bottom=0.08, hspace=0.12)
        self.cv_t = FigureCanvasTkAgg(self.fig_t, master=tf)
        self.cv_t.get_tk_widget().pack(fill="both", expand=True)

        cf = ttk.Frame(right)
        right.add(cf, text="Last capture")
        self.fig_c = Figure(figsize=(8, 6), dpi=90)
        self.cv_c = FigureCanvasTkAgg(self.fig_c, master=cf)
        self.cv_c.get_tk_widget().pack(fill="both", expand=True)

        lf = ttk.Frame(right, padding=4)
        right.add(lf, text="Console")
        bar = ttk.Frame(lf)
        bar.pack(fill="x")
        ttk.Label(bar, text="Command").pack(side="left")
        self.cmd_var = tk.StringVar()
        ce = ttk.Entry(bar, textvariable=self.cmd_var)
        ce.pack(side="left", fill="x", expand=True, padx=4)
        ce.bind("<Return>", lambda _e: self._console_send())
        ttk.Button(bar, text="Send", command=self._console_send).pack(side="left")
        self.show_poll = tk.BooleanVar(value=False)
        ttk.Checkbutton(bar, text="show polling", variable=self.show_poll).pack(side="left", padx=8)
        self.log = tk.Text(lf, height=20, font=("TkFixedFont", 10), wrap="none")
        self.log.pack(fill="both", expand=True, pady=(4, 0))
        self.log.tag_configure("fault", foreground="#b91c1c")
        self.log.tag_configure("me", foreground="#1d4ed8")
        self.log.tag_configure("info", foreground="#6b7280")

        self.status = ttk.Label(self.root, text="", relief="sunken", anchor="w", padding=(6, 2))
        self.status.pack(fill="x", side="bottom")

    # ------------------------------------------------------------------ helpers
    def _log(self, text, tag=None):
        self.log.insert("end", text + "\n", tag if tag else ())
        if int(self.log.index("end-1c").split(".")[0]) > 3000:
            self.log.delete("1.0", "500.0")
        self.log.see("end")

    def _say(self, text, color="#111827"):
        self.status.configure(text=text, foreground=color)

    def cmd(self, text, quiet=False):
        if not self.link:
            self._say("not connected", "#b91c1c")
            return False
        self.link.send(text)
        if text:
            self.echo.append(text)
        if not quiet:
            self.last_user_cmd = time.monotonic()
            self._log("> " + text, "me")
        return True

    def _num(self, var, default=math.nan):
        try:
            return float(var.get())
        except ValueError:
            return default

    # ------------------------------------------------------------------ actions
    def toggle_connect(self):
        if self.link:
            self.link.close()
            self.link = None
            self.conn_btn.configure(text="Connect")
            self.conn_lbl.configure(text="disconnected", foreground="#b91c1c")
            return
        try:
            self.link = Link(self.port_var.get(), self.baud, self.events)
        except Exception as e:
            messagebox.showerror("Serial port", "Cannot open %s:\n%s\n\nIs the terminal (miniterm) still open?"
                                 % (self.port_var.get(), e))
            return
        self.conn_btn.configure(text="Disconnect")
        self.conn_lbl.configure(text="connected", foreground="#15803d")
        self.link.send("")                               # prompt back; polling starts on its own

    def set_duty(self, pct=None):
        if pct is None:
            pct = self._num(self.duty_var)
        if math.isnan(pct):
            self._say("duty: type a number in %", "#b91c1c")
            return
        self.cancel_ramp()
        self.cmd("%.1f" % max(0.0, pct))

    def nudge(self, delta):
        base = self.st.get("duty_pct", self._num(self.duty_var, 0.0))
        pct = round(base + delta, 1)
        self.duty_var.set("%g" % pct)
        self.set_duty(pct)

    def ramp_duty(self):
        target = self._num(self.duty_var)
        if math.isnan(target):
            self._say("ramp: type the target duty in %", "#b91c1c")
            return
        if self.st.get("mode") in ("MPC", "PI"):
            if not messagebox.askyesno("Ramp", "A controller is on. Ramping sets the duty by hand and "
                                       "turns it off. Continue?"):
                return
        start = self.st.get("duty_pct", 0.0)
        steps, d = [], start
        while abs(target - d) > RAMP_STEP:
            d += RAMP_STEP if target > d else -RAMP_STEP
            steps.append(round(d, 1))
        steps.append(target)
        self.cancel_ramp()
        self._ramp_steps = steps
        self._say("ramping: " + " → ".join("%g" % s for s in steps))
        self._ramp_next()

    def _ramp_next(self):
        if not self._ramp_steps:
            self.ramp_job = None
            return
        self.cmd("%.1f" % self._ramp_steps.pop(0))
        self.ramp_job = self.root.after(RAMP_PAUSE_MS, self._ramp_next)

    def cancel_ramp(self):
        if self.ramp_job:
            self.root.after_cancel(self.ramp_job)
            self.ramp_job = None

    def stop(self):
        self.cancel_ramp()
        self.cmd("0")
        self._say("duty 0 sent (controller off)", "#b91c1c")

    def zero(self):
        if self.st.get("duty_pct", 0.0) > 0.0 or self.st.get("mode") not in (None, "manual"):
            messagebox.showwarning("Zero currents", "Zeroing needs manual mode at duty 0 with Vin on\n"
                                   "(no current flowing). Set the duty to 0 first.")
            return
        self.cmd("z")

    def capture(self, kind):
        if self.capturing:
            self._say("a capture is already being received", "#b91c1c")
            return
        if kind == "xs" and self.st.get("mode") not in (None, "manual"):
            self._say("step capture: only in manual mode", "#b91c1c")
            return
        if self.cmd(kind):
            self.capturing = True
            self.cap_lbl.configure(text="waiting for the board…")

    def arm_trigger(self):
        if self.trig_armed:
            self.cmd("xt")                              # second 'xt' disarms
            return
        if self.capturing:
            self._say("a capture is being received: wait for it", "#b91c1c")
            return
        ma = self._num(self.trig_var, 40.0)
        if not (5.0 <= ma <= 500.0):
            self._say("trigger level: 5 .. 500 mA", "#b91c1c")
            return
        self.cmd("xt %g" % ma)

    def _set_trig(self, armed):
        self.trig_armed = armed
        self.trig_btn.configure(text="Cancel trigger" if armed else "Arm trigger (xt)")

    def _console_send(self):
        t = self.cmd_var.get().strip()
        if t:
            self.cmd(t)
            self.cmd_var.set("")

    # ------------------------------------------------------------------ periodic
    def _poll(self):
        busy = self.capturing or (time.monotonic() - self.last_user_cmd) < 0.4
        if self.link and not busy:
            self.poll_toggle = not self.poll_toggle
            self.cmd("m" if self.poll_toggle else "k", quiet=True)
        self.root.after(POLL_MS, self._poll)

    def _pump(self):
        try:
            while True:
                kind, data = self.events.get_nowait()
                if kind == "line":
                    self._on_line(data)
                elif kind == "cap_start":
                    self.capturing = True
                    self.cap_lbl.configure(text="receiving capture…")
                elif kind == "cap_progress":
                    self.cap_lbl.configure(text="receiving capture… %d / 2000 lines" % data)
                elif kind == "capture":
                    self._on_capture(*data)
                elif kind == "error":
                    self._log("serial error: " + data, "fault")
                    self.toggle_connect()
        except queue.Empty:
            pass
        self.root.after(50, self._pump)

    def _on_line(self, line):
        # the firmware echoes every command after its prompt: drop the echo
        if line in self.echo:
            while self.echo and self.echo.popleft() != line:
                pass
            return
        poll = False
        m = RE_M.search(line)
        if m:
            d, i1, i2, vcs, vo = map(float, m.groups())
            self.st.update(vo=vo, il1=i1, il2=i2, duty_cmd=d)
            self._sample()
            poll = True
        m = RE_K1.search(line)
        if m:
            self.st.update(mode=m.group(1), duty_pct=float(m.group(2)),
                           adc=int(m.group(3)) + int(m.group(4)))
            poll = True
        m = RE_K2.search(line)
        if m:
            self.st.update(vcs=float(m.group(1)), w=[float(g) for g in m.groups()[1:]])
            poll = True
        m = RE_K3.search(line)
        if m:
            self.st.update(rms=m.group(2).split(), exp=m.group(3).split())
            poll = True
        m = RE_K4.search(line)
        if m:
            self.st.update(isr=float(m.group(1)), isrmax=float(m.group(2)), resets=int(m.group(3)))
            poll = True
        m = RE_STAMP.search(line)
        if m and "Kalman" in line:
            self.stamp_lbl.configure(text="firmware params: " + m.group(1))
        if line.startswith("***") or "FAULT" in line and "gate forced low" in line:
            self.st["mode"] = "FAULT"
            self.fault_lbl.configure(text=line.strip("* "))
            self._say("FAULT — gate forced low. Read the values, then 'Clear fault'.", "#b91c1c")
            self._log(line, "fault")
        elif line.startswith("fault cleared"):
            self.fault_lbl.configure(text="")
            self.st["mode"] = "manual"
            self._say(line, "#15803d")
        elif line.startswith("refused") or line.startswith("cannot") or line.startswith("xs:") \
                or line.startswith("only in") or line.startswith("??"):
            self._say(line, "#b45309")
        elif line.startswith("duty dither"):
            on = line.startswith("duty dither ON")
            self.dith_btn.configure(text="Duty dither: %s (dith)" % ("ON" if on else "OFF"))
            self._say(line, "#15803d" if on else "#b45309")
        elif line.startswith("trigger armed"):
            self._set_trig(True)
            self.cap_lbl.configure(text="trigger armed — apply the perturbation")
            self._say(line, "#b45309")
        elif line.startswith("trigger disarmed"):
            self._set_trig(False)
            self.cap_lbl.configure(text="trigger cancelled")
            self._say(line, "#6b7280")
        elif line.startswith("waiting for the trigger"):
            self._say(line, "#b45309")
        elif line.startswith("TRIGGERED"):
            self._set_trig(False)
            self._say(line, "#15803d")
            self._log(line, "info")
            if self.autofetch.get():
                self.capture("x")
            else:
                self.cap_lbl.configure(text="triggered — press Capture (x) to fetch it")
        elif line.startswith(("MPC ON", "PI ON", "controller OFF")):
            self._say(line, "#15803d")
            self.st["mode"] = "MPC" if line.startswith("MPC ON") else "PI" if line.startswith("PI ON") else "manual"
        if not poll or self.show_poll.get():
            if not (line.startswith("***")):
                self._log(line)
        self._show()

    def _show(self):
        s, v = self.st, self.vals
        mode = s.get("mode", "?")
        self.mode_lbl.configure(text=mode, bg=MODE_COLORS.get(mode, MODE_COLORS["?"]))
        if "vo" in s:
            v["vo"].configure(text="%.2f V" % s["vo"])
            v["iL1"].configure(text="%.3f A" % s["il1"])
            v["iL2"].configure(text="%.3f A" % s["il2"])
        if "duty_pct" in s:
            v["duty"].configure(text="%.2f %%" % s["duty_pct"])
        if "vcs" in s:
            v["vcs"].configure(text="%.2f V" % s["vcs"])
            v["w1"].configure(text="%.3f V" % s["w"][0])
            v["w2"].configure(text="%.4f A" % s["w"][1])
            v["w3"].configure(text="%.4f A" % s["w"][2])
        if "rms" in s:
            v["innov"].configure(text="%s / %s" % ("·".join(s["rms"]), "·".join(s["exp"])))
        if "isr" in s:
            col = "#b91c1c" if s["isrmax"] > 8.0 else "#111827"
            v["isr"].configure(text="%.2f (%.2f) µs" % (s["isr"], s["isrmax"]), foreground=col)
        if "adc" in s:
            v["adc"].configure(text=str(s["adc"]), foreground="#b91c1c" if s["adc"] else "#111827")

    def _sample(self):
        s, t = self.st, time.monotonic() - self.t0
        self.tr["t"].append(t)
        self.tr["vo"].append(s.get("vo", np.nan))
        self.tr["il1"].append(s.get("il1", np.nan))
        self.tr["il2"].append(s.get("il2", np.nan))
        self.tr["duty"].append(s.get("duty_pct", np.nan))
        self.tr["mode"].append(s.get("mode", "?"))
        while self.tr["t"] and t - self.tr["t"][0] > TREND_S:
            for k in self.tr:
                self.tr[k].pop(0)

    def _refresh_trends(self):
        if self.tr["t"]:
            t = np.array(self.tr["t"])
            t = t - t[-1]
            for ax in (self.ax_vo, self.ax_i, self.ax_d):
                ax.cla()
                ax.grid(True, alpha=0.4)
            self.ax_vo.plot(t, self.tr["vo"], color="#111827")
            self.ax_vo.axhline(20.0, color="#15803d", lw=0.8, ls="--")
            self.ax_vo.set_ylabel("vo [V]")
            self.ax_i.plot(t, self.tr["il1"], label="iL1")
            self.ax_i.plot(t, self.tr["il2"], label="iL2")
            self.ax_i.axhline(1.30, color="#b91c1c", lw=0.8, ls=":")
            self.ax_i.set_ylabel("current [A]")
            self.ax_i.legend(loc="upper left", fontsize=8)
            self.ax_d.step(t, self.tr["duty"], where="post", color="#7c3aed")
            self.ax_d.set_ylabel("duty [%]")
            self.ax_d.set_xlabel("time [s] (0 = now)")
            # shade the periods with a controller on
            modes = self.tr["mode"]
            for ax in (self.ax_vo, self.ax_i, self.ax_d):
                for i in range(1, len(t)):
                    if modes[i] in ("MPC", "PI", "FAULT"):
                        ax.axvspan(t[i - 1], t[i], color=MODE_COLORS[modes[i]], alpha=0.08, lw=0)
            self.cv_t.draw_idle()
        self.root.after(1000, self._refresh_trends)

    def _on_capture(self, header, rows, stamp):
        self.capturing = False
        try:
            cap = sc.save_capture(header, rows, stamp, out=self.out, vin=self._num(self.vin_var),
                                  load=self._num(self.load_var), note=self.note_var.get())
        except Exception as e:
            self.cap_lbl.configure(text="capture could not be saved: %s" % e)
            self._log("capture error: %s" % e, "fault")
            return
        name = cap["base"].name
        self.cap_lbl.configure(text="saved %s (.mat/.csv)%s" % (name, ("\n⚠ " + "; ".join(cap["warnings"])) if cap["warnings"] else ""))
        self._log("saved %s  (mode %s, trigger %s)" % (cap["base"], cap["mode"], cap["trigger"]), "info")
        for w in cap["warnings"]:
            self._log("WARNING: " + w, "fault")
        self._plot_capture(cap)
        self._say("capture saved: " + name + "  — analyse with kf_replay.m", "#15803d")

    def _plot_capture(self, cap):
        f = self.fig_c
        f.clf()
        t = cap["t"] * 1e3
        names, val = cap["names"], cap["value"]
        ix = {n: i for i, n in enumerate(names)}
        has_kf = cap["kf"] is not None
        axs = f.subplots(4 if has_kf else 3, 1, sharex=True)
        f.subplots_adjust(left=0.09, right=0.98, top=0.94, bottom=0.08, hspace=0.15)
        axs[0].plot(t, val[:, ix["vo"]], lw=0.8, color="#111827")
        axs[0].set_ylabel("vo [V]")
        axs[1].plot(t, val[:, ix["iL1"]], lw=0.8, label="iL1")
        axs[1].plot(t, val[:, ix["iL2"]], lw=0.8, label="iL2")
        axs[1].set_ylabel("[A]")
        axs[1].legend(loc="upper right", fontsize=8)
        if has_kf:
            axs[2].step(t, cap["cmpa"] / cap["tbprd"] * 100, where="post", color="#7c3aed")
            axs[2].set_ylabel("duty [%]")
            for i, n in enumerate(cap["kch"]):
                axs[3].plot(t, cap["kf"][:, i] - (cap["kf"][:, i].mean() if n == "vCs_hat" else 0), lw=0.8,
                            label=n + (" (−mean)" if n == "vCs_hat" else ""))
            axs[3].set_ylabel("Kalman")
            axs[3].legend(loc="upper right", fontsize=8)
        else:
            axs[2].plot(t, val[:, ix["vCs"]], lw=0.8)
            axs[2].set_ylabel("vCs [V]")
        for a in axs:
            a.grid(True, alpha=0.4)
            if cap.get("trigger") == "xt":
                a.axvline(cap["step_k"] / 100.0, color="#b45309", lw=0.9, ls="--")   # 100 samples per ms
        axs[-1].set_xlabel("t [ms]" + ("   (dashed: trigger, %s %+.3f A)" % (cap["trig_ch"], cap["step"])
                                        if cap.get("trigger") == "xt" else ""))
        f.suptitle("%s   (mode %s, trigger %s)" % (cap["base"].name, cap["mode"], cap["trigger"]), fontsize=9)
        self.cv_c.draw_idle()

    def on_close(self):
        if self.link:
            self.link.close()
        self.root.destroy()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None, help="serial port (default: the XDS100v2 UART, found by id)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out", default=str(sc.DEFAULT_OUT), help="folder for captures")
    ap.add_argument("--connect", action="store_true", help="connect at start")
    args = ap.parse_args()
    root = tk.Tk()
    app = App(root, args.port or sc.default_port(), args.baud, args.out)
    if args.connect:
        root.after(200, app.toggle_connect)
    root.mainloop()


if __name__ == "__main__":
    main()
