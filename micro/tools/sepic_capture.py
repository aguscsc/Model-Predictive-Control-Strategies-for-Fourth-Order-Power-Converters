#!/usr/bin/python3
"""
sepic_capture.py -- ask the LaunchPad (sepic_duty firmware) for one capture and
save it as .mat (for MATLAB) + .csv, then print the noise statistics.

    /usr/bin/python3 micro/tools/sepic_capture.py --vin 12 --load 40 --note "duty 0, sensor noise"
    /usr/bin/python3 micro/tools/sepic_capture.py --duty 63.9 --vin 12 --load 40 --plot
    /usr/bin/python3 micro/tools/sepic_capture.py --step --vin 12 --load 40 --note "step test"

  --step  sends "xs" instead of "x": the firmware steps the manual duty down by
          2 % at 5 ms and back after the capture (step response for kf_replay.m)
  --trigger [mA]  sends "xt": the firmware records continuously and keeps the
          20 ms around the first iL1/iL2 jump above [mA] (default 40): ~5 ms
          before, ~15 ms after. Apply the perturbation (load / Vin step) any
          time after "trigger armed"; the script waits (--wait s), then fetches it.
              /usr/bin/python3 micro/tools/sepic_capture.py --trigger --vin 12 --load 50 --note "50->40"
  After "on" (MPC) the firmware records the first 20 ms by itself; a normal run
  of this script (no --step) then fetches that recording (header trigger=on).

What happens:
  1. (optional --duty) sends the duty in percent (e.g. "63.9"), waits --settle s
  2. sends "x": the firmware records 2000 consecutive samples (one per PWM
     period, 100 kHz) of iL1, iL2, vCs, vo into RAM, plus (newer firmware)
     the CMPA applied in each period and three Kalman estimates
  3. the firmware sends them as text between CAP_BEGIN / CAP_END (~10 s)
  4. this script checks the block, scales raw counts to A / V with the
     gains/offsets the firmware reports, and saves everything
     (sims/sepic/matlab/kf_replay.m reruns the Kalman filter on the .mat)

Use /usr/bin/python3 (the system Python has pyserial/numpy/scipy/matplotlib;
the pyenv python3 first in PATH does not).
Close the CCS serial terminal first: only one program can open the port.
"""

import argparse
import datetime as dt
import pathlib
import sys
import time

import numpy as np
import serial
from scipy.io import savemat

REPO_MICRO = pathlib.Path(__file__).resolve().parent.parent      # .../micro
DEFAULT_OUT = REPO_MICRO / "data" / "noise"


def default_port():
    """The XDS100v2's UART is its interface 01. Its /dev/ttyUSBn number changes
    (ttyUSB1 normally, ttyUSB0 while CCS holds the JTAG side), but the by-id
    name does not."""
    hits = sorted(pathlib.Path("/dev/serial/by-id").glob("*XDS100*-if01-port0"))
    return str(hits[0]) if hits else "/dev/ttyUSB1"


def send(port, text):
    port.write((text + "\r").encode("ascii"))
    port.flush()


def read_capture(port, timeout_s):
    """Read lines until CAP_END. Returns (header dict, list of rows as strings)."""
    header, rows = {}, []
    in_block = in_data = False
    deadline = time.monotonic() + timeout_s

    while time.monotonic() < deadline:
        line = port.readline().decode("ascii", errors="replace").strip()
        if not line:
            continue
        if line == "CAP_BEGIN":
            in_block, in_data, header, rows = True, False, {}, []
        elif not in_block:
            continue                                   # replies to other commands, banner...
        elif line == "CAP_END":
            return header, rows
        elif line == "DATA":
            in_data = True
        elif in_data:
            rows.append(line.split(","))
        else:
            key, _, val = line.partition("=")
            header[key] = val

    raise TimeoutError("no complete CAP_BEGIN ... CAP_END block within %.0f s" % timeout_s)


def wait_trigger(port, ma, wait_s):
    """Arm the triggered capture ("xt <mA>") and wait for the board's TRIGGERED line."""
    send(port, "xt %g" % ma)
    deadline = time.monotonic() + wait_s
    try:
        while time.monotonic() < deadline:
            line = port.readline().decode("ascii", errors="replace").strip().lstrip("> ").strip()
            if line.startswith("trigger armed"):
                print(line + "\n  ... waiting (Ctrl+C cancels)")
            elif line.startswith(("capture already", "trigger disarmed")):
                raise RuntimeError("board: " + line)
            elif line.startswith("TRIGGERED"):
                print(line)
                return
    except KeyboardInterrupt:
        send(port, "xt")                               # disarm
        raise SystemExit("cancelled (trigger disarmed)")
    send(port, "xt")
    raise TimeoutError("no jump within %.0f s (trigger disarmed)" % wait_s)


def split_rows(header, rows):
    """Rows -> raw counts (n x ch), CMPA (n) and Kalman columns (n x kch).
    Old firmware sends only the raw counts: cmpa / kf are then None."""
    nch = len(header["ch"].split(","))
    nk = len(header["kch"].split(",")) if "kch" in header else 0
    width = nch + (1 + nk if nk else 0)
    good = [r for r in rows if len(r) == width]
    raw = np.array([[int(v) for v in r[:nch]] for r in good], dtype=np.uint16).reshape(-1, nch)
    if not nk:
        return raw, None, None, len(rows) - len(good)
    cmpa = np.array([int(r[nch]) for r in good], dtype=np.uint16)
    kf = np.array([[float(v) for v in r[nch + 1:]] for r in good], dtype=float).reshape(-1, nk)
    return raw, cmpa, kf, len(rows) - len(good)


def check(header, raw, bad_rows):
    """Consistency checks; returns a list of warnings (empty = good capture)."""
    warn = []
    n = int(header["n"])
    nch = len(header["ch"].split(","))
    if bad_rows:
        warn.append("%d malformed data lines dropped (serial noise?)" % bad_rows)
    if raw.shape != (n, nch):
        warn.append("got %s samples, header says %d x %d (line lost on the serial link?)"
                    % (raw.shape, n, nch))
    isr0, isr1 = (int(v) for v in header["isr"].split(","))
    if isr1 - isr0 != n - 1:
        warn.append("ISR counter span %d, expected %d" % (isr1 - isr0, n - 1))
    if int(header["errors"]) != 0:
        warn.append("%s ADC timeouts/overflows during the capture" % header["errors"])
    names = header["ch"].split(",")
    for i in range(raw.shape[1]):
        col = raw[:, i]
        if col.size and col.min() == col.max():
            warn.append("%s is constant at %d counts: not connected?" % (names[i], col[0]))
        elif col.size and (col.max() >= 4095 or col.min() == 0):
            warn.append("%s hits 0 or 4095 counts: ADC saturated, std is meaningless" % names[i])
    return warn


def save_capture(header, rows, stamp, out=DEFAULT_OUT, vin=np.nan, load=np.nan, note="", tag=""):
    """Parse a CAP_BEGIN..CAP_END block (header dict + data rows), save .mat and
    .csv in `out`, and return everything as a dict (also used by sepic_gui.py)."""
    out = pathlib.Path(out)
    raw, cmpa, kf, bad_rows = split_rows(header, rows)
    warnings = check(header, raw, bad_rows)

    # ---- scale to physical units: value = raw * gain - offset (same as firmware)
    names = header["ch"].split(",")
    gain = np.array([float(v) for v in header["gain"].split(",")])
    offset = np.array([float(v) for v in header["offset"].split(",")])
    fs = float(header["fs"])
    duty = float(header["duty"])
    value = raw.astype(float) * gain - offset
    t = np.arange(raw.shape[0]) / fs

    # ---- save
    trig = header.get("trigger", "x")
    step = [float(v) for v in header.get("step", "0,0").split(",")]
    out.mkdir(parents=True, exist_ok=True)
    parts = [stamp.strftime("%Y-%m-%d_%H%M%S"), "d%s" % ("%.3f" % duty).replace(".", "p")]
    if np.isfinite(vin):
        parts.append("Vin%g" % vin)
    if np.isfinite(load):
        parts.append("R%g" % load)
    if trig != "x":
        parts.append(trig)
    if tag:
        parts.append(tag)
    base = out / "_".join(parts)

    meta = dict(fs=fs, duty=duty, mode=header["mode"], trigger=trig, step_k=step[0], step=step[1],
                trig_ch=header.get("tch", ""), dither=header.get("dith", ""), vin=vin, load=load,
                note=note, timestamp=stamp.isoformat(timespec="seconds"),
                isr=header["isr"], errors=int(header["errors"]),
                warnings="; ".join(warnings), adc_vref=3.0)
    extra = {}
    if kf is not None:
        tbprd = float(header.get("tbprd", 500))
        extra = dict(cmpa=cmpa, duty_applied=cmpa / tbprd, tbprd=tbprd, kf=kf,
                     kch=np.array(header["kch"].split(","), dtype=object),
                     kfstamp=header.get("kf", ""),
                     kx0=np.array([float(v) for v in header["kx0"].split(",")]),
                     kX=np.array([float(v) for v in header["kX"].split(",")]),
                     kD0=float(header["kD0"]))
    savemat(str(base) + ".mat", dict(
        raw=raw, value=value, t=t, ch=np.array(names, dtype=object),
        gain=gain, offset=offset, **meta, **extra), do_compression=True)

    with open(str(base) + ".csv", "w") as f:
        for k, v in meta.items():
            f.write("# %s=%s\n" % (k, v))
        f.write("# gain=%s\n# offset=%s\n" % (header["gain"], header["offset"]))
        kn = header["kch"].split(",") if kf is not None else []
        f.write("t," + ",".join("raw_" + n for n in names) + "," + ",".join(names)
                + (",cmpa," + ",".join(kn) if kn else "") + "\n")
        for k in range(raw.shape[0]):
            f.write("%.8f," % t[k] + ",".join(str(v) for v in raw[k]) + ","
                    + ",".join("%.6f" % v for v in value[k])
                    + (",%d," % cmpa[k] + ",".join("%.6f" % v for v in kf[k]) if kn else "")
                    + "\n")

    return dict(base=base, raw=raw, value=value, t=t, names=names, cmpa=cmpa, kf=kf,
                kch=header["kch"].split(",") if kf is not None else [], duty=duty,
                mode=header["mode"], trigger=trig, warnings=warnings,
                step_k=step[0], step=step[1], trig_ch=header.get("tch", ""),
                tbprd=float(header.get("tbprd", 500)), kfstamp=header.get("kf", ""))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None, help="serial port (default: the XDS100v2 UART, found by id)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--duty", type=float, help="set duty [%%] by serial before capturing (omit: keep current)")
    ap.add_argument("--settle", type=float, default=1.0, help="seconds to wait after --duty")
    ap.add_argument("--vin", type=float, default=np.nan, help="input voltage [V] (metadata)")
    ap.add_argument("--load", type=float, default=np.nan, help="load resistance [ohm] (metadata)")
    ap.add_argument("--note", default="", help="free text saved with the capture")
    ap.add_argument("--tag", default="", help="extra word for the file name, e.g. run1")
    ap.add_argument("--out", type=pathlib.Path, default=DEFAULT_OUT, help="output folder")
    ap.add_argument("--timeout", type=float, default=40.0)
    ap.add_argument("--plot", action="store_true", help="show time traces and histograms")
    ap.add_argument("--step", action="store_true", help='duty-step capture ("xs"): -2 %% at 5 ms')
    ap.add_argument("--trigger", type=float, nargs="?", const=40.0, default=None, metavar="mA",
                    help='triggered capture ("xt"): keeps the 20 ms around an iL1/iL2 jump > mA (default 40)')
    ap.add_argument("--wait", type=float, default=600.0, help="--trigger: seconds to wait for the jump")
    args = ap.parse_args()

    args.port = args.port or default_port()
    print("port:", args.port)
    with serial.Serial(args.port, args.baud, timeout=0.5) as port:
        time.sleep(0.1)
        port.reset_input_buffer()
        if args.duty is not None:
            send(port, "%.2f" % args.duty)
            time.sleep(args.settle)
            port.reset_input_buffer()
        if args.trigger is not None:
            wait_trigger(port, args.trigger, args.wait)
        stamp = dt.datetime.now()
        send(port, "xs" if args.step else "x")
        header, rows = read_capture(port, args.timeout)

    cap = save_capture(header, rows, stamp, out=args.out, vin=args.vin, load=args.load,
                       note=args.note, tag=args.tag)
    for w in cap["warnings"]:
        print("WARNING:", w, file=sys.stderr)
    base, raw, value, t, names = cap["base"], cap["raw"], cap["value"], cap["t"], cap["names"]
    cmpa, kf, duty = cap["cmpa"], cap["kf"], cap["duty"]

    # ---- noise summary
    print("saved %s.mat / .csv   (duty %.4f, mode %s, %d samples)"
          % (base, duty, header["mode"], raw.shape[0]))
    if cap["trigger"] == "xt":
        print("trigger: %s jump %+.3f A at sample %d (t = %.2f ms in the capture)"
              % (cap["trig_ch"], cap["step"], cap["step_k"], cap["step_k"] / float(header["fs"]) * 1e3))
    print("%-4s %10s %10s %10s %8s" % ("ch", "mean", "std", "std[cnt]", "p-p[cnt]"))
    for i, n in enumerate(names):
        unit = "A" if n.startswith("i") else "V"
        print("%-4s %9.4f%s %9.5f%s %10.2f %8d" % (
            n, value[:, i].mean(), unit, value[:, i].std(), unit,
            raw[:, i].std(), int(raw[:, i].max()) - int(raw[:, i].min())))

    if kf is not None:
        print("Kalman (%s):  applied duty %.4f .. %.4f" % (header.get("kf", "?"),
              cmpa.min() / float(header.get("tbprd", 500)), cmpa.max() / float(header.get("tbprd", 500))))
        for i, n in enumerate(header["kch"].split(",")):
            print("  %-8s mean %9.4f  std %8.5f" % (n, kf[:, i].mean(), kf[:, i].std()))
        print("  full check: run kf_replay.m in sims/sepic/matlab on this file")

    if args.plot:
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(len(names), 2, figsize=(11, 8), squeeze=False,
                               gridspec_kw=dict(width_ratios=[3, 1]))
        for i, n in enumerate(names):
            ax[i, 0].plot(t * 1e3, value[:, i], lw=0.6)
            ax[i, 0].set_ylabel(n)
            ax[i, 0].grid(True)
            ax[i, 1].hist(value[:, i], bins=40)
        ax[-1, 0].set_xlabel("t [ms]")
        fig.suptitle(base.name)
        fig.tight_layout()
        plt.show()


if __name__ == "__main__":
    main()
