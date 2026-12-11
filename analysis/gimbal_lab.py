#!/usr/bin/env python3
"""
gimbal_lab.py - run PID experiments on the gimbal and analyze the data.

The PID itself runs on the Arduino (src/pid_experiment.cpp, env:pid).
This script only sends commands over USB, records the data, makes plots
and computes performance metrics / a FOPDT model with IMC tuning.

Needs: pip install pyserial numpy pandas matplotlib scipy
Close the PlatformIO serial monitor first (only one program can use the port).

Examples
--------
  # open-loop step test -> FOPDT model + IMC tuning suggestions
  python gimbal_lab.py run step --axis pitch --amp 10

  # setpoint changes with a given tuning
  python gimbal_lab.py run sp --axis pitch --kc 0.6 --ti 0.15 --td 0.0 --amp 10

  # disturbance rejection (OP disturbance injected by the Arduino)
  python gimbal_lab.py run dist --axis pitch --kc 0.6 --ti 0.15 --dist 15

  # closed-loop log while you bump/tilt the handle by hand
  python gimbal_lab.py run log --axis pitch --kc 0.6 --ti 0.15 --dur 20

  # re-analyze / compare saved runs
  python gimbal_lab.py analyze ../data/sp_pitch_20261211_101500.csv
  python gimbal_lab.py fit ../data/step_pitch_20261211_101000.csv
  python gimbal_lab.py compare ../data/sp_*.csv --out ../data/sp_compare.png
"""
import argparse
import glob
import json
import os
import sys
import time
from datetime import datetime

import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.normpath(os.path.join(HERE, "..", "data"))
AXES = {"pitch": "P", "roll": "R"}


# ======================================================================
#  Serial: run a test on the Arduino and save the CSV
# ======================================================================
def find_port():
    ports = sorted(glob.glob("/dev/cu.usbserial*") + glob.glob("/dev/cu.usbmodem*")
                   + glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    if not ports:
        sys.exit("No Arduino serial port found. Plug it in or pass --port.")
    return ports[0]


def read_line(ser):
    raw = ser.readline()
    return raw.decode("ascii", errors="replace").strip() if raw else None


def wait_for(ser, prefixes, timeout):
    t0 = time.time()
    while time.time() - t0 < timeout:
        line = read_line(ser)
        if line is None:
            continue
        if line.startswith("#") or "ERROR" in line or "Calibrat" in line:
            print("  arduino:", line)
        for p in prefixes:
            if line.startswith(p):
                return line
    sys.exit(f"Timed out waiting for {prefixes} from the Arduino.")


def wait_ready(ser, timeout=40):
    """Wait for the PID program's #READY. If the board didn't reset when the
    port opened, ask it with SHOW (it answers #SETTINGS)."""
    t0 = time.time()
    last_show = 0.0
    shown = 0
    while time.time() - t0 < timeout:
        el = time.time() - t0
        if el > 8 and time.time() - last_show > 2:
            ser.write(b"SHOW\n")
            last_show = time.time()
        line = read_line(ser)
        if line is None:
            continue
        if line.startswith("#READY") or line.startswith("#SETTINGS"):
            print("  arduino:", line)
            return
        if shown < 6:
            print("  arduino:", line)
            shown += 1
    sys.exit("No answer from the PID program. Check that env:pid (not env:gimbal) is "
             "uploaded and the PlatformIO serial monitor is closed.")


def send(ser, cmd):
    ser.write((cmd + "\n").encode())
    reply = wait_for(ser, ["#OK", "#ERR"], 5)
    if reply.startswith("#ERR"):
        sys.exit(f"Arduino rejected command: {cmd}")


def parse_meta(begin_line):
    meta = {}
    for tok in begin_line.replace("#BEGIN", "").split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            meta[k] = v
    return meta


def run_test(args):
    import serial  # pyserial

    port = args.port or find_port()
    print(f"Opening {port} (the Arduino resets; wait ~6 s, keep the gimbal still)...")
    ser = serial.Serial(port, 115200, timeout=0.5)
    try:
        wait_ready(ser)
        ax = AXES[args.axis]
        send(ser, f"AXIS {ax}")
        if args.kc is not None:
            ti = args.ti if args.ti is not None else 0.0
            td = args.td if args.td is not None else 0.0
            send(ser, f"TUNE B {args.kc} {ti} {td}")
        send(ser, f"AMP {args.amp}")
        send(ser, f"DIST {args.dist}")
        send(ser, f"DUR {args.dur}")
        ser.write(f"RUN {args.test.upper()}\n".encode())
        begin = wait_for(ser, ["#BEGIN"], 5)
        meta = parse_meta(begin)
        header = read_line(ser)
        rows = []
        print("  recording", end="", flush=True)
        while True:
            line = read_line(ser)
            if line is None:
                continue
            if line.startswith("#END"):
                break
            if line.startswith("#"):
                continue
            parts = line.split(",")
            if len(parts) == 8:
                try:
                    rows.append([float(x) for x in parts])
                except ValueError:
                    pass
                if len(rows) % 50 == 0:
                    print(".", end="", flush=True)
        print(f" {len(rows)} samples")
    finally:
        ser.close()

    os.makedirs(DATA_DIR, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    label = f"_{args.label}" if args.label else ""
    path = os.path.join(DATA_DIR, f"{args.test}_{args.axis}{label}_{stamp}.csv")
    with open(path, "w") as f:
        for k, v in meta.items():
            f.write(f"# {k}={v}\n")
        f.write(header + "\n")
        for r in rows:
            f.write(",".join(f"{x:.3f}" for x in r) + "\n")
    print("Saved", path)
    analyze_file(path, band=args.band)


# ======================================================================
#  Loading
# ======================================================================
def load(path):
    meta = {}
    with open(path) as f:
        for line in f:
            if not line.startswith("#"):
                break
            k, _, v = line[1:].strip().partition("=")
            meta[k.strip()] = v.strip()
    df = pd.read_csv(path, comment="#")
    axis = "pitch" if meta.get("axis", "P").upper().startswith("P") else "roll"
    return df, meta, axis


def axis_cols(df, axis):
    return df["t_s"].values, df[f"sp_{axis}"].values, df[f"pv_{axis}"].values, df[f"op_{axis}"].values


# ======================================================================
#  Metrics
# ======================================================================
def step_metrics(t, sp, pv, t_step, t_end, band=0.05):
    """Metrics for one setpoint step that happens at t_step (ends at t_end)."""
    pre = (t >= t_step - 0.5) & (t < t_step)
    seg = (t >= t_step) & (t < t_end)
    if pre.sum() < 2 or seg.sum() < 5:
        return None
    y0 = pv[pre].mean()
    sp_old = sp[pre][-1]
    sp_new = sp[seg][0]
    A = sp_new - sp_old
    if abs(A) < 1e-6:
        return None
    ts, ys = t[seg] - t_step, pv[seg]
    frac = (ys - y0) / (sp_new - y0)        # 0 -> 1 as PV goes from start to SP

    def first_cross(level):
        idx = np.where(frac >= level)[0]
        return ts[idx[0]] if len(idx) else np.nan

    t10, t90 = first_cross(0.1), first_cross(0.9)
    peak_over = np.max((ys - sp_new) * np.sign(A))   # beyond SP, in step direction
    overshoot_ratio = max(peak_over, 0.0) / abs(A)
    tol = band * abs(A)
    outside = np.where(np.abs(ys - sp_new) > tol)[0]
    if len(outside) == 0:
        t_settle = 0.0
    elif outside[-1] == len(ys) - 1:
        t_settle = np.nan                    # never settled in the window
    else:
        t_settle = ts[outside[-1] + 1]
    iae = np.trapezoid(np.abs(sp[seg] - ys), ts) if hasattr(np, "trapezoid") else np.trapz(np.abs(sp[seg] - ys), ts)
    tail = ys[ts > ts[-1] - 1.0]
    return dict(t_step=t_step, sp_from=sp_old, sp_to=sp_new, rise_time=t90 - t10,
                t10=t10, t90=t90, overshoot_ratio=overshoot_ratio,
                settling_time=t_settle, offset=float(np.mean(tail) - sp_new), iae=iae)


def find_steps(t, sig, thresh=1e-3):
    idx = np.where(np.abs(np.diff(sig)) > thresh)[0] + 1
    return [t[i] for i in idx]


def dist_metrics(t, sp, pv, dist, band_deg=0.5):
    """Metrics for each disturbance on/off event."""
    out = []
    events = find_steps(t, dist)
    bounds = events + [t[-1] + 1e-9]
    for i, te in enumerate(events):
        seg = (t >= te) & (t < bounds[i + 1])
        ts, e = t[seg] - te, pv[seg] - sp[seg]
        k = np.argmax(np.abs(e))
        outside = np.where(np.abs(e) > band_deg)[0]
        if len(outside) == 0:
            rec = 0.0
        elif outside[-1] == len(e) - 1:
            rec = np.nan
        else:
            rec = ts[outside[-1] + 1]
        trap = np.trapezoid if hasattr(np, "trapezoid") else np.trapz
        out.append(dict(t_event=te, dist_change=float(dist[seg][0] - dist[t < te][-1]),
                        peak_dev=float(e[k]), t_peak=float(ts[k]),
                        recovery_time=rec, iae=float(trap(np.abs(e), ts))))
    return out


def fmt(x, unit="", nd=3):
    return "n/a" if x is None or (isinstance(x, float) and np.isnan(x)) else f"{x:.{nd}f}{unit}"


# ======================================================================
#  Plots
# ======================================================================
def plot_run(df, meta, axis, title, path, events=None, show_dist=False):
    t, sp, pv, op = axis_cols(df, axis)
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True,
                                 gridspec_kw={"height_ratios": [2, 1]})
    a1.plot(t, sp, "k--", lw=1.5, label="Setpoint (SP)")
    a1.plot(t, pv, "C0", lw=1.8, label=f"Platform {axis} angle (PV)")
    a1.set_ylabel(f"{axis.capitalize()} angle (deg)")
    a1.grid(alpha=0.3)
    a1.legend(loc="best")
    a1.set_title(title)
    a2.plot(t, op, "C1", lw=1.5, label="Controller output (OP)")
    if show_dist:
        a2.plot(t, df["dist"].values, "C3", lw=1.2, ls=":", label="Injected disturbance")
    a2.set_ylabel("Servo offset (deg)")
    a2.set_xlabel("Time (s)")
    a2.grid(alpha=0.3)
    a2.legend(loc="best")
    for te in events or []:
        for ax in (a1, a2):
            ax.axvline(te, color="0.6", lw=0.8, ls=":")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print("Plot  ", path)


def tune_title(meta, axis):
    g = lambda k: meta.get(f"{axis}_{k}", "?")
    return f"Kc={g('Kc')}, tauI={g('tauI')} s, tauD={g('tauD')} s"


# ======================================================================
#  Analysis entry points
# ======================================================================
def analyze_file(path, band=0.05):
    df, meta, axis = load(path)
    test = meta.get("test", "?")
    t, sp, pv, op = axis_cols(df, axis)
    base = os.path.splitext(path)[0]
    tt = tune_title(meta, axis)
    summary = {"file": os.path.basename(path), "test": test, "axis": axis, "tuning": tt}

    # Sanity checks: a saturated controller or a tilted mount makes the run useless.
    sat = np.mean(np.abs(op) >= 69.5)
    if sat > 0.1:
        print(f"\n*** WARNING: controller output was at its limit {sat*100:.0f}% of the run. "
              "The platform could not reach the setpoint - check that the handle is clamped "
              "upright (platform level with servos centered). ***")
    if test == "STEP":
        pv_center = pv[(t > 1.0) & (t < 1.9)].mean()
        print(f"\nPlatform {axis} with servos centered: {pv_center:+.1f} deg"
              + ("   *** should be near 0 - handle is not upright ***" if abs(pv_center) > 5 else ""))

    if test == "SP":
        steps = find_steps(t, sp)
        ends = steps[1:] + [t[-1] + 1e-9]
        rows = [m for m in (step_metrics(t, sp, pv, s, e, band) for s, e in zip(steps, ends)) if m]
        print(f"\nSetpoint response ({axis}, {tt}), settling band +/-{band*100:.0f}% of step:")
        print(f"{'step':>14} {'rise(s)':>8} {'overshoot':>10} {'settle(s)':>10} {'offset':>8} {'IAE':>7}")
        for m in rows:
            print(f"{m['sp_from']:+6.1f}->{m['sp_to']:+6.1f} {fmt(m['rise_time']):>8} "
                  f"{fmt(m['overshoot_ratio']):>10} {fmt(m['settling_time']):>10} "
                  f"{fmt(m['offset'],nd=2):>8} {fmt(m['iae'],nd=2):>7}")
        summary["steps"] = rows
        plot_run(df, meta, axis, f"Setpoint changes - {axis} ({tt})", base + ".png", steps)
    elif test == "DIST":
        rows = dist_metrics(t, sp, pv, df["dist"].values)
        print(f"\nDisturbance rejection ({axis}, {tt}), recovery band +/-0.5 deg:")
        for m in rows:
            print(f"  disturbance {m['dist_change']:+.1f} deg at t={m['t_event']:.2f}s: "
                  f"peak dev {m['peak_dev']:+.2f} deg, recovered in {fmt(m['recovery_time'])} s, "
                  f"IAE {m['iae']:.2f}")
        summary["disturbances"] = rows
        plot_run(df, meta, axis, f"Disturbance rejection - {axis} ({tt})", base + ".png",
                 find_steps(t, df["dist"].values), show_dist=True)
    elif test == "LOG":
        e = pv - sp
        print(f"\nClosed-loop log ({axis}): max |error| {np.max(np.abs(e)):.2f} deg, "
              f"RMS error {np.sqrt(np.mean(e**2)):.2f} deg")
        summary["max_abs_error"] = float(np.max(np.abs(e)))
        plot_run(df, meta, axis, f"Physical disturbance (handle tilt) - {axis} ({tt})",
                 base + ".png")
    elif test == "STEP":
        summary["fopdt"] = fit_fopdt(path)
    with open(base + "_metrics.json", "w") as f:
        json.dump(summary, f, indent=2, default=float)
    return summary


def simulate_fopdt(t, u, Kp, tau, theta, y0=0.0):
    """First order plus dead time: tau dy/dt = -y + Kp u(t - theta)."""
    tf = np.arange(t[0], t[-1] + 1e-9, 0.002)
    uf = np.interp(tf - theta, t, u, left=u[0])
    yf = np.empty_like(tf)
    yf[0] = y0
    a = 0.002 / max(tau, 1e-4)
    for i in range(1, len(tf)):
        yf[i] = yf[i - 1] + min(a, 1.0) * (Kp * uf[i - 1] - yf[i - 1])
    return np.interp(t, tf, yf)


def fit_fopdt(path):
    from scipy.optimize import minimize

    df, meta, axis = load(path)
    t, sp, pv, op = axis_cols(df, axis)
    u = op - op[0]
    y = pv - pv[t < 1.9].mean()
    du = np.max(np.abs(u)) * np.sign(u[np.argmax(np.abs(u))])
    on = np.abs(u) > 0.5 * abs(du)
    Kp0 = np.median(y[on][len(y[on]) // 2:]) / du

    def sse(x):
        Kp, tau, theta = x
        if tau <= 0 or theta < 0:
            return 1e9
        return np.sum((simulate_fopdt(t, u, Kp, tau, theta) - y) ** 2)

    best = min((minimize(sse, [Kp0, tau0, 0.03], method="Nelder-Mead",
                         options={"xatol": 1e-4, "fatol": 1e-6, "maxiter": 4000})
                for tau0 in (0.05, 0.15, 0.4)), key=lambda r: r.fun)
    Kp, tau, theta = best.x
    r2 = 1 - best.fun / np.sum((y - y.mean()) ** 2)

    # IMC PID tuning (filtered derivative form used in class notes)
    def imc(tc):
        kc = (1 / Kp) * (tau + 0.5 * theta) / (tc + 0.5 * theta)
        ti = tau + 0.5 * theta
        td = tau * theta / (2 * tau + theta)
        return kc, ti, td

    tunings = {}
    for name, tc in [("aggressive", max(0.1 * tau, 0.8 * theta)),
                     ("moderate", max(1.0 * tau, 8.0 * theta)),
                     ("conservative", max(10.0 * tau, 80.0 * theta))]:
        kc, ti, td = imc(tc)
        tunings[name] = dict(tau_c=tc, Kc=kc, tauI=ti, tauD=td,
                             PI_Kc=(1 / Kp) * tau / (tc + theta), PI_tauI=tau)

    print(f"\nFOPDT fit ({axis}): Kp = {Kp:.3f} deg/deg, tau_p = {tau:.3f} s, "
          f"theta_p = {theta:.3f} s  (R^2 = {r2:.3f})")
    print(f"{'IMC':>13} {'tau_c':>7} {'Kc':>7} {'tauI':>7} {'tauD':>7}   | PI only: Kc, tauI")
    for k, v in tunings.items():
        print(f"{k:>13} {v['tau_c']:7.3f} {v['Kc']:7.3f} {v['tauI']:7.3f} {v['tauD']:7.4f}"
              f"   | {v['PI_Kc']:.3f}, {v['PI_tauI']:.3f}")

    base = os.path.splitext(path)[0]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True,
                                 gridspec_kw={"height_ratios": [2, 1]})
    a1.plot(t, y, "C0", lw=1.8, label="Measured PV (deviation)")
    a1.plot(t, simulate_fopdt(t, u, Kp, tau, theta), "C2--", lw=2,
            label=f"FOPDT: Kp={Kp:.3f}, tau={tau:.3f} s, theta={theta:.3f} s")
    a1.set_ylabel(f"{axis.capitalize()} angle change (deg)")
    a1.set_title(f"Open-loop step test - {axis}")
    a1.grid(alpha=0.3)
    a1.legend(loc="best")
    a2.plot(t, u, "C1", lw=1.5, label="OP step (servo offset)")
    a2.set_xlabel("Time (s)")
    a2.set_ylabel("Servo offset (deg)")
    a2.grid(alpha=0.3)
    a2.legend(loc="best")
    fig.tight_layout()
    fig.savefig(base + "_fit.png", dpi=150)
    plt.close(fig)
    print("Plot  ", base + "_fit.png")
    return dict(Kp=Kp, tau=tau, theta=theta, r2=r2, imc=tunings)


def compare(paths, out, band=0.05):
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True,
                                 gridspec_kw={"height_ratios": [2, 1]})
    sp_drawn = False
    for i, p in enumerate(paths):
        df, meta, axis = load(p)
        t, sp, pv, op = axis_cols(df, axis)
        lab = tune_title(meta, axis)
        if not sp_drawn:
            a1.plot(t, sp, "k--", lw=1.5, label="Setpoint")
            if meta.get("test") == "DIST":
                a2.plot(t, df["dist"].values, "k:", lw=1.2, label="Disturbance")
            sp_drawn = True
        a1.plot(t, pv, f"C{i}", lw=1.6, label=lab)
        a2.plot(t, op, f"C{i}", lw=1.3)
    a1.set_ylabel(f"{axis.capitalize()} angle (deg)")
    a1.set_title("Tuning comparison")
    a1.grid(alpha=0.3)
    a1.legend(loc="best", fontsize=8)
    a2.set_xlabel("Time (s)")
    a2.set_ylabel("Servo offset (deg)")
    a2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)
    print("Plot  ", out)


# ======================================================================
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    r = sub.add_parser("run", help="run a test on the gimbal and save/analyze it")
    r.add_argument("test", choices=["sp", "dist", "step", "log"])
    r.add_argument("--axis", choices=["pitch", "roll"], default="pitch")
    r.add_argument("--kc", type=float, help="controller gain (servo deg per deg)")
    r.add_argument("--ti", type=float, help="integral time tauI (s); 0 = no integral")
    r.add_argument("--td", type=float, help="derivative time tauD (s)")
    r.add_argument("--amp", type=float, default=10.0, help="SP step / OP step size (deg)")
    r.add_argument("--dist", type=float, default=15.0, help="injected disturbance (deg)")
    r.add_argument("--dur", type=float, default=20.0, help="length of 'log' test (s)")
    r.add_argument("--label", default="", help="text added to the file name")
    r.add_argument("--port", help="serial port (auto-detected if omitted)")
    r.add_argument("--band", type=float, default=0.05, help="settling band, fraction of step")

    a = sub.add_parser("analyze", help="analyze saved CSV files")
    a.add_argument("files", nargs="+")
    a.add_argument("--band", type=float, default=0.05)

    f = sub.add_parser("fit", help="fit FOPDT model to a step-test CSV")
    f.add_argument("file")

    c = sub.add_parser("compare", help="overlay several runs")
    c.add_argument("files", nargs="+")
    c.add_argument("--out", default=os.path.join(DATA_DIR, "compare.png"))

    args = ap.parse_args()
    if args.cmd == "run":
        run_test(args)
    elif args.cmd == "analyze":
        for p in args.files:
            analyze_file(p, band=args.band)
    elif args.cmd == "fit":
        fit_fopdt(args.file)
    elif args.cmd == "compare":
        compare(args.files, args.out)


if __name__ == "__main__":
    main()
