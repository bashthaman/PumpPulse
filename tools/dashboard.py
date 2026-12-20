"""PumpPulse live dashboard.

Reads the DATA lines the ESP32 prints (firmware/pumppulse_fft, v0.3 or newer) and shows:
  - the live velocity spectrum, with 1X/2X/3X/4X markers from the tachometer
  - a velocity trend for each axis against the ISO 20816 zones
  - a status panel: overall zone, shaft speed, crest factor, kurtosis
Every capture is also saved to a CSV file in data/sessions/, so each run becomes a dataset.

Usage (from the PumpPulse folder):
  pip install -r tools/requirements.txt
  python tools/dashboard.py --port COM7          # live, from the ESP32
  python tools/dashboard.py --demo               # SIMULATED data, no hardware needed

Close the Arduino Serial Monitor first: only one program can use the COM port at a time.
"""

import argparse
import csv
import json
import math
import os
import queue
import random
import threading
import time
from collections import deque
from datetime import datetime

import numpy as np

# ---------------- Look ----------------
SURFACE = "#191919"     # chart surface (dark)
PAGE = "#0b0b0b"
INK = "#efefef"         # primary text
INK2 = "#9c9c9c"        # secondary text: axes, legend, labels
GRID = "#303030"
AXIS = "#474747"
AXIS_COLORS = {"x": "#338ced", "y": "#e76624", "z": "#00a888"}   # fixed order: X, Y, Z
SPECTRUM_COLOR = "#338ced"

# ISO 20816 / 10816-1 Class I (small machines up to 15 kW), velocity in mm/s RMS.
# Each zone has a color AND a letter and name, so the color never carries meaning alone.
ZONES = [
    ("A", 0.00, 0.71, "#0aac23", "#ffffff", "Newly commissioned"),
    ("B", 0.71, 1.80, "#fbb315", "#0b0b0b", "Fine for long-term running"),
    ("C", 1.80, 4.50, "#f18a59", "#ffffff", "Restricted: plan repair"),
    ("D", 4.50, 99.0, "#dc3c3d", "#ffffff", "Damage likely"),
]

HISTORY = 120          # captures kept on the trend plot (~2 minutes)
PEAK_FLOOR_MMS = 0.05  # spectrum peaks below this are treated as noise


def zone_for(v):
    for z in ZONES:
        if v < z[2]:
            return z
    return ZONES[-1]


# ---------------- Data sources ----------------
def serial_reader(port, baud, out_q, stop):
    """Reads lines from the ESP32 and queues every parsed DATA record."""
    import serial  # pyserial
    ser = serial.Serial(port, baud, timeout=1)
    print(f"Connected to {port} at {baud} baud. Waiting for data...")
    while not stop.is_set():
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("utf-8", errors="ignore").strip()
        if not line.startswith("DATA "):
            continue
        try:
            out_q.put(json.loads(line[5:]))
        except json.JSONDecodeError:
            pass  # a line cut short at startup; skip it
    ser.close()


def demo_reader(out_q, stop):
    """SIMULATED data in the same format as the ESP32, for testing without hardware.
    Every 20 s it toggles a fake unbalance so you can see 1X rise."""
    n, t0 = 0, time.time()
    fs, nfft = 3121.7, 2048
    df = fs / nfft
    k0 = math.ceil(5 / df)
    k1 = min(math.floor(1000 / df), nfft // 2 - 1)
    freqs = np.arange(k0, k1 + 1) * df
    while not stop.is_set():
        n += 1
        elapsed = time.time() - t0
        unbalanced = int(elapsed // 20) % 2 == 1
        rpm = 3400 + 400 * math.sin(elapsed / 15)
        f1 = rpm / 60
        vel = 0.02 + 0.04 * np.random.rand(len(freqs))           # noise floor
        for h, a in ((1, 2.2 if unbalanced else 0.35), (2, 0.6), (3, 0.45)):
            vel += a * np.exp(-0.5 * ((freqs - h * f1) / (1.2 * df)) ** 2)
        vel += 0.25 * np.exp(-0.5 * ((freqs - 191) / (1.5 * df)) ** 2)  # a fixed "resonance"
        base = 1.6 if unbalanced else 0.6
        axes = {}
        for i, key in enumerate("xyz"):
            v = base * (1.0, 0.8, 0.6)[i] * random.uniform(0.9, 1.1)
            axes[key] = [0.04 + v / 20, 0.12 + v / 8, random.uniform(2.6, 3.2), random.uniform(2.2, 3.0), v]
        rec = {"n": n, "fs": fs, "df": df, "rpm": rpm, "ov": 0, "k0": k0,
               "vel": [round(float(v), 4) for v in vel], **axes}
        out_q.put(rec)
        time.sleep(0.9)


# ---------------- Logging ----------------
class SessionLog:
    FIELDS = ["time", "capture", "fs_hz", "rpm"] + [
        f"{a}_{m}" for a in "xyz" for m in ("rms_g", "peak_g", "crest", "kurtosis", "vel_mms")
    ] + ["worst_axis", "worst_vel_mms", "iso_zone", "peak1_hz", "peak1_mms", "demo"]

    def __init__(self, folder, demo):
        os.makedirs(folder, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.path = os.path.join(folder, f"session_{stamp}{'_DEMO' if demo else ''}.csv")
        self.f = open(self.path, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(self.FIELDS)
        self.demo = demo

    def write(self, rec, worst, peaks):
        row = [datetime.now().isoformat(timespec="seconds"), rec["n"], rec["fs"], rec["rpm"]]
        for a in "xyz":
            row += rec[a]
        wv = rec[worst][4]
        p1 = peaks[0] if peaks else (None, None)
        row += [worst, wv, zone_for(wv)[0], p1[0], p1[1], int(self.demo)]
        self.w.writerow(row)
        self.f.flush()


def find_peaks(freqs, vel, count=3, min_hz=10.0, min_gap_hz=15.0):
    """Local maxima above the noise floor, tallest first.
    Skips anything under 10 Hz (the ISO band starts there; below it, converting to velocity
    mostly amplifies sensor noise) and keeps labeled peaks at least 15 Hz apart so the
    labels don't pile on top of each other."""
    floor = max(PEAK_FLOOR_MMS, 4 * float(np.median(vel)))
    idx = [i for i in range(1, len(vel) - 1)
           if freqs[i] >= min_hz and vel[i] > vel[i - 1] and vel[i] >= vel[i + 1] and vel[i] > floor]
    idx.sort(key=lambda i: vel[i], reverse=True)
    picked = []
    for i in idx:
        if all(abs(freqs[i] - freqs[j]) >= min_gap_hz for j in picked):
            picked.append(i)
        if len(picked) == count:
            break
    return [(float(freqs[i]), float(vel[i])) for i in picked]


# ---------------- Dashboard ----------------
def run(args):
    import matplotlib
    if args.snapshot:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    from matplotlib.patches import FancyBboxPatch

    q, stop = queue.Queue(), threading.Event()
    source = demo_reader if args.demo else serial_reader
    src_args = (q, stop) if args.demo else (args.port, args.baud, q, stop)
    threading.Thread(target=source, args=src_args, daemon=True).start()

    log = SessionLog(args.log_dir, args.demo)
    print(f"Logging every capture to {log.path}")

    hist = {a: deque(maxlen=HISTORY) for a in "xyz"}
    hist_n = deque(maxlen=HISTORY)

    plt.rcParams.update({
        "figure.facecolor": PAGE, "axes.facecolor": SURFACE, "axes.edgecolor": AXIS,
        "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2, "text.color": INK,
        "grid.color": GRID, "grid.linewidth": 0.6, "font.size": 10, "axes.titlesize": 12,
        "axes.titlecolor": INK, "axes.titleweight": "bold", "axes.titlelocation": "left",
    })
    fig = plt.figure(figsize=(13, 7.5))
    title = "PumpPulse live"
    if args.demo:
        title += "  |  SIMULATED DATA (demo mode)"
    fig.suptitle(title, x=0.012, ha="left", color=INK, fontsize=15, fontweight="bold")
    try:
        fig.canvas.manager.set_window_title(title)
    except Exception:
        pass
    gs = fig.add_gridspec(2, 3, height_ratios=[1.15, 1], width_ratios=[1, 1, 0.8],
                          hspace=0.38, wspace=0.28, left=0.055, right=0.985, top=0.9, bottom=0.08)
    ax_spec = fig.add_subplot(gs[0, :])
    ax_trend = fig.add_subplot(gs[1, :2])
    ax_stat = fig.add_subplot(gs[1, 2])
    ax_stat.axis("off")

    def draw(rec):
        df, k0 = rec["df"], rec["k0"]
        vel = np.array(rec["vel"])
        freqs = (np.arange(len(vel)) + k0) * df
        rpm = rec.get("rpm", 0) or 0
        worst = max("xyz", key=lambda a: rec[a][4])
        wv = rec[worst][4]
        peaks = find_peaks(freqs, vel)
        log.write(rec, worst, peaks)
        for a in "xyz":
            hist[a].append(rec[a][4])
        hist_n.append(rec["n"])

        # --- Spectrum ---
        ax_spec.clear()
        m = freqs <= args.fmax
        ax_spec.fill_between(freqs[m], vel[m], color=SPECTRUM_COLOR, alpha=0.22, linewidth=0)
        ax_spec.plot(freqs[m], vel[m], color=SPECTRUM_COLOR, linewidth=1.6)
        ymax = max(0.5, float(vel[m].max()) * 1.3)
        ax_spec.set_xlim(0, args.fmax)
        ax_spec.set_ylim(0, ymax)
        if rpm > 0:
            for h in range(1, 5):
                fh = h * rpm / 60
                if fh <= args.fmax:
                    ax_spec.axvline(fh, color=INK2, linestyle=(0, (3, 3)), linewidth=1)
                    ax_spec.text(fh, ymax * 0.97, f" {h}X", color=INK2, va="top", ha="left", fontsize=9)
        for f, v in peaks:
            if f <= args.fmax:
                ax_spec.annotate(f"{f:.1f} Hz\n{v:.2f} mm/s", (f, v), xytext=(6, 6),
                                 textcoords="offset points", color=INK, fontsize=9)
        speed = f"{rpm:,.0f} RPM from tachometer" if rpm > 0 else "no tachometer signal"
        ax_spec.set_title(f"Velocity spectrum, all axes combined  ({speed})")
        ax_spec.set_xlabel("Frequency (Hz)")
        ax_spec.set_ylabel("Velocity (mm/s, peak)")
        ax_spec.grid(True, axis="y")
        ax_spec.spines[["top", "right"]].set_visible(False)

        # --- Trend with ISO zones ---
        ax_trend.clear()
        top = max(2.2, max(max(hist[a]) for a in "xyz") * 1.25)
        x = list(range(len(hist_n)))
        for letter, lo, hi, color, _, _ in ZONES:
            if lo < top:
                ax_trend.axhspan(lo, min(hi, top), color=color, alpha=0.10, linewidth=0)
                ax_trend.text(1.005, (lo + min(hi, top)) / 2, letter, transform=ax_trend.get_yaxis_transform(),
                              color=INK2, va="center", ha="left", fontsize=10, fontweight="bold")
        for a in "xyz":
            ax_trend.plot(x, list(hist[a]), color=AXIS_COLORS[a], linewidth=2, label=a.upper())
        ax_trend.set_xlim(0, HISTORY - 1)
        ax_trend.set_ylim(0, top)
        ax_trend.set_title("Velocity trend vs ISO 20816 zones (Class I)")
        ax_trend.set_xlabel(f"Captures (last {HISTORY})")
        ax_trend.set_ylabel("Velocity (mm/s RMS)")
        ax_trend.grid(True, axis="y")
        ax_trend.spines[["top", "right"]].set_visible(False)
        ax_trend.legend(loc="upper left", frameon=False, labelcolor=INK2, ncol=3)

        # --- Status panel ---
        ax_stat.clear()
        ax_stat.axis("off")
        letter, _, _, zcolor, ztext, zname = zone_for(wv)
        ax_stat.add_patch(FancyBboxPatch((0.02, 0.60), 0.96, 0.36, boxstyle="round,pad=0,rounding_size=0.04",
                                         transform=ax_stat.transAxes, facecolor=zcolor, edgecolor="none"))
        ax_stat.text(0.07, 0.86, f"ISO zone {letter}", transform=ax_stat.transAxes, color=ztext,
                     fontsize=18, fontweight="bold", va="center")
        ax_stat.text(0.07, 0.70, zname, transform=ax_stat.transAxes, color=ztext, fontsize=10, va="center")
        r = rec[worst]
        rows = [
            ("Worst axis", f"{worst.upper()}  {wv:.2f} mm/s RMS"),
            ("Shaft speed", f"{rpm:,.0f} RPM  ({rpm / 60:.1f} Hz)" if rpm > 0 else "no signal"),
            ("Crest factor", f"{r[2]:.2f}"),
            ("Kurtosis", f"{r[3]:.2f}"),
            ("Capture", f"#{rec['n']}  @ {rec['fs']:.0f} Hz" + ("  OVERRUN" if rec.get("ov") else "")),
        ]
        for i, (k, v) in enumerate(rows):
            y = 0.48 - i * 0.105
            ax_stat.text(0.04, y, k, transform=ax_stat.transAxes, color=INK2, fontsize=10, va="center")
            ax_stat.text(0.98, y, v, transform=ax_stat.transAxes, color=INK, fontsize=10, va="center", ha="right")

    def update(_):
        latest = None
        while True:
            try:
                latest = q.get_nowait()
            except queue.Empty:
                break
        if latest is not None:
            draw(latest)

    if args.snapshot:
        deadline = time.time() + 60
        count = 0
        while count < args.snapshot_after and time.time() < deadline:
            try:
                draw(q.get(timeout=5))
                count += 1
            except queue.Empty:
                pass
        fig.savefig(args.snapshot, dpi=110, facecolor=PAGE)
        print(f"Saved {args.snapshot}")
        stop.set()
        return

    anim = FuncAnimation(fig, update, interval=250, cache_frame_data=False)  # noqa: F841 (keep a reference)
    try:
        plt.show()
    finally:
        stop.set()


if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    p = argparse.ArgumentParser(description="PumpPulse live vibration dashboard")
    p.add_argument("--port", help="Serial port of the ESP32, e.g. COM7")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--demo", action="store_true", help="use SIMULATED data (no hardware)")
    p.add_argument("--fmax", type=float, default=500, help="highest frequency shown (Hz, up to 1000)")
    p.add_argument("--log-dir", default=os.path.join(here, "..", "data", "sessions"))
    p.add_argument("--snapshot", help="save one PNG and exit (for testing)")
    p.add_argument("--snapshot-after", type=int, default=30, help="captures to collect before the snapshot")
    a = p.parse_args()
    if not a.demo and not a.port:
        p.error("give --port (e.g. --port COM7) or --demo")
    run(a)
