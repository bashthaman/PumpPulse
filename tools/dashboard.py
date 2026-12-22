"""PumpPulse live dashboard.

Reads the DATA lines the ESP32 prints (firmware/pumppulse_fft, v0.3 or newer), logs every
capture to CSV, and serves a live dashboard to your web browser:
  - overall velocity, ISO 20816 zone, shaft speed, impact indicators
  - live velocity spectrum with 1X/2X/3X/4X markers
  - per-axis velocity trend against the ISO zones
  - per-axis table and an event log of confirmed zone changes

Usage (from the PumpPulse folder):
  pip install -r tools/requirements.txt
  python tools/dashboard.py --port COM7      # live from the ESP32
  python tools/dashboard.py --demo           # SIMULATED data, no hardware needed

The dashboard opens at http://localhost:8050. Close the Arduino Serial Monitor first:
only one program can use the COM port at a time.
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
import webbrowser
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
WEB = os.path.join(HERE, "web")

# ISO 20816 / 10816-1 Class I (small machines up to 15 kW), velocity in mm/s RMS.
ZONES = [("A", 0.71), ("B", 1.80), ("C", 4.50), ("D", float("inf"))]
CONFIRM_CAPTURES = 3   # a zone change only counts after this many captures in a row (ignores bumps)


def zone_for(v):
    for letter, upper in ZONES:
        if v < upper:
            return letter
    return "D"


def find_peaks(freqs, vel, count=3, min_hz=10.0, min_gap_hz=15.0, floor_mms=0.05):
    """Tallest local maxima above the noise floor, at least min_gap_hz apart."""
    med = sorted(vel)[len(vel) // 2] if vel else 0
    floor = max(floor_mms, 4 * med)
    idx = [i for i in range(1, len(vel) - 1)
           if freqs[i] >= min_hz and vel[i] > vel[i - 1] and vel[i] >= vel[i + 1] and vel[i] > floor]
    idx.sort(key=lambda i: vel[i], reverse=True)
    picked = []
    for i in idx:
        if all(abs(freqs[i] - freqs[j]) >= min_gap_hz for j in picked):
            picked.append(i)
        if len(picked) == count:
            break
    return [[round(freqs[i], 2), round(vel[i], 3)] for i in picked]


def estimate_1x(freqs, vel, min_hz=20.0, max_hz=400.0, floor_mms=0.05):
    """Guess running speed (1X) without a tachometer.

    Rotating machines show a family of peaks at 1X, 2X, 3X... running speed.
    The tallest peak is often 2X or 3X, so instead of trusting it, try each
    clear peak as 1X and score how well its multiples line up with other peaks.
    Returns {"f": Hz, "orders": [harmonics found]} or None.
    """
    if len(freqs) < 8:
        return None
    df = freqs[1] - freqs[0]
    med = sorted(vel)[len(vel) // 2]
    floor = max(floor_mms, 2.5 * med)  # multiples can be smaller than the peaks we label

    def peak_near(target, tol):
        """Tallest local maximum above the floor within target +/- tol: (freq, vel) or None."""
        lo = max(1, int((target - tol - freqs[0]) / df))
        hi = min(len(vel) - 2, int((target + tol - freqs[0]) / df) + 1)
        best = None
        for i in range(lo, hi + 1):
            if vel[i] > floor and vel[i] >= vel[i - 1] and vel[i] >= vel[i + 1]:
                if abs(freqs[i] - target) <= tol and (best is None or vel[i] > vel[best]):
                    best = i
        if best is None:
            return None
        # Parabolic interpolation for a sub-bin frequency estimate
        a, b, c = vel[best - 1], vel[best], vel[best + 1]
        den = a - 2 * b + c
        shift = 0.5 * (a - c) / den if den else 0.0
        return freqs[best] + shift * df, vel[best]

    found = find_peaks(freqs, vel, count=8, min_hz=min_hz, min_gap_hz=3 * df, floor_mms=floor_mms)
    if not found:
        return None
    tallest = max(v for _, v in found)
    # 1X must be a clear peak in its own right, not a noise bump
    cands = [f for f, v in found if f <= max_hz and v >= 0.2 * tallest]
    best = None
    for f0 in cands:
        hits = {}
        for h in range(1, 6):
            p = peak_near(h * f0, max(2.0 * df, 0.012 * h * f0))
            if p:
                hits[h] = p
        if 1 not in hits or not (2 in hits or 3 in hits):
            continue  # need the fundamental plus 2X or 3X
        # Refine 1X from every matched multiple, weighted by peak size
        wsum = sum(v for _, v in hits.values())
        f1 = sum((f / h) * v for h, (f, v) in hits.items()) / wsum
        score = len(hits) + sum(v for _, v in hits.values()) / (max(vel) or 1)
        if best is None or score > best[0]:
            best = (score, f1, sorted(hits))
    if best is None:
        return None
    return {"f": round(best[1], 2), "orders": best[2]}


# ---------------- Data sources ----------------
def serial_reader(port, baud, on_record, stop, status):
    import serial  # pyserial
    while not stop.is_set():
        try:
            ser = serial.Serial(port, baud, timeout=1)
        except serial.SerialException as e:
            status["source"] = f"Can't open {port}. Is the Arduino Serial Monitor still open?"
            print(f"Can't open {port}: {e}")
            time.sleep(2)
            continue
        status["source"] = f"Connected to {port}"
        print(f"Connected to {port} at {baud} baud.")
        try:
            while not stop.is_set():
                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="ignore").strip()
                if line.startswith("DATA "):
                    try:
                        on_record(json.loads(line[5:]))
                    except json.JSONDecodeError:
                        pass  # a line cut short at startup
        except serial.SerialException:
            status["source"] = f"Lost connection to {port}, retrying..."
        finally:
            ser.close()


def demo_reader(on_record, stop, status):
    """SIMULATED data in the ESP32's format. Every 25 s it toggles a fake unbalance."""
    status["source"] = "SIMULATED data (demo mode)"
    n, t0 = 0, time.time()
    fs, nfft = 3121.7, 2048
    df = fs / nfft
    k0 = math.ceil(5 / df)
    k1 = min(math.floor(1000 / df), nfft // 2 - 1)
    while not stop.is_set():
        n += 1
        el = time.time() - t0
        unb = int(el // 25) % 2 == 1
        rpm = 5650 + 150 * math.sin(el / 9)
        f1 = rpm / 60
        vel = []
        for k in range(k0, k1 + 1):
            f = k * df
            v = 0.02 + 0.04 * random.random() + 2.4 / max(f, 5) * random.random()
            for h, a in ((1, 2.6 if unb else 0.55), (2, 0.45), (3, 0.35)):
                v += a * math.exp(-0.5 * ((f - h * f1) / (1.2 * df)) ** 2)
            v += 0.3 * math.exp(-0.5 * ((f - 191) / (1.5 * df)) ** 2)
            vel.append(round(v, 4))
        base = 2.0 if unb else 0.55
        rec = {"n": n, "fs": fs, "df": df, "rpm": 0.0 if n < 6 else rpm, "ov": 0, "k0": k0, "vel": vel}
        for i, key in enumerate("xyz"):
            v = base * (0.7, 0.85, 1.0)[i] * random.uniform(0.92, 1.08)
            rec[key] = [0.03 + v / 20, 0.1 + v / 7, random.uniform(2.5, 3.1), random.uniform(2.1, 2.9), v]
        on_record(rec)
        time.sleep(0.9)


# ---------------- Processing, logging, alerts ----------------
class Hub:
    """Takes each record, adds derived values, logs it, and sends it to the browser."""

    FIELDS = ["time", "capture", "fs_hz", "rpm"] + [
        f"{a}_{m}" for a in "xyz" for m in ("rms_g", "peak_g", "crest", "kurtosis", "vel_mms")
    ] + ["worst_axis", "worst_vel_mms", "iso_zone", "confirmed_zone", "peak1_hz", "peak1_mms", "demo"]

    def __init__(self, log_dir, demo):
        os.makedirs(log_dir, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.path = os.path.join(log_dir, f"session_{stamp}{'_DEMO' if demo else ''}.csv")
        self.f = open(self.path, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(self.FIELDS)
        self.demo = demo
        self.clients = []
        self.lock = threading.Lock()
        self.status = {"source": "Starting..."}
        self.confirmed = None
        self.candidate, self.streak = None, 0
        self.events = []
        self.last_rec = None

    def event(self, kind, msg):
        self.events.insert(0, {"t": datetime.now().strftime("%H:%M:%S"), "kind": kind, "msg": msg})
        del self.events[30:]

    def on_record(self, rec):
        df, k0 = rec["df"], rec["k0"]
        freqs = [(k0 + i) * df for i in range(len(rec["vel"]))]
        worst = max("xyz", key=lambda a: rec[a][4])
        wv = rec[worst][4]
        z = zone_for(wv)
        # Zone alerts: one bump shouldn't raise an alarm, so a new zone has to hold for
        # CONFIRM_CAPTURES captures in a row before it becomes the confirmed zone.
        if z == self.candidate:
            self.streak += 1
        else:
            self.candidate, self.streak = z, 1
        if self.confirmed is None and self.streak >= CONFIRM_CAPTURES:
            self.confirmed = z
            self.event(z, f"Baseline set: zone {z} at {wv:.2f} mm/s RMS")
        elif self.confirmed and z != self.confirmed and self.streak >= CONFIRM_CAPTURES:
            self.event(z, f"Zone {self.confirmed} \u2192 {z} confirmed: {wv:.2f} mm/s RMS on axis {worst.upper()}")
            self.confirmed = z
        if rec.get("ov"):
            self.event("info", "Samples lost in one capture (FIFO overrun)")
        peaks = find_peaks(freqs, rec["vel"])
        est = None if rec.get("rpm", 0) > 0 else estimate_1x(freqs, rec["vel"])
        rec.update({"worst": worst, "zone": z, "confirmed": self.confirmed or z, "peaks": peaks, "est1x": est,
                    "events": self.events[:12], "demo": self.demo, "source": self.status["source"],
                    "log": os.path.basename(self.path)})
        row = [datetime.now().isoformat(timespec="seconds"), rec["n"], rec["fs"], rec["rpm"]]
        for a in "xyz":
            row += rec[a]
        row += [worst, wv, z, rec["confirmed"], peaks[0][0] if peaks else "", peaks[0][1] if peaks else "",
                int(self.demo)]
        self.w.writerow(row)
        self.f.flush()
        self.last_rec = rec
        msg = json.dumps(rec)
        with self.lock:
            for q in list(self.clients):
                try:
                    q.put_nowait(msg)
                except queue.Full:
                    pass

    def subscribe(self):
        q = queue.Queue(maxsize=5)
        with self.lock:
            self.clients.append(q)
        if self.last_rec:
            q.put_nowait(json.dumps(self.last_rec))
        return q

    def unsubscribe(self, q):
        with self.lock:
            if q in self.clients:
                self.clients.remove(q)


def make_handler(hub):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def send_bytes(self, body, ctype):
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                with open(os.path.join(WEB, "index.html"), "rb") as fh:
                    return self.send_bytes(fh.read(), "text/html; charset=utf-8")
            if self.path == "/chart.umd.min.js":
                with open(os.path.join(WEB, "chart.umd.min.js"), "rb") as fh:
                    return self.send_bytes(fh.read(), "application/javascript")
            if self.path == "/status":
                body = {**hub.status, "demo": hub.demo, "log": os.path.basename(hub.path)}
                return self.send_bytes(json.dumps(body).encode(), "application/json")
            if self.path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                q = hub.subscribe()
                try:
                    while True:
                        try:
                            msg = q.get(timeout=2)
                            self.wfile.write(f"data: {msg}\n\n".encode())
                        except queue.Empty:
                            self.wfile.write(b": ping\n\n")   # keeps the connection alive
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                    pass
                finally:
                    hub.unsubscribe(q)
                return
            self.send_error(404)

    return Handler


def main():
    p = argparse.ArgumentParser(description="PumpPulse live vibration dashboard")
    p.add_argument("--port", help="Serial port of the ESP32, e.g. COM7")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--demo", action="store_true", help="use SIMULATED data (no hardware)")
    p.add_argument("--http-port", type=int, default=8050)
    p.add_argument("--no-browser", action="store_true", help="don't open the browser automatically")
    p.add_argument("--log-dir", default=os.path.join(HERE, "..", "data", "sessions"))
    a = p.parse_args()
    if not a.demo and not a.port:
        p.error("give --port (e.g. --port COM7) or --demo")

    hub = Hub(a.log_dir, a.demo)
    stop = threading.Event()
    if a.demo:
        threading.Thread(target=demo_reader, args=(hub.on_record, stop, hub.status), daemon=True).start()
    else:
        threading.Thread(target=serial_reader, args=(a.port, a.baud, hub.on_record, stop, hub.status),
                         daemon=True).start()

    server = ThreadingHTTPServer(("127.0.0.1", a.http_port), make_handler(hub))
    server.daemon_threads = True
    url = f"http://localhost:{a.http_port}"
    print(f"Dashboard: {url}")
    print(f"Logging every capture to {hub.path}")
    print("Press Ctrl+C to stop.")
    if not a.no_browser:
        threading.Timer(1.0, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        stop.set()
        server.server_close()


if __name__ == "__main__":
    main()
