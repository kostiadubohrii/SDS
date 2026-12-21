#!/usr/bin/env python3
"""
live_view.py - live plot of the geophone logger, for the demo.

The logger sends one line per sample, ">adc:<code>", and every few seconds
"# adc=ADS1115 rate=500 uv_per_code=7.812500". This script uses that line to
turn codes into microvolts, so it works with the ADS1115 and the ADS1256.
From the two-geophone logger (">ab:<codeA>,<codeB>") it shows geophone A, or B
with --geophone B; live_view2.py shows both.

    python live_view.py                       finds the ST-LINK port by itself
    python live_view.py COM5                  Windows (Device Manager > Ports)
    python live_view.py /dev/ttyACM0          Linux; /dev/cu.usbmodem... on a Mac
    python live_view.py --demo                no hardware: a simulated walker
    python live_view.py COM5 --save walk1.csv also keep every sample in a CSV
                                              that steplib.load_csv() can read
    python live_view.py --snapshot view.png   save one picture after 10 s and quit

Top: the raw signal. Bottom: 10-100 Hz ground velocity with its envelope; an
orange mark shows each step the simple detector finds, and the panel flashes.
Lines starting with '#' from the logger are printed in this terminal.

Needs: pip install pyserial numpy scipy matplotlib
"""
import argparse
import collections
import os
import re
import sys
import threading
import time

import numpy as np
from scipy import signal

ADC_DEFAULTS = {"ADS1115": (500.0, 7.8125), "ADS1256": (1000.0, 0.009313)}
ADC_LINE = re.compile(r"adc=(\w+)\s+rate=(\d+(?:\.\d+)?)\s+uv_per_code=(\d+(?:\.\d+)?)")
TEAL, SLATE, RUST, GREY = "#0089AD", "#34495E", "#D06F1C", "#8A939C"


# ---------------------------------------------------------------- input
class Stream:
    """Samples from a reader thread; the plot takes them in batches."""

    def __init__(self, adc, rate, uv_per_code, geophone="A"):
        self.lock = threading.Lock()
        self.new = []
        self.adc, self.rate, self.uvpc = adc, rate, uv_per_code
        self.pick = 1 if geophone.upper() == "B" else 0   # which of ">ab:A,B" to show
        self.got_adc_line = False
        self.said = {}                                 # message -> when it was last printed
        self.stop = threading.Event()
        self.error = None

    def push(self, codes):
        with self.lock:
            self.new.extend(codes)

    def take(self):
        with self.lock:
            out, self.new = self.new, []
        return out

    def handle(self, line):
        if line.startswith(">adc:"):
            try:
                self.push([int(line[5:])])
            except ValueError:
                pass                                   # half a line at start-up
        elif line.startswith(">ab:"):                  # two-geophone logger
            try:
                self.push([int(line[4:].split(",")[self.pick])])
            except (ValueError, IndexError):
                pass
        elif line.startswith("#"):
            m = ADC_LINE.search(line)
            if m:
                with self.lock:
                    self.adc, self.rate, self.uvpc = m.group(1), float(m.group(2)), float(m.group(3))
                    self.got_adc_line = True
            elif line.strip("# "):
                now = time.monotonic()                 # a repeated message: once every 30 s
                if now - self.said.get(line, -1e9) >= 30.0:
                    if len(self.said) > 200:
                        self.said.clear()
                    self.said[line] = now
                    print(line, flush=True)


def find_port():
    """The ST-LINK virtual COM port (STMicroelectronics USB ID 0483)."""
    from serial.tools import list_ports
    ports = list(list_ports.comports())
    for p in ports:
        text = f"{p.description} {p.manufacturer or ''} {p.product or ''}".lower().replace("-", "")
        if p.vid == 0x0483 or "stlink" in text or "stmicro" in text:
            return p.device
    seen = "".join(f"\n  {p.device}: {p.description}" for p in ports) or " none"
    me = os.path.basename(sys.argv[0]) or "live_view.py"
    sys.exit(f"No ST-LINK port found. Give the port, e.g. python {me} COM5. Ports seen:" + seen)


def serial_reader(st, port, baud):
    import serial
    try:
        with serial.Serial(port, baud, timeout=0.2) as ser:
            buf = b""
            while not st.stop.is_set():
                chunk = ser.read(ser.in_waiting or 1)
                if not chunk:
                    continue
                buf += chunk
                *lines, buf = buf.split(b"\n")
                for raw in lines:
                    st.handle(raw.decode("ascii", "replace").strip())
    except Exception as e:                             # port missing, unplugged, in use...
        st.error = f"Serial port {port}: {e}"
        st.stop.set()


def demo_reader(st):
    """A walker passing on a line 10 m from the geophone, one pass every 24 s.
    Made-up amplitudes, for rehearsing the demo without hardware."""
    rate, uvpc = 500.0, 7.8125
    st.handle(f"# adc=ADS1115 rate={rate:g} uv_per_code={uvpc:.6f}")
    print("# demo: simulated walker 10 m away, one pass every 24 s (made-up amplitudes)", flush=True)
    rng = np.random.default_rng(7)
    period, gap = 24.0, 0.62
    steps, next_t, t_made, t0 = [], 0.5, 0.0, time.monotonic()
    while not st.stop.is_set():
        now = time.monotonic() - t0
        while next_t < now + 0.5:                      # plan the next steps
            along = 1.4 * ((next_t % period) - period / 2)
            d = float(np.hypot(10.0, along))           # distance to the geophone, m
            a = 600.0 * np.exp(-0.04 * (d - 5)) * np.sqrt(5 / d) * rng.uniform(0.8, 1.2)
            steps.append((next_t + d / 200.0, a, max(14.0, 42 - 0.45 * d)))
            next_t += gap + rng.uniform(-0.03, 0.03)
        n0, n1 = int(t_made * rate), int(now * rate)
        if n1 > n0:
            tt = np.arange(n0, n1) / rate
            x = rng.normal(0.0, 3.0, tt.size)          # background, microvolts
            for ts, a, f in steps:
                u = tt - ts
                m = (u >= 0) & (u < 0.3)
                if m.any():
                    x[m] += a * np.sin(2 * np.pi * f * u[m]) * np.exp(-u[m] / 0.03)
            steps = [s for s in steps if s[0] > now - 0.5]
            st.push([int(c) for c in np.round(x / uvpc)])
            t_made = n1 / rate
        time.sleep(0.02)


# ---------------------------------------------------------------- processing
def roll(buf, new):
    k = len(new)
    if k >= len(buf):
        buf[:] = new[-len(buf):]
    elif k:
        buf[:-k] = buf[k:]
        buf[-k:] = new


class Processor:
    """Band-pass, envelope and a simple step detector, sample by sample.
    notch = mains frequency to notch out first (Hz, Q 30 as in steplib), or None."""

    def __init__(self, rate, uvpc, band, sens, seconds, k_bg, notch=None):
        self.rate, self.uvpc, self.sens, self.k_bg = rate, uvpc, sens, k_bg
        hi = min(band[1], 0.45 * rate)
        self.sos = signal.butter(4, [band[0], hi], btype="bandpass", fs=rate, output="sos")
        self.zi = None
        self.notch = signal.iirnotch(notch, 30.0, fs=rate) if notch else None
        self.nzi = None
        a = 1.0 - np.exp(-1.0 / (rate * 0.03))         # 30 ms envelope smoothing
        self.eb, self.ea, self.ezi = [a], [1.0, a - 1.0], np.zeros(1)
        n = int(seconds * rate)
        self.raw, self.vel, self.env = (np.full(n, np.nan) for _ in range(3))
        self.hist = np.full(int(10 * rate), np.nan)    # 10 s of envelope for the background
        self.floor = 2.0 * uvpc / sens                 # two codes' worth: ignore rounding flicker
        self.thr = self.floor
        self.n = 0
        self.prev_above = False
        self.last_step = -10 ** 9
        self.refractory = int(0.3 * rate)
        self.steps = collections.deque(maxlen=200)     # sample numbers of detected steps

    def add(self, codes):
        if not codes:
            return
        x = np.asarray(codes, float) * self.uvpc       # microvolts
        y = x
        if self.notch is not None:
            nb, na = self.notch
            if self.nzi is None:
                self.nzi = signal.lfilter_zi(nb, na) * x[0]
            y, self.nzi = signal.lfilter(nb, na, x, zi=self.nzi)
        if self.zi is None:                            # start settled, no jump at switch-on
            self.zi = signal.sosfilt_zi(self.sos) * y[0]
        v, self.zi = signal.sosfilt(self.sos, y, zi=self.zi)
        v = v / self.sens                              # uV / (V per m/s) = um/s
        e, self.ezi = signal.lfilter(self.eb, self.ea, np.abs(v), zi=self.ezi)
        for buf, new in ((self.raw, x), (self.vel, v), (self.env, e), (self.hist, e)):
            roll(buf, new)
        if self.n > 2 * self.rate:                     # after 2 s of warm-up
            above = e > self.thr
            prev = np.concatenate(([self.prev_above], above[:-1]))
            for i in np.flatnonzero(above & ~prev):
                if self.n + i - self.last_step > self.refractory:
                    self.last_step = self.n + i
                    self.steps.append(self.last_step)
            self.prev_above = bool(above[-1])
        self.n += len(x)

    def update_threshold(self):
        bg = np.nanmedian(self.hist) if np.isfinite(self.hist).any() else 0.0
        self.thr = max(self.k_bg * bg, self.floor)

    def cadence(self):
        """Steps per second from the steps of the last 5 s."""
        recent = [s for s in self.steps if self.n - s < 5 * self.rate]
        if len(recent) < 3:
            return None
        gaps = np.diff(recent) / self.rate
        return 1.0 / float(np.median(gaps))


class CsvSaver:
    """Every sample, in the logger's own CSV format (steplib.load_csv reads it)."""

    def __init__(self, path, st):
        self.f = open(path, "w", newline="", encoding="utf-8")
        self.st, self.pending, self.n, self.ready, self.t0 = st, [], 0, False, time.monotonic()

    def add(self, codes):
        if not self.ready:                             # wait for the '# adc=' line (sent every 10 s)
            self.pending.extend(codes)
            if not (self.st.got_adc_line or time.monotonic() - self.t0 > 12):
                return
            self._header()
            codes, self.pending = self.pending, []
        u = self.st.uvpc
        self.f.write("".join(f"{self.n + i},{c},{c * u:.3f}\n" for i, c in enumerate(codes)))
        self.n += len(codes)

    def _header(self):
        st = self.st
        self.f.write("sample,code,microvolts\n")
        self.f.write(f"# live capture by live_view.py: {st.adc}, {st.rate:g} samples/s, {st.uvpc:g} uV per code\n")
        self.f.write("# sample = count of serial lines received (a lost line is not seen). "
                     "Ground velocity (m/s) = volts / 20.9\n")
        self.ready = True

    def close(self):
        if not self.ready:
            self._header()
            self.add([])
        self.f.close()
        print(f"# saved {self.n} samples to {self.f.name}", flush=True)


# ---------------------------------------------------------------- plot
def main():
    p = argparse.ArgumentParser(description="Live plot of the geophone logger's serial stream.")
    p.add_argument("port", nargs="?", help="serial port (default: find the ST-LINK)")
    p.add_argument("--baud", type=int, default=921600)
    p.add_argument("--demo", action="store_true", help="simulated walker, no hardware needed")
    p.add_argument("--adc", choices=sorted(ADC_DEFAULTS), default="ADS1115",
                   help="ADC to assume until the logger's '# adc=' line arrives (default ADS1115)")
    p.add_argument("--geophone", choices=("A", "B"), default="A",
                   help="which geophone to show from the two-geophone logger (default A)")
    p.add_argument("--seconds", type=float, default=6.0, help="width of the window (s)")
    p.add_argument("--band", type=float, nargs=2, default=(10.0, 100.0), metavar=("LO", "HI"))
    p.add_argument("--sens", type=float, default=20.9, help="geophone with shunt, V per m/s")
    p.add_argument("--k", type=float, default=4.0, help="step threshold, times the background")
    p.add_argument("--save", metavar="CSV", help="also save every sample to this CSV")
    p.add_argument("--snapshot", metavar="PNG", help="save one picture after --after s and quit")
    p.add_argument("--after", type=float, default=10.0)
    args = p.parse_args()

    import matplotlib
    if args.snapshot:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    rate, uvpc = ADC_DEFAULTS[args.adc]
    st = Stream(args.adc, rate, uvpc, args.geophone)
    if args.demo:
        source = "demo: simulated walker"
        reader = threading.Thread(target=demo_reader, args=(st,), daemon=True)
    else:
        port = args.port or find_port()
        source = f"{port} at {args.baud} baud"
        reader = threading.Thread(target=serial_reader, args=(st, port, args.baud), daemon=True)
    print(f"# reading {source}; close the window to stop", flush=True)
    reader.start()
    saver = CsvSaver(args.save, st) if args.save else None

    state = {"proc": None, "rate": None, "ylim": [1.0, 1.0], "last_data": time.monotonic()}

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(11, 6.5), constrained_layout=True)
    try:
        fig.canvas.manager.set_window_title("Geophone live view")
    except AttributeError:
        pass
    ln_raw, = ax1.plot([], [], color=SLATE, lw=0.8)
    ln_vel, = ax2.plot([], [], color=TEAL, lw=0.8, label="ground velocity")
    ln_env, = ax2.plot([], [], color=SLATE, lw=1.6, label="envelope")
    ln_thr, = ax2.plot([], [], color=GREY, lw=1.0, ls="--", label="step threshold")
    marks = ax2.scatter([], [], marker="v", s=70, color=RUST, zorder=5, label="step found")
    ax1.set_ylabel("Geophone voltage (µV)\noffset removed")
    ax2.set_ylabel(f"Ground velocity (µm/s)\n{args.band[0]:g}–{args.band[1]:g} Hz")
    ax2.set_xlabel("Time (s), 0 = now")
    ax2.legend(loc="lower left", bbox_to_anchor=(0, 1.0), fontsize=9, ncol=4, frameon=False)
    for ax in (ax1, ax2):
        ax.set_xlim(-args.seconds, 0)
        ax.spines[["top", "right"]].set_visible(False)
    title = ax1.set_title(f"Live from {source}", loc="left", fontsize=11)
    status = ax1.set_title("", loc="right", fontsize=9, color=GREY)
    waiting = ax1.text(0.5, 0.5, "Waiting for samples...", transform=ax1.transAxes,
                       ha="center", va="center", fontsize=12, color=GREY)

    def autoscale(ax, data, i, minimum):
        top = np.nanmax(np.abs(data)) * 1.2 if np.isfinite(data).any() else minimum
        top = max(top, minimum)
        cur = state["ylim"][i]
        cur = top if top > cur else cur + 0.08 * (top - cur)   # fast up, slow down
        state["ylim"][i] = cur
        ax.set_ylim(-cur, cur)

    def update(_frame=None):
        if st.error:
            title.set_text(st.error)
            title.set_color(RUST)
            return
        codes = st.take()
        if saver:
            saver.add(codes)
        if state["rate"] != (st.rate, st.uvpc):        # first batch, or the logger said otherwise
            state["rate"] = (st.rate, st.uvpc)
            state["proc"] = Processor(st.rate, st.uvpc, args.band, args.sens, args.seconds, args.k)
        proc = state["proc"]
        now = time.monotonic()
        if codes:
            state["last_data"] = now
            waiting.set_text("")
            proc.add(codes)
        elif now - state["last_data"] > 3:
            waiting.set_text("No samples for 3 s: is the logger running? Try its RESET button.")
        proc.update_threshold()
        t = (np.arange(len(proc.raw)) - len(proc.raw)) / proc.rate
        raw = proc.raw - np.nanmedian(proc.raw) if np.isfinite(proc.raw).any() else proc.raw
        ln_raw.set_data(t, raw)
        ln_vel.set_data(t, proc.vel)
        ln_env.set_data(t, proc.env)
        ln_thr.set_data([t[0], 0], [proc.thr, proc.thr])
        autoscale(ax1, raw, 0, 5 * proc.uvpc)
        autoscale(ax2, proc.vel, 1, 4 * proc.floor)
        xs = [(s - proc.n) / proc.rate for s in proc.steps if proc.n - s < len(proc.raw)]
        marks.set_offsets(np.c_[xs, np.full(len(xs), 0.9 * state["ylim"][1])] if xs else np.empty((0, 2)))
        since = (proc.n - proc.steps[-1]) / proc.rate if proc.steps else 99
        ax2.set_facecolor((0.82, 0.44, 0.11, 0.18 * max(0.0, 1.0 - since / 0.5)))   # flash on each step
        cad = proc.cadence()
        status.set_text(f"{st.adc}, {st.rate:g} samples/s, {st.uvpc:g} µV per code   ·   "
                        f"steps found: {len(proc.steps)}   ·   "
                        f"rhythm: {f'{cad:.1f} steps/s' if cad else '–'}")

    try:
        if args.snapshot:                               # no window: run, save one picture, stop
            t_end = time.monotonic() + args.after
            while time.monotonic() < t_end and not st.error:
                update()
                time.sleep(0.05)
            update()
            fig.savefig(args.snapshot, dpi=150)
            print(f"# picture saved to {args.snapshot}", flush=True)
        else:
            anim = FuncAnimation(fig, update, interval=50, cache_frame_data=False)  # noqa: F841
            plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        st.stop.set()
        reader.join(timeout=1.0)
        if saver:
            saver.close()
        if st.error:
            print(st.error, file=sys.stderr)


if __name__ == "__main__":
    main()
