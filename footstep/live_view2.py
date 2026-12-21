#!/usr/bin/env python3
"""
live_view2.py - live plot of both geophones from the two-geophone logger.

The logger sends one line per pair of readings, ">ab:<codeA>,<codeB>", and every
few seconds "# adc=ADS1256 rate=1034.523 uv_per_code=0.009313226 channels=2".
This script uses that line for the time axis and to turn codes into microvolts.
From a one-geophone logger (">adc:<code>" lines) it shows A only.

    python live_view2.py                        finds the ST-LINK port by itself
    python live_view2.py COM5                   Windows (Device Manager > Ports)
    python live_view2.py --demo                 no hardware: a simulated walker passing both
    python live_view2.py COM5 --save walk1.csv  also keep every reading in a CSV in the
                                                card's format (steplib.load_csv reads it)
    python live_view2.py --snapshot view.png    save one picture after 10 s and quit

For each geophone, two panels on one time axis: the raw signal, and the 10-100 Hz
ground velocity (50 Hz hum notched out) with its envelope, the step threshold and an
orange mark on each step the simple detector finds; that panel flashes on each step.
The detector is live_view.py's, so both viewers find the same steps. The status line
gives, per geophone, the steps found and their rhythm, and "B - A": how long after
the latest step on A the same step reached B (rough: it comes from the detector).

Keys (click the window first):  s      same vertical scale for A and B, on/off
                                space  freeze the picture (data keeps coming in)
Lines starting with '#' from the logger are printed in this terminal.

Needs: pip install -r requirements.txt
"""
import argparse
import re
import threading
import time

import numpy as np

from live_view import GREY, RUST, SLATE, TEAL, Processor, find_port, serial_reader

PLUM = "#7A4E9E"                                       # geophone B
COLORS = (TEAL, PLUM)
NAMES = ("A", "B")
DEFAULT_RATE, DEFAULT_UVPC = 1030.0, 0.009313226        # ADS1256, until the '# adc=' line comes
ADC_LINE = re.compile(r"adc=(\w+)\s+rate=(\d+(?:\.\d+)?)\s+uv_per_code=(\d+(?:\.\d+)?)"
                      r"(?:\s+channels=(\d+))?")


# ---------------------------------------------------------------- input
class Stream:
    """Readings from a reader thread; the plot takes them in batches."""

    def __init__(self):
        self.lock = threading.Lock()
        self.new_a, self.new_b = [], []
        self.adc, self.rate, self.uvpc = "ADS1256", DEFAULT_RATE, DEFAULT_UVPC
        self.channels = None                           # 2 = ">ab:" lines, 1 = ">adc:" lines
        self.got_adc_line = False
        self.said = {}                                 # message -> when it was last printed
        self.stop = threading.Event()
        self.error = None

    def push(self, a, b):
        with self.lock:
            self.new_a.extend(a)
            self.new_b.extend(b)

    def take(self):
        with self.lock:
            a, b = self.new_a, self.new_b
            self.new_a, self.new_b = [], []
        return a, b

    def handle(self, line):
        if line.startswith(">ab:"):
            try:
                a, b = line[4:].split(",")
                a, b = int(a), int(b)
            except ValueError:
                return                                 # half a line at start-up
            with self.lock:
                self.new_a.append(a)
                self.new_b.append(b)
                self.channels = 2
        elif line.startswith(">adc:"):
            try:
                a = int(line[5:])
            except ValueError:
                return
            with self.lock:
                self.new_a.append(a)
                self.channels = 1
        elif line.startswith("#"):
            m = ADC_LINE.search(line)
            if m:
                with self.lock:
                    self.adc, self.rate, self.uvpc = m.group(1), float(m.group(2)), float(m.group(3))
                    self.got_adc_line = True
                    if m.group(4):
                        self.channels = int(m.group(4))
            elif line.strip("# "):
                now = time.monotonic()                 # a repeated message: once every 30 s
                if now - self.said.get(line, -1e9) >= 30.0:
                    if len(self.said) > 200:
                        self.said.clear()
                    self.said[line] = now
                    print(line, flush=True)


def demo_reader(st):
    """A walker on a straight line 10 m from geophone A, with B 19 m further back from
    the line (the planned layout); one pass every 24 s. Made-up amplitudes, for trying
    the viewer without hardware."""
    rate, uvpc = 1034.5, DEFAULT_UVPC
    st.handle(f"# adc=ADS1256 rate={rate:.3f} uv_per_code={uvpc:.9f} channels=2")
    print("# demo: simulated walker 10 m from A (B 19 m further back), one pass every 24 s, "
          "made-up amplitudes", flush=True)
    rng = np.random.default_rng(7)
    period, gap, speed, wave = 24.0, 0.62, 1.4, 200.0   # s per pass, s per step, m/s walking, m/s ground wave
    across = (10.0, 29.0)                                # A and B: distance from the walking line, m
    steps, next_t, n_made, t0 = [], 0.5, 0, time.monotonic()
    while not st.stop.is_set():
        now = time.monotonic() - t0
        while next_t < now + 0.5:                       # plan the next steps
            along = speed * ((next_t % period) - period / 2)
            for g in (0, 1):
                d = float(np.hypot(across[g], along))   # distance to geophone g, m
                a = 600.0 * np.exp(-0.04 * (d - 5)) * np.sqrt(5 / d) * rng.uniform(0.8, 1.2)
                steps.append((g, next_t + d / wave, a, max(14.0, 42 - 0.45 * d)))
            next_t += gap + rng.uniform(-0.03, 0.03)
        n1 = int(now * rate)
        if n1 > n_made:
            tt = np.arange(n_made, n1) / rate
            x = [rng.normal(0.0, 1.5, tt.size), rng.normal(0.0, 1.5, tt.size)]   # background, µV
            for g, ts, a, f in steps:
                u = tt + (0.5 / rate if g else 0.0) - ts     # B is read half a sample after A
                m = (u >= 0) & (u < 0.3)
                if m.any():
                    x[g][m] += a * np.sin(2 * np.pi * f * u[m]) * np.exp(-u[m] / 0.03)
            steps = [s for s in steps if s[1] > now - 0.5]
            st.push([int(c) for c in np.round(x[0] / uvpc)], [int(c) for c in np.round(x[1] / uvpc)])
            n_made = n1
        time.sleep(0.02)


class CsvSaver:
    """Every reading, in the logger card's CSV format (steplib.load_csv reads it):
    sample,codeA,codeB with two geophones, sample,code,microvolts with one."""

    def __init__(self, path, st):
        self.f = open(path, "w", newline="", encoding="utf-8")
        self.st, self.pa, self.pb, self.n, self.t0 = st, [], [], 0, time.monotonic()
        self.ready, self.two = False, True

    def add(self, a, b):
        if not self.ready:                             # wait for the '# adc=' line (sent every 10 s)
            self.pa.extend(a)
            self.pb.extend(b)
            if self.st.got_adc_line or time.monotonic() - self.t0 > 12:
                self._start()
            return
        self._rows(a, b)

    def _start(self):
        st = self.st
        self.two = st.channels != 1
        if self.two:
            self.f.write("sample,codeA,codeB\n")
            self.f.write(f"# live capture by live_view2.py: 2 geophones, {st.adc}, {st.rate:.3f} samples/s "
                         f"per geophone. B is read half a sample after A: b_delay_us={1e6 / (2 * st.rate):.1f}\n")
            self.f.write(f"# uv_per_code={st.uvpc:.9f}. sample = count of serial lines received "
                         "(a lost line is not seen). Ground velocity (m/s) = volts / 20.9\n")
        else:
            self.f.write("sample,code,microvolts\n")
            self.f.write(f"# live capture by live_view2.py: {st.adc}, {st.rate:g} samples/s, "
                         f"uv_per_code={st.uvpc:.9f}\n")
            self.f.write("# sample = count of serial lines received (a lost line is not seen). "
                         "Ground velocity (m/s) = volts / 20.9\n")
        self.ready = True
        a, b, self.pa, self.pb = self.pa, self.pb, [], []
        self._rows(a, b)

    def _rows(self, a, b):
        if self.two:
            k = min(len(a), len(b))
            text = "".join(f"{self.n + i},{x},{y}\n" for i, (x, y) in enumerate(zip(a[:k], b[:k])))
        else:
            k, u = len(a), self.st.uvpc
            text = "".join(f"{self.n + i},{c},{c * u:.3f}\n" for i, c in enumerate(a))
        self.f.write(text)
        self.n += k

    def close(self):
        if not self.ready:
            self._start()
        self.f.close()
        print(f"# saved {self.n} rows to {self.f.name}", flush=True)


def b_minus_a(pa, pb):
    """Seconds from the latest step on B back to the nearest step on A, if within 0.5 s."""
    if not pa.steps or not pb.steps:
        return None
    sb = pb.steps[-1]
    if pb.n - sb > 3 * pb.rate:                        # no recent step on B
        return None
    sa = min(pa.steps, key=lambda s: abs(s - sb))
    d = (sb - sa + 0.5) / pa.rate                      # + B's half-sample delay
    return d if abs(d) <= 0.5 else None


# ---------------------------------------------------------------- plot
def main():
    p = argparse.ArgumentParser(description="Live plot of both geophones from the logger's serial stream.")
    p.add_argument("port", nargs="?", help="serial port (default: find the ST-LINK)")
    p.add_argument("--baud", type=int, default=921600)
    p.add_argument("--demo", action="store_true", help="simulated walker, no hardware needed")
    p.add_argument("--seconds", type=float, default=6.0, help="width of the window (s)")
    p.add_argument("--band", type=float, nargs=2, default=(10.0, 100.0), metavar=("LO", "HI"))
    p.add_argument("--notch", type=float, default=50.0, help="mains hum to notch out, Hz (0 = off)")
    p.add_argument("--sens", type=float, default=20.9, help="geophone with shunt, V per m/s")
    p.add_argument("--k", type=float, default=4.0, help="step threshold, times the background")
    p.add_argument("--same-scale", action="store_true", help="start with A and B on one vertical scale")
    p.add_argument("--save", metavar="CSV", help="also save every reading to this CSV")
    p.add_argument("--snapshot", metavar="PNG", help="save one picture after --after s and quit")
    p.add_argument("--after", type=float, default=10.0)
    args = p.parse_args()

    import matplotlib
    if args.snapshot:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    plt.rcParams["keymap.save"] = [k for k in plt.rcParams["keymap.save"] if k != "s"]

    st = Stream()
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

    state = {"key": None, "procs": None, "ylim": [1.0] * 4, "last_data": time.monotonic(),
             "same": args.same_scale, "frozen": False}

    fig, axes = plt.subplots(4, 1, sharex=True, figsize=(11, 8.6), constrained_layout=True,
                             gridspec_kw={"height_ratios": [1, 1.7, 1, 1.7]})
    try:
        fig.canvas.manager.set_window_title("Two-geophone live view")
    except AttributeError:
        pass
    panels = []
    for g in (0, 1):
        ax_r, ax_v = axes[2 * g], axes[2 * g + 1]
        ln_raw, = ax_r.plot([], [], color=SLATE, lw=0.8)
        ln_vel, = ax_v.plot([], [], color=COLORS[g], lw=0.8, label="ground velocity")
        ln_env, = ax_v.plot([], [], color=SLATE, lw=1.6, label="envelope")
        ln_thr, = ax_v.plot([], [], color=GREY, lw=1.0, ls="--", label="step threshold")
        marks = ax_v.scatter([], [], marker="v", s=70, color=RUST, zorder=5, label="step found")
        ax_r.set_ylabel(f"{NAMES[g]}: voltage (µV)\noffset removed")
        ax_v.set_ylabel(f"{NAMES[g]}: velocity (µm/s)\n{args.band[0]:g}–{args.band[1]:g} Hz")
        ax_r.text(0.005, 0.97, f"Geophone {NAMES[g]}", transform=ax_r.transAxes, ha="left", va="top",
                  fontsize=11, fontweight="bold", color=COLORS[g])
        note = ax_v.text(0.5, 0.5, "", transform=ax_v.transAxes, ha="center", va="center",
                         fontsize=12, color=GREY)
        panels.append({"ax_r": ax_r, "ax_v": ax_v, "raw": ln_raw, "vel": ln_vel, "env": ln_env,
                       "thr": ln_thr, "marks": marks, "note": note})
    axes[1].legend(loc="lower right", bbox_to_anchor=(1.0, 1.0), fontsize=9, ncol=4, frameon=False)
    axes[-1].set_xlabel("Time (s), 0 = now")
    for ax in axes:
        ax.set_xlim(-args.seconds, 0)
        ax.spines[["top", "right"]].set_visible(False)
    title = axes[0].set_title(f"Live from {source}", loc="left", fontsize=11)
    status = fig.suptitle(" ", x=0.99, ha="right", fontsize=9, color=GREY)   # own line, top right
    waiting = axes[0].text(0.5, 0.5, "Waiting for samples...", transform=axes[0].transAxes,
                           ha="center", va="center", fontsize=12, color=GREY)

    def top_of(data, minimum):
        top = np.nanmax(np.abs(data)) * 1.2 if np.isfinite(data).any() else minimum
        return max(top, minimum)

    def smooth(i, top):
        cur = state["ylim"][i]
        cur = top if top > cur else cur + 0.08 * (top - cur)   # fast up, slow down
        state["ylim"][i] = cur
        return cur

    def update(_frame=None):
        if st.error:
            title.set_text(st.error)
            title.set_color(RUST)
            return
        a, b = st.take()
        if saver:
            saver.add(a, b)
        if state["key"] != (st.rate, st.uvpc):         # first batch, or the logger said otherwise
            state["key"] = (st.rate, st.uvpc)
            notch = args.notch if args.notch and args.notch < 0.45 * st.rate else None
            state["procs"] = [Processor(st.rate, st.uvpc, args.band, args.sens, args.seconds, args.k, notch)
                              for _ in NAMES]
        procs = state["procs"]
        now = time.monotonic()
        if a:
            state["last_data"] = now
            waiting.set_text("")
            procs[0].add(a)
        elif now - state["last_data"] > 3:
            waiting.set_text("No samples for 3 s: is the logger running? Try its RESET button.")
        if b:
            procs[1].add(b)
        for pr in procs:
            pr.update_threshold()
        if state["frozen"]:
            status.set_text("FROZEN (press space)")
            return
        two = st.channels != 1

        raws = []
        for pr, pn in zip(procs, panels):
            t = (np.arange(len(pr.raw)) - len(pr.raw)) / pr.rate
            raw = pr.raw - np.nanmedian(pr.raw) if np.isfinite(pr.raw).any() else pr.raw
            raws.append(raw)
            pn["raw"].set_data(t, raw)
            pn["vel"].set_data(t, pr.vel)
            pn["env"].set_data(t, pr.env)
            pn["thr"].set_data([t[0], 0], [pr.thr, pr.thr])
        tops_r = [top_of(raw, 5 * pr.uvpc) for raw, pr in zip(raws, procs)]
        tops_v = [top_of(pr.vel, 4 * pr.floor) for pr in procs]
        if state["same"]:
            tops_r, tops_v = [max(tops_r)] * 2, [max(tops_v)] * 2
        for g, (pr, pn) in enumerate(zip(procs, panels)):
            r = smooth(2 * g, tops_r[g])
            v = smooth(2 * g + 1, tops_v[g])
            pn["ax_r"].set_ylim(-r, r)
            pn["ax_v"].set_ylim(-v, v)
            xs = [(s - pr.n) / pr.rate for s in pr.steps if pr.n - s < len(pr.raw)]
            pn["marks"].set_offsets(np.c_[xs, np.full(len(xs), 0.9 * v)] if xs else np.empty((0, 2)))
            since = (pr.n - pr.steps[-1]) / pr.rate if pr.steps else 99
            pn["ax_v"].set_facecolor((0.82, 0.44, 0.11, 0.18 * max(0.0, 1.0 - since / 0.5)))   # flash
        panels[1]["note"].set_text("" if two else "No geophone B: the logger sends one geophone (GEO_CHANNELS 1)")

        def summary(g):
            cad = procs[g].cadence()
            return f"{NAMES[g]}: {len(procs[g].steps)} steps, {f'{cad:.1f}/s' if cad else '–'}"

        parts = [f"{st.adc}, {st.rate:.1f} samples/s{' per geophone' if two else ''}", summary(0)]
        if two:
            d = b_minus_a(procs[0], procs[1])
            parts += [summary(1), f"B − A ≈ {d:+.2f} s" if d is not None else "B − A: –"]
        parts.append("same scale" if state["same"] else "own scales (s)")
        status.set_text("   ·   ".join(parts))

    def on_key(e):
        if e.key == "s":
            state["same"] = not state["same"]
        elif e.key == " ":
            state["frozen"] = not state["frozen"]

    fig.canvas.mpl_connect("key_press_event", on_key)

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
            print(st.error, flush=True)


if __name__ == "__main__":
    main()
