"""Live FFT (frequency spectrum) of the SM-24 geophone signal.

Reads the same serial stream as plot_geophone.py: one ADC code per line,
plain "1234" or Teleplot ">adc:1234"; lines starting with '#' are status lines.
From the two-geophone logger (">ab:A,B") it shows geophone A: pass --fs with the
rate the logger prints ("# adc=... rate=1034.523"), not the default 1000.

Install:  pip install pyserial numpy matplotlib
Run:      python fft_live.py COM3
Options:  --fs 1000 --vref 2.5 --pga 64 --window 2 --baud 921600
          --sens 20.9 --f0 10 --damping 0.69   (SM-24 with 1 kOhm shunt)

Keys (click the plot window first):
  space    pause / resume
  up/down  longer / shorter FFT window (finer / coarser frequency resolution)
  l        log / linear amplitude axis
  x        log / linear frequency axis
  v        units: geophone voltage (uV) <-> ground velocity (um/s, response-corrected)
  h        peak hold on / off       r   reset peak hold
  a        averaging on / off (steadier noise floor, but smooths out footsteps)
"""
import argparse
import collections
import time

import matplotlib.pyplot as plt
import numpy as np
import serial
from matplotlib.animation import FuncAnimation

# ---------------- settings ----------------
p = argparse.ArgumentParser(description=__doc__,
                            formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument("port", help="serial port, e.g. COM3")
p.add_argument("--baud", type=int, default=921600)
p.add_argument("--fs", type=float, default=1000.0, help="ADC data rate, samples/s")
p.add_argument("--vref", type=float, default=2.5, help="ADC reference voltage, V")
p.add_argument("--pga", type=int, default=64, help="PGA gain set in the firmware")
p.add_argument("--window", type=float, default=2.0, help="FFT window length, s")
p.add_argument("--sens", type=float, default=20.9,
               help="geophone sensitivity with shunt, V/(m/s) (1 kOhm shunt: 20.9)")
p.add_argument("--f0", type=float, default=10.0, help="geophone natural frequency, Hz")
p.add_argument("--damping", type=float, default=0.69, help="geophone damping with shunt")
p.add_argument("--band", type=float, nargs=2, default=[20.0, 90.0],
               help="band for the filtered RMS readout, Hz")
args = p.parse_args()

FS = args.fs
FULL = 2**23 - 1
UV_PER_CODE = 2 * args.vref / args.pga / FULL * 1e6
WINDOWS = [0.5, 1.0, 2.0, 4.0, 8.0]                      # selectable FFT lengths, s
MAX_N = int(FS * max(WINDOWS))

SURFACE, INK, INK2, GRID = "#fcfcfb", "#0b0b0b", "#52514e", "#e4e3df"
SIGNAL, HOLD, BAND, CRITICAL, GOOD = "#2a78d6", "#b8b7b0", "#eef4fb", "#d03b3b", "#0ca30c"

for key, drop in (("keymap.home", ("h", "r")), ("keymap.forward", ("v",)),
                  ("keymap.yscale", ("l",)), ("keymap.xscale", ("x",))):
    plt.rcParams[key] = [k for k in plt.rcParams[key] if k not in drop]
plt.rcParams.update({"font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK2,
                     "xtick.color": INK2, "ytick.color": INK2, "axes.titlesize": 9,
                     "axes.titleweight": "bold", "axes.titlelocation": "left"})

# ---------------- state ----------------
buf = collections.deque([0] * MAX_N, maxlen=MAX_N)          # raw ADC codes
st = {"pending": b"", "count": 0, "paused": False, "win": args.window,
      "ylog": True, "xlog": False, "vel": False, "hold_on": True, "avg_on": False,
      "hold": None, "avg": None, "init": "waiting for '# init' (press RESET)",
      "rate_hist": collections.deque(maxlen=40), "last_hdr": 0.0, "ylim": None}

ser = serial.serial_for_url(args.port, baudrate=args.baud, timeout=0)


def response(f):
    """Normalised geophone response |H(f)| (1.0 well above f0)."""
    r = np.asarray(f) / args.f0
    return r**2 / np.sqrt((1 - r**2) ** 2 + (2 * args.damping * r) ** 2)


# ---------------- figure ----------------
fig = plt.figure(figsize=(11, 7.6), facecolor=SURFACE)
fig.canvas.manager.set_window_title("Geophone FFT")
gs = fig.add_gridspec(2, 1, height_ratios=[1, 3.2], left=0.08, right=0.98,
                      top=0.84, bottom=0.11, hspace=0.35)
ax_t = fig.add_subplot(gs[0])
ax_f = fig.add_subplot(gs[1])
for a in (ax_t, ax_f):
    a.set_facecolor(SURFACE)
    for side in ("top", "right"):
        a.spines[side].set_visible(False)
    a.grid(color=GRID, lw=0.6, which="both")

fig.text(0.08, 0.965, "SM-24 geophone  ·  live FFT", fontsize=13, fontweight="bold", color=INK)
fig.text(0.98, 0.965, f"{args.port} @ {args.baud}  ·  gain {args.pga}  ·  {FS:g} S/s",
         ha="right", fontsize=9, color=INK2)
hdr1 = fig.text(0.08, 0.92, "", family="monospace", fontsize=10, color=INK)
hdr2 = fig.text(0.08, 0.885, "", fontsize=9, color=INK2)
state_txt = fig.text(0.98, 0.92, "", ha="right", fontsize=9, fontweight="bold", color=GOOD)
fig.text(0.08, 0.025, "keys: space pause · ↑/↓ window length · l log/lin amplitude · "
         "x log/lin frequency · v µV ↔ ground velocity · h peak hold · r reset hold · "
         "a averaging", fontsize=8, color=INK2)

(line_t,) = ax_t.plot([], [], color=SIGNAL, lw=0.8)
ax_t.set_title("Signal in the FFT window (mean removed)")
ax_t.set_xlabel("time (s)")

# shaded footstep band, mains lines, geophone resonance
ax_f.axvspan(args.band[0], args.band[1], color=BAND, zorder=0,
             label=f"footstep band {args.band[0]:g}–{args.band[1]:g} Hz")
for k in range(1, int(FS / 2 // 50) + 1):
    ax_f.axvline(50 * k, color=INK2, lw=0.5, ls=(0, (2, 3)), zorder=1,
                 label="50 Hz mains and harmonics" if k == 1 else None)
ax_f.axvline(args.f0, color=INK2, lw=0.8, ls=":", zorder=1,
             label=f"geophone natural frequency {args.f0:g} Hz")

(line_hold,) = ax_f.plot([], [], color=HOLD, lw=0.9, label="peak hold", zorder=2)
(line_f,) = ax_f.plot([], [], color=SIGNAL, lw=1.0, label="live spectrum", zorder=3)
peak_txt = [ax_f.text(0, 0, "", fontsize=8, color=INK, ha="center", va="bottom",
                      zorder=5) for _ in range(3)]
peak_dot = ax_f.scatter([], [], s=18, color=INK, zorder=5)
ax_f.legend(loc="upper right", fontsize=8, frameon=True, facecolor=SURFACE, edgecolor="none", framealpha=0.9)
ax_f.set_xlabel("frequency (Hz)")


# ---------------- serial ----------------
def read_serial():
    data = ser.read(ser.in_waiting or 1)
    if not data:
        return
    *lines, st["pending"] = (st["pending"] + data).split(b"\n")
    for raw in lines:
        s = raw.strip()
        if not s:
            continue
        if s.startswith(b"#"):
            st["init"] = s.decode(errors="replace").lstrip("# ")
            continue
        if s.startswith(b">"):
            s = s.rsplit(b":", 1)[-1].split(b",")[0]   # ">ab:A,B" (two geophones): A
        try:
            buf.append(int(s))
        except ValueError:
            continue
        st["count"] += 1
    st["rate_hist"].append((time.monotonic(), st["count"]))


# ---------------- spectrum ----------------
def spectrum(y_uv):
    """Amplitude spectrum (peak amplitude of a sine in each bin, uV), Hann window."""
    w = np.hanning(len(y_uv))
    X = np.fft.rfft((y_uv - y_uv.mean()) * w)
    amp = 2 * np.abs(X) / w.sum()
    return np.fft.rfftfreq(len(y_uv), 1 / FS), amp


def band_rms(y_uv, lo, hi):
    """RMS of the signal after an ideal band-pass filter lo..hi Hz."""
    X = np.fft.rfft(y_uv - y_uv.mean())
    f = np.fft.rfftfreq(len(y_uv), 1 / FS)
    X[(f < lo) | (f > hi)] = 0
    return float(np.std(np.fft.irfft(X, n=len(y_uv))))


def find_peaks(f, a, n=3, min_sep=2.0, fmin=1.0):
    """Up to n tallest local maxima that stand well above the median level."""
    i = np.arange(1, len(a) - 1)
    cand = i[(a[i] > a[i - 1]) & (a[i] >= a[i + 1]) & (f[i] >= fmin)]
    cand = cand[a[cand] > 4 * np.median(a[1:])]
    picked = []
    for j in cand[np.argsort(a[cand])[::-1]]:
        if all(abs(f[j] - f[k]) >= min_sep for k in picked):
            picked.append(j)
        if len(picked) == n:
            break
    return picked


def reset_traces():
    st["hold"], st["avg"], st["ylim"] = None, None, None


# ---------------- update ----------------
def update(_):
    read_serial()
    now = time.monotonic()
    if st["paused"]:
        state_txt.set_text("PAUSED (space)")
        state_txt.set_color(INK2)
        return ()

    n = int(FS * st["win"])
    y = np.fromiter(buf, dtype=np.float64, count=MAX_N)[-n:] * UV_PER_CODE
    f, amp = spectrum(y)

    if st["avg_on"]:
        p2 = amp**2
        st["avg"] = p2 if st["avg"] is None or len(st["avg"]) != len(p2) else 0.8 * st["avg"] + 0.2 * p2
        amp = np.sqrt(st["avg"])

    unit = "µV"
    if st["vel"]:                                   # ground velocity, response-corrected
        keep = f >= 3.0
        f, amp = f[keep], amp[keep] / (args.sens * response(f[keep]))
        unit = "µm/s"

    if st["hold_on"]:
        st["hold"] = amp.copy() if st["hold"] is None or len(st["hold"]) != len(amp) \
            else np.maximum(st["hold"], amp)
        line_hold.set_data(f, st["hold"])
    else:
        line_hold.set_data([], [])
    line_f.set_data(f, np.maximum(amp, 1e-6))

    # axes
    ax_f.set_xscale("log" if st["xlog"] else "linear")
    ax_f.set_xlim(1 if st["xlog"] else 0, FS / 2)
    ax_f.set_yscale("log" if st["ylog"] else "linear")
    shown = st["hold"] if st["hold_on"] and st["hold"] is not None else amp
    top = float(np.max(shown[f >= 1])) if np.any(f >= 1) else 1.0
    if st["ylog"]:
        lo = max(float(np.percentile(amp[f >= 1], 5)) / 3, 1e-5)
        target = (lo, max(top * 3, lo * 100))
    else:
        target = (0, max(top * 1.15, 1e-3))
    old = st["ylim"]
    st["ylim"] = target if old is None else (
        target[0] if target[0] < old[0] else 0.9 * old[0] + 0.1 * target[0],
        target[1] if target[1] > old[1] else 0.9 * old[1] + 0.1 * target[1])
    ax_f.set_ylim(*st["ylim"])
    ax_f.set_ylabel(f"amplitude ({unit} peak)")
    ax_f.set_title(f"Spectrum: {'ground velocity (geophone response removed)' if st['vel'] else 'geophone output voltage'}"
                   f"   ·   window {st['win']:g} s, resolution Δf = {FS / n:.3g} Hz")

    # peak labels
    pk = find_peaks(f, amp, fmin=5.0 if st["vel"] else 1.0)
    peak_dot.set_offsets(np.c_[f[pk], amp[pk]] if pk else np.empty((0, 2)))
    for t in peak_txt:
        t.set_text("")
    for t, j in zip(peak_txt, pk):
        t.set_position((f[j], amp[j] * (1.25 if st["ylog"] else 1.02)))
        t.set_text(f"{f[j]:.1f} Hz\n{amp[j]:.3g} {unit}")

    # waveform strip
    t_axis = np.arange(n) / FS - st["win"]
    yc = y - y.mean()
    line_t.set_data(t_axis, yc)
    ax_t.set_xlim(t_axis[0], 0)
    lim = max(np.max(np.abs(yc)) * 1.2, 0.5)
    ax_t.set_ylim(-lim, lim)
    ax_t.set_ylabel("µV")

    # header, 4 times per second
    if now - st["last_hdr"] > 0.25:
        st["last_hdr"] = now
        h = st["rate_hist"]
        rate = (h[-1][1] - h[0][1]) / (h[-1][0] - h[0][0]) if len(h) > 1 and h[-1][0] > h[0][0] else 0
        lo_b, hi_b = args.band
        top_f = f"{f[pk[0]]:6.1f} Hz" if pk else "     –   "
        hdr1.set_text(f"total RMS {np.std(y):9.3f} µV   ·   {lo_b:g}–{hi_b:g} Hz RMS "
                      f"{band_rms(y, lo_b, hi_b):9.3f} µV   ·   strongest peak {top_f}   ·   "
                      f"rate {rate:5.0f} S/s")
        hdr2.set_text(f"board: {st['init']}   ·   amplitude {'log' if st['ylog'] else 'linear'}"
                      f" · frequency {'log' if st['xlog'] else 'linear'} · peak hold "
                      f"{'on' if st['hold_on'] else 'off'} · averaging {'on' if st['avg_on'] else 'off'}")
        state_txt.set_text("LIVE")
        state_txt.set_color(GOOD)
    return ()


def on_key(e):
    k = e.key
    if k == " ":
        st["paused"] = not st["paused"]
    elif k in ("up", "down"):
        i = WINDOWS.index(st["win"]) if st["win"] in WINDOWS else 2
        i = min(i + 1, len(WINDOWS) - 1) if k == "up" else max(i - 1, 0)
        st["win"] = WINDOWS[i]
        reset_traces()
    elif k == "l":
        st["ylog"] = not st["ylog"]
        st["ylim"] = None
    elif k == "x":
        st["xlog"] = not st["xlog"]
    elif k == "v":
        st["vel"] = not st["vel"]
        reset_traces()
    elif k == "h":
        st["hold_on"] = not st["hold_on"]
        st["hold"] = None
    elif k == "r":
        st["hold"] = None
    elif k == "a":
        st["avg_on"] = not st["avg_on"]
        st["avg"] = None


fig.canvas.mpl_connect("key_press_event", on_key)
ani = FuncAnimation(fig, update, interval=100, cache_frame_data=False)
try:
    plt.show()
finally:
    ser.close()
