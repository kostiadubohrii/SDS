"""Live monitor for the SM-24 geophone + ADS1256 + STM32.

The firmware sends one ADC code per line (plain "1234" or Teleplot ">adc:1234");
lines starting with '#' are status messages (shown in the header).
From the two-geophone logger (">ab:A,B") it shows geophone A: pass --fs with the
rate the logger prints ("# adc=... rate=1034.523"), not the default 1000.

Install:  pip install pyserial numpy matplotlib
Run:      python plot_geophone.py COM3
Options:  --baud 921600  --fs 1000  --vref 2.5  --pga 64  --seconds 5
          --csv run1.csv   (also saves every sample)
Keys:     space = pause/resume the display (logging continues)
          up / down = waveform range x10 / /10,  a = auto range
Waveform range: type an exponent in the "±10^" box (e.g. -3 = ±1 mV,
          -6 = ±1 µV, -8 = ±10 nV) and press Enter, or type "auto".
"""
import argparse
import collections
import time

import matplotlib.pyplot as plt
import numpy as np
import serial
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Button, TextBox

# ---------------- settings ----------------
p = argparse.ArgumentParser(description=__doc__,
                            formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument("port", help="serial port, e.g. COM3")
p.add_argument("--baud", type=int, default=921600)
p.add_argument("--fs", type=float, default=1000.0, help="ADC data rate, samples/s")
p.add_argument("--vref", type=float, default=2.5, help="reference voltage, V")
p.add_argument("--pga", type=int, default=64, help="PGA gain in the firmware")
p.add_argument("--seconds", type=float, default=5.0, help="waveform window, s")
p.add_argument("--csv", help="save every sample to this CSV file")
args = p.parse_args()

FS = args.fs
FULL = 2**23 - 1
UV_PER_CODE = 2 * args.vref / args.pga / FULL * 1e6
N_WAVE = int(FS * args.seconds)
N_SPEC = int(FS * 30)                 # spectrogram history: 30 s
N_PSD = int(FS * 10)                  # noise-density average: last 10 s

# colours (light surface, one series colour, reserved red for warnings)
SURFACE, INK, INK2, GRID = "#fcfcfb", "#0b0b0b", "#52514e", "#e4e3df"
SIGNAL, CRITICAL, GOOD = "#2a78d6", "#d03b3b", "#0ca30c"

# ---------------- state ----------------
codes = collections.deque([0] * N_SPEC, maxlen=N_SPEC)   # raw codes, newest last
st = {"pending": b"", "count": 0, "clip_total": 0, "init": "waiting for '# init' line "
      "(press RESET on the Nucleo)", "paused": False, "ylim": 1e-6, "yexp": None, "unit": None,
      "rate_hist": collections.deque(maxlen=40), "last_status": 0.0, "clim": None}

ser = serial.serial_for_url(args.port, baudrate=args.baud, timeout=0)
log = open(args.csv, "w") if args.csv else None
if log:
    log.write("sample,code,microvolts\n")

# ---------------- figure ----------------
plt.rcParams.update({"font.size": 9, "axes.edgecolor": INK2, "axes.labelcolor": INK2,
                     "xtick.color": INK2, "ytick.color": INK2, "axes.titlesize": 9,
                     "axes.titleweight": "bold", "axes.titlecolor": INK,
                     "axes.titlelocation": "left"})
fig = plt.figure(figsize=(11, 8.2), facecolor=SURFACE)
fig.canvas.manager.set_window_title("Geophone monitor")
gs = fig.add_gridspec(3, 2, height_ratios=[1.1, 1, 1], width_ratios=[1.6, 1],
                      left=0.07, right=0.98, top=0.79, bottom=0.07, hspace=0.55, wspace=0.32)
ax_w = fig.add_subplot(gs[0, :])          # waveform, full width
ax_s = fig.add_subplot(gs[1:, 0])         # spectrogram
ax_p = fig.add_subplot(gs[1:, 1])         # noise density
for a in (ax_w, ax_s, ax_p):
    a.set_facecolor(SURFACE)
    for side in ("top", "right"):
        a.spines[side].set_visible(False)

# header: fixed positions, monospace numbers -> nothing jumps around
fig.text(0.07, 0.965, "SM-24 geophone  ·  ADS1256", fontsize=13, fontweight="bold", color=INK)
fig.text(0.98, 0.965, f"{args.port} @ {args.baud}  ·  gain {args.pga}  ·  {FS:g} S/s",
         ha="right", fontsize=9, color=INK2)
hdr_stats = fig.text(0.07, 0.915, "", family="monospace", fontsize=10, color=INK)
hdr_info = fig.text(0.07, 0.875, "", fontsize=9, color=INK2)
hdr_state = fig.text(0.98, 0.915, "", ha="right", fontsize=9, fontweight="bold", color=GOOD)

# waveform
t_w = np.arange(N_WAVE) / FS - args.seconds
(line_w,) = ax_w.plot(t_w, np.zeros(N_WAVE), color=SIGNAL, lw=1.0)
ax_w.set_xlim(t_w[0], 0)
ax_w.set_title(f"Ground signal (mean removed)  ·  1 ADC step = {UV_PER_CODE * 1e3:.1f} nV")
ax_w.set_xlabel("time (s)")
ax_w.grid(color=GRID, lw=0.6)
ax_w.axhline(0, color=INK2, lw=0.6)

# ---- waveform range control: ±10^k V, units follow the range ----
PREFIXES = [(1.0, "V"), (1e-3, "mV"), (1e-6, "µV"), (1e-9, "nV"), (1e-12, "pV")]


def unit_for(range_v):
    """SI prefix that shows range_v as a number between 1 and 999."""
    for factor, name in PREFIXES:
        if range_v >= factor * 0.999:
            return factor, name
    return PREFIXES[-1]


def fmt_exp(e):
    return str(int(e)) if float(e).is_integer() else f"{e:g}"


def parse_range(text):
    """'auto' -> None; '-3', '10^-3', '1e-3' -> exponent -3. Raises ValueError."""
    s = text.strip().lower().replace(" ", "").replace("−", "-")
    if s in ("", "a", "auto"):
        return None
    if s.startswith("10^"):
        e = float(s[3:])
    elif "e" in s:
        v = float(s)
        if v <= 0:
            raise ValueError
        e = float(np.log10(v))
    else:
        e = float(s)
    return float(np.clip(e, -12, 1))


fig.text(0.735, 0.837, "Waveform range", ha="right", va="center", fontsize=9, color=INK2)
tb = TextBox(fig.add_axes([0.775, 0.822, 0.05, 0.03]), "±10^ ", initial="auto",
             color=SURFACE, hovercolor="#f0efec", label_pad=0.02)
fig.text(0.829, 0.837, "V", va="center", fontsize=9, color=INK2)
b_dn = Button(fig.add_axes([0.85, 0.822, 0.04, 0.03]), "÷10", color="#f0efec", hovercolor=GRID)
b_up = Button(fig.add_axes([0.895, 0.822, 0.04, 0.03]), "×10", color="#f0efec", hovercolor=GRID)
b_auto = Button(fig.add_axes([0.94, 0.822, 0.04, 0.03]), "Auto", color="#f0efec", hovercolor=GRID)


def on_range_submit(text):
    try:
        st["yexp"] = parse_range(text)
    except ValueError:                       # bad input: show the current setting again
        tb.set_val("auto" if st["yexp"] is None else fmt_exp(st["yexp"]))


def step_range(k):
    e = st["yexp"] if st["yexp"] is not None else round(float(np.log10(st["ylim"])))
    tb.set_val(fmt_exp(float(np.clip(e + k, -12, 1))))


tb.on_submit(on_range_submit)
b_dn.on_clicked(lambda _e: step_range(-1))
b_up.on_clicked(lambda _e: step_range(+1))
b_auto.on_clicked(lambda _e: tb.set_val("auto"))

# spectrogram
NPS, HOP = 256, 128
win_s = np.hanning(NPS)
f_s = np.fft.rfftfreq(NPS, 1 / FS)
n_frames = (N_SPEC - NPS) // HOP + 1
img = ax_s.imshow(np.zeros((len(f_s), n_frames)), origin="lower", aspect="auto",
                  cmap="Blues", extent=[-30, 0, 0, FS / 2], vmin=-40, vmax=20,
                  interpolation="nearest")
ax_s.set_title("Spectrogram, last 30 s, dB re 1 µV/√Hz (footsteps = vertical stripes)")
ax_s.set_xlabel("time (s)")
ax_s.set_ylabel("frequency (Hz)")
ax_s.set_ylim(0, min(250, FS / 2))
cb = fig.colorbar(img, ax=ax_s, pad=0.01, fraction=0.04)
cb.outline.set_visible(False)

# noise density (Welch average)
NPP, HOPP = 1024, 512
win_p = np.hanning(NPP)
f_p = np.fft.rfftfreq(NPP, 1 / FS)
(line_p,) = ax_p.loglog(f_p[1:], np.ones(len(f_p) - 1), color=SIGNAL, lw=1.0)
ax_p.set_xlim(1, FS / 2)
ax_p.set_title("Noise density, last 10 s")
ax_p.set_xlabel("frequency (Hz)")
ax_p.set_ylabel("µV/√Hz")
ax_p.grid(color=GRID, lw=0.6, which="both")
ax_p.axvline(50, color=INK2, lw=0.8, ls="--")
ax_p.text(52, 0.98, "50 Hz mains", transform=ax_p.get_xaxis_transform(),
          va="top", fontsize=8, color=INK2)


def frames(x, n, hop, win):
    """Overlapping, mean-removed, windowed segments of x (rows)."""
    seg = np.lib.stride_tricks.sliding_window_view(x, n)[::hop]
    return (seg - seg.mean(axis=1, keepdims=True)) * win


def density(seg, win):
    """One-sided amplitude spectral density, µV/√Hz, per segment."""
    return np.sqrt(2 * np.abs(np.fft.rfft(seg, axis=1)) ** 2 / (FS * np.sum(win ** 2)))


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
            print(s.decode(errors="replace"))
            continue
        if s.startswith(b">"):
            s = s.rsplit(b":", 1)[-1].split(b",")[0]   # ">ab:A,B" (two geophones): A
        try:
            c = int(s)
        except ValueError:
            continue
        codes.append(c)
        if c >= FULL or c <= -FULL - 1:
            st["clip_total"] += 1
        if log:
            log.write(f"{st['count']},{c},{c * UV_PER_CODE:.4f}\n")
        st["count"] += 1
    st["rate_hist"].append((time.monotonic(), st["count"]))


# ---------------- update ----------------
def update(_):
    read_serial()
    now = time.monotonic()
    raw = np.fromiter(codes, dtype=np.int64, count=N_SPEC)
    uv = raw * UV_PER_CODE

    if not st["paused"]:
        # waveform with smooth autoscale (grows fast, shrinks slowly)
        y_v = (uv[-N_WAVE:] - uv[-N_WAVE:].mean()) * 1e-6          # volts
        if st["yexp"] is None:                                      # auto range
            target = max(np.max(np.abs(y_v)) * 1.2, 5e-7)
            st["ylim"] = target if target > st["ylim"] else 0.9 * st["ylim"] + 0.1 * target
        else:                                                       # fixed ±10^k V
            st["ylim"] = 10.0 ** st["yexp"]
        factor, name = unit_for(st["ylim"])
        if name != st["unit"]:
            st["unit"] = name
            ax_w.set_ylabel(name)
        line_w.set_ydata(y_v / factor)
        ax_w.set_ylim(-st["ylim"] / factor, st["ylim"] / factor)

        # spectrogram
        S = density(frames(uv, NPS, HOP, win_s), win_s).T
        D = 20 * np.log10(np.maximum(S, 1e-6))
        img.set_data(D)
        lo, hi = np.percentile(D, 20), np.percentile(D, 99.9)   # adaptive colour range
        hi = max(hi, lo + 25)
        c = st["clim"] or (lo, hi)
        st["clim"] = (0.8 * c[0] + 0.2 * lo, 0.8 * c[1] + 0.2 * hi)
        img.set_clim(*st["clim"])

        # noise density
        P = density(frames(uv[-N_PSD:], NPP, HOPP, win_p), win_p)
        P = np.sqrt(np.mean(P ** 2, axis=0))[1:]
        line_p.set_ydata(np.maximum(P, 1e-5))
        lo, hi = np.percentile(P, 2), P.max()
        ax_p.set_ylim(max(lo / 3, 1e-5), max(hi * 3, lo * 10, 1e-4))

    # header text: refreshed 4x per second so it is readable
    if now - st["last_status"] > 0.25:
        st["last_status"] = now
        y = uv[-N_WAVE:] - uv[-N_WAVE:].mean()
        last1s = raw[-int(FS):]
        h = st["rate_hist"]
        rate = (h[-1][1] - h[0][1]) / (h[-1][0] - h[0][0]) if len(h) > 1 and h[-1][0] > h[0][0] else 0
        clip_win = int(np.sum((raw[-N_WAVE:] >= FULL) | (raw[-N_WAVE:] <= -FULL - 1)))
        hdr_stats.set_text(
            f"RMS {y.std():9.3f} µV    peak {np.max(np.abs(y)):9.1f} µV    "
            f"rate {rate:6.0f} S/s    last code {int(raw[-1]) & 0xFFFFFF:06X}    "
            f"clipped {clip_win:4d}")

        problem = None
        if st["count"] > FS and len(np.unique(last1s)) <= 3:
            problem = ("ADC output is not changing (a real ADS1256 varies by ~40 codes). "
                       "Check the 5 V supply, DOUT -> D12 wire, PDWN -> 3V3.")
        elif clip_win:
            problem = "Signal clipping: lower the PGA gain in the firmware."
        elif st["count"] > 2 * FS and abs(rate - FS) > 0.2 * FS:
            problem = f"Sample rate is {rate:.0f} S/s, expected {FS:g}. Check the DRDY wire (D8)."
        if problem:
            hdr_info.set_text("⚠  " + problem)
            hdr_info.set_color(CRITICAL)
        else:
            hdr_info.set_text(f"board: {st['init']}    ·    total samples {st['count']:,}"
                              f"    ·    total clipped {st['clip_total']}")
            hdr_info.set_color(INK2)
        hdr_state.set_text("PAUSED (space)" if st["paused"] else "LIVE")
        hdr_state.set_color(INK2 if st["paused"] else GOOD)
    return ()


def on_key(event):
    if tb.capturekeystrokes:                 # typing in the range box
        return
    if event.key == " ":
        st["paused"] = not st["paused"]
    elif event.key == "up":
        step_range(+1)
    elif event.key == "down":
        step_range(-1)
    elif event.key == "a":
        tb.set_val("auto")


fig.canvas.mpl_connect("key_press_event", on_key)
ani = FuncAnimation(fig, update, interval=100, cache_frame_data=False)
try:
    plt.show()
finally:
    ser.close()
    if log:
        log.close()