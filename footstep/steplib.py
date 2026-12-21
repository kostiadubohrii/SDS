"""steplib.py - shared code for the footstep tools (labelling, dataset, training, detection).

Everything that turns a logger CSV into step candidates and features lives here,
so the labelling tool, the training and the detector all use exactly the same steps.
"""
import os
import re

import numpy as np
import pandas as pd
from scipy import signal, stats
from scipy.ndimage import median_filter

FS = 1000.0                 # sample rate, samples/s. load_csv() sets it from the file's header
BAND = (10.0, 100.0)        # band-pass for footsteps, Hz
NOTCH_HZ = 50.0             # mains hum (UK). None = no notch
ENV_SMOOTH_HZ = 8.0         # envelope smoothing
TRIGGER_FACTOR = 2.0        # candidate = envelope peak > factor x local background
MIN_GAP_S = 0.25            # two candidates at least this far apart
BACKGROUND_S = 10.0         # window for the local background level
WIN_PRE_S = 0.10            # feature window: 0.1 s before the peak ...
WIN_POST_S = 0.40           # ... to 0.4 s after it (0.5 s in total)
MATCH_S = 0.15              # a label within this distance belongs to a candidate
EDGE_S = 0.5                # ignore the first and last 0.5 s of a file (filter start-up)

LABELS = ("step", "other")  # "other" = any event that is NOT a footstep

BANDS = [(5, 15), (15, 30), (30, 45), (45, 60), (60, 80), (80, 120), (120, 250)]


# ---------------------------------------------------------------- loading
# File formats (the '#' lines describe the recording):
#   one geophone  : sample,code,microvolts           "... 1000 samples/s ..."
#   two geophones : sample,codeA,codeB               "... 1034.523 samples/s per geophone ...
#                                                     b_delay_us=483.3 ... uv_per_code=0.009313226"
#   denoised      : sample,microvolts  or  sample,uvA,uvB   (wavelet_denoise.py)
_RATE = re.compile(r"(\d+(?:\.\d+)?)\s*samples/s")
_UVPC = re.compile(r"uv_per_code=(\d+(?:\.\d+)?)")
_BDELAY = re.compile(r"b_delay_us=(\d+(?:\.\d+)?)")


def read_header(path, default_rate=1000.0):
    """What the file's first lines say, as a dict:
    rate        samples/s (per geophone); default_rate if the file does not say
    uv_per_code microvolts per ADC code, or None if not given
    b_delay_s   how long after A geophone B was read (0 for one geophone)
    columns     column names
    geophones   ("A",) or ("A", "B")"""
    info = {"rate": None, "uv_per_code": None, "b_delay_s": 0.0, "columns": []}
    with open(path, "r", errors="replace") as f:
        for _ in range(30):
            line = f.readline()
            if not line:
                break
            if line.startswith("#"):
                m = _RATE.search(line)
                if m and info["rate"] is None:
                    info["rate"] = float(m.group(1))
                m = _UVPC.search(line)
                if m:
                    info["uv_per_code"] = float(m.group(1))
                m = _BDELAY.search(line)
                if m:
                    info["b_delay_s"] = float(m.group(1)) / 1e6
            elif not info["columns"] and line.strip():
                info["columns"] = [c.strip() for c in line.strip().split(",")]
    if info["rate"] is None:
        info["rate"] = default_rate
    cols = info["columns"]
    info["geophones"] = ("A", "B") if ("codeB" in cols or "uvB" in cols) else ("A",)
    return info


def read_rate(path, default=1000.0):
    """Sample rate from the '#' header lines ('... 500 samples/s ...'): 1000 for
    one-geophone ADS1256 files, 500 for ADS1115 ones, about 1030 per geophone for
    two-geophone files. Files that do not say are taken as 1000."""
    return read_header(path, default)["rate"]


def _microvolts(d, info, geophone, path):
    """One geophone's signal in microvolts, from whichever columns the file has."""
    g = geophone.upper()
    if f"uv{g}" in d:
        return d[f"uv{g}"].to_numpy(dtype=float)
    if f"code{g}" in d or (g == "A" and "code" in d and "microvolts" not in d):
        if info["uv_per_code"] is None:
            raise ValueError(f"{path}: no 'uv_per_code=' in the header, cannot turn codes into microvolts")
        col = f"code{g}" if f"code{g}" in d else "code"
        return d[col].to_numpy(dtype=float) * info["uv_per_code"]
    if g == "A" and "microvolts" in d:
        return d["microvolts"].to_numpy(dtype=float)
    raise ValueError(f"{path} has no geophone {g} (columns: {', '.join(d.columns)})")


def load_csv(path, geophone="A"):
    """Read a logger CSV. Returns (t seconds, microvolts) of one geophone: "A", or "B"
    in a two-geophone file. Uses the sample column, so lost samples (a jump in
    'sample') keep the right timing; B's times include its half-sample delay.
    Also sets FS (the sample rate) from the file, so every filter below uses the right rate."""
    global FS
    info = read_header(path)
    FS = info["rate"]
    d = pd.read_csv(path, comment="#")
    t = d["sample"].to_numpy(dtype=float) / FS
    x = _microvolts(d, info, geophone, path)
    if geophone.upper() == "B":
        t = t + info["b_delay_s"]
    return t, x


def load_both(path):
    """Both geophones of a file: (t, uv_a, uv_b, info). t = A's sample times; B was
    read info["b_delay_s"] later. uv_b is None for a one-geophone file. Sets FS."""
    global FS
    info = read_header(path)
    FS = info["rate"]
    d = pd.read_csv(path, comment="#")
    t = d["sample"].to_numpy(dtype=float) / FS
    xa = _microvolts(d, info, "A", path)
    xb = _microvolts(d, info, "B", path) if "B" in info["geophones"] else None
    return t, xa, xb, info


def labels_path(csv_path):
    base, _ = os.path.splitext(csv_path)
    return base + "_labels.csv"


def load_labels(csv_path):
    """Labels saved by label_steps.py: columns time_s,label. Empty frame if none yet."""
    p = labels_path(csv_path)
    if not os.path.exists(p):
        return pd.DataFrame({"time_s": [], "label": []})
    lab = pd.read_csv(p)
    return lab.sort_values("time_s").reset_index(drop=True)


def save_labels(csv_path, times, labels):
    df = pd.DataFrame({"time_s": np.round(times, 3), "label": labels}).sort_values("time_s")
    df.to_csv(labels_path(csv_path), index=False)
    return labels_path(csv_path)


# ---------------------------------------------------------------- signal
def bandpass(x):
    """Remove DC, notch the mains hum, band-pass 10-100 Hz (zero phase)."""
    x = x - np.median(x)
    if NOTCH_HZ:
        b, a = signal.iirnotch(NOTCH_HZ, 30.0, fs=FS)
        x = signal.filtfilt(b, a, x)
    sos = signal.butter(4, BAND, btype="band", fs=FS, output="sos")
    return signal.sosfiltfilt(sos, x)


def envelope(y):
    """Smoothed amplitude envelope of the band-passed signal."""
    sos = signal.butter(2, ENV_SMOOTH_HZ, fs=FS, output="sos")
    return np.maximum(signal.sosfiltfilt(sos, np.abs(y)), 0.0)


def background(env):
    """Local background level: running median of the envelope over BACKGROUND_S
    (computed at 50 Hz to stay fast on hour-long files)."""
    step = int(FS // 50)
    e = env[::step]
    k = max(3, int(BACKGROUND_S * 50) | 1)
    bg = median_filter(e, size=k, mode="reflect")
    return np.repeat(bg, step)[: len(env)]


def candidates(env, bg):
    """Trigger: envelope peaks above TRIGGER_FACTOR x background. Returns sample indexes."""
    pk, _ = signal.find_peaks(env - TRIGGER_FACTOR * bg, height=0, distance=int(MIN_GAP_S * FS))
    edge = int(EDGE_S * FS)                     # the filters ring at the file ends: skip them
    return pk[(pk >= edge) & (pk < len(env) - edge)]


def prepare(csv_path, geophone="A"):
    """Load one geophone of a file and run the shared processing. Returns a dict."""
    t, x = load_csv(csv_path, geophone)
    y = bandpass(x)
    env = envelope(y)
    bg = background(env)
    return {"t": t, "x": x, "y": y, "env": env, "bg": bg, "cand": candidates(env, bg)}


def snap_to_peak(env, i, radius_s=MATCH_S):
    """Move index i to the highest envelope point within +/- radius."""
    r = int(radius_s * FS)
    a, b = max(0, i - r), min(len(env), i + r + 1)
    return a + int(np.argmax(env[a:b]))


# ---------------------------------------------------------------- features
FEATURES = (["log_peak", "log_rms", "crest", "kurtosis", "zcr", "snr_db",
             "centroid_hz", "dominant_hz", "rise_ms", "decay_ms", "width_ms"]
            + [f"band_{a}_{b}" for a, b in BANDS])


def window(y, i):
    a, b = i - int(WIN_PRE_S * FS), i + int(WIN_POST_S * FS)
    if a < 0 or b > len(y):
        return None
    return y[a:b]


def features(y, env, bg, i):
    """Features of the 0.5 s window around envelope peak i. None if too close to the file edge."""
    w = window(y, i)
    ew = window(env, i)
    if w is None:
        return None
    peak = np.max(np.abs(w))
    rms = np.std(w) + 1e-12
    f = {
        "log_peak": np.log10(peak + 1e-9),
        "log_rms": np.log10(rms),
        "crest": peak / rms,
        "kurtosis": float(stats.kurtosis(w)),
        "zcr": np.count_nonzero(np.diff(np.signbit(w))) / (len(w) / FS),
        "snr_db": 20 * np.log10(env[i] / (bg[i] + 1e-9) + 1e-12),
    }
    spec = np.abs(np.fft.rfft(w * np.hanning(len(w)))) ** 2
    fr = np.fft.rfftfreq(len(w), 1 / FS)
    tot = spec.sum() + 1e-12
    f["centroid_hz"] = float((fr * spec).sum() / tot)
    f["dominant_hz"] = float(fr[np.argmax(spec)])
    for a, b in BANDS:
        f[f"band_{a}_{b}"] = float(spec[(fr >= a) & (fr < b)].sum() / tot)
    # shape of the envelope around the peak
    p = int(WIN_PRE_S * FS)
    half = ew[p] / 2
    left = np.where(ew[:p] < half)[0]
    right = np.where(ew[p:] < half)[0]
    rise = (p - left[-1]) if len(left) else p
    decay = right[0] if len(right) else len(ew) - p
    f["rise_ms"] = rise / FS * 1000
    f["decay_ms"] = decay / FS * 1000
    f["width_ms"] = (rise + decay) / FS * 1000
    return f


# ---------------------------------------------------------------- matching
def match(cand_times, label_times, tol=MATCH_S):
    """For each candidate, the index of its label, or -1. One-to-one: a label goes to
    the nearest candidate within tol only, so one step never counts twice."""
    out = np.full(len(cand_times), -1)
    if len(label_times) == 0 or len(cand_times) == 0:
        return out
    cand_times = np.asarray(cand_times)
    for j, lt in enumerate(np.asarray(label_times)):
        k = int(np.argmin(np.abs(cand_times - lt)))
        if abs(cand_times[k] - lt) <= tol and out[k] < 0:
            out[k] = j
    return out


def walking_events(step_times, min_steps=3, min_dt=0.3, max_dt=1.2):
    """Group steps into walks: consecutive steps 0.3-1.2 s apart, at least 3 of them.
    Returns a list of (start_s, end_s, n_steps, cadence_steps_per_s)."""
    ev, cur = [], []
    for s in sorted(step_times):
        if cur and not (min_dt <= s - cur[-1] <= max_dt):
            if len(cur) >= min_steps:
                ev.append(cur)
            cur = []
        cur.append(s)
    if len(cur) >= min_steps:
        ev.append(cur)
    return [(c[0], c[-1], len(c), (len(c) - 1) / (c[-1] - c[0])) for c in ev]
