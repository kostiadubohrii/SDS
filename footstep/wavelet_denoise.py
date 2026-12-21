"""wavelet_denoise.py - remove background noise from a logger CSV with wavelet denoising.

    python wavelet_denoise.py data/S0003_00.CSV
    python wavelet_denoise.py data/*.CSV                  (several files)
    python wavelet_denoise.py data/S0003_00.CSV --k 0.5   (gentler: keeps fainter steps)

What it does, in order:
  1. removes steady hum lines (mains 50 Hz, motors, fans): it finds narrow peaks that
     stand well above the noise floor in the file's spectrum and notches them out.
     Wavelets are poor at removing steady tones, so this is done first. (--no-notch skips it)
  2. wavelet denoising: Daubechies-4 wavelet, 6 levels, which splits 0-500 Hz into bands
         D1 250-500  D2 125-250  D3 62-125  D4 31-62  D5 16-31  D6 8-16  A6 0-8 Hz
     (for a 1000 samples/s file. A 500 samples/s file (ADS1115) gets 5 levels, so the
     bands are the same up to 250 Hz and 0-8 Hz is still what is dropped.)
     In each band the noise level is measured (median absolute value, so footsteps,
     being short, do not count as noise) and every coefficient below
     k x noise x sqrt(2 ln N) (k = 0.8 by default) is set to zero and the rest are shrunk by that amount
     ("soft threshold", Donoho-Johnstone). A6 (0-8 Hz drift) is dropped.
     It is done for 32 shifted copies of the signal and averaged
     ("cycle spinning"), which avoids the small ripples plain wavelet denoising leaves.
  3. writes  <folder>/denoised/<same name>.CSV  (columns sample,microvolts; for a
     two-geophone file sample,uvA,uvB), so the labelling and training scripts can
     read it, plus a before/after picture (one per geophone).

Only numpy, scipy, pandas and matplotlib are needed (no PyWavelets).
"""
import argparse
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy import signal

import steplib

FS = 1000.0                 # set from each file's header in run()


def auto_levels(fs):
    """Levels that leave 0-8 Hz in the last band: 6 at 1000 samples/s, 5 at 500."""
    return max(1, int(round(np.log2(fs / 8.0))) - 1)

# Daubechies-4 (8-tap) scaling filter, the same as PyWavelets' "db4" reconstruction filter
DB4 = np.array([0.23037781330885523, 0.71484657055254153, 0.63088076792959036, -0.02798376941698385,
                -0.18703481171888114, 0.03084138183598697, 0.03288301166698295, -0.01059740178499728])


def qmf(h):
    """Wavelet (high-pass) filter from the scaling filter."""
    return np.array([(-1) ** n * h[len(h) - 1 - n] for n in range(len(h))])


# ------------------------------------------------------------------ periodic DWT
def dwt(x, h, g):
    n = len(x)
    idx = (2 * np.arange(n // 2)[:, None] + np.arange(len(h))[None, :]) % n
    xx = x[idx]
    return xx @ h, xx @ g


def idwt(a, d, h, g):
    n = 2 * len(a)
    x = np.zeros(n)
    k2 = 2 * np.arange(len(a))
    for j in range(len(h)):
        x[(k2 + j) % n] += a * h[j] + d * g[j]
    return x


def wavedec(x, h, g, levels):
    out, a = [], x
    for _ in range(levels):
        a, d = dwt(a, h, g)
        out.append(d)
    return a, out                      # out[0] = D1 (finest) ... out[-1] = D_levels


def waverec(a, ds, h, g):
    for d in reversed(ds):
        a = idwt(a, d, h, g)
    return a


# ------------------------------------------------------------------ denoising
def find_tones(x, min_db=10.0, fmin=5.0, fmax=250.0, max_tones=12):
    """Steady narrow peaks in the spectrum, at least min_db above the local floor."""
    nper = min(len(x), 4096)
    f, p = signal.welch(x, FS, nperseg=nper)
    floor = signal.medfilt(p, 31) + 1e-30
    rel = 10 * np.log10(p / floor)
    pk, prop = signal.find_peaks(rel, height=min_db, distance=max(1, int(1.0 / (f[1] - f[0]))))
    pk = [i for i in pk if fmin <= f[i] <= fmax]
    pk = sorted(pk, key=lambda i: -rel[i])[:max_tones]
    return sorted((float(f[i]), float(rel[i])) for i in pk)


def notch(x, tones, q=30.0):
    for f0, _ in tones:
        b, a = signal.iirnotch(f0, q, fs=FS)
        x = signal.filtfilt(b, a, x)
    return x


def denoise_block(x, levels=6, k=1.0, shifts=32, keep_low=False):
    """Translation-invariant wavelet denoising of one block (length multiple of 2**levels)."""
    h = DB4
    g = qmf(h)
    n = len(x)
    _, ds = wavedec(x, h, g, levels)
    sig = [np.median(np.abs(d)) / 0.6745 for d in ds]          # noise in each band
    lam = [k * s * np.sqrt(2 * np.log(n)) for s in sig]
    out = np.zeros(n)
    for s in range(shifts):
        a, ds = wavedec(np.roll(x, s), h, g, levels)
        ds = [np.sign(d) * np.maximum(np.abs(d) - l, 0.0) for d, l in zip(ds, lam)]
        if not keep_low:
            a = np.zeros_like(a)
        out += np.roll(waverec(a, ds, h, g), -s)
    return out / shifts, sig, lam


def denoise(x, levels=6, k=1.0, shifts=32, keep_low=False, block=65536, pad=2048):
    """Whole recording, in overlapping blocks so hour-long files fit in memory and the
    thresholds follow slow changes in the background."""
    x = np.asarray(x, float) - np.median(x)
    m = 2 ** levels
    out = np.zeros_like(x)
    info = None
    start = 0
    while start < len(x):
        stop = min(len(x), start + block)
        a, b = max(0, start - pad), min(len(x), stop + pad)
        seg = x[a:b]
        L = int(np.ceil((len(seg) + 2 * pad) / m) * m)
        extra = L - len(seg)
        left = extra // 2
        seg = np.pad(seg, (left, extra - left), mode="symmetric")
        y, sig, lam = denoise_block(seg, levels, k, shifts, keep_low)
        y = y[left:left + (b - a)]
        out[start:stop] = y[start - a:stop - a]
        if info is None:
            info = (sig, lam)
        start = stop
    return out, info


# ------------------------------------------------------------------ main
def denoise_one(raw, args, levels, name):
    """Notch + wavelet-denoise one geophone's signal. Prints what it did.
    Returns (x = raw minus its median, y = denoised, tones)."""
    x = raw - np.median(raw)
    tones = [] if args.no_notch else find_tones(x)
    xn = notch(x, tones) if tones else x
    y, (sig, lam) = denoise(xn, levels, args.k, args.shifts, args.keep_low)

    # how much background was removed: the quietest 20 % of 1 s windows
    w = int(FS)
    nw = len(x) // w
    if nw >= 3:
        rms_raw = np.array([np.std(x[i * w:(i + 1) * w]) for i in range(nw)])
        quiet = np.argsort(rms_raw)[:max(1, nw // 5)]
        bg_raw = np.sqrt(np.mean([np.var(x[i * w:(i + 1) * w]) for i in quiet]))
        bg_new = np.sqrt(np.mean([np.var(y[i * w:(i + 1) * w]) for i in quiet]))
        print(f"{name}: background {bg_raw:.1f} -> {bg_new:.1f} µV RMS "
              f"({20 * np.log10(bg_raw / max(bg_new, 1e-9)):.1f} dB quieter)")
    if tones:
        print("  hum lines notched (Hz): " + ", ".join(f"{f0:.1f}" for f0, _ in tones))
    bands = [f"{FS / 2 ** (j + 2):.0f}-{FS / 2 ** (j + 1):.0f}" for j in range(len(sig))]
    print("  background in each band before denoising (µV RMS): " + ", ".join(
        f"{bands[j]} Hz {s / 2 ** ((j + 1) / 2):.0f}" for j, s in enumerate(sig)))
    return x, y, tones


def picture(t, x, y, title, png):
    fig, ax = plt.subplots(3, 1, figsize=(15, 8), sharex=True)
    ax[0].plot(t, x, lw=0.4, color="grey")
    ax[0].set_ylabel("raw (µV)")
    ax[1].plot(t, y, lw=0.5, color="tab:blue")
    ax[1].set_ylabel("denoised (µV)")
    ax[1].set_ylim(ax[0].get_ylim())
    fq, ts, S = signal.spectrogram(y, FS, nperseg=256, noverlap=224)
    ax[2].pcolormesh(ts + t[0], fq, 10 * np.log10(S + 1e-6), shading="auto", cmap="viridis")
    ax[2].set_ylim(0, min(250, FS / 2))
    ax[2].set_ylabel("Hz (denoised)")
    ax[2].set_xlabel("time (s)")
    fig.suptitle(title)
    plt.tight_layout()
    plt.savefig(png, dpi=110)
    plt.close(fig)


def run(path, args):
    global FS
    t, raw_a, raw_b, info = steplib.load_both(path)
    FS = info["rate"]
    levels = args.levels or auto_levels(FS)
    samp = np.rint(t * FS).astype(np.int64)
    two = raw_b is not None
    base = os.path.basename(path)

    out_dir = os.path.join(os.path.dirname(path) or ".", "denoised")
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, base)
    stem = os.path.splitext(out)[0]
    title = f"wavelet denoising (db4, {levels} levels, k={args.k}, {FS:g} samples/s)"

    results = []
    for g, raw in (("A", raw_a), ("B", raw_b)) if two else (("A", raw_a),):
        x, y, tones = denoise_one(raw, args, levels, f"{base} geophone {g}" if two else base)
        results.append((g, y, tones))
        png = f"{stem}_{g}_denoise.png" if two else f"{stem}_denoise.png"
        tt = t + info["b_delay_s"] if g == "B" else t
        picture(tt, x, y, f"{base}{' geophone ' + g if two else ''} - {title}", png)

    low = f"below {FS / 2 ** (levels + 1):.0f} Hz removed"
    notched = "; ".join(f"{g} {[round(a, 1) for a, _ in tones]}" for g, _, tones in results) if two \
        else f"{[round(a, 1) for a, _ in results[0][2]]}"
    with open(out, "w", newline="") as f:
        f.write("sample,uvA,uvB\n" if two else "sample,microvolts\n")
        f.write(f"# wavelet denoised from {base} at {FS:g} samples/s: notch {notched} Hz, "
                f"db4, {levels} levels, k={args.k}, {'low band kept' if args.keep_low else low}\n")
        if two:
            f.write(f"# B is read half a sample after A: b_delay_us={info['b_delay_s'] * 1e6:.1f}\n")
        cols = [samp] + [np.round(y, 3) for _, y, _ in results]
        np.savetxt(f, np.column_stack(cols), fmt=["%d"] + ["%.3f"] * len(results), delimiter=",")
    print(f"  saved {out}")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("csv", nargs="+")
    p.add_argument("--k", type=float, default=0.8,
                   help="threshold scale: 1 = standard, lower keeps fainter steps (and more noise)")
    p.add_argument("--levels", type=int, default=None,
                   help="wavelet levels (default: 6 at 1000 samples/s, 5 at 500, so 0-8 Hz is dropped)")
    p.add_argument("--shifts", type=int, default=32, help="cycle-spinning shifts (1 = plain, faster)")
    p.add_argument("--no-notch", action="store_true", help="do not notch steady hum lines first")
    p.add_argument("--keep-low", action="store_true", help="keep the 0-8 Hz band")
    a = p.parse_args()
    for f in a.csv:
        if f.lower().endswith("_labels.csv"):
            continue
        run(f, a)
    return 0


if __name__ == "__main__":
    sys.exit(main())
