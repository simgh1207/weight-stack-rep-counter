"""Reconstruct weight-stack height from logged Z acceleration (offline analysis).

Method: a_up = -(z - baseline) * 3.9 mg/LSB * g  (sensor mounted upside down, z ~ -257 LSB at rest)
 - baseline: mean z_flt over each board-flagged rest period, linearly interpolated between rests
 - velocity integrated between rests, with a linear drift correction so v = 0 at both rest ends (per-segment ZUPT)
 - position integrated; for continuous logs without rests a zero-phase high-pass is applied instead
"""
import sys
import numpy as np
import pandas as pd
from scipy.signal import butter, filtfilt

G = 9.81
K = 3.9e-3 * G  # m/s^2 per LSB
DT = 0.01


def load(path):
    d = pd.read_csv(path)
    d["t"] = pd.to_numeric(d["t"])
    return d


def rest_runs(mask):
    runs, start = [], None
    for i, m in enumerate(mask):
        if m and start is None:
            start = i
        if not m and start is not None:
            runs.append((start, i - 1)); start = None
    if start is not None:
        runs.append((start, len(mask) - 1))
    return runs


def zupt_height(d):
    z = d.z_flt.to_numpy(float)
    rest = d.resting.to_numpy(bool)
    runs = [r for r in rest_runs(rest) if r[1] - r[0] >= 5]
    n = len(z)
    # baseline: interpolate rest means
    cx = [(a + b) / 2 for a, b in runs]
    cy = [z[a:b + 1].mean() for a, b in runs]
    base = np.interp(np.arange(n), cx, cy)
    a = -(z - base) * K
    v = np.zeros(n); p = np.zeros(n)
    for (a0, b0), (a1, b1) in zip(runs[:-1], runs[1:]):
        s, e = b0, a1  # moving segment between rests
        seg = np.cumsum(a[s:e + 1]) * DT
        seg -= np.linspace(0, seg[-1], len(seg))  # v=0 at both ends
        v[s:e + 1] = seg
    p = np.cumsum(v) * DT
    # anchor: subtract slow drift through local-minimum rests (bottom rests)
    rest_p = np.array([p[a:b + 1].mean() for a, b in runs])
    bottom = [i for i in range(len(runs)) if rest_p[i] <= np.min(rest_p[max(0, i - 2):i + 3]) + 0.03]
    bx = [cx[i] for i in bottom]; by = [rest_p[i] for i in bottom]
    p = p - np.interp(np.arange(n), bx, by)
    return v, p


def hp_height(d, fc=0.15):
    z = d.z_flt.to_numpy(float)
    base = np.median(z)
    a = -(z - base) * K
    b, aa = butter(2, fc / (50), "high")
    v = filtfilt(b, aa, np.cumsum(a) * DT)
    p = filtfilt(b, aa, np.cumsum(v) * DT)
    return v, p


if __name__ == "__main__":
    d = load(sys.argv[1])
    v, p = zupt_height(d)
    print(p.min(), p.max())
