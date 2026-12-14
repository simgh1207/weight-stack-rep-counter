import sys
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parent))
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from scipy.signal import find_peaks
from heights import load, zupt_height, hp_height

for f in fm.findSystemFonts():
    if "NotoSansCJK-Regular" in f or "NotoSansCJK-Bold" in f:
        fm.fontManager.addfont(f)
plt.rcParams["font.family"] = "Noto Sans CJK KR"
plt.rcParams["axes.unicode_minus"] = False

INK, MUTED, GRID = "#14181B", "#5A6461", "#E3E7E2"
GREEN, AMBER = "#0B6E4F", "#B54708"
from pathlib import Path
U = str(Path(__file__).resolve().parent.parent / "data") + "/"
OUT = sys.argv[1] if len(sys.argv) > 1 else str(Path(__file__).resolve().parent.parent / "figures")


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#C9CFC9")
    ax.tick_params(colors=MUTED, labelsize=11)
    ax.grid(axis="y", color=GRID, lw=0.8)
    ax.set_axisbelow(True)


# --- v4 (2026-11-06 hand test, after last recalibration)
d4 = load(U + "adxl_log_20261106_210344.csv")
d4 = d4[d4.t >= 109].reset_index(drop=True)
_, p4 = zupt_height(d4)
m4 = (d4.t <= 162).to_numpy()
t4 = d4.t.to_numpy()[m4] - 109
h4 = p4[m4] * 100
inc4 = (d4["count"].diff().fillna(0) > 0).to_numpy()[m4]

# --- v5 (2026-11-11, 28 continuous reps)
d5 = load(U + "adxl_log_20261111_124844.csv")
d5 = d5[(d5.t >= 17) & (d5.t <= 87)].reset_index(drop=True)
_, p5 = hp_height(d5, 0.1)
h5 = p5 * 100
h5 = h5 - np.percentile(h5, 5)
t5 = d5.t.to_numpy() - 17
inc5 = (d5["count"].diff().fillna(0) > 0).to_numpy()
pk, _ = find_peaks(h5, prominence=4, distance=80)
cidx = np.where(inc5)[0]
missed = [k for i, k in enumerate(pk)
          if not np.any((cidx > k) & (cidx < (pk[i + 1] if i + 1 < len(pk) else len(h5))))]
print("v5 peaks", len(pk), "counted", len(cidx), "missed", len(missed))

fig, ax = plt.subplots(2, 1, figsize=(12, 9), dpi=150, gridspec_kw={"hspace": 0.55})
fig.patch.set_facecolor("white")

a = ax[0]; style(a)
a.plot(t4, h4, color=INK, lw=1.8)
a.scatter(t4[inc4], h4[inc4], s=90, color=AMBER, zorder=5, edgecolor="white", lw=1.5)
a.set_title("v4 — 무게추가 꼭대기에 머무는 동안 카운트 (오카운트)", loc="left", fontsize=16, color=INK, fontweight="bold", pad=12)
a.set_ylabel("추정 높이 (cm)", color=MUTED, fontsize=12)
a.set_xlabel("시간 (s)", color=MUTED, fontsize=11)
a.annotate("● 보드가 횟수를 올린 순간", xy=(1, 1.04), xycoords="axes fraction", ha="right", color=AMBER, fontsize=12)

b = ax[1]; style(b)
b.plot(t5, h5, color=INK, lw=1.4)
b.scatter(t5[inc5], h5[inc5], s=60, color=GREEN, zorder=5, edgecolor="white", lw=1.2)
b.scatter(t5[missed], h5[missed] + 3, s=70, marker="x", color=AMBER, zorder=5, lw=2)
b.set_title(f"v5 — 내려온 뒤에만 카운트, 연속 28회 중 {len(cidx)}회", loc="left", fontsize=16, color=INK, fontweight="bold", pad=12)
b.set_ylabel("추정 높이 (cm)", color=MUTED, fontsize=12)
b.set_xlabel("시간 (s)", color=MUTED, fontsize=11)
b.annotate("● 카운트   × 놓친 회차 (낮고 느린 동작)", xy=(1, 1.04), xycoords="axes fraction", ha="right", color=MUTED, fontsize=12)

fig.text(0.01, 0.005, "ADXL345 실측 로그(100 Hz)를 두 번 적분해 추정한 높이 · 자로 잰 값이 아님", color=MUTED, fontsize=10)
fig.savefig(OUT + "/v4_vs_v5_count_timing.png", bbox_inches="tight", pad_inches=0.3)

# --- rest noise histogram (repo doc)
d = load(U + "adxl_log_20261106_210344.csv")
d = d[(d.t >= 109) & (d.resting == 1) & (~d.z_raw.isin([0, -1]))]
dev = (d.z_raw - d.z_raw.rolling(200, center=True, min_periods=20).mean()).dropna()
print("rest noise std", dev.std().round(2), "p99 |dev|", np.percentile(np.abs(dev), 99).round(1))
fig, a = plt.subplots(figsize=(10, 5), dpi=150); style(a)
a.hist(dev, bins=np.arange(-15.5, 16.5, 1), color="#9AA6A1")
for x, c, l in [(4, AMBER, "v4 정지 폭 ±4"), (8, GREEN, "v5 정지 폭 ±8")]:
    a.axvline(x, color=c, lw=2); a.axvline(-x, color=c, lw=2)
    a.text(x + 0.3, a.get_ylim()[1] * (0.9 if x == 4 else 0.75), l, color=c, fontsize=12)
a.set_title(f"정지 중 가속도 잡음 분포 (표준편차 {dev.std():.1f} LSB)", loc="left", fontsize=15, fontweight="bold", color=INK)
a.set_xlabel("평균 대비 편차 (LSB, 1 LSB ≈ 3.9 mg)", color=MUTED); a.set_ylabel("샘플 수", color=MUTED)
fig.savefig(OUT + "/rest_noise_histogram.png", bbox_inches="tight", pad_inches=0.3)

# --- raw vs filtered (README: signal section)
d = load(U + "adxl_log_20261106_210344.csv")
rep = d[(d.t >= 113) & (d.t <= 126.8)]
rest = d[(d.t >= 109) & (d.t < 111)]
base = d[(d.t >= 113) & (d.t < 114)].z_raw.mean()
fig, ax = plt.subplots(1, 2, figsize=(13, 4.6), dpi=150, gridspec_kw={"width_ratios": [1.7, 1], "wspace": 0.18})
a = ax[0]; style(a)
for s, e, name in [(1.0, 2.96, "들기"), (8.18, 10.21, "내리기")]:
    a.axvspan(s, e, color="#EEF0ED", zorder=0)
    a.text((s + e) / 2, -200, name, ha="center", color=INK, fontsize=11, fontweight="bold")
a.plot(rep.t - 113, rep.z_raw, color=GREEN, lw=1.2)
a.axhline(base, color=MUTED, ls="--", lw=1)
a.text(5.6, base - 22, f"정지값 {base:.0f} LSB (중력 1 g)", ha="center", color=MUTED, fontsize=10)
a.set_ylim(-340, -195); a.set_xlabel("시간 (s)", color=MUTED); a.set_ylabel("Z축 원시값 (LSB)", color=MUTED)
a.set_title("원신호: 1회 동작은 정지값 위의 짧은 출렁임 두 번", loc="left", fontsize=13, fontweight="bold", color=INK)
b = ax[1]; style(b)
sd_r, sd_f = rest.z_raw.std(), rest.z_flt.std()
b.plot(rest.t - 109, rest.z_raw, color="#9AA6A1", lw=0.8, marker=".", ms=3, label=f"원신호 (표준편차 {sd_r:.1f})")
b.plot(rest.t - 109, rest.z_flt, color=GREEN, lw=2, label=f"4샘플 평균 ({sd_f:.1f})")
b.set_xlabel("시간 (s)", color=MUTED); b.set_ylabel("LSB", color=MUTED)
b.legend(frameon=False, fontsize=10, loc="lower right")
b.set_title("필터: 정지 잡음이 절반 이하로", loc="left", fontsize=13, fontweight="bold", color=INK)
fig.savefig(OUT + "/signal_raw_filtered.png", bbox_inches="tight", pad_inches=0.3)

# --- naive vs ZUPT integration (README: principle section)
seg = d[d.t >= 109].reset_index(drop=True)
_, pz = zupt_height(seg)
b0 = seg.z_flt[seg.t < 114].mean()
acc = (-(seg.z_flt - b0) * 3.9e-3 * 9.81).to_numpy()
pn = np.cumsum(np.cumsum(acc) * 0.01) * 0.01
m = (seg.t <= 162).to_numpy(); tt = seg.t.to_numpy()[m] - 109
fig, ax = plt.subplots(2, 1, figsize=(12, 6.5), dpi=150, sharex=True, gridspec_kw={"hspace": 0.45})
a = ax[0]; style(a)
a.plot(tt, pn[m], color="#9AA6A1", lw=2)
a.set_title(f"그냥 이중 적분: {tt[-1]:.0f}초 만에 {pn[m][-1]:.1f} m로 흘러감", loc="left", fontsize=13, fontweight="bold", color=INK)
a.set_ylabel("m", color=MUTED)
b = ax[1]; style(b)
rest_m = seg.resting.to_numpy()[m] == 1
b.fill_between(tt, -5, 62, where=rest_m, color="#EEF0ED", step="mid", lw=0)
b.plot(tt, pz[m] * 100, color=GREEN, lw=2)
b.set_ylim(-5, 62)
b.set_title(f"이중 적분 + ZUPT: 0–{pz[m].max() * 100:.0f} cm 안에 머묾 (회색 = 정지로 보고 속도 0으로 리셋)", loc="left", fontsize=13, fontweight="bold", color=INK)
b.set_ylabel("cm", color=MUTED); b.set_xlabel("시간 (s)", color=MUTED)
fig.savefig(OUT + "/zupt_vs_naive.png", bbox_inches="tight", pad_inches=0.3)
