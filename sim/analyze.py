"""Summarise SIL results and draw the figures used in the proposal.

Usage: python analyze.py [results_dir]
Writes results/summary_table.md and results/fig_*.png
"""
import csv
import os
import sys
from collections import defaultdict

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

RES = sys.argv[1] if len(sys.argv) > 1 else "results"
CTLS = ["TIMER", "SINGLE", "VOTE3", "TWINDRIP"]
LABEL = {"TIMER": "Timer", "SINGLE": "Single probe", "VOTE3": "3-probe voting",
         "TWINDRIP": "TwinDrip (proposed)"}
COLOR = {"TIMER": "#257de0", "SINGLE": "#f47230", "VOTE3": "#00b894", "TWINDRIP": "#6a4ce2"}
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
SCEN = ["healthy", "disconnect_P1", "stuck_P1", "drift_P1", "common_drift_fast",
        "common_drift_slow", "all_probes_lost", "total_sensing_loss"]
SCEN_LABEL = {"healthy": "Healthy", "disconnect_P1": "P1 disconnected", "stuck_P1": "P1 stuck",
              "drift_P1": "P1 drift", "common_drift_fast": "Common drift\n1.5 pt/h",
              "common_drift_slow": "Common drift\n0.3 pt/h", "all_probes_lost": "All probes\nlost",
              "total_sensing_loss": "Total sensing\nloss"}

plt.rcParams.update({"font.size": 9, "text.color": INK, "axes.labelcolor": INK2,
                     "xtick.color": INK2, "ytick.color": INK2, "axes.edgecolor": GRID,
                     "font.family": "DejaVu Sans"})

rows = list(csv.DictReader(open(os.path.join(RES, "summary.csv"))))
agg = defaultdict(list)
for r in rows:
    agg[(r["scenario"], r["controller"])].append(r)


def mean(rs, k):
    return sum(float(r[k]) for r in rs) / len(rs)


# ---------- markdown table ----------
lines = ["| Scenario | Controller | Water (L/14 d) | In band (%) | Stress (h) | Waterlogged (h) "
         "| First alarm after onset (h) | Detected | Stopped (h) |",
         "|---|---|---|---|---|---|---|---|---|"]
for s in SCEN:
    for c in CTLS:
        rs = agg[(s, c)]
        al = [float(r["alarm_h"]) for r in rs if float(r["alarm_h"]) != -999]
        if s == "healthy":
            alarm = f"{len(al)} false" if al else "none"
        else:
            alarm = f"{sum(al)/len(al):.1f}" if al else "-"
        det = sum(1 for r in rs if float(r["detect_h"]) >= 0)
        lines.append(f"| {s} | {c} | {mean(rs,'water_L'):.1f} | {mean(rs,'in_band_pct'):.1f} | "
                     f"{mean(rs,'stress_h'):.0f} | {mean(rs,'wet_h'):.0f} | {alarm} | "
                     f"{det}/{len(rs)} | {mean(rs,'stop_h'):.0f} |")
open(os.path.join(RES, "summary_table.md"), "w").write("\n".join(lines) + "\n")
print("\n".join(lines))


def style(ax):
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)


# ---------- fig 1: time in band, grouped bars ----------
fig, ax = plt.subplots(figsize=(7.2, 2.9), dpi=200)
w = 0.2
for k, c in enumerate(CTLS):
    xs = [i + (k - 1.5) * w for i in range(len(SCEN))]
    ys = [mean(agg[(s, c)], "in_band_pct") for s in SCEN]
    ax.bar(xs, ys, width=w * 0.9, color=COLOR[c], label=LABEL[c])
ax.set_xticks(range(len(SCEN)))
ax.set_xticklabels([SCEN_LABEL[s] for s in SCEN], fontsize=6.8)
ax.set_ylabel("Time soil in target band (%)")
ax.set_ylim(0, 105)
style(ax)
ax.legend(ncol=4, frameon=False, fontsize=8, loc="upper center", bbox_to_anchor=(0.5, 1.16))
fig.tight_layout()
fig.savefig(os.path.join(RES, "fig_in_band.png"))


# ---------- fig 2 + 3: traces ----------
def trace(scen, ctl):
    t, th, est, mode = [], [], [], []
    for r in csv.DictReader(open(os.path.join(RES, f"trace_{scen}_{ctl}.csv"))):
        t.append(float(r["t"]) / 86400)
        th.append(float(r["theta_true"]))
        est.append(float(r["estimate"]))
        mode.append(int(r["mode"]))
    return t, th, est, mode


def band(ax):
    ax.axhspan(45, 60, color="#efefef", zorder=0)
    ax.axhline(35, color=INK2, linewidth=0.8, linestyle=":")
    ax.text(0.2, 35.8, "plant stress", fontsize=7, color=INK2)
    ax.text(0.2, 58.5, "target band", fontsize=7, color=INK2)
    ax.axvline(6, color=INK, linewidth=0.8, linestyle="--")
    ax.text(6.1, 92, "fault injected", fontsize=7, color=INK)


fig, ax = plt.subplots(figsize=(7.2, 2.7), dpi=200)
band(ax)
for c in ["VOTE3", "TWINDRIP"]:
    t, th, _, _ = trace("common_drift_fast", c)
    ax.plot(t, th, color=COLOR[c], linewidth=1.5, label=LABEL[c] + " (true soil moisture)")
ax.set_xlabel("Day")
ax.set_ylabel("Moisture index")
ax.set_ylim(0, 100)
ax.set_xlim(0, 14)
style(ax)
ax.legend(frameon=False, fontsize=8, loc="lower left")
fig.tight_layout()
fig.savefig(os.path.join(RES, "fig_common_drift.png"))

fig, ax = plt.subplots(figsize=(7.2, 2.7), dpi=200)
band(ax)
t, th, est, mode = trace("total_sensing_loss", "TWINDRIP")
ax.plot(t, th, color=COLOR["TWINDRIP"], linewidth=1.5, label="TwinDrip: true soil moisture")
ax.plot(t, est, color=INK2, linewidth=1, linestyle="--", label="TwinDrip: twin estimate used")
t2, th2, _, _ = trace("total_sensing_loss", "VOTE3")
ax.plot(t2, th2, color=COLOR["VOTE3"], linewidth=1.5, label="3-probe voting: true soil moisture")
tw = [x for x, m in zip(t, mode) if m == 2]
if tw:
    ax.axvspan(min(tw), max(tw), color=COLOR["TWINDRIP"], alpha=0.08, zorder=0)
    ax.text(min(tw) + 0.1, 80, "TWIN_ONLY (72 h limit)", fontsize=7, color=INK)
ax.set_xlabel("Day")
ax.set_ylabel("Moisture index")
ax.set_ylim(0, 100)
ax.set_xlim(0, 14)
style(ax)
ax.legend(frameon=False, fontsize=7.5, loc="lower left")
fig.tight_layout()
fig.savefig(os.path.join(RES, "fig_twin_only.png"))
print("figures written to", RES)
