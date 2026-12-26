"""Performance evaluation: every scenario x controller x seed, in parallel.

Writes results/nodesim_runs.csv, results/nodesim_table.md and results/fig_*.png
Usage (from nodesim/): python evaluate.py [--seeds 3]
"""
import argparse
import csv
import math
import os
from collections import defaultdict
from multiprocessing import Pool

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

from scenarios import CONTROLLERS, FAULT_DAY, SCENARIOS, run

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")
CTL = list(CONTROLLERS)
COLOR = {"TIMER": "#257de0", "SINGLE": "#f47230", "VOTE3": "#00b894", "TWINDRIP": "#6a4ce2",
         "TWINDRIP@FOG": "#ee7fac"}
LABEL = {"TIMER": "Timer", "SINGLE": "Single probe", "VOTE3": "3-probe voting (initial)",
         "TWINDRIP": "TwinDrip on ESP32 (proposed)", "TWINDRIP@FOG": "TwinDrip on fog node"}
SC_LABEL = {"healthy": "Healthy", "disconnect_P1": "P1\ndisconnected", "stuck_P1": "P1 stuck",
            "drift_P1": "P1 drift", "common_drift": "Common\ndrift", "all_probes_lost": "All probes\nlost",
            "total_sensing_loss": "Total sensing\nloss", "wifi_outage_36h": "36 h Wi-Fi\noutage"}
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
plt.rcParams.update({"font.size": 9, "text.color": INK, "axes.labelcolor": INK2, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.edgecolor": GRID, "font.family": "DejaVu Sans"})


def job(args):
    return run(*args)


def mean(rs, k):
    xs = [r[k] for r in rs if r[k] is not None and not (isinstance(r[k], float) and math.isnan(r[k]))]
    return sum(xs) / len(xs) if xs else None


def style(ax):
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)


def topology_figure(path):
    fig, ax = plt.subplots(figsize=(7.4, 3.3), dpi=200)
    ax.set_xlim(0, 10)
    ax.set_ylim(0, 4.4)
    ax.axis("off")
    nodes = {"P1": (0.9, 3.8), "P2": (0.9, 3.05), "P3": (0.9, 2.3), "LOAD": (0.9, 1.55),
             "ENV": (0.9, 0.8), "ESP32": (4.4, 2.3), "PUMP": (4.4, 0.6), "FOG": (8.4, 2.3)}
    desc = {"P1": "capacitive probe", "P2": "capacitive probe", "P3": "probe (VOTE3 only)",
            "LOAD": "load cell + HX711", "ENV": "DHT22 temp/RH", "ESP32": "edge controller",
            "PUMP": "pump + flow sensor", "FOG": "broker + database"}

    def box(n, w=1.45, h=0.5, fc="#f1f4f7"):
        x, y = nodes[n]
        ax.add_patch(FancyBboxPatch((x - w / 2, y - h / 2), w, h, boxstyle="round,pad=0.02",
                                    fc=fc, ec="#1b3a5f", lw=1.1))
        ax.text(x, y + 0.07, n, ha="center", va="center", fontsize=8.5, weight="bold")
        ax.text(x, y - 0.13, desc[n], ha="center", va="center", fontsize=6.5, color=INK2)

    def arrow(a, b, txt=None, color="#1b3a5f", ls="-", off=0.0):
        (x1, y1), (x2, y2) = nodes[a], nodes[b]
        sg = 1 if x2 > x1 else -1
        ax.annotate("", xy=(x2 - sg * 0.76, y2 + off), xytext=(x1 + sg * 0.76, y1 + off),
                    arrowprops=dict(arrowstyle="-|>", color=color, lw=1.1, ls=ls))
        if txt:
            ax.text((x1 + x2) / 2, (y1 + y2) / 2 + off + (0.1 if off >= 0 else -0.22), txt,
                    ha="center", fontsize=6.8, color=INK2)

    for s in ("P1", "P2", "P3", "LOAD", "ENV"):
        arrow(s, "ESP32")
    ax.text(2.6, 3.55, "READING every 30 s\nwired, 1 ms", ha="center", fontsize=6.8, color=INK2)
    ax.annotate("", xy=(4.25, 0.87), xytext=(4.25, 2.03), arrowprops=dict(arrowstyle="-|>", color="#1b3a5f"))
    ax.annotate("", xy=(4.55, 2.03), xytext=(4.55, 0.87), arrowprops=dict(arrowstyle="-|>", color="#1b3a5f"))
    ax.text(3.35, 1.45, "PULSE", fontsize=6.8, color=INK2)
    ax.text(4.65, 1.45, "DELIVERED", fontsize=6.8, color=INK2)
    arrow("ESP32", "FOG", "TELEMETRY (seq)  |  SENSOR (fog mode)", off=0.1)
    arrow("FOG", "ESP32", "ACK  |  CMD (fog mode, expires 60 s)", color="#b8913a", off=-0.1)
    ax.text(6.4, 1.35, "Wi-Fi: 25 ms + jitter, 1% loss,\nscheduled outages", ha="center", fontsize=6.8, color=INK2)
    for n in nodes:
        box(n, fc="#e9e4fb" if n == "ESP32" else "#f1f4f7")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--figures-only", action="store_true", help="redraw the topology figure only")
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    jobs = [(s, c, seed) for s in SCENARIOS for c in CTL for seed in range(1, a.seeds + 1)]
    print(f"running {len(jobs)} simulations on {os.cpu_count()} cores ...")
    if a.figures_only and os.path.exists(os.path.join(OUT, "fig_topology.png")):
        topology_figure(os.path.join(OUT, "fig_topology.png"))
        return
    with Pool() as pool:
        results = pool.map(job, jobs)

    keys = [k for k in results[0] if k != "trace"]
    with open(os.path.join(OUT, "nodesim_runs.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in results:
            w.writerow({k: r[k] for k in keys})

    agg = defaultdict(list)
    for r in results:
        agg[(r["scenario"], r["controller"])].append(r)

    def fmt(v, d=1):
        return "-" if v is None else f"{v:.{d}f}"

    lines = ["| Scenario | Controller | In band (%) | Stress (h) | Water (L) | First alarm (h) "
             "| Missed decisions | Sensor-to-pump (ms) | Telemetry stored / lost / dup |",
             "|---|---|---|---|---|---|---|---|---|"]
    for s in SCENARIOS:
        for c in CTL:
            rs = agg[(s, c)]
            al = mean(rs, "first_alarm_h")
            lines.append(
                f"| {s} | {c} | {fmt(mean(rs,'in_band_pct'))} | {fmt(mean(rs,'stress_h'),0)} | "
                f"{fmt(mean(rs,'water_L'))} | {('none' if s in ('healthy','wifi_outage_36h') and al is None else fmt(al))} | "
                f"{fmt(mean(rs,'missed_steps'),0)} | {fmt(mean(rs,'act_lat_ms'),0)} | "
                f"{fmt(mean(rs,'tel_stored'),0)} / {fmt(mean(rs,'tel_overflow'),0)} / {fmt(mean(rs,'tel_dup'),0)} |")
    table = "\n".join(lines)
    open(os.path.join(OUT, "nodesim_table.md"), "w").write(table + "\n")
    print(table)

    # --- figures ---
    topology_figure(os.path.join(OUT, "fig_topology.png"))

    scen = list(SCENARIOS)
    fig, ax = plt.subplots(figsize=(7.4, 3.0), dpi=200)
    w = 0.16
    for k, c in enumerate(CTL):
        xs = [i + (k - 2) * w for i in range(len(scen))]
        ax.bar(xs, [mean(agg[(s, c)], "in_band_pct") for s in scen], width=w * 0.9, color=COLOR[c], label=LABEL[c])
    ax.set_xticks(range(len(scen)))
    ax.set_xticklabels([SC_LABEL[s] for s in scen], fontsize=6.8)
    ax.set_ylabel("Time soil in target band (%)")
    ax.set_ylim(0, 105)
    style(ax)
    ax.legend(ncol=3, frameon=False, fontsize=7, loc="upper center", bbox_to_anchor=(0.5, 1.22))
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "fig_nodesim_in_band.png"))
    plt.close(fig)

    def trace_fig(scenario, ctls, path, shade=None, shade_label=None):
        fig, ax = plt.subplots(figsize=(7.4, 2.6), dpi=200)
        ax.axhspan(45, 60, color="#efefef", zorder=0)
        ax.axhline(35, color=INK2, lw=0.8, ls=":")
        ax.text(0.15, 36, "plant stress", fontsize=7, color=INK2)
        if shade:
            ax.axvspan(*shade, color="#b8913a", alpha=0.12, zorder=0)
            ax.text(shade[0] + 0.05, 92, shade_label, fontsize=7, color=INK)
        for c in ctls:
            r = agg[(scenario, c)][0]
            ax.plot([t / 86400 for t, _ in r["trace"]], [th for _, th in r["trace"]], color=COLOR[c],
                    lw=1.5, label=LABEL[c])
        ax.set_xlim(0, 14)
        ax.set_ylim(0, 100)
        ax.set_xlabel("Day")
        ax.set_ylabel("True moisture index")
        style(ax)
        ax.legend(frameon=False, fontsize=7.5, loc="lower left")
        fig.tight_layout()
        fig.savefig(path)
        plt.close(fig)

    trace_fig("wifi_outage_36h", ["TWINDRIP", "TWINDRIP@FOG"], os.path.join(OUT, "fig_nodesim_wifi.png"),
              (FAULT_DAY, FAULT_DAY + 1.5), "36 h Wi-Fi outage")
    trace_fig("common_drift", ["VOTE3", "TWINDRIP"], os.path.join(OUT, "fig_nodesim_drift.png"),
              (FAULT_DAY, 14), "both probes drifting")

    # latency figure: telemetry delay percentiles + actuation latency, healthy scenario
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(7.4, 2.5), dpi=200)
    for c in ("TWINDRIP", "TWINDRIP@FOG"):
        rs = agg[("healthy", c)]
        a1.bar(LABEL[c].replace(" (proposed)", ""), mean(rs, "act_lat_ms"), color=COLOR[c], width=0.5)
    a1.set_ylabel("Sensor sample -> pump start (ms)")
    a1.tick_params(axis="x", labelsize=7)
    style(a1)
    for c in ("TWINDRIP", "TWINDRIP@FOG"):
        rs = agg[("wifi_outage_36h", c)]
        a2.bar(LABEL[c].replace(" (proposed)", ""), mean(rs, "missed_steps"), color=COLOR[c], width=0.5)
    a2.set_ylabel("Missed control decisions\n(36 h outage scenario)")
    a2.tick_params(axis="x", labelsize=7)
    style(a2)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "fig_nodesim_latency.png"))
    plt.close(fig)
    print("figures written to", OUT)


if __name__ == "__main__":
    main()
