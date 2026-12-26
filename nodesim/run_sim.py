"""Run ONE node simulation and print what happens.

Examples (from the nodesim/ folder):
  python run_sim.py --scenario common_drift --controller TWINDRIP
  python run_sim.py --scenario wifi_outage_36h --controller TWINDRIP@FOG
  python run_sim.py --trace 1        # print every message of the first control cycle
"""
import argparse

from engine import fmt_time
from scenarios import CONTROLLERS, DAY, SCENARIOS, build, run

ap = argparse.ArgumentParser(description="TwinDrip IoT node simulation")
ap.add_argument("--scenario", default="common_drift", choices=SCENARIOS)
ap.add_argument("--controller", default="TWINDRIP", choices=CONTROLLERS)
ap.add_argument("--seed", type=int, default=1)
ap.add_argument("--days", type=float, default=14)
ap.add_argument("--trace", type=int, default=0, help="print every message for the first N cycles")
a = ap.parse_args()

if a.trace:
    sim, planter, m, nodes = build(a.scenario, a.controller, a.seed)
    sim.trace_until = a.trace * 30 + 29
    print(f"Message trace, first {a.trace} control cycle(s) of 30 s:")
    sim.run(a.trace * 30 + 29)
    print()

print("=" * 78)
print(f" TwinDrip node simulation | scenario={a.scenario} | controller={a.controller} | seed={a.seed}")
print("=" * 78)
print(" Nodes: P1 P2 P3 (capacitive)  LOAD (load cell)  ENV (DHT22)  PUMP  ESP32 (edge)  FOG")
print(" Links: sensors/pump <-> ESP32 wired 1 ms | ESP32 <-> FOG Wi-Fi 25 ms + jitter, 1% loss")
f, outs = SCENARIOS[a.scenario]
print(f" Fault: {f.type} from {fmt_time(f.t0)} | extra Wi-Fi outages: "
      f"{[(fmt_time(x), fmt_time(y)) for x, y in outs] or 'none'} (+2 h drop on D3)")
print("-" * 78)
r = run(a.scenario, a.controller, a.seed, verbose=True, days=a.days)
print("-" * 78)
fa = "none" if r["first_alarm_h"] is None else f"{r['first_alarm_h']:.1f} h after fault onset"
rows = [
    ("Plant", f"in band {r['in_band_pct']:.1f}% | stress {r['stress_h']:.0f} h | waterlogged {r['wet_h']:.0f} h | water {r['water_L']:.1f} L"),
    ("Faults", f"first alarm: {fa} | false flags: {r['false_flags']}"),
    ("Modes", f"NORMAL {r['normal_h']:.0f} h, DEGRADED {r['degraded_h']:.0f} h, TWIN_ONLY {r['twin_only_h']:.0f} h, STOP {r['stop_h']:.0f} h"),
    ("Control", f"{r['control_steps']} decisions, {r['missed_steps']} missed | sensor->pump latency mean {r['act_lat_ms']:.0f} ms, p95 {r['act_lat_p95_ms']:.0f} ms"),
    ("Telemetry", f"{r['tel_stored']}/{r['tel_generated']} stored, {r['tel_dup']} duplicates dropped, {r['tel_overflow']} lost to buffer overflow"),
    ("Latency", f"sample->database median {r['tel_lat_median_s']*1000:.0f} ms, p99 {r['tel_lat_p99_s']:.1f} s, max {r['tel_lat_max_s']/3600:.2f} h (outage backlog)"),
    ("Sim", f"{r['events']:,} events processed"),
]
for k, v in rows:
    print(f" {k:<10} {v}")
