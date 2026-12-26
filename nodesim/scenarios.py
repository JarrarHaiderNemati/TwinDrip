"""Topology construction, scenarios and one simulation run."""
import statistics

from engine import Link, Simulator
from environment import (FT_ALL_PROBES_LOST, FT_COMMON_DRIFT, FT_DISCONNECT, FT_DRIFT, FT_NONE,
                         FT_STUCK, FT_TOTAL_LOSS, FaultSpec, Planter)
from nodes import Esp32Node, FogNode, Metrics, PlantMonitor, PumpNode, SensorNode
from strategies import STRATEGIES

DAY = 86400.0
DAYS = 14
FAULT_DAY = 6
BASE_OUTAGE = (3 * DAY + 10 * 3600, 3 * DAY + 12 * 3600)  # every run: 2 h Wi-Fi drop on day 3

# name -> (fault spec, extra Wi-Fi outages)
SCENARIOS = {
    "healthy": (FaultSpec(FT_NONE), []),
    "disconnect_P1": (FaultSpec(FT_DISCONNECT, 0, FAULT_DAY * DAY), []),
    "stuck_P1": (FaultSpec(FT_STUCK, 0, FAULT_DAY * DAY), []),
    "drift_P1": (FaultSpec(FT_DRIFT, 0, FAULT_DAY * DAY, 1.5), []),
    "common_drift": (FaultSpec(FT_COMMON_DRIFT, 0, FAULT_DAY * DAY, 1.5), []),
    "all_probes_lost": (FaultSpec(FT_ALL_PROBES_LOST, 0, FAULT_DAY * DAY), []),
    "total_sensing_loss": (FaultSpec(FT_TOTAL_LOSS, 0, FAULT_DAY * DAY), []),
    "wifi_outage_36h": (FaultSpec(FT_NONE, 0, FAULT_DAY * DAY), [(FAULT_DAY * DAY, FAULT_DAY * DAY + 36 * 3600)]),
}

# controller name -> (strategy, placement)
CONTROLLERS = {
    "TIMER": ("TIMER", "edge"),
    "SINGLE": ("SINGLE", "edge"),
    "VOTE3": ("VOTE3", "edge"),
    "TWINDRIP": ("TWINDRIP", "edge"),
    "TWINDRIP@FOG": ("TWINDRIP", "fog"),
}


def build(scenario, controller, seed, verbose=False, wifi_loss=0.01):
    fault, outages = SCENARIOS[scenario]
    strat_name, placement = CONTROLLERS[controller]
    sim = Simulator(verbose)
    planter = Planter(seed, fault)
    m = Metrics(fault.t0)
    strategy = STRATEGIES[strat_name]()
    PlantMonitor(sim, planter, m)
    sensors = [SensorNode(sim, "P1", planter, "probe", 0), SensorNode(sim, "P2", planter, "probe", 1),
               SensorNode(sim, "P3", planter, "probe", 2), SensorNode(sim, "LOAD", planter, "load"),
               SensorNode(sim, "ENV", planter, "env")]
    pump = PumpNode(sim, planter, m)
    esp = Esp32Node(sim, planter, strategy if placement == "edge" else None, m, placement)
    fog = FogNode(sim, planter, m, strategy if placement == "fog" else None)
    for s in sensors:  # wired: ~1 ms, lossless
        s.connect(Link(sim, s, esp, 1.0))
    esp.connect(Link(sim, esp, pump, 1.0))
    pump.connect(Link(sim, pump, esp, 1.0))
    all_out = [BASE_OUTAGE] + outages
    esp.connect(Link(sim, esp, fog, 25.0, 10.0, wifi_loss, all_out, seed=seed * 7 + 1))
    fog.connect(Link(sim, fog, esp, 25.0, 10.0, wifi_loss, all_out, seed=seed * 7 + 2))
    return sim, planter, m, {"esp": esp, "fog": fog, "pump": pump, "sensors": sensors}


def pct(xs, q):
    if not xs:
        return float("nan")
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(q / 100 * len(xs)))]


def run(scenario, controller, seed=1, verbose=False, days=DAYS):
    sim, planter, m, nodes = build(scenario, controller, seed, verbose)
    sim.run(days * DAY)
    lat = m.telemetry_lat
    return {
        "scenario": scenario, "controller": controller, "seed": seed,
        "water_L": planter.water_ml / 1000,
        "in_band_pct": 100.0 * m.in_band / max(1, m.n),
        "stress_h": m.stress_h, "wet_h": m.wet_h,
        "first_alarm_h": None if m.first_alarm is None else m.first_alarm / 3600,
        "detect_h": None if m.detect is None else m.detect / 3600,
        "false_flags": m.false_flags,
        "normal_h": m.mode_h[0], "degraded_h": m.mode_h[1], "twin_only_h": m.mode_h[2],
        "stop_h": m.mode_h[3],
        "control_steps": m.control_steps,
        "missed_steps": int(round(days * DAY / 30)) - m.control_steps,  # lost/refused SENSOR msgs (fog)
        "act_lat_ms": 1000 * statistics.mean(m.actuation_lat) if m.actuation_lat else float("nan"),
        "act_lat_p95_ms": 1000 * pct(m.actuation_lat, 95),
        "tel_generated": m.generated, "tel_stored": m.stored, "tel_dup": m.duplicates,
        "tel_overflow": m.overflow, "max_backlog": m.max_backlog,
        "tel_lat_median_s": pct(lat, 50), "tel_lat_p99_s": pct(lat, 99),
        "tel_lat_max_s": max(lat) if lat else float("nan"),
        "cmd_expired": m.cmd_expired, "events": sim.events,
        "trace": m.trace,
    }
