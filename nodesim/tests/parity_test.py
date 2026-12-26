"""Parity test: the Python port must make the same decisions as the C++ firmware core.

Replays the exact inputs recorded from the C++ core (sim/parity_dump) through
nodesim/twindrip.py and compares mode, pulse, per-source faults and alarms at every
30 s step. The estimate is compared with a small tolerance (C++ uses float32).

Usage (from the project root): python nodesim/tests/parity_test.py
"""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "nodesim"))
from twindrip import Inputs, Params, TwinDripController  # noqa: E402

DUMP = os.path.join(ROOT, "sim", "parity_dump")


def run_case(fault, days=10, seed=1000):
    lines = subprocess.run([DUMP, fault, str(days), str(seed)], capture_output=True, text=True,
                           check=True).stdout.splitlines()
    c = TwinDripController(Params(), 0.0)
    steps = mism = 0
    max_est = 0.0
    first = None
    for ln in lines:
        a, b = ln.split("|")
        t, p1, p2, lg, lok, tc, rh, dl = a.split()
        mode, pulse, est, twin, f0, f1, f2, alarms = b.split()
        o = c.step(Inputs(float(t), (float(p1), float(p2)), float(lg), lok == "1",
                          float(tc), float(rh), True, float(dl)))
        exp = (int(mode), float(pulse), int(f0), int(f1), int(f2), int(alarms))
        got = (o.mode, round(o.pulse_ml, 1), *o.faults, o.alarms)
        steps += 1
        max_est = max(max_est, abs(o.estimate - float(est)))
        if exp != got:
            mism += 1
            first = first or (float(t) / 3600, exp, got)
    return steps, mism, max_est, first


if __name__ == "__main__":
    ok = True
    print(f"{'fault':12}{'steps':>8}{'mismatch':>10}{'max |est diff|':>16}")
    for fault in ["none", "disconnect", "stuck", "drift", "common", "allprobes", "total"]:
        steps, mism, max_est, first = run_case(fault)
        print(f"{fault:12}{steps:8d}{mism:10d}{max_est:16.4f}")
        if mism:
            ok = False
            print("   first mismatch at %.2f h: C++ %s vs Python %s" % first)
    print("PARITY OK" if ok else "PARITY FAILED")
    sys.exit(0 if ok else 1)
