"""Control strategies that can be installed on the ESP32 (edge) or fog node.

Every strategy sees only sensor readings, never the true soil moisture.
  TIMER     fixed schedule                       (baseline 1)
  SINGLE    single-probe threshold controller    (baseline 2)
  VOTE3     3 identical probes, median + rules   (baseline 3 = our initial proposal)
  TWINDRIP  proposed technique (twindrip.py)
"""
from dataclasses import dataclass, field

from twindrip import (MODE_NORMAL, MODE_SAFE_STOP, A_SENSOR_FAULT, A_MODALITY_CONFLICT, Inputs,
                      Params, TwinDripController)


@dataclass
class Decision:
    pulse_ml: float = 0.0
    mode: int = MODE_NORMAL
    flagged: list = field(default_factory=lambda: [False, False, False])  # P1, P2, P3
    alarm: bool = False
    info: dict = field(default_factory=dict)


class Hysteresis:
    def __init__(self, low=45.0, high=60.0, soak=600.0, pulse=150.0):
        self.low, self.high, self.soak, self.pulse = low, high, soak, pulse
        self.irrigating, self.last = False, 0.0

    def decide(self, est, t, stop):
        if stop:
            self.irrigating = False
            return 0.0
        if not self.irrigating and est < self.low:
            self.irrigating = True
        if self.irrigating and est >= self.high:
            self.irrigating = False
        if self.irrigating and t - self.last >= self.soak:
            self.last = t
            return self.pulse
        return 0.0


class TimerStrategy:
    name = "TIMER"
    slots = (7.0, 7 + 10 / 60, 7 + 20 / 60, 7.5, 18.0, 18 + 10 / 60, 18 + 20 / 60, 18.5)

    def decide(self, t, r, delivered):
        h = (t % 86400) / 3600
        pulse = 150.0 if any(s <= h < s + 30 / 3600 for s in self.slots) else 0.0
        return Decision(pulse, info={"est": float("nan")})


class SingleStrategy:
    name = "SINGLE"

    def __init__(self):
        self.h = Hysteresis()

    def decide(self, t, r, delivered):
        return Decision(self.h.decide(r["p1"], t, False), info={"est": r["p1"]})  # trusts blindly


class Vote3Strategy:
    name = "VOTE3"

    def __init__(self):
        self.h = Hysteresis()
        self.bad = [False] * 3
        self.dis = [0] * 3
        self.hist = [[] for _ in range(3)]

    def decide(self, t, r, delivered):
        v = [r["p1"], r["p2"], r["p3"]]
        for i in range(3):
            if not -5 <= v[i] <= 105:
                self.bad[i] = True
            self.hist[i].append(v[i])
            if len(self.hist[i]) > 240:
                self.hist[i].pop(0)
        for i in range(3):  # outlier against two agreeing probes
            j, k = (i + 1) % 3, (i + 2) % 3
            if self.bad[i] or self.bad[j] or self.bad[k]:
                continue
            if abs(v[j] - v[k]) <= 8 and abs(v[i] - v[j]) > 8 and abs(v[i] - v[k]) > 8:
                self.dis[i] += 1
                if self.dis[i] >= 20:
                    self.bad[i] = True
            else:
                self.dis[i] = 0
        if len(self.hist[0]) == 240:  # stuck: flat for 2 h while the others moved
            for i in range(3):
                if self.bad[i]:
                    continue
                moved = sum(1 for j in range(3) if j != i and not self.bad[j]
                            and max(self.hist[j]) - min(self.hist[j]) > 3)
                if max(self.hist[i]) - min(self.hist[i]) < 0.05 and moved >= 2:
                    self.bad[i] = True
        ok = sorted(v[i] for i in range(3) if not self.bad[i])
        stop, est = True, float("nan")
        if len(ok) == 3:
            est, stop = ok[1], False
        elif len(ok) == 2 and abs(ok[0] - ok[1]) <= 8:
            est, stop = 0.5 * (ok[0] + ok[1]), False
        mode = MODE_SAFE_STOP if stop else (MODE_NORMAL if len(ok) == 3 else 1)
        return Decision(self.h.decide(est, t, stop), mode, list(self.bad), any(self.bad),
                        {"est": est})


class TwinDripStrategy:
    name = "TWINDRIP"

    def __init__(self, params=None):
        self.c = TwinDripController(params or Params(), 0.0)

    def decide(self, t, r, delivered):
        o = self.c.step(Inputs(t, (r["p1"], r["p2"]), r["load_g"], r["load_ok"], r["temp"],
                               r["rh"], True, delivered))
        alarm = bool(o.alarms & (A_SENSOR_FAULT | A_MODALITY_CONFLICT))
        return Decision(o.pulse_ml, o.mode, [o.faults[0] != 0, o.faults[1] != 0, False], alarm,
                        {"est": o.estimate, "twin": o.twin, "faults": o.faults, "alarms": o.alarms,
                         "a": self.c.twin.a, "g": self.c.twin.g})


STRATEGIES = {"TIMER": TimerStrategy, "SINGLE": SingleStrategy, "VOTE3": Vote3Strategy,
              "TWINDRIP": TwinDripStrategy}
