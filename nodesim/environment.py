"""The physical world: planter soil water, weather, and sensor physics with faults.

Port of sim/plant.h. Each sensor has its own random stream so that every
controller sees exactly the same weather, noise and faults (fair comparison).
"""
import math
import random
from dataclasses import dataclass

FT_NONE, FT_DISCONNECT, FT_STUCK, FT_DRIFT, FT_COMMON_DRIFT = "none", "disconnect", "stuck", "drift", "common_drift"
FT_ALL_PROBES_LOST, FT_TOTAL_LOSS = "all_probes_lost", "total_sensing_loss"


@dataclass
class FaultSpec:
    type: str = FT_NONE
    target: int = 0          # probe index for single-probe faults
    t0: float = 6 * 86400    # onset
    rate: float = 0.0        # drift [index points / hour]


class Planter:
    N_PROBES = 3

    def __init__(self, seed, fault: FaultSpec):
        self.fault = fault
        w = random.Random(seed)
        self.Tmean = [w.uniform(26, 34) for _ in range(40)]
        self.RHmean = [w.uniform(35, 60) for _ in range(40)]
        for d in (9, 10, 11):  # heatwave
            self.Tmean[d], self.RHmean[d] = 38.0, 25.0
        self.theta, self.surf = 55.0, 0.0
        self.a_true, self.g_true, self.wp, self.fc = 0.6, 0.03, 10.0, 80.0
        self.off = [-1.5, 1.0, 0.5]                 # spatial heterogeneity
        self.lag = [self.theta + o for o in self.off]
        self.rng = [random.Random(seed * 10 + i) for i in range(5)]
        self.stuck_val = None
        self.water_ml = 0.0

    # weather
    def temp(self, t):
        d, h = int(t // 86400), (t % 86400) / 3600
        return self.Tmean[d] + 6 * math.sin(2 * math.pi * (h - 9) / 24)

    def rh(self, t):
        d, h = int(t // 86400), (t % 86400) / 3600
        return min(95.0, max(10.0, self.RHmean[d] - 20 * math.sin(2 * math.pi * (h - 9) / 24)))

    @staticmethod
    def vpd(T, RH):
        return 0.6108 * math.exp(17.27 * T / (T + 237.3)) * (1 - RH / 100)

    # physics
    def add_water(self, ml):
        self.surf += ml
        self.water_ml += ml

    def step(self, t, dt):
        infil = self.surf * dt / 300.0
        self.surf -= infil
        s = min(1.0, max(0.0, (self.theta - self.wp) / (self.fc - self.wp)))
        growth = 1 + 0.25 * t / (14 * 86400)
        rate = self.a_true * growth * (self.vpd(self.temp(t), self.rh(t)) + 0.3) * s
        drain = 2.0 * (self.theta - self.fc) if self.theta > self.fc else 0.0
        self.theta = max(0.0, self.theta - (rate + drain) * dt / 3600 + self.g_true * infil)
        for i in range(self.N_PROBES):
            self.lag[i] += (self.theta + self.off[i] - self.lag[i]) * dt / 600.0

    # sensors
    def probe(self, i, t):
        v = self.lag[i] + self.rng[i].gauss(0, 0.4)
        f, active = self.fault, t >= self.fault.t0
        if f.type == FT_DISCONNECT and active and i == f.target:
            v = 130.0  # bias resistor pulls an open probe to the rail
        elif f.type in (FT_ALL_PROBES_LOST, FT_TOTAL_LOSS) and active:
            v = 130.0
        elif f.type == FT_STUCK and active and i == f.target:
            if self.stuck_val is None:
                self.stuck_val = v
            v = self.stuck_val
        elif f.type == FT_DRIFT and active and i == f.target:
            v += f.rate * (t - f.t0) / 3600
        elif f.type == FT_COMMON_DRIFT and active:
            v += f.rate * (t - f.t0) / 3600
        return v

    def load_grams(self, t):
        return 6000 + self.theta / self.g_true + self.surf + 2.0 * t / 86400 + self.rng[3].gauss(0, 2.0)

    def load_ok(self, t):
        return not (self.fault.type == FT_TOTAL_LOSS and t >= self.fault.t0)

    def probe_faulty(self, i, t):
        f = self.fault
        if t < f.t0:
            return False
        if f.type in (FT_DISCONNECT, FT_STUCK, FT_DRIFT):
            return i == f.target
        return f.type in (FT_COMMON_DRIFT, FT_ALL_PROBES_LOST, FT_TOTAL_LOSS)
