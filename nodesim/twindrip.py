"""TwinDrip control logic - Python port of firmware/lib/twindrip_core.

Line-for-line port of twin.cpp, health.cpp and controller.cpp, so the node
simulation runs the same decisions as the ESP32 firmware. tests/parity_test.py
checks this port against the compiled C++ core step by step.
"""
import math
from dataclasses import dataclass, field

SRC_P1, SRC_P2, SRC_LOAD, NSRC = 0, 1, 2, 3
MOD_CAPACITIVE, MOD_GRAVIMETRIC = 0, 1
MODALITY = (MOD_CAPACITIVE, MOD_CAPACITIVE, MOD_GRAVIMETRIC)

F_RANGE, F_STUCK, F_DRIFT, F_OUTLIER = 1, 2, 4, 8
FAULT_NAMES = {F_RANGE: "RANGE", F_STUCK: "STUCK", F_DRIFT: "DRIFT", F_OUTLIER: "OUTLIER"}

MODE_NORMAL, MODE_DEGRADED, MODE_TWIN_ONLY, MODE_SAFE_STOP = 0, 1, 2, 3
MODE_NAMES = ["NORMAL", "DEGRADED", "TWIN_ONLY", "SAFE_STOP"]

A_SENSOR_FAULT, A_MODALITY_CONFLICT, A_TWIN_ONLY = 1, 2, 4
A_RESERVOIR_EMPTY, A_NO_FLOW, A_NO_RESPONSE, A_VOLUME_CAP, A_SAFE_STOP = 8, 16, 32, 64, 128


def fault_names(bits):
    return "+".join(v for k, v in FAULT_NAMES.items() if bits & k) or "ok"


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


@dataclass
class Params:
    dt_s: float = 30.0
    band_low: float = 45.0
    band_high: float = 60.0
    theta_wp: float = 10.0
    theta_fc: float = 80.0
    pulse_ml: float = 150.0
    soak_s: float = 600.0
    max_ml_per_hour: float = 900.0
    agree_tol: float = 8.0
    disagree_persist: int = 20
    range_recover: int = 10
    window_s: float = 3600.0
    window_tol: float = 1.5
    cusum_k: float = 1.0
    cusum_h: float = 4.0
    stuck_min_expected: float = 1.5
    stuck_ratio: float = 0.3
    load_g_per_pt: float = 33.3
    twin_only_max_s: float = 72 * 3600.0
    twin_only_factor: float = 0.85
    twin_min_dry_updates: int = 12
    twin_min_gain_updates: int = 3
    e0_kpa: float = 0.3


# ----------------------------------------------------------------- twin ----
class SoilTwin:
    """Lumped soil-water balance used as a virtual sensor (see twin.h)."""

    def __init__(self, p: Params, theta0=50.0):
        self.p = p
        self.th = theta0
        self.surf = 0.0
        self.dry_total = 0.0
        self.a, self.g, self.P = 0.3, 0.02, 1.0  # deliberately wrong priors
        self.n_dry = self.n_gain = 0

    def feature(self, vpd, theta):
        s = clamp((theta - self.p.theta_wp) / (self.p.theta_fc - self.p.theta_wp), 0.0, 1.0)
        return (vpd + self.p.e0_kpa) * s

    def drying_rate_ph(self, vpd, theta):
        r = self.a * self.feature(vpd, theta)
        if theta > self.p.theta_fc:
            r += 2.0 * (theta - self.p.theta_fc)
        return r

    def step(self, dt, vpd, added_ml):
        self.surf += added_ml
        infil = self.surf * clamp(dt / 300.0, 0.0, 1.0)
        self.surf -= infil
        dry = self.drying_rate_ph(vpd, self.th) * dt / 3600.0
        self.dry_total += dry
        self.th = clamp(self.th - dry + self.g * infil, 0.0, 100.0)

    def anchor(self, theta):
        self.th = theta

    def learn_drying(self, y, x):  # scalar RLS, forgetting 0.98
        if x < 0.05:
            return
        lam = 0.98
        k = self.P * x / (lam + x * self.P * x)
        self.a = clamp(self.a + k * (y - self.a * x), 0.01, 5.0)
        self.P = min((self.P - k * x * self.P) / lam, 10.0)
        self.n_dry += 1

    def learn_gain(self, rise, ml):
        if ml < 1.0 or rise <= 0.0:
            return
        est = clamp(rise / ml, 0.001, 0.2)
        self.g = est if self.n_gain == 0 else 0.7 * self.g + 0.3 * est
        self.n_gain += 1

    def confident(self):
        return (self.n_dry >= self.p.twin_min_dry_updates and
                self.n_gain >= self.p.twin_min_gain_updates)


# --------------------------------------------------------------- health ----
@dataclass
class SourceState:
    v: float = 0.0
    in_range: bool = False
    faults: int = 0
    good_run: int = 0
    disagree_run: int = 0
    stuck_strikes: int = 0
    win_start: float = 0.0
    pulse_start: float = 0.0
    win_valid: bool = False
    pulse_valid: bool = False
    cus_pos: float = 0.0
    cus_neg: float = 0.0
    last_residual: float = 0.0


class HealthMonitor:
    """RANGE, OUTLIER, active-pulse STUCK and cross-modality CUSUM DRIFT checks."""

    def __init__(self, p: Params):
        self.p = p
        self.s = [SourceState() for _ in range(NSRC)]
        self.win_twin = self.pulse_twin = 0.0
        self.modality_run = 0
        self.modality_conflict = False
        self.pair_conflict = False

    def usable(self, i):
        return self.s[i].in_range and self.s[i].faults == 0

    def clear(self, i):
        self.s[i] = SourceState()

    def observe(self, v, in_range, twin, twin_conf):
        p = self.p
        for i in range(NSRC):
            s = self.s[i]
            s.v, s.in_range = v[i], in_range[i]
            if not in_range[i]:
                s.faults |= F_RANGE
                s.good_run = 0
                s.win_valid = s.pulse_valid = False
            elif s.faults & F_RANGE:
                s.good_run += 1
                if s.good_run >= p.range_recover:
                    s.faults &= ~F_RANGE
        u = [i for i in range(NSRC) if self.usable(i)]
        tol = p.agree_tol
        self.pair_conflict = False
        if len(u) == 3:
            load_odd = False
            for a in range(3):
                i, j, k = u[a], u[(a + 1) % 3], u[(a + 2) % 3]
                others_agree = abs(self.s[j].v - self.s[k].v) <= tol
                i_away = abs(self.s[i].v - self.s[j].v) > tol and abs(self.s[i].v - self.s[k].v) > tol
                if others_agree and i_away:
                    if i == SRC_LOAD:  # two probes vs load cell: ambiguous common mode
                        load_odd = True
                        self.s[i].disagree_run = 0
                    else:
                        self.s[i].disagree_run += 1
                        if self.s[i].disagree_run >= p.disagree_persist:
                            self.s[i].faults |= F_OUTLIER
                else:
                    self.s[i].disagree_run = 0
            self.modality_run = self.modality_run + 1 if load_odd else 0
            self.modality_conflict = self.modality_run >= p.disagree_persist
        elif len(u) == 2:
            self.modality_run = 0
            self.modality_conflict = False
            i, j = u
            if abs(self.s[i].v - self.s[j].v) > tol:
                if twin_conf:
                    bad = i if abs(self.s[i].v - twin) > abs(self.s[j].v - twin) else j
                    good = j if bad == i else i
                    self.s[good].disagree_run = 0
                    self.s[bad].disagree_run += 1
                    if self.s[bad].disagree_run >= p.disagree_persist:
                        self.s[bad].faults |= F_OUTLIER
                else:
                    self.pair_conflict = True
            else:
                self.s[i].disagree_run = self.s[j].disagree_run = 0
        else:
            self.modality_run = 0
            self.modality_conflict = False

    def window_start(self, twin):
        self.win_twin = twin
        for i in range(NSRC):
            self.s[i].win_start = self.s[i].v
            self.s[i].win_valid = self.usable(i)

    def _other_modality_ref(self, i):
        best = None
        for j in range(NSRC):
            if j == i or not self.usable(j) or not self.s[j].win_valid or MODALITY[j] == MODALITY[i]:
                continue
            r = self.s[j].last_residual
            if abs(r) <= self.p.window_tol and (best is None or abs(r) < abs(best)):
                best = r
        return best

    def window_end(self, twin):
        d_twin = twin - self.win_twin
        all_ok, compared = True, 0
        for i in range(NSRC):
            s = self.s[i]
            if not self.usable(i) or not s.win_valid:
                continue
            s.last_residual = (s.v - s.win_start) - d_twin
            if abs(s.last_residual) > self.p.window_tol:
                all_ok = False
            compared += 1
        for i in range(NSRC):
            s = self.s[i]
            if not self.usable(i) or not s.win_valid:
                continue
            ref, x = self._other_modality_ref(i), 0.0
            if ref is not None and abs(s.last_residual) > abs(ref):
                x = s.last_residual - ref
            s.cus_pos = max(0.0, s.cus_pos + x - self.p.cusum_k)
            s.cus_neg = max(0.0, s.cus_neg - x - self.p.cusum_k)
            if s.cus_pos > self.p.cusum_h or s.cus_neg > self.p.cusum_h:
                s.faults |= F_DRIFT
        return compared >= 2 and all_ok

    def pulse_start(self, twin):
        self.pulse_twin = twin
        for i in range(NSRC):
            self.s[i].pulse_start = self.s[i].v
            self.s[i].pulse_valid = self.usable(i)

    def pulse_end(self, twin):
        expected = twin - self.pulse_twin
        responded = [False] * NSRC
        for i in range(NSRC):
            if self.usable(i) and self.s[i].pulse_valid:
                responded[i] = (self.s[i].v - self.s[i].pulse_start) >= self.p.stuck_ratio * expected
        any_resp = any(responded)
        if expected < self.p.stuck_min_expected:
            return True
        for i in range(NSRC):
            s = self.s[i]
            if not self.usable(i) or not s.pulse_valid:
                continue
            if responded[i]:
                s.stuck_strikes = 0
                continue
            for j in range(NSRC):
                if responded[j] and MODALITY[j] != MODALITY[i]:
                    s.stuck_strikes += 1
                    if s.stuck_strikes >= 3:
                        s.faults |= F_STUCK
                    break
        return any_resp


# ----------------------------------------------------------- controller ----
@dataclass
class Inputs:
    t_s: float
    probe: tuple
    load_g: float
    load_ok: bool
    temp_c: float
    rh_pct: float
    env_ok: bool = True
    delivered_ml: float = 0.0
    no_flow: bool = False
    reservoir_ok: bool = True


@dataclass
class Outputs:
    pulse_ml: float = 0.0
    mode: int = MODE_SAFE_STOP
    estimate: float = 0.0
    twin: float = 0.0
    src: list = field(default_factory=lambda: [0.0] * NSRC)
    faults: list = field(default_factory=lambda: [0] * NSRC)
    alarms: int = 0
    vpd_kpa: float = 0.0


def vpd_kpa(t, rh):
    es = 0.6108 * math.exp(17.27 * t / (t + 237.3))
    return max(0.0, es * (1 - rh / 100))


def in_band(v):
    return v == v and -5.0 <= v <= 105.0


class TwinDripController:
    """Fusion + degradation ladder + pulse/soak irrigation (see controller.h)."""

    def __init__(self, p: Params = None, t0=0.0):
        self.p = p or Params()
        self.twin = SoilTwin(self.p, 50.0)
        self.health = HealthMonitor(self.p)
        self.mode = MODE_SAFE_STOP
        self.v = [0.0] * NSRC
        self.in_range = [False] * NSRC
        self.twin_init = self.load_ref_set = False
        self.load_ref_theta = self.load_ref_g = 0.0
        self.last_vpd = 1.5
        self.t = t0
        self.last_pulse_t = t0  # conservative cooldown after boot
        self.win_start_t = t0
        self.win_fused_start = self.win_x = self.win_ml = 0.0
        self.win_n = 0
        self.irrigating = False
        self.pulse_pending = False
        self.pulse_load = self.pulse_dry = self.pulse_ml = 0.0
        self.ml_hist = [0.0] * 120
        self.ml_idx = 0
        self.no_flow_latched = self.no_response = False
        self.reservoir_ok = True
        self.twin_only_since = -1.0

    def clear_source(self, i):
        self.health.clear(i)

    def clear_latched(self):
        self.no_flow_latched = False
        self.twin_only_since = -1.0

    def _fuse(self, out):
        h, p = self.health, self.p
        u = [i for i in range(NSRC) if h.usable(i)]
        caps = [self.v[i] for i in u if MODALITY[i] == MOD_CAPACITIVE]
        if any(h.s[i].faults for i in range(NSRC)):
            out.alarms |= A_SENSOR_FAULT
        est = self.twin.th
        n = len(u)
        if n >= 2 and h.modality_conflict:
            cap = sum(caps) / len(caps)
            est = min(cap, self.v[SRC_LOAD])
            m = MODE_DEGRADED
            out.alarms |= A_MODALITY_CONFLICT
        elif n == 3:
            est = sorted(self.v)[1]
            m = MODE_NORMAL
        elif n == 2 and not h.pair_conflict:
            est = 0.5 * (self.v[u[0]] + self.v[u[1]])
            m = MODE_NORMAL
        elif n == 1 and self.twin.confident() and abs(self.v[u[0]] - self.twin.th) <= 2 * p.agree_tol:
            est = self.v[u[0]]
            m = MODE_DEGRADED
        elif self.twin.confident():
            m = MODE_TWIN_ONLY
        else:
            m = MODE_SAFE_STOP
        if m == MODE_TWIN_ONLY:
            if self.twin_only_since < 0:
                self.twin_only_since = self.t
            out.alarms |= A_TWIN_ONLY
            if self.t - self.twin_only_since > p.twin_only_max_s:
                m = MODE_SAFE_STOP
        elif m != MODE_SAFE_STOP:
            self.twin_only_since = -1.0
        if not self.reservoir_ok:
            m = MODE_SAFE_STOP
            out.alarms |= A_RESERVOIR_EMPTY
        if self.no_flow_latched:
            m = MODE_SAFE_STOP
            out.alarms |= A_NO_FLOW
        if m == MODE_SAFE_STOP:
            out.alarms |= A_SAFE_STOP
        self.mode = m
        return est

    def step(self, inp: Inputs) -> Outputs:
        p, h, tw = self.p, self.health, self.twin
        out = Outputs()
        self.t = inp.t_s
        self.reservoir_ok = inp.reservoir_ok
        vp = vpd_kpa(inp.temp_c, inp.rh_pct) if inp.env_ok else self.last_vpd
        self.last_vpd = vp

        for i in range(2):
            self.v[i] = inp.probe[i]
            self.in_range[i] = in_band(inp.probe[i])
        if (not self.load_ref_set and inp.load_ok and self.in_range[0] and self.in_range[1]
                and abs(self.v[0] - self.v[1]) <= p.agree_tol):
            self.load_ref_theta = 0.5 * (self.v[0] + self.v[1])
            self.load_ref_g = inp.load_g
            self.load_ref_set = True
        self.v[SRC_LOAD] = (self.load_ref_theta + (inp.load_g - self.load_ref_g) / p.load_g_per_pt
                            if self.load_ref_set else 0.0)
        self.in_range[SRC_LOAD] = self.load_ref_set and inp.load_ok and in_band(self.v[SRC_LOAD])

        tw.step(p.dt_s, vp, inp.delivered_ml)
        self.ml_hist[self.ml_idx] = inp.delivered_ml
        self.ml_idx = (self.ml_idx + 1) % 120
        if inp.no_flow:
            self.no_flow_latched = True

        h.observe(self.v, self.in_range, tw.th, tw.confident())
        est = self._fuse(out)
        sensed = self.mode in (MODE_NORMAL, MODE_DEGRADED)

        if not self.twin_init and sensed:
            tw.anchor(est)
            self.twin_init = True
            self.win_start_t = self.t
            self.win_fused_start = est
            h.window_start(tw.th)

        # active pulse test
        if self.pulse_pending:
            self.pulse_ml += inp.delivered_ml
        if self.pulse_pending and self.t - self.last_pulse_t >= p.soak_s:
            self.pulse_pending = False
            if sensed:
                any_resp = h.pulse_end(tw.th)
                self.no_response = (not any_resp) and self.pulse_ml > 0
                out.alarms = 0
                est = self._fuse(out)
                if any_resp and h.usable(SRC_LOAD) and self.pulse_ml > 0:
                    rise = (self.v[SRC_LOAD] - self.pulse_load) + (tw.dry_total - self.pulse_dry)
                    tw.learn_gain(rise, self.pulse_ml)
        if self.no_response:
            out.alarms |= A_NO_RESPONSE

        # twin residual window
        self.win_x += tw.feature(vp, est)
        self.win_n += 1
        self.win_ml += inp.delivered_ml
        if (self.twin_init and self.t - self.win_start_t >= p.window_s
                and self.t - self.last_pulse_t >= 2 * p.soak_s and not self.pulse_pending):
            consistent = h.window_end(tw.th)
            out.alarms = 0
            est = self._fuse(out)
            if self.mode == MODE_NORMAL and consistent and self.win_ml == 0 and self.win_n > 0:
                hours = (self.t - self.win_start_t) / 3600.0
                tw.learn_drying(-(est - self.win_fused_start) / hours, self.win_x / self.win_n)
            if self.mode in (MODE_NORMAL, MODE_DEGRADED):
                tw.anchor(est)
            self.win_start_t = self.t
            self.win_fused_start = est
            self.win_x = self.win_ml = 0.0
            self.win_n = 0
            h.window_start(tw.th)
        if self.mode == MODE_TWIN_ONLY:
            est = tw.th

        # irrigation decision
        if self.mode == MODE_SAFE_STOP:
            self.irrigating = False
        else:
            if not self.irrigating and est < p.band_low:
                self.irrigating = True
            if self.irrigating and est >= p.band_high:
                self.irrigating = False
            vol = p.pulse_ml * (p.twin_only_factor if self.mode == MODE_TWIN_ONLY else 1.0)
            steps = min(int(3600 / p.dt_s), 120)
            hour_ml = sum(self.ml_hist[(self.ml_idx - k) % 120] for k in range(1, steps + 1))
            if self.irrigating and self.t - self.last_pulse_t >= p.soak_s:
                if hour_ml + vol <= p.max_ml_per_hour:
                    out.pulse_ml = vol
                    self.last_pulse_t = self.t
                    if sensed:
                        h.pulse_start(tw.th)
                        self.pulse_pending = True
                        self.pulse_dry = tw.dry_total
                        self.pulse_load = self.v[SRC_LOAD]
                        self.pulse_ml = 0.0
                else:
                    out.alarms |= A_VOLUME_CAP

        out.mode = self.mode
        out.estimate = est
        out.twin = tw.th
        out.vpd_kpa = vp
        out.src = list(self.v)
        out.faults = [h.s[i].faults for i in range(NSRC)]
        return out
