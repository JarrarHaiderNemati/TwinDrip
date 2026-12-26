"""Discrete-event engine and network links for the TwinDrip node simulation.

Every device is a node; nodes only interact by sending Messages over Links.
A Link has a propagation/processing delay, random jitter, packet loss and
scheduled outages, so network effects (latency, loss, disconnection) are
part of every experiment.
"""
import heapq
import itertools
import random
from dataclasses import dataclass, field


def fmt_time(t):
    d, r = divmod(int(t), 86400)
    h, r = divmod(r, 3600)
    m, s = divmod(r, 60)
    return f"D{d} {h:02d}:{m:02d}:{s:02d}"


class Simulator:
    """Minimal discrete-event scheduler: (time, priority, counter) ordered queue."""

    def __init__(self, verbose=False):
        self.t = 0.0
        self._q = []
        self._n = itertools.count()
        self.verbose = verbose
        self.events = 0
        self.trace_until = -1.0  # print every message delivered before this time

    def at(self, t, fn, *args, prio=5):
        heapq.heappush(self._q, (t, prio, next(self._n), fn, args))

    def after(self, dt, fn, *args, prio=5):
        self.at(self.t + dt, fn, *args, prio=prio)

    def every(self, period, offset, fn, prio=5):
        def tick():
            fn()
            self.after(period, tick, prio=prio)
        self.at(offset, tick, prio=prio)

    def log(self, who, text):
        if self.verbose:
            print(f"[{fmt_time(self.t)}] {who:<9} {text}")

    def run(self, until):
        while self._q and self._q[0][0] <= until:
            self.t, _, _, fn, args = heapq.heappop(self._q)
            fn(*args)
            self.events += 1
        self.t = until


@dataclass
class Message:
    kind: str           # READING, PULSE, DELIVERED, TELEMETRY, ACK, SENSOR, CMD
    src: str
    dst: str
    payload: dict = field(default_factory=dict)
    created: float = 0.0  # time the data was produced (for end-to-end latency)
    sent: float = 0.0


class Link:
    """One-way link. Wired links: ~1 ms, lossless. Wi-Fi: ~25 ms + jitter, lossy, outages."""

    def __init__(self, sim, src, dst, base_ms, jitter_ms=0.0, loss=0.0, outages=(), seed=0,
                 name=None):
        self.sim, self.src, self.dst = sim, src, dst
        self.base, self.jitter, self.loss = base_ms / 1000, jitter_ms / 1000, loss
        self.outages = list(outages)
        self.rng = random.Random(seed)
        self.name = name or f"{src.name}->{dst.name}"
        self.sent = self.dropped = self.refused = 0

    def up(self, t=None):
        t = self.sim.t if t is None else t
        return not any(a <= t < b for a, b in self.outages)

    def send(self, msg: Message):
        """Returns False if there is no connection (caller keeps the data)."""
        if not self.up():
            self.refused += 1
            return False
        msg.sent = self.sim.t
        self.sent += 1
        if self.loss and self.rng.random() < self.loss:
            self.dropped += 1  # lost in transit; sender learns only via missing ACK
            return True
        delay = self.base + (self.rng.expovariate(1 / self.jitter) if self.jitter else 0.0)
        if self.sim.t < self.sim.trace_until:
            print(f"  [{fmt_time(self.sim.t)}+{delay*1000:6.1f} ms] {msg.src:>8} -> {msg.dst:<8} "
                  f"{msg.kind:<9} {short(msg.payload)}")
        self.sim.after(delay, self.dst.receive, msg, prio=3)
        return True


def short(p):
    out = []
    for k, v in p.items():
        if isinstance(v, float):
            out.append(f"{k}={v:.2f}")
        elif isinstance(v, (list, tuple)) and len(v) > 4:
            out.append(f"{k}=[{len(v)} items]")
        else:
            out.append(f"{k}={v}")
    return ", ".join(out)[:90]
