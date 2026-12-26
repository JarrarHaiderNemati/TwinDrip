"""IoT nodes of the TwinDrip system. Nodes only talk through Messages on Links.

  ProbeNode x3, LoadCellNode, EnvNode  -> sample every 30 s, send READING to the ESP32
  PumpNode                             <- PULSE, -> DELIVERED (flow-metered volume)
  Esp32Node (edge)                     runs the control strategy locally ("edge" placement)
                                       or forwards SENSOR data and obeys CMDs ("fog" placement)
  FogNode (gateway/laptop)             MQTT broker + database: stores TELEMETRY, de-duplicates
                                       by sequence number, ACKs; in fog placement it also runs
                                       the control strategy
"""
import math
from collections import OrderedDict

from engine import Message
from twindrip import MODE_NAMES, fault_names

PERIOD = 30.0          # sensing / control period [s]
PUMP_ML_S = 10.0       # pump flow rate
LOG_CAPACITY = 720     # ESP32 RAM backlog (6 h) - same as firmware/config.h
RESEND_S = 10.0        # QoS-1 style resend if no ACK
BURST = 40             # max telemetry messages per control tick (rate limit)
CMD_EXPIRY_S = 60.0    # firmware rejects commands older than this


class Metrics:
    def __init__(self, fault_t0):
        self.t0 = fault_t0
        self.n = self.in_band = 0
        self.stress_h = self.wet_h = 0.0
        self.mode_h = [0.0] * 4
        self.control_steps = self.missed_steps = 0
        self.first_alarm = None
        self.detect = None
        self.false_flags = 0
        self.ever_flagged = [False] * 3
        self.actuation_lat = []      # sensor sample -> pump start [s]
        self.telemetry_lat = []      # sample -> stored at fog [s]
        self.generated = self.stored = self.duplicates = self.overflow = 0
        self.max_backlog = 0
        self.cmd_expired = 0
        self.trace = []              # (t, true theta) every 5 min, for plots


class Node:
    def __init__(self, sim, name):
        self.sim, self.name, self.links = sim, name, {}

    def connect(self, link):
        self.links[link.dst.name] = link

    def send(self, dst, kind, payload=None, created=None):
        m = Message(kind, self.name, dst, payload or {}, self.sim.t if created is None else created)
        return self.links[dst].send(m)

    def receive(self, msg):
        pass


class SensorNode(Node):
    """Capacitive probe, load cell or DHT22. Samples on its own clock."""

    def __init__(self, sim, name, planter, kind, idx=0):
        super().__init__(sim, name)
        self.planter, self.kind, self.idx = planter, kind, idx
        sim.every(PERIOD, 0.010, self.sample, prio=2)

    def sample(self):
        t, p = self.sim.t, self.planter
        if self.kind == "probe":
            payload = {"value": p.probe(self.idx, t)}
        elif self.kind == "load":
            payload = {"grams": p.load_grams(t) if p.load_ok(t) else 0.0, "ok": p.load_ok(t)}
        else:
            payload = {"temp": p.temp(t), "rh": p.rh(t)}
        self.send("ESP32", "READING", payload)


class PumpNode(Node):
    def __init__(self, sim, planter, metrics):
        super().__init__(sim, "PUMP")
        self.planter, self.m, self.busy = planter, metrics, False

    def receive(self, msg):
        if msg.kind != "PULSE" or self.busy:
            return
        ml = msg.payload["ml"]
        self.busy = True
        self.m.actuation_lat.append(self.sim.t - msg.created)
        self.sim.after(ml / PUMP_ML_S, self._done, ml)

    def _done(self, ml):
        self.busy = False
        self.planter.add_water(ml)
        self.send("ESP32", "DELIVERED", {"ml": ml})


class ControlHost:
    """Shared bookkeeping for whichever node runs the strategy (ESP32 or fog)."""

    def run_strategy(self, t, readings, delivered):
        d = self.strategy.decide(t, readings, delivered)
        m = self.m
        m.control_steps += 1
        m.mode_h[d.mode] += PERIOD / 3600
        if d.alarm and m.first_alarm is None:
            m.first_alarm = t - m.t0
        for i in range(3):
            if d.flagged[i] and not m.ever_flagged[i]:
                m.ever_flagged[i] = True
                if self.planter.probe_faulty(i, t):
                    m.detect = m.detect if m.detect is not None else t - m.t0
                else:
                    m.false_flags += 1
        if d.mode != self.last_mode:
            self.sim.log(self.name, f"mode {MODE_NAMES[self.last_mode]} -> {MODE_NAMES[d.mode]}")
            self.last_mode = d.mode
        f = d.info.get("faults")
        if f is not None and f != self.last_faults:
            self.sim.log(self.name, "sensor health: P1=%s P2=%s LOAD=%s" %
                         tuple(fault_names(x) for x in f))
            self.last_faults = list(f)
        return d


class Esp32Node(Node, ControlHost):
    def __init__(self, sim, planter, strategy, metrics, placement="edge"):
        Node.__init__(self, sim, "ESP32")
        self.planter, self.strategy, self.m, self.placement = planter, strategy, metrics, placement
        self.r = {"p1": 0.0, "p2": 0.0, "p3": 0.0, "load_g": 0.0, "load_ok": False,
                  "temp": 30.0, "rh": 50.0}
        self.sample_t = 0.0
        self.delivered = 0.0
        self.seq = 0
        self.backlog = OrderedDict()   # seq -> record (unacknowledged telemetry)
        self.inflight = {}             # seq -> last send time
        self.last_mode, self.last_faults = 0, None
        self.wifi_was_up = True
        sim.every(PERIOD, 0.050, self.tick, prio=5)

    def receive(self, msg):
        k, p = msg.kind, msg.payload
        if k == "READING":
            self.sample_t = msg.created
            if msg.src.startswith("P"):
                self.r["p" + msg.src[1]] = p["value"]
            elif msg.src == "LOAD":
                self.r["load_g"], self.r["load_ok"] = p["grams"], p["ok"]
            else:
                self.r["temp"], self.r["rh"] = p["temp"], p["rh"]
        elif k == "DELIVERED":
            self.delivered += p["ml"]
        elif k == "ACK":
            self.backlog.pop(p["seq"], None)
            self.inflight.pop(p["seq"], None)
        elif k == "CMD":  # fog placement only
            age = self.sim.t - msg.created
            if age > CMD_EXPIRY_S:
                self.m.cmd_expired += 1
                self.sim.log(self.name, f"rejected expired CMD (age {age:.0f} s)")
            else:
                self.send("PUMP", "PULSE", {"ml": p["ml"]}, created=msg.payload["sample_t"])

    def tick(self):
        t = self.sim.t
        delivered, self.delivered = self.delivered, 0.0
        wifi = self.links["FOG"]
        if wifi.up() != self.wifi_was_up:
            self.wifi_was_up = wifi.up()
            self.sim.log(self.name, "Wi-Fi " + ("restored, %d records buffered" % len(self.backlog)
                                                 if self.wifi_was_up else "LOST - control continues locally"
                                                 if self.placement == "edge" else "LOST - waiting for fog"))
        if self.placement == "edge":
            d = self.run_strategy(round(t), dict(self.r), delivered)
            if d.pulse_ml > 0:
                self.send("PUMP", "PULSE", {"ml": d.pulse_ml}, created=self.sample_t)
            self._log_record(t, d)
            self._publish()
        else:
            ok = self.send("FOG", "SENSOR", {**self.r, "delivered": delivered,
                                             "step_t": round(t)}, created=self.sample_t)
            if not ok:
                self.m.missed_steps += 1

    def _log_record(self, t, d):
        self.seq += 1
        self.m.generated += 1
        if len(self.backlog) >= LOG_CAPACITY:  # RAM full: oldest record is overwritten
            old, _ = self.backlog.popitem(last=False)
            self.inflight.pop(old, None)
            self.m.overflow += 1
        self.backlog[self.seq] = {"seq": self.seq, "sample_t": self.sample_t, "mode": d.mode,
                                  "est": d.info.get("est", math.nan), "pulse": d.pulse_ml}
        self.m.max_backlog = max(self.m.max_backlog, len(self.backlog))

    def _publish(self):
        if not self.links["FOG"].up():
            return
        sent = 0
        for seq, rec in self.backlog.items():
            if sent >= BURST:
                break
            last = self.inflight.get(seq)
            if last is not None and self.sim.t - last < RESEND_S:
                continue
            if self.send("FOG", "TELEMETRY", rec, created=rec["sample_t"]):
                self.inflight[seq] = self.sim.t
                sent += 1


class FogNode(Node, ControlHost):
    def __init__(self, sim, planter, metrics, strategy=None):
        Node.__init__(self, sim, "FOG")
        self.planter, self.m, self.strategy = planter, metrics, strategy
        self.store = {}
        self.last_mode, self.last_faults = 0, None

    def receive(self, msg):
        if msg.kind == "TELEMETRY":
            seq = msg.payload["seq"]
            if seq in self.store:
                self.m.duplicates += 1
            else:
                self.store[seq] = msg.payload
                self.m.stored += 1
                self.m.telemetry_lat.append(self.sim.t - msg.created)
            self.send("ESP32", "ACK", {"seq": seq})  # may itself be lost -> resend -> duplicate
        elif msg.kind == "SENSOR":  # fog placement: decide here, command back
            p = msg.payload
            self.m.generated += 1
            self.m.stored += 1
            self.m.telemetry_lat.append(self.sim.t - msg.created)
            d = self.run_strategy(p["step_t"], p, p["delivered"])
            if d.pulse_ml > 0:
                self.send("ESP32", "CMD", {"ml": d.pulse_ml, "sample_t": msg.created},
                          created=self.sim.t)


class PlantMonitor:
    """Ground truth bookkeeping (not a network node: nobody can read the truth)."""

    def __init__(self, sim, planter, metrics):
        self.sim, self.p, self.m = sim, planter, metrics
        sim.every(PERIOD, 0.0, self.tick, prio=0)

    def tick(self):
        t = self.sim.t
        self.p.step(t, PERIOD)
        if int(t) % 300 == 0:
            self.m.trace.append((t, self.p.theta))
        if t >= 86400:
            th = self.p.theta
            self.m.n += 1
            self.m.in_band += 40 <= th <= 65
            self.m.stress_h += (th < 35) * PERIOD / 3600
            self.m.wet_h += (th > 72) * PERIOD / 3600
