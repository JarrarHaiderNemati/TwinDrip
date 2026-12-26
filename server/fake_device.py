"""Publish telemetry as if it came from the ESP32 (dashboard demo without hardware).

Reads JSON lines from stdin - normally from sim/virtual_device, which runs the
real control core against the simulated planter - and publishes them to MQTT.
It also simulates a Wi-Fi outage (records buffered, then flushed in order) and
a duplicate resend, so the store-and-forward and de-duplication paths are exercised.

Usage: ../sim/virtual_device common_drift | python fake_device.py [--rate 40]

With --device it starts virtual_device itself and also obeys the dashboard
buttons (twindrip/<id>/cmd), with the firmware's replay and expiry checks:
       python fake_device.py --device common_drift 3 30
"""
import argparse
import json
import os
import queue
import subprocess
import sys
import time

import paho.mqtt.client as mqtt

ap = argparse.ArgumentParser()
ap.add_argument("--host", default="localhost")
ap.add_argument("--rate", type=float, default=40, help="records per real second")
ap.add_argument("--outage", default="1200:1320", help="seq range kept offline, e.g. 1200:1320")
ap.add_argument("--device", nargs=3, metavar=("SCENARIO", "ONSET_DAY", "DAYS"),
                help="run virtual_device interactively so dashboard commands work")
a = ap.parse_args()
o_lo, o_hi = (int(x) for x in a.outage.split(":"))

c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="twindrip-fake")
c.will_set("twindrip/twindrip-01/online", "0", retain=True)
commands, last_id = queue.Queue(), 0


def on_connect(c, *_):
    if a.device:
        c.subscribe("twindrip/twindrip-01/cmd", qos=1)


def on_message(c, userdata, msg):
    try:
        commands.put(json.loads(msg.payload))
    except ValueError:
        print("[fake] bad command ignored", flush=True)


def to_line(m):
    """Dashboard command -> one virtual_device input line (None = not accepted)."""
    global last_id
    if int(m.get("id", 0)) <= last_id or time.time() > m.get("expires", float("inf")):
        return None
    last_id = int(m["id"])
    cmd = m.get("cmd")
    if cmd == "clear_source":
        return f"clear {int(m.get('src', 0))}"
    if cmd == "set_band":
        return f"band {float(m.get('low') or 0)} {float(m.get('high') or 0)}"
    if cmd == "manual_pulse":
        return f"pulse {float(m.get('ml') or 0)}"
    return {"clear_latched": "latched", "recommission_load": "recommission"}.get(cmd)


def device_lines():
    """Step virtual_device one record at a time, passing on waiting commands."""
    exe = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sim", "virtual_device")
    p = subprocess.Popen([exe, *a.device, "1000", "interactive"], text=True,
                         stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    seq = 0
    while True:
        if not o_lo <= seq < o_hi:  # Wi-Fi down: commands wait, and may expire
            while not commands.empty():
                m = commands.get()
                try:
                    line = to_line(m)
                except (TypeError, ValueError):
                    line = None
                if line:
                    p.stdin.write(line + "\n")
                else:
                    ack(m.get("id"), "command ignored (expired, repeated or invalid)")
                    continue
                p.stdin.flush()
                ack(m["id"], json.loads(p.stdout.readline())["ack"])
        try:
            p.stdin.write("\n")
            p.stdin.flush()
        except BrokenPipeError:
            return
        line = p.stdout.readline()
        if not line:
            return
        yield line
        seq += 1


def ack(cmd_id, text):
    print("[fake] command:", text, flush=True)
    c.publish("twindrip/twindrip-01/ack", json.dumps({"id": cmd_id, "result": text}), qos=1)


c.on_connect, c.on_message = on_connect, on_message
c.connect(a.host, 1883)
c.loop_start()
c.publish("twindrip/twindrip-01/online", "1", retain=True)

backlog, sent = [], 0
for line in device_lines() if a.device else sys.stdin:
    m = json.loads(line)
    m.pop("truth", None)
    backlog.append(m)
    if o_lo <= m["seq"] < o_hi:  # Wi-Fi down: device keeps controlling, buffers records
        if m["seq"] == o_lo:
            c.publish("twindrip/twindrip-01/online", "0", retain=True)
            print(f"[fake] simulated outage from seq {o_lo}", flush=True)
        time.sleep(1 / a.rate)
        continue
    if m["seq"] == o_hi:
        c.publish("twindrip/twindrip-01/online", "1", retain=True)
        print(f"[fake] reconnected, uploading {len(backlog)} buffered records", flush=True)
    for b in backlog:
        b["backlog"] = len(backlog) - 1
        c.publish("twindrip/twindrip-01/telemetry", json.dumps(b), qos=1)
        sent += 1
    if m["seq"] == o_hi + 5:  # lost-ack resend -> server must drop it
        c.publish("twindrip/twindrip-01/telemetry", json.dumps(backlog[-1]), qos=1)
    backlog = []
    time.sleep(1 / a.rate)
time.sleep(1)
c.publish("twindrip/twindrip-01/online", "0", retain=True)
print("[fake] published", sent, "records", flush=True)
