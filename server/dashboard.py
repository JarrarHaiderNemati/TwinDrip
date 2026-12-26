"""Minimal web dashboard: live state, history chart, fault view, commands.

Usage: python dashboard.py [--db twindrip.db] [--mqtt localhost]  -> http://localhost:5000
"""
import argparse
import json
import time

import paho.mqtt.client as mqtt
from flask import Flask, jsonify, request, send_from_directory

from ingest import open_db

MODES = ["NORMAL", "DEGRADED", "TWIN_ONLY", "SAFE_STOP"]
FAULTS = {1: "RANGE", 2: "STUCK", 4: "DRIFT", 8: "OUTLIER"}
ALARMS = {1: "sensor fault", 2: "probe/load-cell conflict", 4: "running on twin",
          8: "reservoir empty", 16: "no flow", 32: "no response to water", 64: "volume cap",
          128: "safe stop"}

app = Flask(__name__, static_folder="static")
args = None
pub = None
last_ack = {}


def db():
    return open_db(args.db)


def names(bits, table):
    return [v for k, v in table.items() if bits & k] or ["ok"]


@app.route("/")
def index():
    return send_from_directory("static", "index.html")


@app.route("/api/history")
def history():
    device = request.args.get("device", "twindrip-01")
    n = min(int(request.args.get("n", 2880)), 20000)
    rows = db().execute(
        "SELECT seq,t,mode,est,twin,p1,p2,load,pulse,a,g,f1,f2,fl,alarms FROM telemetry "
        "WHERE device=? ORDER BY seq DESC LIMIT ?", (device, n)).fetchall()
    rows.reverse()
    keys = ["seq", "t", "mode", "est", "twin", "p1", "p2", "load", "pulse", "a", "g",
            "f1", "f2", "fl", "alarms"]
    return jsonify([dict(zip(keys, r)) for r in rows])


@app.route("/api/state")
def state():
    device = request.args.get("device", "twindrip-01")
    con = db()
    r = con.execute("SELECT seq,mode,est,twin,a,g,f1,f2,fl,alarms,received FROM telemetry "
                    "WHERE device=? ORDER BY seq DESC LIMIT 1", (device,)).fetchone()
    on = con.execute("SELECT online FROM online WHERE device=?", (device,)).fetchone()
    cnt = con.execute("SELECT COUNT(*), MIN(seq), MAX(seq) FROM telemetry WHERE device=?",
                      (device,)).fetchone()
    if not r:
        return jsonify({"empty": True})
    total, lo, hi = cnt
    return jsonify({
        "seq": r[0], "mode": MODES[r[1]], "estimate": r[2], "twin": r[3], "a": r[4], "g": r[5],
        "faults": {"Probe 1": names(r[6], FAULTS), "Probe 2": names(r[7], FAULTS),
                   "Load cell": names(r[8], FAULTS)},
        "alarms": names(r[9], ALARMS) if r[9] else [],
        "age_s": round(time.time() - r[10]),
        "online": bool(on and on[0]),
        "ack": last_ack.get(device),
        "records": total, "missing": (hi - lo + 1 - total) if total else 0,
    })


@app.route("/api/cmd", methods=["POST"])
def command():
    body = request.get_json(force=True)
    body["id"] = int(time.time() * 1000) % 2_000_000_000  # increasing, fits uint32
    body["expires"] = int(time.time()) + 60
    device = body.pop("device", "twindrip-01")
    pub.publish(f"twindrip/{device}/cmd", json.dumps(body), qos=1)
    return jsonify({"sent": body})


def on_ack(c, userdata, msg):
    try:
        last_ack[msg.topic.split("/")[1]] = json.loads(msg.payload)
    except ValueError:
        pass


def main():
    global args, pub
    ap = argparse.ArgumentParser()
    ap.add_argument("--db", default="twindrip.db")
    ap.add_argument("--mqtt", default="localhost")
    ap.add_argument("--port", type=int, default=5000)
    args = ap.parse_args()
    pub = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="twindrip-dashboard")
    pub.on_connect = lambda c, *_: c.subscribe("twindrip/+/ack", qos=1)
    pub.on_message = on_ack
    pub.connect(args.mqtt, 1883)
    pub.loop_start()
    app.run(host="0.0.0.0", port=args.port)


if __name__ == "__main__":
    main()
    
    
