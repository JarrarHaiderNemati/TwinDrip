"""MQTT -> SQLite ingest with sequence-number de-duplication.

The device re-sends its offline backlog after reconnecting; (device, seq) is the
primary key, so duplicates are dropped and gaps (lost records) can be counted.

Usage: python ingest.py [--host localhost] [--db twindrip.db]
"""
import argparse
import json
import sqlite3
import time

import paho.mqtt.client as mqtt

SCHEMA = """
CREATE TABLE IF NOT EXISTS telemetry (
  device TEXT, seq INTEGER, t INTEGER, received REAL, mode INTEGER,
  est REAL, twin REAL, p1 REAL, p2 REAL, load REAL, vpd REAL, pulse REAL,
  a REAL, g REAL, f1 INTEGER, f2 INTEGER, fl INTEGER, alarms INTEGER, backlog INTEGER,
  PRIMARY KEY (device, seq)
);
CREATE TABLE IF NOT EXISTS online (device TEXT PRIMARY KEY, online INTEGER, changed REAL);
"""


def open_db(path):
    db = sqlite3.connect(path, check_same_thread=False)
    db.executescript(SCHEMA)
    return db


def store(db, topic, payload):
    """Store one message. Returns True if it was new."""
    parts = topic.split("/")
    if len(parts) != 3 or parts[0] != "twindrip":
        return False
    device, kind = parts[1], parts[2]
    if kind == "online":
        db.execute("INSERT OR REPLACE INTO online VALUES (?,?,?)",
                   (device, int(payload or b"0"), time.time()))
        db.commit()
        return True
    if kind != "telemetry":
        return False
    m = json.loads(payload)
    f = m.get("faults", [0, 0, 0])
    cur = db.execute(
        "INSERT OR IGNORE INTO telemetry VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)",
        (device, m["seq"], m["t"], time.time(), m["mode"], m["est"], m["twin"], m["p1"], m["p2"],
         m["load"], m["vpd"], m["pulse"], m["a"], m["g"], f[0], f[1], f[2], m["alarms"],
         m.get("backlog", 0)))
    db.commit()
    return cur.rowcount == 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--db", default="twindrip.db")
    args = ap.parse_args()
    db = open_db(args.db)

    def on_connect(c, *_):
        c.subscribe("twindrip/+/#", qos=1)
        print("ingest: subscribed")

    def on_message(c, userdata, msg):
        try:
            new = store(db, msg.topic, msg.payload)
            if not new:
                print("duplicate dropped:", msg.topic)
        except (ValueError, KeyError) as e:
            print("bad message:", e)

    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="twindrip-ingest")
    c.on_connect = on_connect
    c.on_message = on_message
    c.connect(args.host, args.port)
    c.loop_forever()


if __name__ == "__main__":
    main()
