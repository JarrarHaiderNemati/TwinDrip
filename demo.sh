#!/bin/bash
# One-command TwinDrip demo: starts the broker, database, dashboard and the
# simulated plant, with a fresh (empty) database every time. Ctrl+C stops it all.
#
#   ./demo.sh                     # default: both probes drift (common_drift)
#   ./demo.sh stuck_P1            # other faults: healthy disconnect_P1 stuck_P1
#                                 #   drift_P1 all_probes_lost total_sensing_loss
#   ./demo.sh common_drift 100    # second number = speed (200 = fault caught after ~1 min)

SCENARIO=${1:-common_drift}
RATE=${2:-40}
cd "$(dirname "$0")"
ROOT=$(pwd)
# Prefer the copy outside Documents: iCloud offloads .venv and makes it very slow.
PY="$HOME/.twindrip-env/bin/python"
[ -x "$PY" ] || PY="$ROOT/.venv/bin/python"
DB="$ROOT/server/demo_run.db"

cleanup() {
  trap - INT TERM
  echo; echo "Stopping the demo..."
  kill 0 2>/dev/null   # stops every program this script started
  exit 0
}
trap cleanup INT TERM

# wait_for <what> <pid> <command...>: wait until the command succeeds, or stop with an error
wait_for() {
  local what=$1 pid=$2; shift 2
  for _ in $(seq 1 120); do
    "$@" && return 0
    kill -0 "$pid" 2>/dev/null || break
    sleep 0.5
  done
  echo "ERROR: $what did not start. Its messages:"; tail -5 /tmp/twindrip_*.log
  cleanup
}
port_up() { lsof -iTCP:"$1" -sTCP:LISTEN -n -P >/dev/null 2>&1; }

# 1. Fresh database = reset
rm -f "$DB" "$DB-wal" "$DB-shm" /tmp/twindrip_*.log

# 2. MQTT broker (reuse one that is already running)
if port_up 1883; then
  echo "[1/4] MQTT broker already running"
else
  echo "[1/4] Starting MQTT broker ..."
  "$PY" -c "from amqtt.scripts.broker_script import main; main()" -c server/broker.yaml > /tmp/twindrip_broker.log 2>&1 &
  wait_for "MQTT broker" $! port_up 1883
fi

# 3. Ingest: MQTT -> database
echo "[2/4] Starting database writer..."
(cd server && exec "$PY" -u ingest.py --host 127.0.0.1 --db "$DB") > /tmp/twindrip_ingest.log 2>&1 &
wait_for "Database writer" $! grep -qs subscribed /tmp/twindrip_ingest.log

# 4. Dashboard
if port_up 5050; then
  echo "Port 5050 is busy. Close the other dashboard first."; exit 1
fi
echo "[3/4] Starting dashboard..."
(cd server && exec "$PY" dashboard.py --db "$DB" --mqtt 127.0.0.1 --port 5050) > /tmp/twindrip_dashboard.log 2>&1 &
wait_for "Dashboard" $! port_up 5050
[ -z "$NO_OPEN" ] && open "http://localhost:5050"

# 5. Simulated plant
echo "[4/4] Plant running: scenario '$SCENARIO' (fault starts on day 3). Watch the browser."
echo "      The dashboard buttons work while it runs. Press Ctrl+C to stop."
"$PY" -u server/fake_device.py --host 127.0.0.1 --rate "$RATE" --device "$SCENARIO" 3 30 &
PLANT=$!
wait "$PLANT"
echo "Plant finished (30 days). The dashboard stays open. Press Ctrl+C to close everything."
while true; do sleep 3600; done
