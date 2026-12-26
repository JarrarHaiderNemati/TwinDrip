# TwinDrip: self-verifying IoT irrigation

An ESP32 irrigation controller that checks its own sensors. It combines evidence from
two capacitive probes, a load cell (planter weight) and an on-device soil-water
digital twin, and falls back through NORMAL → DEGRADED → TWIN_ONLY → SAFE_STOP
instead of stopping on the first doubt.

IoT semester project, NUST SEECS (BESE 14-B). The system is tested in simulation; no hardware is needed.

## Quick start (live demo)
Needs macOS or Linux, a C++ compiler, `lsof` and Python 3.10 to 3.13. Run once:
```bash
python3 -m venv .venv && .venv/bin/pip install -r server/requirements.txt && make -C sim virtual_device
```
Then start the demo. It serves the dashboard at http://localhost:5050:
```bash
./demo.sh common_drift 200
```
Press Ctrl+C to stop.

## Layout
| Path | What |
|---|---|
| `firmware/lib/twindrip_core/` | Portable C++ control core (twin, health checks, controller); shared by firmware and simulator |
| `firmware/src/` | ESP32 firmware: FreeRTOS tasks, sensors, pump/flow, NVS, watchdog, MQTT store-and-forward |
| `sim/` | Software-in-the-loop simulator + `analyze.py` (metrics and figures) |
| `nodesim/` | **Python node-based IoT simulation** (sensor, pump, ESP32 and fog nodes exchanging messages over links with delay, loss and outages) |
| `server/` | MQTT → SQLite ingest, Flask dashboard, fake device for demos |
| `wokwi/` | Browser simulation of the firmware (Wokwi) |

## 1. Run the simulator (no hardware needed)
```bash
cd sim && make run
```
```bash
pip install matplotlib && python analyze.py results
```
This writes `results/summary.csv`, `results/summary_table.md` and `results/fig_*.png`.

## 1b. Python node simulation (assignment style)
Each device is a node object that sends messages over links with delay, jitter, loss and outages.
The TwinDrip logic in `nodesim/twindrip.py` is a port of the firmware core, and
`tests/parity_test.py` checks that it makes the same decisions as the C++ core at every step.
```bash
cd sim && make parity_dump && cd .. && .venv/bin/python nodesim/tests/parity_test.py
```
```bash
cd nodesim && ../.venv/bin/python run_sim.py --trace 1 --days 0.01
```
```bash
cd nodesim && ../.venv/bin/python run_sim.py --scenario common_drift --controller TWINDRIP
```
```bash
cd nodesim && ../.venv/bin/python evaluate.py --seeds 3
```
Scenarios: `healthy disconnect_P1 stuck_P1 drift_P1 common_drift all_probes_lost total_sensing_loss wifi_outage_36h`.
Controllers: `TIMER SINGLE VOTE3 TWINDRIP TWINDRIP@FOG` (the last one runs the same logic on the fog node instead of the ESP32).

## 2. Build and flash the firmware
Install PlatformIO (`pip install platformio`), set the Wi-Fi and broker in `firmware/src/config.h`, then:
```bash
cd firmware && pio run -e esp32dev -t upload && pio device monitor
```
Wokwi: run `pio run -e wokwi`, open the `wokwi/` folder in VS Code with the Wokwi extension, and start the simulator.
Turn a potentiometer fully clockwise to "disconnect" a probe. The flow sensor is simulated in this build.

## 3. Server and dashboard, step by step
`demo.sh` does all of this for you. To run the parts by hand, use four terminals, all from the project folder. Start the MQTT broker first:
```bash
.venv/bin/amqtt -c server/broker.yaml
```
Then store incoming records in the database:
```bash
cd server && ../.venv/bin/python ingest.py --host 127.0.0.1 --db demo.db
```
Then start the dashboard:
```bash
cd server && ../.venv/bin/python dashboard.py --db demo.db --mqtt 127.0.0.1 --port 5050
```
Open http://localhost:5050 (port 5000 is taken by AirPlay on macOS). Then start a virtual device: the C++ simulator streams records, and `fake_device.py` publishes them over MQTT, including a short outage and one duplicate:
```bash
cd sim && make virtual_device && ./virtual_device common_drift 3 6 | ../.venv/bin/python ../server/fake_device.py --host 127.0.0.1
```
The arguments are: scenario, fault onset day, number of days.

### MQTT topics
- `twindrip/<id>/telemetry`: JSON record with `seq`, mode, estimate, twin, sources, faults and alarms
- `twindrip/<id>/online`: retained 1/0 (last will)
- `twindrip/<id>/cmd`: `{"id": <increasing>, "expires": <unix>, "cmd": "clear_source|clear_latched|set_band|recommission_load|manual_pulse", ...}`

## Calibration (before trials)
1. Probe dry/wet ADC counts in the test soil → NVS keys `dry0/wet0/dry1/wet1` (defaults in `config.h`).
2. `LOAD_SCALE`: put a known mass on the load cell.
3. `FLOW_PULSES_PER_ML`: pump into a graduated cylinder.
4. `load_g_per_pt` in `params.h`: grams of water between the dry and wet calibration points ÷ 100.
