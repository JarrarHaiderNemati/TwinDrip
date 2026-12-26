// Virtual TwinDrip device: the real control core + the simulated planter,
// printing one telemetry JSON line per 30 s step in exactly the firmware's
// MQTT format. Pipe into server/fake_device.py to drive the dashboard live.
//
// Usage: ./virtual_device <scenario> [onset_days=3] [days=6] [seed=1000]
//   scenario: healthy | disconnect_P1 | stuck_P1 | drift_P1 | common_drift |
//             all_probes_lost | total_sensing_loss
//
// With a 5th argument "interactive" it waits for stdin before every step, so the
// dashboard buttons work: zero or more command lines, then an empty line = go.
//   clear <0|1|2> | latched | recommission | band <lo> <hi> | pulse <ml>
// Each command is answered with one {"ack":...} line. "clear" stands for "the
// operator repaired this sensor", so the simulated sensor is healthy afterwards.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "plant.h"
#include "controller.h"

using namespace sim;

int main(int argc, char** argv) {
  const char* sc = argc > 1 ? argv[1] : "common_drift";
  double onset = argc > 2 ? atof(argv[2]) : 3, days = argc > 3 ? atof(argv[3]) : 6;
  unsigned seed = argc > 4 ? atoi(argv[4]) : 1000;
  FaultSpec f;
  f.t0 = onset * 86400;
  if (!strcmp(sc, "disconnect_P1")) f.type = FT_DISCONNECT;
  else if (!strcmp(sc, "stuck_P1")) f.type = FT_STUCK;
  else if (!strcmp(sc, "drift_P1")) { f.type = FT_DRIFT; f.rate = 1.5; }
  else if (!strcmp(sc, "common_drift")) { f.type = FT_COMMON_DRIFT; f.rate = 1.5; }
  else if (!strcmp(sc, "all_probes_lost")) f.type = FT_ALL_PROBES_LOST;
  else if (!strcmp(sc, "total_sensing_loss")) f.type = FT_TOTAL_LOSS;

  Plant p(seed, f);
  td::Params prm = td::defaultParams();
  td::TwinDripController c;
  c.init(prm, 0);
  const bool interactive = argc > 5 && !strcmp(argv[5], "interactive");
  if (interactive) setvbuf(stdout, nullptr, _IOLBF, 1 << 16);  // answer at once, or both sides wait forever
  bool repaired[3] = {false, false, false};
  const double off[2] = {-1.5, 1.0};   // same probe placement offsets as plant.h
  double lag[2] = {0, 0};
  std::mt19937 repairRng(seed + 7);
  std::normal_distribution<double> noise(0, 0.4);
  double delivered = 0;
  unsigned seq = 0;
  for (double t = 0; t < days * 86400; t += 30) {
    double manual = 0;
    if (interactive) {
      char line[128];
      for (;;) {
        if (!fgets(line, sizeof line, stdin)) return 0;
        if (line[0] == '\n') break;
        int i; float a, b;
        if (sscanf(line, "clear %d", &i) == 1 && i >= 0 && i < 3) {
          if (!repaired[i] && i < 2) lag[i] = p.theta() + off[i];
          repaired[i] = true;
          c.clearSource(i);
          const char* nm[3] = {"probe 1", "probe 2", "load cell"};
          printf("{\"ack\":\"%s repaired and trusted again\"}\n", nm[i]);
        } else if (!strncmp(line, "latched", 7)) {
          c.clearLatched();
          printf("{\"ack\":\"safe-stop latch cleared\"}\n");
        } else if (!strncmp(line, "recommission", 12)) {
          c.recommissionLoadCell();
          printf("{\"ack\":\"load cell re-zeroed against the probes\"}\n");
        } else if (sscanf(line, "band %f %f", &a, &b) == 2) {
          c.setBand(a, b);
          bool ok = c.params().band_low == a && c.params().band_high == b;
          printf("{\"ack\":\"%sband is %.0f to %.0f\"}\n", ok ? "" : "refused, not a valid range: ",
                 c.params().band_low, c.params().band_high);
        } else if (sscanf(line, "pulse %f", &a) == 1) {
          bool ok = a > 0 && a <= 300 && c.mode() != td::MODE_SAFE_STOP;  // as in firmware
          if (ok) manual += a;
          if (ok) printf("{\"ack\":\"watered %.0f mL by hand\"}\n", a);
          else printf("{\"ack\":\"manual water refused (safe stop or bad volume)\"}\n");
        } else {
          printf("{\"ack\":\"unknown command\"}\n");
        }
      }
    }
    td::Inputs in;
    in.t_s = (float)t;
    in.probe[0] = (float)p.probe(0, t);
    in.probe[1] = (float)p.probe(1, t);
    for (int i = 0; i < 2; i++)
      if (repaired[i]) {
        lag[i] += (p.theta() + off[i] - lag[i]) * 30 / 600.0;
        in.probe[i] = (float)(lag[i] + noise(repairRng));
      }
    in.load_ok = p.loadOk(t) || repaired[2];
    in.load_g = in.load_ok ? (float)p.loadGrams(t) : 0;
    in.temp_c = (float)p.temp(t); in.rh_pct = (float)p.rh(t); in.env_ok = true;
    in.delivered_ml = (float)delivered;
    in.no_flow = false; in.reservoir_ok = true;
    td::Outputs o = c.step(in);
    const double pumped = o.pulse_ml + manual;
    p.step(t, 30, pumped);
    delivered = pumped;
    printf("{\"seq\":%u,\"t\":%u,\"mode\":%u,\"est\":%.2f,\"twin\":%.2f,\"p1\":%.2f,\"p2\":%.2f,"
           "\"load\":%.2f,\"vpd\":%.3f,\"pulse\":%.0f,\"a\":%.4f,\"g\":%.5f,\"faults\":[%u,%u,%u],"
           "\"alarms\":%u,\"backlog\":0,\"truth\":%.2f}\n",
           seq++, (unsigned)t, o.mode, o.estimate, o.twin, o.src[0], o.src[1], o.src[2], o.vpd_kpa,
           pumped, c.twin().a(), c.twin().g(), o.faults[0], o.faults[1], o.faults[2], o.alarms,
           p.theta());
  }
  return 0;
}
