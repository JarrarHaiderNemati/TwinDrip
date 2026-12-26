// Dumps every controller input and output of the C++ core (closed loop with the
// simulated planter) so nodesim/tests/parity_test.py can replay the same inputs
// through the Python port and compare decisions step by step.
// Usage: ./parity_dump <fault: none|disconnect|stuck|drift|common|allprobes|total> [days] [seed]
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "plant.h"
#include "controller.h"
using namespace sim;

int main(int argc, char** argv) {
  const char* fs = argc > 1 ? argv[1] : "common";
  double days = argc > 2 ? atof(argv[2]) : 10;
  unsigned seed = argc > 3 ? atoi(argv[3]) : 1000;
  FaultSpec f;
  f.t0 = 4 * 86400;
  if (!strcmp(fs, "disconnect")) f.type = FT_DISCONNECT;
  else if (!strcmp(fs, "stuck")) f.type = FT_STUCK;
  else if (!strcmp(fs, "drift")) { f.type = FT_DRIFT; f.rate = 1.5; }
  else if (!strcmp(fs, "common")) { f.type = FT_COMMON_DRIFT; f.rate = 1.5; }
  else if (!strcmp(fs, "allprobes")) f.type = FT_ALL_PROBES_LOST;
  else if (!strcmp(fs, "total")) f.type = FT_TOTAL_LOSS;
  Plant p(seed, f);
  td::Params prm = td::defaultParams();
  td::TwinDripController c;
  c.init(prm, 0);
  double delivered = 0;
  for (double t = 0; t < days * 86400; t += 30) {
    td::Inputs in;
    in.t_s = (float)t;
    in.probe[0] = (float)p.probe(0, t);
    in.probe[1] = (float)p.probe(1, t);
    in.load_ok = p.loadOk(t);
    in.load_g = in.load_ok ? (float)p.loadGrams(t) : 0;
    in.temp_c = (float)p.temp(t); in.rh_pct = (float)p.rh(t); in.env_ok = true;
    in.delivered_ml = (float)delivered; in.no_flow = false; in.reservoir_ok = true;
    td::Outputs o = c.step(in);
    p.step(t, 30, o.pulse_ml);
    delivered = o.pulse_ml;
    // inputs | outputs
    printf("%.0f %.6f %.6f %.6f %d %.6f %.6f %.1f | %d %.1f %.4f %.4f %d %d %d %d\n", t, in.probe[0],
           in.probe[1], in.load_g, in.load_ok, in.temp_c, in.rh_pct, in.delivered_ml, o.mode,
           o.pulse_ml, o.estimate, o.twin, o.faults[0], o.faults[1], o.faults[2], o.alarms);
  }
  return 0;
}
