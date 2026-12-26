// Extra experiments for the project report: ablation, sensitivity, plant/model
// mismatch, drift-rate sweep and twin accuracy. The control code is unmodified;
// only its parameters, its inputs or the simulated plant are changed.
//   make report_experiments && ./report_experiments 20 > results/report_experiments.csv
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <random>
#include <string>
#include <vector>
#define private public   // the mismatch tests need to change the plant's true constants
#include "plant.h"
#undef private
#define main twindrip_sim_main
#include "sim_main.cpp"
#undef main

struct Opt {
  std::function<void(td::Params&)> prm = [](td::Params&) {};
  std::function<void(Plant&)> plant = [](Plant&) {};
  bool noLoad = false;
  double loadScale = 1;   // error in the grams-per-point calibration
};

struct Out {
  double inBand = 0, stress = 0, water = 0, alarmH = -1, probeH = -1;
  int firstFault = 0, falseProbe = 0, falseLoad = 0, hit = 0, faulty = 0, falseAlarm = 0;
  double err[4] = {-1, -1, -1, -1};   // |twin - truth| 6, 24, 48, 72 h after onset
};

static Out go(unsigned seed, FaultSpec f, const Opt& o) {
  Plant p(seed, f);
  o.plant(p);
  td::Params prm = td::defaultParams();
  o.prm(prm);
  td::TwinDripController c;
  c.init(prm, 0);
  Out r;
  double delivered = 0, load0 = 0;
  long n = 0, in = 0;
  bool seen[3] = {false, false, false};
  const double hs[4] = {6, 24, 48, 72};
  for (double t = 0; t < DAYS * 86400; t += DT) {
    td::Inputs x;
    x.t_s = (float)t;
    x.probe[0] = (float)p.probe(0, t);
    x.probe[1] = (float)p.probe(1, t);
    x.load_ok = p.loadOk(t) && !o.noLoad;
    double g = p.loadGrams(t);
    if (t == 0) load0 = g;
    x.load_g = x.load_ok ? (float)(load0 + (g - load0) * o.loadScale) : 0;
    x.temp_c = (float)p.temp(t); x.rh_pct = (float)p.rh(t); x.env_ok = true;
    x.delivered_ml = (float)delivered;
    x.no_flow = false; x.reservoir_ok = true;
    td::Outputs u = c.step(x);
    for (int k = 0; k < 4; k++)
      if (std::fabs(t - f.t0 - hs[k] * 3600) < 1) r.err[k] = std::fabs(u.twin - p.theta());
    p.step(t, DT, u.pulse_ml);
    delivered = u.pulse_ml;
    r.water += delivered / 1000;
    double th = p.theta();
    if (t >= 86400) { n++; if (th >= 40 && th <= 65) in++; if (th < 35) r.stress += DT / 3600; }
    bool alarm = u.alarms & (td::A_SENSOR_FAULT | td::A_MODALITY_CONFLICT);
    bool active = f.type != FT_NONE && t >= f.t0;
    if (alarm && !active) r.falseAlarm = 1;
    if (alarm && active && r.alarmH < 0) r.alarmH = (t - f.t0) / 3600;
    for (int i = 0; i < 3; i++) {
      if (o.noLoad && i == 2) continue;
      if (!u.faults[i] || seen[i]) continue;
      seen[i] = true;
      bool truly = i < 2 ? p.probeFaulty(i, t) : (f.type == FT_TOTAL_LOSS && active);
      if (truly) { r.hit++; if (r.probeH < 0) { r.probeH = (t - f.t0) / 3600; r.firstFault = u.faults[i]; } }
      else if (i < 2) r.falseProbe++; else r.falseLoad++;
    }
  }
  for (int i = 0; i < 2; i++) r.faulty += p.probeFaulty(i, DAYS * 86400 - 1);
  if (f.type == FT_TOTAL_LOSS) r.faulty++;
  r.inBand = 100.0 * in / n;
  return r;
}

int main(int argc, char** argv) {
  int seeds = argc > 1 ? std::atoi(argv[1]) : 20;
  auto F = [](FaultType t, double rate = 0) { FaultSpec f; f.type = t; f.rate = rate; return f; };
  struct S { const char* n; FaultSpec f; };
  std::vector<S> all = {{"healthy", F(FT_NONE)}, {"disconnect", F(FT_DISCONNECT)}, {"stuck", F(FT_STUCK)},
    {"drift_one", F(FT_DRIFT, 1.5)}, {"drift_both_fast", F(FT_COMMON_DRIFT, 1.5)},
    {"drift_both_slow", F(FT_COMMON_DRIFT, 0.3)}, {"probes_lost", F(FT_ALL_PROBES_LOST)}, {"all_lost", F(FT_TOTAL_LOSS)}};
  std::printf("group,variant,scenario,seed,in_band,stress_h,water_L,alarm_h,fault_h,first_fault,hits,faulty,false_probe,false_load,false_alarm,e6,e24,e48,e72\n");
  auto emit = [&](const char* g, const std::string& v, const S& s, const Opt& o) {
    for (int k = 0; k < seeds; k++) {
      Out r = go(1000 + k, s.f, o);
      std::printf("%s,%s,%s,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%d,%d,%d,%d,%d,%.3f,%.3f,%.3f,%.3f\n", g, v.c_str(), s.n, k,
        r.inBand, r.stress, r.water, r.alarmH, r.probeH, r.firstFault, r.hit, r.faulty, r.falseProbe, r.falseLoad,
        r.falseAlarm, r.err[0], r.err[1], r.err[2], r.err[3]);
    }
  };
  std::vector<std::pair<std::string, Opt>> ab(5), mm;
  ab[0].first = "full";
  ab[1].first = "no_load_cell"; ab[1].second.noLoad = true;
  ab[2].first = "no_drift_check"; ab[2].second.prm = [](td::Params& p) { p.cusum_h = 1e9f; };
  ab[3].first = "no_watering_test"; ab[3].second.prm = [](td::Params& p) { p.stuck_min_expected = 1e9f; };
  ab[4].first = "no_twin_only"; ab[4].second.prm = [](td::Params& p) { p.twin_only_max_s = -1; };
  for (auto& a : ab) for (auto& s : all) emit("ablation", a.first, s, a.second);

  auto add = [&](const char* n, std::function<void(Plant&)> f, double ls = 1) { Opt o; o.plant = f; o.loadScale = ls; mm.push_back({n, o}); };
  add("matched", [](Plant&) {});
  add("dries_40pct_slower", [](Plant& p) { p.aTrue_ *= 0.6; });
  add("dries_40pct_faster", [](Plant& p) { p.aTrue_ *= 1.4; });
  add("soil_limits_moved", [](Plant& p) { p.wp_ = 20; p.fc_ = 70; });
  add("load_calib_minus20", [](Plant&) {}, 0.8);
  add("load_calib_plus20", [](Plant&) {}, 1.2);
  for (auto& m : mm) for (auto& s : all) emit("mismatch", m.first, s, m.second);

  for (double h : {2.0, 3.0, 4.0, 6.0, 8.0}) {
    Opt o; o.prm = [h](td::Params& p) { p.cusum_h = (float)h; };
    char b[16]; std::snprintf(b, sizeof b, "h=%.0f", h);
    for (int i : {0, 4, 5}) emit("cusum_h", b, all[i], o);
  }
  for (double r : {0.1, 0.2, 0.3, 0.5, 0.75, 1.0, 1.25, 1.5, 2.0, 3.0}) {
    S s{"drift_both", F(FT_COMMON_DRIFT, r)};
    char b[16]; std::snprintf(b, sizeof b, "%.2f", r);
    emit("drift_rate", b, s, Opt());
  }
  for (double h : {24.0, 48.0, 72.0, 120.0, 192.0}) {
    Opt o; o.prm = [h](td::Params& p) { p.twin_only_max_s = (float)(h * 3600); };
    char b[16]; std::snprintf(b, sizeof b, "%.0fh", h);
    emit("twin_limit", b, all[7], o);
  }
}
