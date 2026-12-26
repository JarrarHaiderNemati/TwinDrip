// Software-in-the-loop evaluation: the *unmodified* firmware core (TwinDrip)
// against three baselines on identical simulated planters, weather and faults.
//
//   TIMER   - fixed schedule (no sensing)
//   SINGLE  - single-probe threshold controller
//   VOTE3   - three identical probes, median + outlier/stuck rules, hard stop
//             when agreement is lost (the earlier proposal's design)
//   TWINDRIP- 2 capacitive probes + load cell + soil-water digital twin
//
// Usage: ./twindrip_sim [out_dir] [seeds]
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
#include <cmath>
#include <algorithm>
#include "plant.h"
#include "../firmware/lib/twindrip_core/controller.h"

using namespace sim;

static const double DT = 30, DAYS = 14;

struct Ctl {
  virtual ~Ctl() {}
  virtual const char* name() const = 0;
  // returns pulse ml; fills mode (0 normal,1 degraded,2 twin-only,3 stop) & detected-faulty flags
  virtual double step(Plant& p, double t, double deliveredPrev, int* mode, bool flagged[3]) = 0;
  bool alarm = false;  // any sensor-related alarm raised this step (inspection request)
};

// ---------------- baselines ----------------
struct TimerCtl : Ctl {
  const char* name() const override { return "TIMER"; }
  double step(Plant&, double t, double, int* mode, bool f[3]) override {
    *mode = 0; f[0] = f[1] = f[2] = false;
    double h = std::fmod(t, 86400) / 3600;
    // two daily sessions of 4 x 150 mL, ten minutes apart = 1.2 L/day, sized to the
    // average demand of this planter (what a careful user would program)
    const double slots[] = {7.0, 7.1667, 7.3333, 7.5, 18.0, 18.1667, 18.3333, 18.5};
    for (double s : slots) if (h >= s && h < s + DT / 3600) return 150;
    return 0;
  }
};

struct Hyst {  // shared pulse/soak hysteresis logic for the sensor baselines
  bool irrigating = false; double lastPulse = 0;
  double decide(double est, double t, bool stop) {
    if (stop) { irrigating = false; return 0; }
    if (!irrigating && est < 45) irrigating = true;
    if (irrigating && est >= 60) irrigating = false;
    if (irrigating && t - lastPulse >= 600) { lastPulse = t; return 150; }
    return 0;
  }
};

struct SingleCtl : Ctl {
  Hyst h;
  const char* name() const override { return "SINGLE"; }
  double step(Plant& p, double t, double, int* mode, bool f[3]) override {
    *mode = 0; f[0] = f[1] = f[2] = false;
    return h.decide(p.probe(0, t), t, false);  // trusts the probe blindly
  }
};

struct Vote3Ctl : Ctl {
  Hyst h;
  bool bad[3] = {false, false, false};
  int dis[3] = {0, 0, 0};
  std::vector<double> hist[3];
  const char* name() const override { return "VOTE3"; }
  double step(Plant& p, double t, double, int* mode, bool f[3]) override {
    double v[3];
    for (int i = 0; i < 3; i++) {
      v[i] = p.probe(i, t);
      if (v[i] < -5 || v[i] > 105) bad[i] = true;
      hist[i].push_back(v[i]);
      if (hist[i].size() > 240) hist[i].erase(hist[i].begin());  // 2 h
    }
    // outlier vs two agreeing probes
    for (int i = 0; i < 3; i++) {
      int j = (i + 1) % 3, k = (i + 2) % 3;
      if (bad[i] || bad[j] || bad[k]) continue;
      if (std::fabs(v[j] - v[k]) <= 8 && std::fabs(v[i] - v[j]) > 8 && std::fabs(v[i] - v[k]) > 8) {
        if (++dis[i] >= 20) bad[i] = true;
      } else dis[i] = 0;
    }
    // stuck: flat over 2 h while the others moved
    if (hist[0].size() == 240) {
      for (int i = 0; i < 3; i++) {
        if (bad[i]) continue;
        auto mm = std::minmax_element(hist[i].begin(), hist[i].end());
        double range = *mm.second - *mm.first;
        int moved = 0;
        for (int j = 0; j < 3; j++) if (j != i && !bad[j]) {
          auto m2 = std::minmax_element(hist[j].begin(), hist[j].end());
          if (*m2.second - *m2.first > 3) moved++;
        }
        if (range < 0.05 && moved >= 2) bad[i] = true;
      }
    }
    std::vector<double> ok;
    for (int i = 0; i < 3; i++) { f[i] = bad[i]; if (!bad[i]) ok.push_back(v[i]); }
    alarm = bad[0] || bad[1] || bad[2];
    bool stop = true; double est = 0;
    if (ok.size() == 3) { std::sort(ok.begin(), ok.end()); est = ok[1]; stop = false; }
    else if (ok.size() == 2 && std::fabs(ok[0] - ok[1]) <= 8) { est = 0.5 * (ok[0] + ok[1]); stop = false; }
    *mode = stop ? 3 : (ok.size() == 3 ? 0 : 1);
    return h.decide(est, t, stop);
  }
};

struct TwinDripCtl : Ctl {
  td::TwinDripController c;
  td::Params prm = td::defaultParams();
  TwinDripCtl() { c.init(prm, 0); }
  const char* name() const override { return "TWINDRIP"; }
  double step(Plant& p, double t, double deliveredPrev, int* mode, bool f[3]) override {
    td::Inputs in;
    in.t_s = (float)t;
    in.probe[0] = (float)p.probe(0, t);
    in.probe[1] = (float)p.probe(1, t);
    in.load_ok = p.loadOk(t);
    in.load_g = in.load_ok ? (float)p.loadGrams(t) : 0;
    in.temp_c = (float)p.temp(t); in.rh_pct = (float)p.rh(t); in.env_ok = true;
    in.delivered_ml = (float)deliveredPrev;
    in.no_flow = false; in.reservoir_ok = true;
    td::Outputs o = c.step(in);
    *mode = o.mode;
    f[0] = o.faults[0] != 0; f[1] = o.faults[1] != 0; f[2] = false;
    last = o;
    alarm = (o.alarms & (td::A_SENSOR_FAULT | td::A_MODALITY_CONFLICT)) != 0;
    return o.pulse_ml;
  }
  td::Outputs last;
};

// ---------------- runner ----------------
struct Result {
  double waterL = 0, inBandPct = 0, stressH = 0, wetH = 0, detectH = -1, alarmH = -999, modeH[4] = {0, 0, 0, 0};
  int falseFlags = 0;
};

static Result run(Ctl& c, Plant& p, FILE* trace) {
  Result r;
  double delivered = 0, ml = 0;
  bool everFlagged[3] = {false, false, false};
  long n = 0, inBand = 0;
  for (double t = 0; t < DAYS * 86400; t += DT) {
    int mode = 0;
    bool f[3];
    ml = c.step(p, t, delivered, &mode, f);
    p.step(t, DT, ml);
    delivered = ml;
    r.waterL += ml / 1000;
    double th = p.theta();
    if (t >= 86400) {  // skip day-1 settling
      n++;
      if (th >= 40 && th <= 65) inBand++;
      if (th < 35) r.stressH += DT / 3600;
      if (th > 72) r.wetH += DT / 3600;
    }
    r.modeH[mode] += DT / 3600;
    if (c.alarm && r.alarmH == -999) r.alarmH = (t - p.fault().t0) / 3600;  // negative = false alarm
    for (int i = 0; i < 3; i++) {
      if (f[i] && !everFlagged[i]) {
        everFlagged[i] = true;
        if (p.probeFaulty(i, t)) { if (r.detectH < 0) r.detectH = (t - p.fault().t0) / 3600; }
        else r.falseFlags++;
      }
    }
    if (trace && std::fmod(t, 300) == 0) {
      TwinDripCtl* td = dynamic_cast<TwinDripCtl*>(&c);
      std::fprintf(trace, "%.0f,%.3f,%.3f,%d,%.1f,%.3f,%.3f,%.3f,%.3f\n", t, th,
                   td ? td->last.estimate : 0.0, mode, ml, td ? td->last.twin : 0.0,
                   td ? td->last.src[0] : 0.0, td ? td->last.src[1] : 0.0,
                   td ? td->last.src[2] : 0.0);
    }
  }
  r.inBandPct = 100.0 * inBand / n;
  return r;
}

int main(int argc, char** argv) {
  std::string out = argc > 1 ? argv[1] : "results";
  int seeds = argc > 2 ? std::atoi(argv[2]) : 5;
  struct Sc { const char* name; FaultSpec f; };
  std::vector<Sc> sc;
  auto mk = [](FaultType t, int target, double rate) { FaultSpec f; f.type = t; f.target = target; f.rate = rate; return f; };
  sc.push_back({"healthy", mk(FT_NONE, 0, 0)});
  sc.push_back({"disconnect_P1", mk(FT_DISCONNECT, 0, 0)});
  sc.push_back({"stuck_P1", mk(FT_STUCK, 0, 0)});
  sc.push_back({"drift_P1", mk(FT_DRIFT, 0, 1.5)});
  sc.push_back({"common_drift_fast", mk(FT_COMMON_DRIFT, 0, 1.5)});
  sc.push_back({"common_drift_slow", mk(FT_COMMON_DRIFT, 0, 0.3)});
  sc.push_back({"all_probes_lost", mk(FT_ALL_PROBES_LOST, 0, 0)});
  sc.push_back({"total_sensing_loss", mk(FT_TOTAL_LOSS, 0, 0)});

  std::string sumPath = out + "/summary.csv";
  FILE* sum = std::fopen(sumPath.c_str(), "w");
  if (!sum) { std::perror(sumPath.c_str()); return 1; }
  std::fprintf(sum, "scenario,controller,seed,water_L,in_band_pct,stress_h,wet_h,detect_h,false_flags,"
                    "normal_h,degraded_h,twin_only_h,stop_h,alarm_h\n");
  for (auto& s : sc) {
    for (int seed = 0; seed < seeds; seed++) {
      for (int k = 0; k < 4; k++) {
        Plant p(1000 + seed, s.f);
        TimerCtl a; SingleCtl b; Vote3Ctl c; TwinDripCtl d;
        Ctl* ctls[4] = {&a, &b, &c, &d};
        FILE* tr = nullptr;
        if (seed == 0) {
          std::string tp = out + "/trace_" + s.name + "_" + ctls[k]->name() + ".csv";
          tr = std::fopen(tp.c_str(), "w");
          std::fprintf(tr, "t,theta_true,estimate,mode,pulse_ml,twin,p1,p2,load\n");
        }
        Result r = run(*ctls[k], p, tr);
        if (tr) std::fclose(tr);
        std::fprintf(sum, "%s,%s,%d,%.3f,%.2f,%.2f,%.2f,%.2f,%d,%.1f,%.1f,%.1f,%.1f,%.2f\n", s.name,
                     ctls[k]->name(), seed, r.waterL, r.inBandPct, r.stressH, r.wetH, r.detectH,
                     r.falseFlags, r.modeH[0], r.modeH[1], r.modeH[2], r.modeH[3], r.alarmH);
      }
    }
    std::printf("done %s\n", s.name);
  }
  std::fclose(sum);
  return 0;
}
