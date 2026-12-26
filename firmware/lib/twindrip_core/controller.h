// TwinDripController - fuses evidence, runs the degradation ladder and decides
// irrigation pulses. Called once per control period (30 s) with fresh inputs.
//
// Degradation ladder (instead of a single hard stop):
//   NORMAL    >= 2 agreeing physical sources
//   DEGRADED  1 physical source confirmed by the twin, or a modality conflict
//             (dry-biased estimate + inspection alarm)
//   TWIN_ONLY no trustworthy physical source, twin is trained: irrigate from the
//             model at a de-rated volume for at most twin_only_max_s
//   SAFE_STOP reservoir empty, no flow, untrained twin, or twin time limit hit
#pragma once
#include "health.h"
#include "params.h"
#include "twin.h"

namespace td {

enum Mode : uint8_t { MODE_NORMAL = 0, MODE_DEGRADED = 1, MODE_TWIN_ONLY = 2, MODE_SAFE_STOP = 3 };
enum Alarm : uint16_t {
  A_SENSOR_FAULT = 1,      // at least one source isolated
  A_MODALITY_CONFLICT = 2, // capacitive pair vs load cell disagree
  A_TWIN_ONLY = 4,         // running open-loop on the model
  A_RESERVOIR_EMPTY = 8,
  A_NO_FLOW = 16,          // pump on but no flow (dry run / blocked line)
  A_NO_RESPONSE = 32,      // water delivered but no source responded (leak?)
  A_VOLUME_CAP = 64,       // hourly volume cap reached
  A_SAFE_STOP = 128,
};

struct Inputs {
  float t_s;              // monotonic time [s]
  float probe[2];         // calibrated capacitive probes [index]; rail value if open
  float load_g;           // planter weight [g]
  bool load_ok;           // HX711 responded
  float temp_c, rh_pct;   // air temperature / humidity
  bool env_ok;
  float delivered_ml;     // water delivered since the previous step (flow sensor)
  bool no_flow;           // pump driver saw no flow after start
  bool reservoir_ok;      // float switch
};

struct Outputs {
  float pulse_ml;         // > 0: request one pulse of this volume now
  Mode mode;
  float estimate;         // moisture estimate used for the decision
  float twin;
  float src[NSRC];        // per-source value in index units
  uint8_t faults[NSRC];
  uint16_t alarms;
  float vpd_kpa;
};

class TwinDripController {
 public:
  void init(const Params& p, float t0_s);
  Outputs step(const Inputs& in);

  // Operator / MQTT actions
  void clearSource(int i) { health_.clear(i); }
  void clearLatched() { noFlowLatched_ = false; twinOnlySince_ = -1; }
  void recommissionLoadCell() { loadRefSet_ = false; }
  void setBand(float lo, float hi) { if (lo > 5 && hi > lo + 5 && hi < 90) { p_.band_low = lo; p_.band_high = hi; } }
  const Params& params() const { return p_; }

  SoilTwin& twin() { return twin_; }
  const HealthMonitor& health() const { return health_; }
  Mode mode() const { return mode_; }

 private:
  float fuse(Mode* mode, uint16_t* alarms);
  static float vpd(float t, float rh);

  Params p_;
  SoilTwin twin_;
  HealthMonitor health_;
  Mode mode_ = MODE_SAFE_STOP;
  float v_[NSRC];
  bool inRange_[NSRC];

  bool twinInit_ = false, loadRefSet_ = false;
  float loadRefTheta_ = 0, loadRefG_ = 0;
  float lastVpd_ = 1.5f;

  float t_ = 0, lastPulseT_ = 0, winStartT_ = 0;
  float winFusedStart_ = 0, winX_ = 0, winMl_ = 0;
  int winN_ = 0;
  bool irrigating_ = false;

  bool pulsePending_ = false;
  float pulseLoad_ = 0, pulseDry_ = 0, pulseMl_ = 0;

  float mlHist_[120];   // last hour at 30 s steps
  int mlIdx_ = 0;
  bool noFlowLatched_ = false, noResponse_ = false, reservoirOk_ = true;
  float twinOnlySince_ = -1;
};

}  // namespace td
