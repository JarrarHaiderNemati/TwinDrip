// TwinDrip core - parameters shared by firmware and the desktop simulator.
// Portable C++11: no Arduino, no heap, so the exact same control logic runs on
// the ESP32 and in the software-in-the-loop (SIL) simulator.
#pragma once
#include <stdint.h>

namespace td {

// Physical evidence sources. Two capacitive probes share one modality; the load
// cell (planter weight) is a physically different modality. The soil-water
// digital twin is the fourth, analytical, "virtual sensor".
enum Src { SRC_P1 = 0, SRC_P2 = 1, SRC_LOAD = 2, NSRC = 3 };
enum Modality { MOD_CAPACITIVE = 0, MOD_GRAVIMETRIC = 1 };
static const uint8_t kModality[NSRC] = {MOD_CAPACITIVE, MOD_CAPACITIVE, MOD_GRAVIMETRIC};

struct Params {
  float dt_s;                 // control period [s]
  float band_low, band_high;  // target moisture band [index points, 0..100]
  float theta_wp, theta_fc;   // twin: wilting point / field capacity [index]
  float pulse_ml;             // one irrigation pulse
  float soak_s;               // wait after a pulse before re-assessing
  float max_ml_per_hour;      // hard runtime/volume cap
  float agree_tol;            // absolute agreement tolerance between sources
  int   disagree_persist;     // steps a disagreement must persist before flagging
  int   range_recover;        // consecutive in-range samples to clear a RANGE fault
  float window_s;             // twin-residual evaluation window
  float window_tol;           // |change residual| below this = consistent with twin
  float cusum_k, cusum_h;     // CUSUM slack / alarm threshold [index points]
  float stuck_min_expected;   // pulse test only runs if twin expects >= this rise
  float stuck_ratio;          // observed/expected rise below this => STUCK
  float load_g_per_pt;        // grams of water per index point (pilot calibration)
  float twin_only_max_s;      // max time to irrigate from the twin alone
  float twin_only_factor;     // volume de-rating while running on the twin
  int   twin_min_dry_updates; // learning windows before the twin is trusted
  int   twin_min_gain_updates;// pulse-gain updates before the twin is trusted
  float e0_kpa;               // baseline evaporative demand added to VPD
};

inline Params defaultParams() {
  Params p;
  p.dt_s = 30.0f;
  p.band_low = 45.0f;  p.band_high = 60.0f;
  p.theta_wp = 10.0f;  p.theta_fc = 80.0f;
  p.pulse_ml = 150.0f; p.soak_s = 600.0f; p.max_ml_per_hour = 900.0f;
  p.agree_tol = 8.0f;  p.disagree_persist = 20; p.range_recover = 10;
  p.window_s = 3600.0f; p.window_tol = 1.5f;
  p.cusum_k = 1.0f;    p.cusum_h = 4.0f;
  p.stuck_min_expected = 1.5f; p.stuck_ratio = 0.3f;
  p.load_g_per_pt = 33.3f;
  p.twin_only_max_s = 72.0f * 3600.0f; p.twin_only_factor = 0.85f;
  p.twin_min_dry_updates = 12; p.twin_min_gain_updates = 3;
  p.e0_kpa = 0.3f;
  return p;
}

}  // namespace td
