// HealthMonitor - decides which evidence sources can be trusted.
//
// Four independent checks:
//  1. RANGE    : electrical sanity (open/short probe, load-cell rail).
//  2. OUTLIER  : absolute disagreement with two mutually agreeing sources.
//  3. STUCK    : active pulse test - every irrigation pulse is a known stimulus;
//                a source that does not respond while a source of a *different
//                modality* does, is stuck.
//  4. DRIFT    : twin-referenced CUSUM on per-window *change* residuals. A source
//                is only charged when a source of another modality agrees with
//                the twin, so common-mode drift of both capacitive probes (which
//                majority voting cannot see) is caught by gravimetric + model.
#pragma once
#include "params.h"

namespace td {

enum Fault : uint8_t { F_RANGE = 1, F_STUCK = 2, F_DRIFT = 4, F_OUTLIER = 8 };

struct SourceState {
  float v = 0;
  bool inRange = false;
  uint8_t faults = 0;
  int goodRun = 0, disagreeRun = 0, stuckStrikes = 0;
  float winStart = 0, pulseStart = 0;
  bool winValid = false, pulseValid = false;
  float cusPos = 0, cusNeg = 0, lastResidual = 0;
};

class HealthMonitor {
 public:
  void init(const Params& p) { p_ = &p; }
  void observe(const float v[NSRC], const bool inRange[NSRC], float twin, bool twinConfident);

  bool usable(int i) const { return s_[i].inRange && s_[i].faults == 0; }
  int usableCount() const;
  bool modalityConflict() const { return modalityConflict_; }
  bool pairConflict() const { return pairConflict_; }

  void windowStart(float twin);
  // Returns true when every usable source was consistent with the twin.
  bool windowEnd(float twin);

  void pulseStart(float twin);
  // Returns true when at least one source responded to the pulse.
  bool pulseEnd(float twin);

  void clear(int i) { s_[i] = SourceState(); }
  uint8_t faults(int i) const { return s_[i].faults; }
  float residual(int i) const { return s_[i].lastResidual; }
  float cusum(int i) const { return s_[i].cusPos > s_[i].cusNeg ? s_[i].cusPos : s_[i].cusNeg; }

 private:
  bool otherModalityConsistent(int i, float* refResidual) const;
  const Params* p_ = 0;
  SourceState s_[NSRC];
  float winTwin_ = 0, pulseTwin_ = 0;
  int modalityRun_ = 0;
  bool modalityConflict_ = false, pairConflict_ = false;
};

}  // namespace td
