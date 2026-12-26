#include "health.h"
#include <math.h>

namespace td {

static float maxf(float a, float b) { return a > b ? a : b; }

int HealthMonitor::usableCount() const {
  int n = 0;
  for (int i = 0; i < NSRC; i++) n += usable(i) ? 1 : 0;
  return n;
}

void HealthMonitor::observe(const float v[NSRC], const bool inRange[NSRC], float twin,
                            bool twinConfident) {
  // 1. Range checks with hysteretic recovery.
  for (int i = 0; i < NSRC; i++) {
    SourceState& s = s_[i];
    s.v = v[i];
    s.inRange = inRange[i];
    if (!inRange[i]) {
      s.faults |= F_RANGE;
      s.goodRun = 0;
      s.winValid = s.pulseValid = false;
    } else if (s.faults & F_RANGE) {
      if (++s.goodRun >= p_->range_recover) s.faults &= ~F_RANGE;
    }
  }

  // 2. Absolute agreement.
  int u[NSRC], n = 0;
  for (int i = 0; i < NSRC; i++)
    if (usable(i)) u[n++] = i;
  const float tol = p_->agree_tol;
  pairConflict_ = false;

  if (n == 3) {
    bool loadIsOddOne = false;
    for (int a = 0; a < 3; a++) {
      int i = u[a], j = u[(a + 1) % 3], k = u[(a + 2) % 3];
      bool othersAgree = fabsf(s_[j].v - s_[k].v) <= tol;
      bool iAway = fabsf(s_[i].v - s_[j].v) > tol && fabsf(s_[i].v - s_[k].v) > tol;
      if (othersAgree && iAway) {
        if (i == SRC_LOAD) {
          // Two capacitive probes agree against the load cell: this is exactly
          // the ambiguous common-mode case. Do not blindly trust the majority.
          loadIsOddOne = true;
          s_[i].disagreeRun = 0;
        } else if (++s_[i].disagreeRun >= p_->disagree_persist) {
          s_[i].faults |= F_OUTLIER;
        }
      } else {
        s_[i].disagreeRun = 0;
      }
    }
    modalityRun_ = loadIsOddOne ? modalityRun_ + 1 : 0;
    modalityConflict_ = modalityRun_ >= p_->disagree_persist;
  } else if (n == 2) {
    modalityRun_ = 0;
    modalityConflict_ = false;
    int i = u[0], j = u[1];
    if (fabsf(s_[i].v - s_[j].v) > tol) {
      if (twinConfident) {
        int bad = fabsf(s_[i].v - twin) > fabsf(s_[j].v - twin) ? i : j;
        int good = bad == i ? j : i;
        s_[good].disagreeRun = 0;
        if (++s_[bad].disagreeRun >= p_->disagree_persist) s_[bad].faults |= F_OUTLIER;
      } else {
        pairConflict_ = true;  // cannot arbitrate: caller must stop or fall back
      }
    } else {
      s_[i].disagreeRun = s_[j].disagreeRun = 0;
    }
  } else {
    modalityRun_ = 0;
    modalityConflict_ = false;
  }
}

void HealthMonitor::windowStart(float twin) {
  winTwin_ = twin;
  for (int i = 0; i < NSRC; i++) {
    s_[i].winStart = s_[i].v;
    s_[i].winValid = usable(i);
  }
}

bool HealthMonitor::otherModalityConsistent(int i, float* refResidual) const {
  // Reference = the other-modality usable source closest to the twin.
  bool found = false;
  float best = 1e9f;
  for (int j = 0; j < NSRC; j++) {
    if (j == i || !usable(j) || !s_[j].winValid || kModality[j] == kModality[i]) continue;
    float r = s_[j].lastResidual;
    if (fabsf(r) <= p_->window_tol && fabsf(r) < fabsf(best)) {
      best = r;
      found = true;
    }
  }
  if (found) *refResidual = best;
  return found;
}

bool HealthMonitor::windowEnd(float twin) {
  const float dTwin = twin - winTwin_;
  bool allConsistent = true;
  int compared = 0;
  for (int i = 0; i < NSRC; i++) {
    SourceState& s = s_[i];
    if (!usable(i) || !s.winValid) continue;
    s.lastResidual = (s.v - s.winStart) - dTwin;  // change-domain residual
    if (fabsf(s.lastResidual) > p_->window_tol) allConsistent = false;
    compared++;
  }
  for (int i = 0; i < NSRC; i++) {
    SourceState& s = s_[i];
    if (!usable(i) || !s.winValid) continue;
    float ref = 0, x = 0;
    // Charge source i only if another modality corroborates the twin AND
    // source i is the one farther from the twin.
    if (otherModalityConsistent(i, &ref) && fabsf(s.lastResidual) > fabsf(ref))
      x = s.lastResidual - ref;
    s.cusPos = maxf(0.0f, s.cusPos + x - p_->cusum_k);
    s.cusNeg = maxf(0.0f, s.cusNeg - x - p_->cusum_k);
    if (s.cusPos > p_->cusum_h || s.cusNeg > p_->cusum_h) s.faults |= F_DRIFT;
  }
  return compared >= 2 && allConsistent;
}

void HealthMonitor::pulseStart(float twin) {
  pulseTwin_ = twin;
  for (int i = 0; i < NSRC; i++) {
    s_[i].pulseStart = s_[i].v;
    s_[i].pulseValid = usable(i);
  }
}

bool HealthMonitor::pulseEnd(float twin) {
  const float expected = twin - pulseTwin_;
  bool responded[NSRC] = {false, false, false};
  bool any = false;
  for (int i = 0; i < NSRC; i++) {
    if (!usable(i) || !s_[i].pulseValid) continue;
    responded[i] = (s_[i].v - s_[i].pulseStart) >= p_->stuck_ratio * expected;
    any = any || responded[i];
  }
  if (expected < p_->stuck_min_expected) return true;  // test not informative
  for (int i = 0; i < NSRC; i++) {
    if (!usable(i) || !s_[i].pulseValid) continue;
    if (responded[i]) { s_[i].stuckStrikes = 0; continue; }
    for (int j = 0; j < NSRC; j++) {
      // Corroborated non-response on 3 consecutive pulses => STUCK
      // (a single miss can be noise or an unusually slow infiltration).
      if (responded[j] && kModality[j] != kModality[i]) {
        if (++s_[i].stuckStrikes >= 3) s_[i].faults |= F_STUCK;
        break;
      }
    }
  }
  return any;
}

}  // namespace td
