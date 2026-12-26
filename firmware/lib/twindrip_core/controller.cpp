#include "controller.h"
#include <math.h>

namespace td {

static bool inBand(float v) { return v == v && v >= -5.0f && v <= 105.0f; }  // v==v rejects NaN

float TwinDripController::vpd(float t, float rh) {
  float es = 0.6108f * expf(17.27f * t / (t + 237.3f));
  float d = es * (1.0f - rh / 100.0f);
  return d < 0 ? 0 : d;
}

void TwinDripController::init(const Params& p, float t0_s) {
  p_ = p;
  twin_.init(p_, 50.0f);
  health_.init(p_);
  t_ = t0_s;
  lastPulseT_ = t0_s;  // conservative cooldown after every boot / reset
  winStartT_ = t0_s;
  for (int i = 0; i < 120; i++) mlHist_[i] = 0;
  for (int i = 0; i < NSRC; i++) { v_[i] = 0; inRange_[i] = false; }
}

float TwinDripController::fuse(Mode* mode, uint16_t* alarms) {
  int u[NSRC], n = 0, nCap = 0;
  float capSum = 0;
  for (int i = 0; i < NSRC; i++) {
    if (!health_.usable(i)) continue;
    u[n++] = i;
    if (kModality[i] == MOD_CAPACITIVE) { capSum += v_[i]; nCap++; }
  }
  for (int i = 0; i < NSRC; i++)
    if (health_.faults(i)) *alarms |= A_SENSOR_FAULT;

  float est = twin_.theta();
  Mode m;
  if (n >= 2 && health_.modalityConflict()) {
    // Capacitive pair and load cell disagree and nobody can arbitrate:
    // act on the drier estimate (plant safety) and ask for inspection.
    float cap = capSum / nCap;
    est = cap < v_[SRC_LOAD] ? cap : v_[SRC_LOAD];
    m = MODE_DEGRADED;
    *alarms |= A_MODALITY_CONFLICT;
  } else if (n == 3) {
    float a = v_[0], b = v_[1], c = v_[2];
    est = fmaxf(fminf(a, b), fminf(fmaxf(a, b), c));  // median of three
    m = MODE_NORMAL;
  } else if (n == 2 && !health_.pairConflict()) {
    est = 0.5f * (v_[u[0]] + v_[u[1]]);
    m = MODE_NORMAL;
  } else if (n == 1 && twin_.confident() && fabsf(v_[u[0]] - twin_.theta()) <= 2 * p_.agree_tol) {
    est = v_[u[0]];
    m = MODE_DEGRADED;
  } else if (twin_.confident()) {
    m = MODE_TWIN_ONLY;
  } else {
    m = MODE_SAFE_STOP;
  }

  if (m == MODE_TWIN_ONLY) {
    if (twinOnlySince_ < 0) twinOnlySince_ = t_;
    *alarms |= A_TWIN_ONLY;
    if (t_ - twinOnlySince_ > p_.twin_only_max_s) m = MODE_SAFE_STOP;
  } else if (m != MODE_SAFE_STOP) {
    twinOnlySince_ = -1;
  }
  if (!reservoirOk_) { m = MODE_SAFE_STOP; *alarms |= A_RESERVOIR_EMPTY; }
  if (noFlowLatched_) { m = MODE_SAFE_STOP; *alarms |= A_NO_FLOW; }
  if (m == MODE_SAFE_STOP) *alarms |= A_SAFE_STOP;
  *mode = m;
  return est;
}

Outputs TwinDripController::step(const Inputs& in) {
  Outputs out;
  out.pulse_ml = 0;
  out.alarms = 0;
  t_ = in.t_s;
  reservoirOk_ = in.reservoir_ok;

  float vp = in.env_ok ? vpd(in.temp_c, in.rh_pct) : lastVpd_;
  lastVpd_ = vp;

  // --- sources in a common moisture-index scale ---
  for (int i = 0; i < 2; i++) { v_[i] = in.probe[i]; inRange_[i] = inBand(in.probe[i]); }
  if (!loadRefSet_ && in.load_ok && inRange_[0] && inRange_[1] &&
      fabsf(v_[0] - v_[1]) <= p_.agree_tol) {
    loadRefTheta_ = 0.5f * (v_[0] + v_[1]);  // commission load cell against probes
    loadRefG_ = in.load_g;
    loadRefSet_ = true;
  }
  v_[SRC_LOAD] = loadRefSet_ ? loadRefTheta_ + (in.load_g - loadRefG_) / p_.load_g_per_pt : 0;
  inRange_[SRC_LOAD] = loadRefSet_ && in.load_ok && inBand(v_[SRC_LOAD]);

  // --- model + bookkeeping ---
  twin_.step(p_.dt_s, vp, in.delivered_ml);
  mlHist_[mlIdx_] = in.delivered_ml;
  mlIdx_ = (mlIdx_ + 1) % 120;
  if (in.no_flow) noFlowLatched_ = true;

  health_.observe(v_, inRange_, twin_.theta(), twin_.confident());
  float est = fuse(&mode_, &out.alarms);
  bool sensed = mode_ == MODE_NORMAL || mode_ == MODE_DEGRADED;

  if (!twinInit_ && sensed) {
    twin_.anchor(est);
    twinInit_ = true;
    winStartT_ = t_;
    winFusedStart_ = est;
    health_.windowStart(twin_.theta());
  }

  // --- active pulse test: was the last pulse seen by every source? ---
  if (pulsePending_) pulseMl_ += in.delivered_ml;
  if (pulsePending_ && t_ - lastPulseT_ >= p_.soak_s) {
    pulsePending_ = false;
    if (sensed) {
      bool any = health_.pulseEnd(twin_.theta());
      noResponse_ = !any && pulseMl_ > 0;
      out.alarms = 0;
      est = fuse(&mode_, &out.alarms);
      // Gain is learned from the gravimetric source: a direct mass balance,
      // free of the capacitive probes' response lag.
      if (any && health_.usable(SRC_LOAD) && pulseMl_ > 0) {
        float rise = (v_[SRC_LOAD] - pulseLoad_) + (twin_.cumulativeDrying() - pulseDry_);
        twin_.learnGain(rise, pulseMl_);
      }
    }
  }
  if (noResponse_) out.alarms |= A_NO_RESPONSE;

  // --- twin residual window: drift detection, learning, re-anchoring ---
  winX_ += twin_.feature(vp, est);
  winN_++;
  winMl_ += in.delivered_ml;
  if (twinInit_ && t_ - winStartT_ >= p_.window_s && t_ - lastPulseT_ >= 2 * p_.soak_s &&
      !pulsePending_) {
    bool consistent = health_.windowEnd(twin_.theta());
    out.alarms = 0;
    est = fuse(&mode_, &out.alarms);
    if (mode_ == MODE_NORMAL && consistent && winMl_ == 0 && winN_ > 0) {
      float hours = (t_ - winStartT_) / 3600.0f;
      twin_.learnDrying(-(est - winFusedStart_) / hours, winX_ / winN_);
    }
    if (mode_ == MODE_NORMAL || mode_ == MODE_DEGRADED) twin_.anchor(est);
    winStartT_ = t_;
    winFusedStart_ = est;
    winX_ = winMl_ = 0;
    winN_ = 0;
    health_.windowStart(twin_.theta());
  }
  if (mode_ == MODE_TWIN_ONLY) est = twin_.theta();

  // --- irrigation decision: hysteresis + pulse/soak + hard volume cap ---
  if (mode_ == MODE_SAFE_STOP) {
    irrigating_ = false;
  } else {
    if (!irrigating_ && est < p_.band_low) irrigating_ = true;
    if (irrigating_ && est >= p_.band_high) irrigating_ = false;
    float vol = p_.pulse_ml * (mode_ == MODE_TWIN_ONLY ? p_.twin_only_factor : 1.0f);
    float hourMl = 0;
    int steps = (int)(3600.0f / p_.dt_s);
    if (steps > 120) steps = 120;
    for (int k = 1; k <= steps; k++) hourMl += mlHist_[(mlIdx_ - k + 120) % 120];
    if (irrigating_ && t_ - lastPulseT_ >= p_.soak_s) {
      if (hourMl + vol <= p_.max_ml_per_hour) {
        out.pulse_ml = vol;
        lastPulseT_ = t_;
        if (sensed) {
          health_.pulseStart(twin_.theta());
          pulsePending_ = true;
          pulseDry_ = twin_.cumulativeDrying();
          pulseLoad_ = v_[SRC_LOAD];
          pulseMl_ = 0;
        }
      } else {
        out.alarms |= A_VOLUME_CAP;
      }
    }
  }

  out.mode = mode_;
  out.estimate = est;
  out.twin = twin_.theta();
  out.vpd_kpa = vp;
  for (int i = 0; i < NSRC; i++) { out.src[i] = v_[i]; out.faults[i] = health_.faults(i); }
  return out;
}

}  // namespace td
