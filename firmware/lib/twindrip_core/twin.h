// SoilTwin - an on-device soil-water-balance model used as a virtual sensor.
//
//   d(theta)/dt = -a * (VPD + e0) * s(theta)  - drainage(theta)  + infiltration
//   s(theta)    = clamp((theta - wp) / (fc - wp), 0, 1)      (water-stress factor)
//   infiltration: pumped water enters a surface store, infiltrates with tau=300 s,
//                 and raises theta by g [index points per mL].
//
// a (drying coefficient) is learned online with scalar recursive least squares
// from clean, pump-free windows; g (pulse gain) is learned from pulse responses.
#pragma once
#include "params.h"

namespace td {

class SoilTwin {
 public:
  void init(const Params& p, float theta0);
  void step(float dt_s, float vpd_kpa, float added_ml);
  void anchor(float theta) { th_ = theta; }

  float theta() const { return th_; }
  float feature(float vpd_kpa, float theta) const;      // x in the RLS model
  float dryingRatePerHour(float vpd_kpa, float theta) const;
  float cumulativeDrying() const { return dryTotal_; }   // [index points]

  void learnDrying(float observed_rate_pph, float x);    // RLS update of a
  void learnGain(float rise_without_drying, float ml);   // EMA update of g

  bool confident() const;
  float a() const { return a_; }
  float g() const { return g_; }
  int dryUpdates() const { return nDry_; }
  int gainUpdates() const { return nGain_; }
  void restore(float a, float g, int nDry, int nGain) { a_ = a; g_ = g; nDry_ = nDry; nGain_ = nGain; }

 private:
  const Params* p_ = 0;
  float th_ = 50, surf_ = 0, dryTotal_ = 0;
  float a_ = 0.3f;   // prior [%/h per kPa]; deliberately not the true value
  float g_ = 0.02f;  // prior [index points per mL]
  float P_ = 1.0f;   // RLS covariance
  int nDry_ = 0, nGain_ = 0;
};

}  // namespace td
