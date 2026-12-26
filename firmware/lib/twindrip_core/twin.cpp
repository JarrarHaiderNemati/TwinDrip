#include "twin.h"

namespace td {

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void SoilTwin::init(const Params& p, float theta0) {
  p_ = &p;
  th_ = theta0;
  surf_ = 0;
  dryTotal_ = 0;
}

float SoilTwin::feature(float vpd_kpa, float theta) const {
  float s = clampf((theta - p_->theta_wp) / (p_->theta_fc - p_->theta_wp), 0.0f, 1.0f);
  return (vpd_kpa + p_->e0_kpa) * s;
}

float SoilTwin::dryingRatePerHour(float vpd_kpa, float theta) const {
  float r = a_ * feature(vpd_kpa, theta);
  if (theta > p_->theta_fc) r += 2.0f * (theta - p_->theta_fc);  // fast drainage
  return r;
}

void SoilTwin::step(float dt_s, float vpd_kpa, float added_ml) {
  surf_ += added_ml;
  const float tau_s = 300.0f;
  float infil = surf_ * clampf(dt_s / tau_s, 0.0f, 1.0f);
  surf_ -= infil;
  float dry = dryingRatePerHour(vpd_kpa, th_) * dt_s / 3600.0f;
  dryTotal_ += dry;
  th_ = clampf(th_ - dry + g_ * infil, 0.0f, 100.0f);
}

// Scalar RLS with forgetting factor: y = a * x.
void SoilTwin::learnDrying(float y, float x) {
  if (x < 0.05f) return;  // not informative (very wet night / dry soil)
  const float lambda = 0.98f;
  float k = P_ * x / (lambda + x * P_ * x);
  a_ += k * (y - a_ * x);
  a_ = clampf(a_, 0.01f, 5.0f);
  P_ = (P_ - k * x * P_) / lambda;
  if (P_ > 10.0f) P_ = 10.0f;
  nDry_++;
}

void SoilTwin::learnGain(float rise, float ml) {
  if (ml < 1.0f || rise <= 0.0f) return;
  float est = clampf(rise / ml, 0.001f, 0.2f);
  g_ = (nGain_ == 0) ? est : 0.7f * g_ + 0.3f * est;
  nGain_++;
}

bool SoilTwin::confident() const {
  return nDry_ >= p_->twin_min_dry_updates && nGain_ >= p_->twin_min_gain_updates;
}

}  // namespace td
