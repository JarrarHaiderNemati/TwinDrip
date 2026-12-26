// Synthetic planter for software-in-the-loop (SIL) testing.
// "Truth" soil water + weather + sensor models with labelled fault injection.
// The controllers never see theta directly - only the simulated sensor outputs.
#pragma once
#include <cmath>
#include <random>

namespace sim {

enum FaultType { FT_NONE, FT_DISCONNECT, FT_STUCK, FT_DRIFT, FT_COMMON_DRIFT,
                 FT_ALL_PROBES_LOST, FT_TOTAL_LOSS };

struct FaultSpec {
  FaultType type = FT_NONE;
  int target = 0;        // probe index for single-probe faults
  double t0 = 6 * 86400; // onset
  double rate = 0;       // drift [index points per hour]
};

class Plant {
 public:
  static constexpr int NPROBE = 3;

  explicit Plant(unsigned seed, FaultSpec f) : rng_(seed), f_(f) {
    std::uniform_real_distribution<double> uT(26, 34), uRH(35, 60);
    for (int d = 0; d < 40; d++) {
      Tmean_[d] = uT(rng_);
      RHmean_[d] = uRH(rng_);
      if (d >= 9 && d <= 11) { Tmean_[d] = 38; RHmean_[d] = 25; }  // heatwave
    }
    const double off[NPROBE] = {-1.5, 1.0, 0.5};  // spatial heterogeneity
    for (int i = 0; i < NPROBE; i++) { off_[i] = off[i]; lag_[i] = theta_ + off[i]; }
  }

  // --- weather ---
  double temp(double t) const {
    int d = (int)(t / 86400);
    double h = std::fmod(t, 86400) / 3600;
    return Tmean_[d] + 6 * std::sin(2 * M_PI * (h - 9) / 24);
  }
  double rh(double t) const {
    int d = (int)(t / 86400);
    double h = std::fmod(t, 86400) / 3600;
    double r = RHmean_[d] - 20 * std::sin(2 * M_PI * (h - 9) / 24);
    return r < 10 ? 10 : (r > 95 ? 95 : r);
  }
  static double vpd(double T, double RH) {
    double es = 0.6108 * std::exp(17.27 * T / (T + 237.3));
    return es * (1 - RH / 100);
  }

  // --- truth dynamics ---
  void step(double t, double dt, double ml) {
    surf_ += ml;
    double infil = surf_ * dt / 300.0;
    surf_ -= infil;
    double s = (theta_ - wp_) / (fc_ - wp_);
    s = s < 0 ? 0 : (s > 1 ? 1 : s);
    double growth = 1 + 0.25 * t / (14 * 86400.0);  // plant grows -> uses more water
    double rate = aTrue_ * growth * (vpd(temp(t), rh(t)) + 0.3) * s;  // %/h
    double drain = theta_ > fc_ ? 2.0 * (theta_ - fc_) : 0;
    theta_ += -(rate + drain) * dt / 3600 + gTrue_ * infil;
    if (theta_ < 0) theta_ = 0;
    for (int i = 0; i < NPROBE; i++) lag_[i] += (theta_ + off_[i] - lag_[i]) * dt / 600.0;
  }

  // --- sensors (with fault injection) ---
  double probe(int i, double t) {
    std::normal_distribution<double> n(0, 0.4);
    double v = lag_[i] + n(rng_);
    bool active = t >= f_.t0;
    switch (f_.type) {
      case FT_DISCONNECT: if (active && i == f_.target) v = 130; break;
      case FT_ALL_PROBES_LOST:
      case FT_TOTAL_LOSS: if (active) v = 130; break;
      case FT_STUCK:
        if (active && i == f_.target) { if (!stuckSet_) { stuck_ = v; stuckSet_ = true; } v = stuck_; }
        break;
      case FT_DRIFT: if (active && i == f_.target) v += f_.rate * (t - f_.t0) / 3600; break;
      case FT_COMMON_DRIFT: if (active) v += f_.rate * (t - f_.t0) / 3600; break;
      default: break;
    }
    return v;
  }
  double loadGrams(double t) {
    std::normal_distribution<double> n(0, 2.0);
    return 6000 + theta_ / gTrue_ + surf_ + 2.0 * t / 86400 + n(rng_);  // + plant growth
  }
  bool loadOk(double t) const { return !(f_.type == FT_TOTAL_LOSS && t >= f_.t0); }
  // which probes are truly faulty at time t (ground truth for metrics)
  bool probeFaulty(int i, double t) const {
    if (t < f_.t0) return false;
    switch (f_.type) {
      case FT_DISCONNECT: case FT_STUCK: case FT_DRIFT: return i == f_.target;
      case FT_COMMON_DRIFT: case FT_ALL_PROBES_LOST: case FT_TOTAL_LOSS: return true;
      default: return false;
    }
  }

  double theta() const { return theta_; }
  const FaultSpec& fault() const { return f_; }

 private:
  std::mt19937 rng_;
  FaultSpec f_;
  double Tmean_[40], RHmean_[40];
  double theta_ = 55, surf_ = 0;
  double aTrue_ = 0.6, gTrue_ = 0.03, wp_ = 10, fc_ = 80;
  double off_[NPROBE], lag_[NPROBE];
  bool stuckSet_ = false;
  double stuck_ = 0;
};

}  // namespace sim
