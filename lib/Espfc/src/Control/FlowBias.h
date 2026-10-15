#pragma once
#include <cmath>
#include <cstdint>

namespace Espfc { namespace Diagnostic {
// Raw counts/frame. Empirical limits from stationary hardware captures (sigma
// X=3..4.31, Y=5.7..7.06), not a manufacturer sensor-quality specification.
struct FlowBiasWindow {
  static constexpr float MAX_STDDEV = 10.f;
  uint32_t count = 0;
  double mean[2] = {}, m2[2] = {};
  void add(double x, double y) {
    ++count; const double v[2] = {x,y};
    for(unsigned a=0;a<2;++a) { const double d=v[a]-mean[a]; mean[a]+=d/count; m2[a]+=d*(v[a]-mean[a]); }
  }
  double sigma(unsigned a) const { return count ? std::sqrt(std::fmax(0.,m2[a]/count)) : 0.; }
  bool quiet() const { return count && std::isfinite(mean[0]) && std::isfinite(mean[1]) && sigma(0)<=MAX_STDDEV && sigma(1)<=MAX_STDDEV; }
  static double tolerance(double sigmaA,unsigned nA,double sigmaB,unsigned nB) {
    return std::fmax(3.,3.*std::sqrt(sigmaA*sigmaA/nA+sigmaB*sigmaB/nB));
  }
  bool consistent(const FlowBiasWindow& other) const {
    if(!count || !other.count)return false;
    for(unsigned a=0;a<2;++a)
      if(std::fabs(mean[a]-other.mean[a])>tolerance(sigma(a),count,other.sigma(a),other.count))return false;
    return true;
  }
};
}}
