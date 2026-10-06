#pragma once
#include "Control/FlowVelocity.h"
#include <cmath>
namespace Espfc { namespace Blackbox {
// One controller-iteration snapshot. No control/filter/cache mutations.
struct FlowRollDiag {
  float lateral=0,correction=0,base=0,final=0,measured=0,desiredRate=0,gyroRate=0;
  uint32_t timestampUs=0,cacheAgeMs=UINT32_MAX;
  FlowReject rejection=FlowReject::FILTER_PRIMING;
  uint8_t flags=0;
  static int16_t quantize(float v,float scale=1) {
    if(!std::isfinite(v))return 0;
    const double x=double(v)*scale;
    return int16_t(lrint(fmax(-32768.,fmin(32767.,x))));
  }
  void fill(int16_t (&out)[8]) const {
    out[0]=quantize(lateral,1000);out[1]=quantize(correction,1000);
    out[2]=quantize(base,100);out[3]=quantize(final,100);out[4]=quantize(measured,100);
    out[5]=int16_t(rejection);out[6]=cacheAgeMs>32767?32767:int16_t(cacheAgeMs);out[7]=flags;
  }
};
}}
