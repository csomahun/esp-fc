#pragma once
#include <cstdint>
#include <cmath>
#include <cstring>
namespace Espfc {
// v13 append-only configuration block. Integrity is for corruption detection,
// not authentication. All fields have fixed representations (no persisted bool).
struct FlowSavedBias {
  uint32_t flow_saved_bias_valid=0;
  float flow_saved_bias_x=0,flow_saved_bias_y=0;
  uint32_t checksum=0;
  static bool sane(float x,float y){return std::isfinite(x)&&std::isfinite(y)&&std::fabs(x)<=100.f&&std::fabs(y)<=100.f;}
  uint32_t digest()const{
    uint32_t words[3]={flow_saved_bias_valid,0,0};
    std::memcpy(&words[1],&flow_saved_bias_x,4);std::memcpy(&words[2],&flow_saved_bias_y,4);
    uint32_t h=2166136261u;
    for(auto word:words)for(unsigned i=0;i<4;++i){h^=(word>>(i*8))&255u;h*=16777619u;}
    return h;
  }
  bool valid()const{return flow_saved_bias_valid==1&&sane(flow_saved_bias_x,flow_saved_bias_y)&&checksum==digest();}
  bool stage(float x,float y,bool runtimeValid,bool calibrating,bool validationPass,bool armed){
    if(armed||!runtimeValid||calibrating||!validationPass||!sane(x,y))return false;
    flow_saved_bias_valid=1;flow_saved_bias_x=x;flow_saved_bias_y=y;checksum=digest();return true;
  }
  bool clear(bool armed){if(armed)return false;*this=FlowSavedBias();return true;}
};
}
