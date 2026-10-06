#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
namespace Espfc {
// v4 append-only EEPROM block. No estimator state belongs here.
struct HeightSettings {
  float baroLpf=1.5f,accelLpf=8,posGain=2,velGain=1;
  float outlier=.75f,noiseThreshold=.15f;
  float activate=.12f,deactivate=.08f;
  int32_t activateMs=350,lossMs=500;
  float cameraOffset=0;
  bool valid() const {
    const auto r=[](float v,float a,float b){return std::isfinite(v)&&v>=a&&v<=b;};
    return r(baroLpf,.5,5)&&r(accelLpf,2,20)&&r(posGain,.2,5)&&r(velGain,.05,4)&&
      r(outlier,.2,3)&&r(noiseThreshold,.03,1)&&r(activate,.08,1)&&r(deactivate,0,activate-.02f)&&
      activateMs>=250&&activateMs<=2000&&lossMs>=200&&lossMs<=1000&&r(cameraOffset,0,.5);
  }
  bool set(const char* n,float v) {
    if(!std::isfinite(v))return false;
    auto c=*this;
    if(!strcmp(n,"height_baro_lpf_hz"))c.baroLpf=v;
    else if(!strcmp(n,"height_accel_lpf_hz"))c.accelLpf=v;
    else if(!strcmp(n,"height_fusion_pos_gain"))c.posGain=v;
    else if(!strcmp(n,"height_fusion_vel_gain"))c.velGain=v;
    else if(!strcmp(n,"height_baro_outlier_m"))c.outlier=v;
    else if(!strcmp(n,"height_baro_noise_threshold_m"))c.noiseThreshold=v;
    else if(!strcmp(n,"height_camera_ground_offset_m"))c.cameraOffset=v;
    else if(!strcmp(n,"flow_hold_activate_height_m"))c.activate=v;
    else if(!strcmp(n,"flow_hold_deactivate_height_m"))c.deactivate=v;
    else if(!strcmp(n,"flow_hold_activate_delay_ms")) {if(floorf(v)!=v||v<250||v>2000)return false;c.activateMs=int(v);}
    else if(!strcmp(n,"height_baro_timeout_ms")) {if(floorf(v)!=v||v<200||v>1000)return false;c.lossMs=int(v);}
    else return false;
    if(!c.valid())return false;
    *this=c;
    return true;
  }
};
struct HeightTelemetry {
  uint32_t timestampUs=0,baroUs=0,outliers=0;
  float pressure=0,temperature=0,raw=0,median=0,filtered=0,baroVelocity=0; // derivative for diagnostics only
  float noiseMean=0,noiseStd=0,innovation=0,innovationRms=0,trust=1;
  float bodyX=0,bodyY=0,bodyZ=0,accelRaw=0,accelFiltered=0,accelBias=0;
  float flowFiltered=0,flowMedian=0;bool groundConfirmed=false;
  float accelAfter=0;bool stationaryConfirmed=false,fusionValid=false,gyroStationary=false,accelStationary=false;
  float height=0,velocity=0,groundPressure=0,groundMean=0,groundStd=0;
  uint32_t groundSamples=0;
  bool valid=false,baroValid=false,baseline=false,imuValid=false,stationary=false;
  uint8_t source=0; // 0 INVALID, 2 FUSED_BARO_IMU, 3 FILTERED_BARO_FALLBACK
  const char* reason="NO_BASELINE";
  const char* groundResult="COLLECTING";
};
class HeightAirborneGate {
public:
  bool active=false;const char* reason="disarmed";
  void reset(const char* why){active=false;_waiting=false;reason=why;}
  bool update(const HeightTelemetry& h,const HeightSettings& c,bool armed,uint32_t now) {
    if(!armed){reset("disarmed");return false;}
    if(!h.valid||!std::isfinite(h.height)||uint32_t(now-h.timestampUs)>=50000){reset("height_invalid");return false;}
    if(h.height<=c.deactivate){reset("below_deactivate_height");return false;}
    if(active){reason="airborne";return true;}
    if(h.height<c.activate){reset("below_activate_height");return false;}
    if(!_waiting){_waiting=true;_since=now;}
    if(uint32_t(now-_since)>=uint32_t(c.activateMs)*1000u){active=true;reason="airborne";}
    else reason="activation_dwell";
    return active;
  }
private:bool _waiting=false;uint32_t _since=0;
};
}
