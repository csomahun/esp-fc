#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#include <algorithm>

namespace Espfc {
struct HoverTiming {
  uint32_t lastUs=0,count=0,lastDt=0,minDt=UINT32_MAX,maxDt=0;
  uint64_t totalUs=0;
  void event(uint32_t now){if(count){lastDt=now-lastUs;minDt=std::min(minDt,lastDt);maxDt=std::max(maxDt,lastDt);totalUs+=lastDt;}lastUs=now;++count;}
  double average() const{return count>1?double(totalUs)/(count-1):0;}
};
// Append-only EEPROM block. All enables are integers, never unvalidated bools.
struct HoverSettings {
  int32_t tofEnable=0, altEnable=0, heightSource=0; // AUTO, TOF, BARO_IMU, OVERRIDE
  float minHeight=.05f,maxHeight=1.5f,maxTilt=20,lpf=5,velocityLpf=3;
  float kpHeight=0,kpVelocity=0,kiVelocity=0,maxSpeed=.3f,maxCorrection=.1f,stickDeadband=.1f;
  float minActivationHeight=.12f;
  int32_t recaptureMs=300;
  bool valid() const {
    return (tofEnable==0||tofEnable==1)&&(altEnable==0||altEnable==1)&&heightSource>=0&&heightSource<=3&&
      range(minHeight,.02f,1)&&range(maxHeight,minHeight+.01f,2)&&range(maxTilt,1,45)&&range(lpf,.1f,20)&&range(velocityLpf,.1f,20)&&
      range(kpHeight,0,5)&&range(kpVelocity,0,2)&&range(kiVelocity,0,2)&&range(maxSpeed,.01f,1)&&range(maxCorrection,0,.3f)&&range(stickDeadband,.01f,.3f)&&range(minActivationHeight,.02f,2)&&recaptureMs>=0&&recaptureMs<=5000;
  }
  static bool range(float v,float a,float b){return std::isfinite(v)&&v>=a&&v<=b;}
  bool set(const char* name,float value) {
    if(!std::isfinite(value))return false;
    auto c=*this;
    if(!strcmp(name,"tof_enable")){if(value!=0&&value!=1)return false;c.tofEnable=int(value);}
    else if(!strcmp(name,"alt_hold_enable")){if(value!=0&&value!=1)return false;c.altEnable=int(value);}
    else if(!strcmp(name,"flow_height_source")){if(value<0||value>3||value!=std::floor(value))return false;c.heightSource=int(value);}
    else if(!strcmp(name,"tof_min_height_m"))c.minHeight=value;
    else if(!strcmp(name,"tof_max_height_m"))c.maxHeight=value;
    else if(!strcmp(name,"tof_max_tilt_deg"))c.maxTilt=value;
    else if(!strcmp(name,"tof_lpf_hz"))c.lpf=value;
    else if(!strcmp(name,"tof_velocity_lpf_hz"))c.velocityLpf=value;
    else if(!strcmp(name,"alt_hold_kp_height"))c.kpHeight=value;
    else if(!strcmp(name,"alt_hold_kp_velocity"))c.kpVelocity=value;
    else if(!strcmp(name,"alt_hold_ki_velocity"))c.kiVelocity=value;
    else if(!strcmp(name,"alt_hold_max_vertical_speed_mps"))c.maxSpeed=value;
    else if(!strcmp(name,"alt_hold_max_throttle_correction"))c.maxCorrection=value;
    else if(!strcmp(name,"alt_hold_stick_deadband"))c.stickDeadband=value;
    else if(!strcmp(name,"alt_hold_min_activation_height_m"))c.minActivationHeight=value;
    else if(!strcmp(name,"alt_hold_recapture_ms")){if(value<0||value>5000||value!=std::floor(value))return false;c.recaptureMs=int(value);}
    else return false;
    if(!c.valid())return false;
    *this=c;return true;
  }
};
enum class TofError:uint8_t { NONE,DISABLED_SENSOR,NOT_INITIALIZED,BUS,TIMEOUT,RANGE_STATUS,RANGE,IMU,TILT,STALE };
struct TofState {
  bool initialized=false,present=false,valid=false,velocityValid=false;
  uint16_t distanceMm=0;uint8_t rangeStatus=0;
  uint32_t timestampUs=0,sequence=0,invalidCount=0,timeoutCount=0,transactionUs=0,maxTransactionUs=0,transactions=0;
  uint64_t transactionTotalUs=0;
  float distance=0,vertical=0,filtered=0,velocity=0,rateHz=0,roll=0,pitch=0,tiltFactor=0;
  TofError error=TofError::NOT_INITIALIZED;
  static constexpr uint32_t FRESH_US=150000;
  bool fresh(uint32_t now) const {return valid&&uint32_t(now-timestampUs)<FRESH_US;}
};
class TofFilter {
public:
  TofState state;
  void invalidate(TofError e){state.valid=state.velocityValid=false;state.error=e;_primed=false;}
  void tick(uint32_t now){if(state.valid&&!state.fresh(now))invalidate(TofError::STALE);}
  void sample(uint16_t mm,uint8_t status,uint32_t now,float roll,float pitch,bool imuValid,const HoverSettings& c) {
    const uint32_t elapsed=now-state.timestampUs;
    state.rateHz=state.sequence&&elapsed?1e6f/elapsed:0;
    state.timestampUs=now;++state.sequence;state.distanceMm=mm;state.distance=mm/1000.f;
    state.roll=roll;state.pitch=pitch;state.rangeStatus=status;
    TofError e=TofError::NONE;
    if(!c.tofEnable)e=TofError::DISABLED_SENSOR;
    else if(!state.initialized)e=TofError::NOT_INITIALIZED;
    else if(status!=11)e=TofError::RANGE_STATUS; // ST device RANGECOMPLETE, not PAL status.
    else if(!c.valid()||state.distance<c.minHeight||state.distance>c.maxHeight)e=TofError::RANGE;
    else if(!imuValid||!std::isfinite(roll)||!std::isfinite(pitch))e=TofError::IMU;
    else if(std::fabs(roll)>c.maxTilt*.01745329252f||std::fabs(pitch)>c.maxTilt*.01745329252f)e=TofError::TILT;
    if(e!=TofError::NONE){++state.invalidCount;invalidate(e);return;}
    state.tiltFactor=std::cos(roll)*std::cos(pitch);state.vertical=state.distance*state.tiltFactor;
    if(state.vertical<c.minHeight||state.vertical>c.maxHeight){++state.invalidCount;invalidate(TofError::RANGE);return;}
    const bool timing=_primed&&elapsed>=10000&&elapsed<TofState::FRESH_US;
    const float dt=elapsed*1e-6f,previous=state.filtered;
    if(timing){state.filtered+=alpha(c.lpf,dt)*(state.vertical-state.filtered);state.velocity+=alpha(c.velocityLpf,dt)*((state.filtered-previous)/dt-state.velocity);}
    else {state.filtered=state.vertical;state.velocity=0;}
    state.velocityValid=timing;state.valid=true;state.error=TofError::NONE;_primed=true;
  }
private:
  bool _primed=false;
  static float alpha(float hz,float dt){return dt/(dt+1/(6.283185307f*hz));}
};
struct AltState {
  bool enabled=false,eligible=false,active=false,pilotOverride=false;
  bool baselineValid=false,recapturePending=false;
  uint32_t recaptureElapsedMs=0;
  float throttleInput=0,throttleBaseline=0,throttleDelta=0,stickDeadband=0;
  uint32_t timestampUs=0;
  float target=0,height=0,error=0,velocity=0,targetVelocity=0,p=0,i=0,correction=0,limit=0;
  const char* reason="disabled";
};
class AltitudeHold {
public:
  AltState state;
  // Throttle and correction use the existing [-1,+1] controller coordinate.
  // Capture actual pilot throttle; override is relative to that baseline.
  float update(const HoverSettings& c,const TofState& h,uint32_t now,float throttle,bool armed,bool receiver,bool imu,bool angle) {
    state.enabled=c.altEnable;state.timestampUs=now;state.height=h.filtered;state.velocity=h.velocity;state.limit=c.maxCorrection;
    state.throttleInput=throttle;state.stickDeadband=c.stickDeadband;
    state.throttleDelta=state.baselineValid?throttle-state.throttleBaseline:0;
    const char* reason=!c.valid()?"config_invalid":!c.altEnable?"disabled":!armed?"disarmed":!receiver?"rx_or_failsafe":!angle?"angle_required":
      !imu?"imu_or_tilt":!c.tofEnable||!h.initialized||!h.fresh(now)||!h.velocityValid||!std::isfinite(h.filtered)||!std::isfinite(h.velocity)||h.filtered<c.minHeight||h.filtered>c.maxHeight?"tof_invalid":
      !std::isfinite(throttle)||throttle < -1 || throttle > 1?"throttle_invalid":
      h.filtered<=c.minActivationHeight?"below_activation_height":
      c.kpHeight<=0||c.kpVelocity<=0||c.maxCorrection<=0?"gains_unconfigured":nullptr;
    if(reason){reset(reason);return throttle;}
    if(state.active&&std::fabs(state.throttleDelta)>c.stickDeadband){
      clearCorrection();state.recapturePending=true;state.pilotOverride=true;
      _stableThrottle=throttle;_stableSince=now;state.recaptureElapsedMs=0;
    }
    if(state.recapturePending){
      // Anchor the stable window, not the previous loop, so a slow cumulative
      // stick ramp cannot pass the debounce merely through small loop steps.
      if(std::fabs(throttle-_stableThrottle)>c.stickDeadband){_stableThrottle=throttle;_stableSince=now;}
      state.recaptureElapsedMs=uint32_t(now-_stableSince)/1000;
      if(state.recaptureElapsedMs<uint32_t(c.recaptureMs)){
        state.eligible=false;state.reason="pilot_override";return throttle;
      }
    }
    state.eligible=true;
    if(!state.active){
      state.target=h.filtered;state.throttleBaseline=throttle;state.baselineValid=true;state.throttleDelta=0;
      state.recapturePending=state.pilotOverride=false;state.recaptureElapsedMs=0;
      _sequence=h.sequence;_sampleUs=h.timestampUs;state.active=true;state.reason="active";
      state.p=state.i=state.correction=state.error=state.targetVelocity=0;return throttle;
    }
    if(h.sequence!=_sequence){
      float dt=uint32_t(h.timestampUs-_sampleUs)*1e-6f;_sequence=h.sequence;_sampleUs=h.timestampUs;
      if(dt<=0||dt>=.15f){reset("sample_timing");return throttle;}
      state.error=state.target-h.filtered;state.targetVelocity=clamp(c.kpHeight*state.error,-c.maxSpeed,c.maxSpeed);
      float error=state.targetVelocity-h.velocity;state.p=c.kpVelocity*error;
      float candidate=clamp(state.i+c.kiVelocity*error*dt,-c.maxCorrection,c.maxCorrection);
      const float low=std::max(-c.maxCorrection,-1-state.throttleBaseline),high=std::min(c.maxCorrection,1-state.throttleBaseline);
      if(!((state.p+candidate>high&&error>0)||(state.p+candidate<low&&error<0)))state.i=candidate;
      state.correction=clamp(state.p+state.i,low,high);
    }
    return clamp(state.throttleBaseline+state.correction,-1,1);
  }
private:
  uint32_t _sequence=0,_sampleUs=0,_stableSince=0;
  float _stableThrottle=0;
  void clearCorrection(){state.active=false;state.p=state.i=state.correction=state.error=state.targetVelocity=0;}
  void reset(const char* reason){clearCorrection();state.eligible=state.baselineValid=state.recapturePending=state.pilotOverride=false;
    state.throttleBaseline=state.throttleDelta=0;state.recaptureElapsedMs=0;state.reason=reason;_stableSince=0;}
  static float clamp(float v,float low,float high){return std::max(low,std::min(high,v));}
};

struct HoverInput {HoverSettings config;TofState tof;uint32_t publishedUs=0;};
inline int16_t hoverLogValue(float v,float scale=1000) {if(!std::isfinite(v))return 0;return int16_t(std::lround(std::max(-32768.f,std::min(32767.f,v*scale))));}
inline void encodeHover(int16_t* d,const HoverInput& in,const AltState& a,uint32_t now) {
  d[0]=hoverLogValue(in.tof.distance);d[1]=hoverLogValue(in.tof.filtered);d[2]=hoverLogValue(in.tof.velocity);
  d[3]=hoverLogValue(a.target);d[4]=hoverLogValue(a.correction);d[5]=hoverLogValue(a.p);d[6]=hoverLogValue(a.i);
  d[7]=(in.config.tofEnable?1:0)|(in.tof.initialized?2:0)|(in.tof.fresh(now)?4:0)|(in.tof.velocityValid?8:0)|
    (a.enabled?16:0)|(a.eligible?32:0)|(a.active?64:0)|(a.pilotOverride?128:0)|(int(in.tof.error)<<8);
}
}
