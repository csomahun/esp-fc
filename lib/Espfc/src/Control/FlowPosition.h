#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#include <algorithm>
namespace Espfc {
struct FlowPositionSettings {
 int32_t enable=0,auxChannel=6,auxThreshold=1700;
 float kpX=0,kpY=0,maxSpeed=.25f;
 bool valid()const{return (enable==0||enable==1)&&auxChannel>=4&&auxChannel<=15&&auxThreshold>=1000&&auxThreshold<=2000&&
  std::isfinite(kpX)&&kpX>=0&&kpX<=2&&std::isfinite(kpY)&&kpY>=0&&kpY<=2&&std::isfinite(maxSpeed)&&maxSpeed>=.01f&&maxSpeed<=1;}
 bool set(const char* name,float v){if(!std::isfinite(v))return false;auto c=*this;
  if(!strcmp(name,"flow_pos_hold_enable")){if(v!=0&&v!=1)return false;c.enable=int(v);}
  else if(!strcmp(name,"flow_pos_aux_channel")){if(v<4||v>15||v!=floorf(v))return false;c.auxChannel=int(v);}
  else if(!strcmp(name,"flow_pos_aux_threshold")){if(v<1000||v>2000||v!=floorf(v))return false;c.auxThreshold=int(v);}
  else if(!strcmp(name,"flow_pos_kp_x"))c.kpX=v;
  else if(!strcmp(name,"flow_pos_kp_y"))c.kpY=v;
  else if(!strcmp(name,"flow_pos_max_speed_mps"))c.maxSpeed=v;else return false;
  if(!c.valid())return false;
  *this=c;return true;
 }
};
struct FlowPositionState {
 enum Reason:uint8_t {POS_OFF,POS_DISABLED,POS_WAIT_EDGE,POS_DISARMED,POS_RECEIVER,POS_CONFIG,POS_INVALID,POS_LOST,POS_NO_GAIN,POS_ACTIVE,POS_NO_CHANNEL,POS_TIMING_RETAINED,POS_ROTATION_REQUIRED,POS_YAW_INVALID,POS_SAMPLE_STALE};
 float x=0,y=0,localX=0,localY=0,targetX=0,targetY=0,bodyRight=0,bodyForward=0,yawReference=0,yaw=0;
 uint32_t activations=0,losses=0,lastGoodUs=0,sequence=0;
 uint16_t auxRaw=0;Reason reason=POS_OFF;
 bool requested=false,anchored=false,valid=false,active=false,channelPresent=false;
 static const char* name(Reason r){static const char* const names[]={"off","disabled","need_aux_off_on","disarmed","receiver_failsafe","configuration_changed","input_gate_invalid","position_lost_recapture_required","zero_position_gains","active","aux_channel_unavailable","accepted_velocity_timing_retained","rotation_compensation_required","yaw_snapshot_invalid","accepted_velocity_stale"};return names[unsigned(r)];}
 void targetsOff(){targetX=targetY=bodyRight=bodyForward=0;active=false;}
};
// Local X=forward at capture; local Y=right at capture. AHRS axes are F/LEFT/up.
class FlowPositionHold {
public:
 FlowPositionState state;
 static constexpr uint32_t LOST_US=250000;
 static void bodyToLocal(float f,float r,float yaw,float& x,float& y){const float c=cosf(yaw),s=sinf(yaw);x=c*f+s*r;y=-s*f+c*r;}
 static void localToBody(float x,float y,float yaw,float& f,float& r){const float c=cosf(yaw),s=sinf(yaw);f=c*x-s*y;r=s*x+c*y;}
 // eligible excludes pilot stick override: tracking must continue while the pilot moves.
 bool update(const FlowPositionSettings& c,uint32_t revision,uint32_t now,bool armed,bool receiver,bool present,uint16_t aux,
             bool eligible,uint32_t sequence,uint32_t sampleUs,float dt,float right,float forward,float sampleYaw,float currentYaw){
  auto& s=state;const bool wasAnchored=s.anchored;s.targetsOff();s.yaw=std::isfinite(currentYaw)?currentYaw:0;s.auxRaw=aux;s.channelPresent=present;s.requested=present&&aux>c.auxThreshold;
  const bool rising=s.requested&&!_high;_high=s.requested;
  if(!s.requested){_sawLow=receiver&&present;s.anchored=s.valid=false;s.reason=present?FlowPositionState::POS_OFF:FlowPositionState::POS_NO_CHANNEL;return wasAnchored;}
  bool reset=false;
  if(_revision!=revision){_revision=revision;reset=s.anchored;s.anchored=s.valid=false;}
  if(!c.enable||!c.valid()){reset|=s.anchored;s.anchored=s.valid=false;s.reason=FlowPositionState::POS_DISABLED;_sawLow=false;return reset;}
  if(!armed||!receiver||!present){reset|=s.anchored;s.anchored=s.valid=false;s.reason=!armed?FlowPositionState::POS_DISARMED:FlowPositionState::POS_RECEIVER;_sawLow=false;return reset;}
  const bool finite=std::fabs(currentYaw)<=3.142f&&std::fabs(sampleYaw)<=3.142f&&std::isfinite(currentYaw)&&std::isfinite(sampleYaw)&&std::isfinite(dt)&&std::isfinite(right)&&std::isfinite(forward);
  const bool usable=eligible&&finite&&dt>=.005f&&dt<=.12f&&uint32_t(now-sampleUs)<120000;
  if(rising&&_sawLow&&usable){s.x=s.y=s.localX=s.localY=0;s.yawReference=currentYaw;
   s.anchored=s.valid=true;s.sequence=sequence;s.lastGoodUs=now;_sampleUs=sampleUs;++s.activations;reset=true;_sawLow=false;}
  if(!s.anchored){s.reason=FlowPositionState::POS_WAIT_EDGE;return reset;}
  if(s.valid&&uint32_t(now-s.lastGoodUs)>=LOST_US){s.valid=false;++s.losses;reset=true;}
  if(!s.valid){s.reason=FlowPositionState::POS_LOST;return reset;}
  if(!usable){s.reason=FlowPositionState::POS_INVALID;return reset;}
  if(sequence!=s.sequence){
   // Sequence/time corruption is an unobserved motion boundary; latch until recapture.
   if(int32_t(sequence-s.sequence)<=0||int32_t(sampleUs-_sampleUs)<=0){s.valid=false;++s.losses;s.reason=FlowPositionState::POS_LOST;return true;}
   float lx,ly;bodyToLocal(forward,right,sampleYaw-s.yawReference,lx,ly);
   const float x=s.x+lx*dt,y=s.y+ly*dt;
   if(!std::isfinite(x)||!std::isfinite(y)){s.valid=false;++s.losses;s.reason=FlowPositionState::POS_LOST;return true;}
   s.localX=lx;s.localY=ly;s.x=x;s.y=y;s.sequence=sequence;_sampleUs=sampleUs;s.lastGoodUs=sampleUs;
  }
  s.targetX=std::max(-c.maxSpeed,std::min(c.maxSpeed,-c.kpX*s.x));s.targetY=std::max(-c.maxSpeed,std::min(c.maxSpeed,-c.kpY*s.y));
  localToBody(s.targetX,s.targetY,currentYaw-s.yawReference,s.bodyForward,s.bodyRight);
  s.active=c.kpX>0||c.kpY>0;s.reason=s.active?FlowPositionState::POS_ACTIVE:FlowPositionState::POS_NO_GAIN;
  return reset;
 }
private:
 bool _high=false,_sawLow=false;uint32_t _revision=0,_sampleUs=0;
};
// Append-only FLOW_POSITION Blackbox mode. Units mm and mm/s; saturating int16.
inline int16_t flowPositionQ(float v){return std::isfinite(v)?int16_t(lroundf(std::max(-32767.f,std::min(32767.f,v*1000)))):0;}
template<class T> void encodeFlowPosition(const T& t,int16_t* d){const auto& p=t.position;
 d[0]=flowPositionQ(p.x);d[1]=flowPositionQ(p.y);d[2]=flowPositionQ(p.targetX);d[3]=flowPositionQ(p.targetY);
 d[4]=flowPositionQ(t.targetRightVelocity);d[5]=flowPositionQ(t.targetForwardVelocity);
 d[6]=int16_t(uint16_t(p.requested)|(uint16_t(p.anchored)<<1)|(uint16_t(p.valid)<<2)|(uint16_t(p.active)<<3)|
  (uint16_t(t.active)<<4)|(uint16_t(t.pitchActive)<<5)|(uint16_t(!t.inside)<<6)|(uint16_t(!t.pitchInside)<<7)|
  (uint16_t(p.reason)<<8)|(uint16_t(p.channelPresent)<<13)|(uint16_t(t.armed)<<14)|(uint16_t(bool(t.eligibility&(1<<14)))<<15));
 d[7]=int16_t((uint16_t(p.sequence)&1023u)|(uint16_t(t.activeGate.block)<<10));
}
}
