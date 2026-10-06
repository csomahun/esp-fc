#pragma once
#include "HeightReplayCodec.h"
#include "Utils/BufferedTx.h"
namespace Espfc { namespace Diagnostic {
// Dedicated host recorder required. Binary, bounded, nonblocking, disarmed only.
class HeightNativeReplay {
public:
 enum {CHECKPOINT=1,CONTEXT=2,IMU=3,PRESSURE=4,TICK=5,VERIFY=6,END=255};
 enum {COMPLETE=0,OVERFLOW=1,ARMED=2,CANCELLED=3,CONFIG_CHANGED=4,BASELINE_LOST=5};
 bool active=false,draining=false;uint32_t records=0,dropped=0;uint8_t result=COMPLETE;
 bool busy()const{return active||draining;}
 bool start(unsigned seconds,uint32_t now,bool armed,HeightEstimator& e){
  if(busy()||armed||!e.state.baseline||!e.state.valid||seconds<1||seconds>60)return false;
  ReplayBytes snapshot(_checkpoint,sizeof(_checkpoint));HeightReplayCodec::checkpoint(snapshot,e);if(!snapshot.ok)return false;
  _tx.reset();_hash=2166136261u;records=dropped=0;result=COMPLETE;_haveI=_haveP=false;_start=now;_duration=seconds*1000000u;_config=e.config;_tau=e.flowFilterTau;_vtau=e.stationaryVelocityTau;_ptau=e.stationaryPositionTau;_footer=false;
  const char* magic="HRP1";for(unsigned i=0;i<4;++i)_tx.write(uint8_t(magic[i]));active=true;draining=false;packet(CHECKPOINT,_checkpoint,snapshot.pos);return true;
 }
 void serviceTime(uint32_t now,bool armed,const HeightEstimator& e){
  if(!active)return;
  if(armed){stop(ARMED);return;}if(!e.state.baseline){stop(BASELINE_LOST);return;}
  if(std::memcmp(&_config,&e.config,sizeof(_config))||_tau!=e.flowFilterTau||_vtau!=e.stationaryVelocityTau||_ptau!=e.stationaryPositionTau){stop(CONFIG_CHANGED);return;}
  if(uint32_t(now-_start)>=_duration)stop(COMPLETE);
 }
 void context(uint32_t now,bool armed,const HeightEstimator& e){serviceTime(now,armed,e);if(!active)return;uint8_t raw[5];ReplayBytes b(raw,sizeof(raw));b.value(now);b.value(armed);packet(CONTEXT,raw,b.pos);}
 void imu(const ImuSample& input,uint32_t now){if(!active||(_haveI&&input.sequence==_iseq))return;_haveI=true;_iseq=input.sequence;auto s=input;uint8_t raw[64];ReplayBytes b(raw,sizeof(raw));HeightReplayCodec::imu(b,now,s);packet(IMU,raw,b.pos);}
 void pressure(const HeightPressureSample& input,uint32_t now){if(!active||(_haveP&&input.sequence==_pseq))return;_haveP=true;_pseq=input.sequence;auto s=input;uint8_t raw[24];ReplayBytes b(raw,sizeof(raw));HeightReplayCodec::pressure(b,now,s);packet(PRESSURE,raw,b.pos);}
 void tick(uint32_t now){if(!active)return;uint8_t raw[4];ReplayBytes b(raw,sizeof(raw));b.value(now);packet(TICK,raw,b.pos);}
 void verify(uint32_t now,const HeightEstimator& e){if(!active)return;uint8_t raw[48];ReplayBytes b(raw,sizeof(raw));b.value(now);auto h=e.state;b.value(h.height);b.value(h.velocity);b.value(h.flowMedian);b.value(h.flowFiltered);b.value(h.filtered);b.value(h.accelBias);b.value(h.valid);b.value(h.stationaryConfirmed);b.value(h.groundConfirmed);b.value(h.source);packet(VERIFY,raw,b.pos);}
 void stop(uint8_t why=CANCELLED){if(!active)return;active=false;draining=true;result=why;}
 template<class Port> void pump(Port& port){
  if(!busy())return;
  if(draining&&!_footer&&_tx.free()>=16){uint8_t raw[13];ReplayBytes b(raw,sizeof(raw));b.value(records);b.value(dropped);b.value(_hash);b.value(result);frame(END,raw,b.pos,false);_footer=true;}
  // Up to 256 bytes per serial-task visit, never more than advertised TX room.
  for(unsigned i=0;i<4&&_tx.size();++i){const int room=port.availableForWrite();if(room<=0)break;_tx.pump(port,room);}
  if(draining&&_footer&&!_tx.size())draining=false;
 }
private:
 Utils::BufferedTx<32768> _tx;uint8_t _checkpoint[2048];bool _footer=false,_haveI=false,_haveP=false;uint32_t _iseq=0,_pseq=0,_start=0,_duration=0,_hash=2166136261u;
 HeightSettings _config;float _tau=0,_vtau=0,_ptau=0;
 void byte(uint8_t v,bool hash){_tx.write(v);if(hash){_hash^=v;_hash*=16777619u;}}
 void frame(uint8_t type,const uint8_t* data,size_t n,bool hash){byte(type,hash);byte(uint8_t(n),hash);byte(uint8_t(n>>8),hash);for(size_t i=0;i<n;++i)byte(data[i],hash);}
 void packet(uint8_t type,const uint8_t* data,size_t n){if(_tx.free()<n+3){++dropped;stop(OVERFLOW);return;}frame(type,data,n,true);++records;}
};
}}
