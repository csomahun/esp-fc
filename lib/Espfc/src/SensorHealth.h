#pragma once
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <algorithm>
namespace Espfc {
struct SensorFreshness {
 std::atomic<uint32_t> lastUs{0}, samples{0}, failures{0}, consecutive{0}, notReady{0},lastFailureUs{0};
 bool enabled=false; // fixed during startup, before control task starts
 void result(int status,uint32_t now){if(status>0){lastUs.store(now);samples.fetch_add(1);consecutive.store(0);}else if(status==0){lastFailureUs=now;failures.fetch_add(1);consecutive.fetch_add(1);}else notReady.fetch_add(1);}
 uint32_t age(uint32_t now)const {if(!samples.load())return UINT32_MAX;const uint32_t d=now-lastUs.load();return d>UINT32_MAX-50000u?0:d;}
 bool fresh(uint32_t now,uint32_t timeout)const{return enabled&&samples.load()&&age(now)<timeout;}
};
struct I2cDeviceHealth {
 std::atomic<uint32_t> address{255},lastSuccessUs{0},lastFailureUs{0},failures{0},consecutive{0},lastError{0},lastRegister{0},lastOperation{0},lastStage{0},lastDurationUs{0},timeouts{0};
 void reset(){address=255;lastSuccessUs=0;lastFailureUs=0;failures=0;consecutive=0;lastError=0;lastRegister=0;lastOperation=0;lastStage=0;lastDurationUs=0;timeouts=0;}
};
struct I2cBusHealth {
 I2cDeviceHealth devices[8];
 std::atomic<uint32_t> failures{0}, consecutive{0}, successes{0}, attempts{0}, recovered{0}, recoveryFailed{0}, lastError{0}, lastAddress{0}, lastRegister{0};
 std::atomic<bool> healthy{false}, recovering{false};
 std::atomic<uint32_t> lastAttempt{0};
 uint32_t goodRun=0,outageAttempts=0,faults=0;bool attempted=false;
 void resetRuntime(){for(auto& d:devices)d.reset();failures=0;consecutive=0;successes=0;lastError=0;lastAddress=0;lastRegister=0;faults=0;goodRun=0;healthy=false;}
 void result(uint8_t error,uint8_t addr,uint8_t reg,uint32_t now=0,bool write=false,uint8_t stage=0,uint32_t duration=0){
  for(auto& d:devices){if(d.address!=255&&d.address!=addr)continue;d.address=addr;
    if(error){d.lastFailureUs=now;++d.failures;++d.consecutive;d.lastError=error;d.lastRegister=reg;d.lastOperation=write?2:1;d.lastStage=stage;d.lastDurationUs=duration;if(error==5)++d.timeouts;}
    else{d.lastSuccessUs=now;d.consecutive=0;}break;}

  if(error){++failures;++consecutive;lastError=error;lastAddress=addr;lastRegister=reg;healthy=false;goodRun=0;++faults;}
  else{++successes;consecutive=0;if(++goodRun>=100){healthy=true;faults=0;}}
 }
 bool recoveryDue(uint32_t now,bool armed)const{return !armed&&faults>=3&&outageAttempts<3&&(!attempted||uint32_t(now-lastAttempt)>=1000000u);}
 void startRecovery(uint32_t now){lastAttempt=now;attempted=true;++outageAttempts;++attempts;recovering=true;healthy=false;}
 void finishRecovery(bool ok){recovering=false;if(ok)++recovered;else ++recoveryFailed;goodRun=0;}
 void rearmRecoveryBudget(bool sensorsFresh){if(sensorsFresh&&healthy.load()){outageAttempts=0;}}
};
struct SensorHealth {
 static constexpr uint32_t GYRO_US=25000,ACCEL_US=100000,BARO_US=250000,MAG_US=250000;
 SensorFreshness gyro,accel,baro,mag;
 std::atomic<uint32_t> filteredGyroSequence{0},filteredGyroUs{0};
 I2cBusHealth* bus=nullptr;
 bool monitoring=false;
 std::atomic<bool> gyroFailsafe{false},accelFailsafe{false};
 std::atomic<uint32_t> gyroTrips{0},accelTrips{0};
 bool gyroFresh(uint32_t now)const{return !monitoring||gyro.fresh(now,GYRO_US);}
 bool accelFresh(uint32_t now)const{return !monitoring||accel.fresh(now,ACCEL_US);}
 bool safe(uint32_t now,bool angle)const{return !monitoring||(gyroFresh(now)&&(!angle||accelFresh(now))&&!gyroFailsafe.load()&&!accelFailsafe.load());}
 void latch(uint32_t now,bool armed,bool angle){if(!monitoring||!armed)return;if(!gyroFresh(now)&&!gyroFailsafe.exchange(true))++gyroTrips;if(angle&&!accelFresh(now)&&!accelFailsafe.exchange(true))++accelTrips;}
 // Producer/actuator task only. Require arm switch OFF and 500 ms uninterrupted
 // good reads; a recovered bus can never automatically resume flight.
 void acknowledge(uint32_t now,bool armSwitch,bool armed){
  const bool needAccel=accelFailsafe.load();
  bool ok=gyroFresh(now)&&(!needAccel||accelFresh(now))&&gyro.consecutive.load()==0&&(!needAccel||accel.consecutive.load()==0);
  const uint32_t gf=gyro.failures.load(),af=accel.failures.load();
  if(gf!=_ackGyroFailures||(needAccel&&af!=_ackAccelFailures))_waiting=false;
  _ackGyroFailures=gf;_ackAccelFailures=af;
  if(!ok||armSwitch||armed){_waiting=false;return;}
  if(!_waiting){_waiting=true;_since=now;_ackSequence=gyro.samples.load();}
  if(uint32_t(now-_since)>=500000u&&gyro.samples.load()!=_ackSequence){gyroFailsafe=false;accelFailsafe=false;}
 }
 struct Event {uint32_t us=0,value=0;uint8_t type=0;};
 Event events[16];uint32_t eventCount=0;
 void event(uint8_t type,uint32_t now,uint32_t value=0){auto& e=events[eventCount++%16];e.us=now;e.value=value;e.type=type;}
 void observe(uint32_t now){
  const SensorFreshness* sensors[]={&gyro,&accel,&baro,&mag};
  const uint32_t limits[]={GYRO_US,ACCEL_US,BARO_US,MAG_US};const uint8_t codes[]={1,6,8,10};
  for(unsigned i=0;i<4;++i){bool stale=monitoring&&sensors[i]->enabled&&!sensors[i]->fresh(now,limits[i]);if(stale!=_stale[i]){event(codes[i]+(stale?0:1),now,sensors[i]->age(now));_stale[i]=stale;}}
 }
 static const char* eventName(uint8_t t){switch(t){case 1:return "I2C STALE GYRO";case 2:return "I2C FRESH GYRO";case 3:return "I2C RECOVERY START";case 4:return "I2C RECOVERY SUCCESS";case 5:return "I2C RECOVERY FAILED";case 6:return "I2C STALE ACCEL";case 7:return "I2C FRESH ACCEL";case 8:return "I2C STALE BARO";case 9:return "I2C FRESH BARO";case 10:return "I2C STALE MAG";case 11:return "I2C FRESH MAG";default:return "UNKNOWN";}}
 void debug(uint32_t now,bool armed,int16_t (&out)[8])const{
  auto cap=[](uint32_t n){return int16_t(std::min(n,32767u));};
  out[0]=cap(gyro.age(now)/1000);out[1]=cap(accel.age(now)/1000);out[2]=cap(baro.age(now)/1000);out[3]=cap(mag.age(now)/1000);
  out[4]=cap(gyro.consecutive.load());out[5]=bus?cap(bus->failures.load()):0;out[6]=bus?cap(bus->attempts.load()):0;
  bool recent=bus&&(bus->recovering.load()||(bus->attempts.load()&&uint32_t(now-bus->lastAttempt)<1000000u));
  out[7]=int16_t(gyro.fresh(now,GYRO_US)|(accel.fresh(now,ACCEL_US)<<1)|(baro.fresh(now,BARO_US)<<2)|(mag.fresh(now,MAG_US)<<3)|((bus&&bus->healthy.load())<<4)|(recent<<5)|(gyroFailsafe.load()<<6)|(armed<<7)|(accelFailsafe.load()<<8));
 }
private:bool _waiting=false,_stale[4]={};uint32_t _since=0,_ackSequence=0,_ackGyroFailures=0,_ackAccelFailures=0;
};
}
