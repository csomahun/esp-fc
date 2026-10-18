#pragma once
#include "VL53L0X/VL53L0X.h"
#include "Control/Hover.h"
namespace Espfc { namespace Device {
class TofDevice {
public:
  TofFilter filter;
  // Boot only. No reinitialization/calibration inside a running control loop.
  void begin(BusDevice* bus,const HoverSettings& c) {
    _bus=bus;_enabled=c.tofEnable;
    if(!c.tofEnable){filter.invalidate(TofError::DISABLED_SENSOR);return;}
    if(!bus||!c.valid())return;
    _driver.setBus(bus);_driver.setTimeout(100);
    filter.state.present=_driver.readReg(0xc0)==0xee&&!_driver.io_error;
    if(!filter.state.present)return;
    bool okay=_driver.init()&&!_driver.io_error;
    if(okay)okay=_driver.setMeasurementTimingBudget(33000);
    if(okay)_driver.startContinuous(40);
    filter.state.initialized=okay&&!_driver.io_error;
    _lastSample=_lastPoll=micros();
    if(!filter.state.initialized)filter.invalidate(TofError::BUS);
  }
  // At most ONE short I2C operation per invocation. No measurement-ready loops.
  bool update(uint32_t now,const HoverSettings& c,float roll,float pitch,bool imu) {
    auto& diag=filter.state;
    if(diag.updateCalls){diag.lastUpdateGapUs=now-diag.lastUpdateUs;diag.maxUpdateGapUs=std::max(diag.maxUpdateGapUs,diag.lastUpdateGapUs);}
    ++diag.updateCalls;diag.lastUpdateUs=now;
    filter.configure(c);
    filter.tick(now);
    if(!c.tofEnable){_enabled=false;filter.invalidate(TofError::DISABLED_SENSOR);return false;}
    if(!filter.state.initialized||!_bus)return false;
    // Discard a result latched while disabled; never stamp it as a new measurement.
    if(!_enabled){_enabled=true;_phase=3;_lastSample=now;_lastPoll=now;}
    if(uint32_t(now-_lastSample)>=TofState::FRESH_US){
      if(!_timedOut){++filter.state.timeoutCount;_timedOut=true;}filter.reject(TofError::TIMEOUT,now);
    }
    if(_phase==0&&uint32_t(now-_lastPoll)<5000)return false;
    const uint32_t start=micros();bool okay=true;
    const uint8_t attemptedPhase=_phase;
    if(_phase==0){uint8_t ready=0;okay=_bus->read(0x29,0x13,1,&ready)==1;_lastPoll=now;if(okay&&(ready&7)){_phase=1;diag.readyUs=now;}else if(okay)++diag.notReadyCount;}
    else if(_phase==1){okay=_bus->read(0x29,0x14,12,_result)==12;if(okay){_phase=2;diag.resultReadUs=now;}}
    else {
      const bool discard=_phase==3;
      const uint8_t clear=1;okay=_bus->write(0x29,0x0b,1,&clear);_phase=0;
      if(okay&&!discard){_lastSample=now;_timedOut=false;diag.completionLatencyUs=now-diag.readyUs;filter.sample((uint16_t(_result[10])<<8)|_result[11],(_result[0]>>3)&15,now,roll,pitch,imu,c);}
    }
    auto& s=filter.state;s.transactionUs=micros()-start;s.maxTransactionUs=std::max(s.maxTransactionUs,s.transactionUs);++s.transactions;s.transactionTotalUs+=s.transactionUs;
    // Latch a bus failure off until reboot, preventing repeated timeout stalls.
    if(!okay){s.initialized=false;++s.invalidCount;++s.busFailures;s.lastFailurePhase=attemptedPhase;filter.reject(TofError::BUS,now);_phase=0;}
    s.phase=_phase;
    return true;
  }
private:
  BusDevice* _bus=nullptr;VL53L0X _driver;
  uint32_t _lastSample=0,_lastPoll=0;uint8_t _phase=0,_result[12]={};bool _timedOut=false,_enabled=false;
};
}}
