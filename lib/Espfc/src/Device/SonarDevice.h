#pragma once
#include "Control/Hover.h"
#include "Device/HcSr04.h"
#if defined(ESP32S3)
#include <Arduino.h>
#endif

// Board wiring, kept outside the pulse driver. Override only in reviewed builds.
#ifndef HC_SR04_TRIG_PIN
#define HC_SR04_TRIG_PIN 10
#endif
#ifndef HC_SR04_ECHO_PIN
#define HC_SR04_ECHO_PIN 39
#endif

namespace Espfc { namespace Device {
class SonarDevice {
public:
  static constexpr float MAX_TILT_DEG=25;
  TofFilter filter;
  void begin(const HoverSettings&,const int8_t* pins,unsigned count) {
    auto& s=filter.state;
    for(unsigned i=0;i<count;++i)if(pins[i]==HC_SR04_TRIG_PIN||pins[i]==HC_SR04_ECHO_PIN)s.sonarPinConflict=true;
    if(s.sonarPinConflict){filter.invalidate(TofError::NOT_INITIALIZED);return;}
#if defined(ESP32S3)
    pinMode(HC_SR04_TRIG_PIN,OUTPUT);digitalWrite(HC_SR04_TRIG_PIN,LOW);
    pinMode(HC_SR04_ECHO_PIN,INPUT);
    attachInterruptArg(HC_SR04_ECHO_PIN,interrupt,this,CHANGE);
    s.initialized=true; // Wiring is configured, not proof of a connected sensor.
#endif
  }
  bool update(uint32_t now,const HoverSettings& c,float roll,float pitch,bool imu) {
    auto& s=filter.state;
    s.sonarRoll=roll;s.sonarPitch=pitch;s.sonarImuValid=imu;
    if(s.updateCalls){s.lastUpdateGapUs=now-s.lastUpdateUs;s.maxUpdateGapUs=std::max(s.maxUpdateGapUs,s.lastUpdateGapUs);}
    ++s.updateCalls;s.lastUpdateUs=now;filter.configure(c);filter.tick(now);
    if(!s.initialized)return false;
    if(!c.tofEnable){cancel();_enabled=false;filter.invalidate(TofError::DISABLED_SENSOR);return false;}
    if(!_enabled){_enabled=true;_lastTrigger=now-HcSr04Pulse::PERIOD_US;}
    uint32_t width=0,stamp=0;
    const int result=poll(now,width,stamp);
    if(result){
      if(result<0){++s.timeoutCount;++s.invalidCount;s.timestampUs=now;++s.sequence;s.rangeStatus=0;filter.reject(TofError::TIMEOUT,now);}
      else {
        s.sonarEchoUs=width;const uint32_t mm=HcSr04Pulse::millimeters(width);
        // Existing filter provides range rejection, tilt correction and PT1.
        const bool physical=mm>=HcSr04Pulse::MIN_MM&&mm<=HcSr04Pulse::MAX_MM;
        const bool tilt=std::isfinite(roll)&&std::isfinite(pitch)&&std::fabs(roll)<=MAX_TILT_DEG*.01745329252f&&std::fabs(pitch)<=MAX_TILT_DEG*.01745329252f;
        filter.sample(uint16_t(std::min(mm,uint32_t(UINT16_MAX))),physical?11:0,stamp,roll,pitch,imu&&tilt,c);
        if(!tilt&&imu){filter.invalidate(TofError::TILT);}
        // ISR may finish after the caller captured now; that is not a stale pulse.
        if(int32_t(now-stamp)>=int32_t(TofState::FRESH_US))filter.tick(now);
        s.present=true;
      }
      return true;
    }
    if(uint32_t(now-_lastTrigger)<HcSr04Pulse::PERIOD_US)return false;
#if defined(ESP32S3)
    // Only 12 us bounded trigger generation; echo waiting is entirely asynchronous.
    // An already-high ECHO cannot be mistaken for a fresh pulse.
    if(digitalRead(HC_SR04_ECHO_PIN)){_lastTrigger=now;++s.timeoutCount;++s.invalidCount;s.timestampUs=now;++s.sequence;s.rangeStatus=0;filter.reject(TofError::TIMEOUT,now);return true;}
    digitalWrite(HC_SR04_TRIG_PIN,LOW);delayMicroseconds(2);
    portENTER_CRITICAL(&_mux);const bool started=_pulse.start(micros());portEXIT_CRITICAL(&_mux);
    if(started){digitalWrite(HC_SR04_TRIG_PIN,HIGH);delayMicroseconds(10);digitalWrite(HC_SR04_TRIG_PIN,LOW);_lastTrigger=now;}
#endif
    return true;
  }
private:
  HcSr04Pulse _pulse;
  uint32_t _lastTrigger=0;
  bool _enabled=false;
#if defined(ESP32S3)
  portMUX_TYPE _mux=portMUX_INITIALIZER_UNLOCKED;
  static void interrupt(void* arg);
#endif
  void cancel(){
#if defined(ESP32S3)
    portENTER_CRITICAL(&_mux);
#endif
    _pulse.cancel();
#if defined(ESP32S3)
    portEXIT_CRITICAL(&_mux);
#endif
  }
  int poll(uint32_t now,uint32_t& width,uint32_t& stamp){
#if defined(ESP32S3)
    portENTER_CRITICAL(&_mux);
#endif
    const int result=_pulse.poll(now,width,stamp);
#if defined(ESP32S3)
    portEXIT_CRITICAL(&_mux);
#endif
    return result;
  }
};
}}
