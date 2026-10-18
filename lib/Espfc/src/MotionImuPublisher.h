#pragma once
#include "MotionEstimator.h"
#include "Control/ImuPipelineDiagnostics.h"
namespace Espfc {
// Fusion-owner only. Latest accel snapshot is the work notification; it cannot
// be lost when the independent gyro/control event queue fills. No waits/spins.
class MotionImuPublisher {
public:
  template<class Fuse,class Publish,class Clock>
  bool service(Diagnostic::Mailbox<Diagnostic::ImuSample>& input,uint32_t now,
               ImuPipelineDiagnostics& d,Fuse fuse,Publish publish,Clock clock) {
    using D=ImuPipelineDiagnostics;d.event(D::FUSION_SERVICE,now);
    if(!_sample){d.skip(D::PUBLISH_STORAGE_UNAVAILABLE);return false;}
    if(_pending){
      if(uint32_t(now-_sample->timestampUs)>=Diagnostic::MotionEstimator::IMU_MAX_DT_US){d.skip(D::PUBLISH_EXPIRED);_pending=false;}
      else return deliver(now,d,publish);
    }
    Diagnostic::ImuSample next;
    if(!input.read(next)){d.skip(D::FUSION_INPUT_BUSY);return false;}
    now=clock(); // freshness after the concurrent mailbox read
    if(!next.sequence&&!next.valid){d.skip(D::FUSION_NO_SAMPLE);return false;}
    if(uint32_t(now-next.timestampUs)>=Diagnostic::MotionEstimator::IMU_MAX_DT_US){d.skip(D::FUSION_STALE);return false;}
    if(_haveSequence&&next.sequence==_sequence){d.skip(D::FUSION_DUPLICATE);return false;}
    if(!next.valid||!Diagnostic::MotionEstimator::finite(next.accel)){d.skip(D::FUSION_INVALID);return false;}
    if(_haveSequence){const uint32_t delta=next.sequence-_sequence;if(delta>1&&delta<0x80000000u)d.skip(D::FUSION_COALESCED,delta-1);}
    _sequence=next.sequence;_haveSequence=true;
    d.event(D::FUSION_ATTEMPT,now);
    fuse(next); // attitude and accel now belong to this exact observation
    d.event(D::FUSION_DONE,next.gyroTimestampUs);
    *_sample=next;_pending=true;
    return deliver(next.gyroTimestampUs,d,publish);
  }
private:
  template<class Publish>bool deliver(uint32_t now,ImuPipelineDiagnostics& d,Publish publish){
    using D=ImuPipelineDiagnostics;
    // Fusion may itself have been preempted: never emit an aged result as valid.
    if(uint32_t(now-_sample->timestampUs)>=Diagnostic::MotionEstimator::IMU_MAX_DT_US){d.skip(D::PUBLISH_EXPIRED);_pending=false;return false;}
    d.event(D::PUBLISH_ATTEMPT,now);
    if(!publish(*_sample)){d.skip(D::PUBLISH_BUSY);return false;}
    d.event(D::PUBLISHED,now);
    if(!_sample->valid||!Diagnostic::finiteImu(*_sample))d.skip(D::PUBLISH_INVALID);
    else d.event(D::PUBLISHED_VALID,now);
    _pending=false;return true;
  }
  std::unique_ptr<Diagnostic::ImuSample> _sample{new(std::nothrow) Diagnostic::ImuSample};
  uint32_t _sequence=0;bool _haveSequence=false,_pending=false;
};
}
