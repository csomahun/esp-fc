#include "Control/FlowGyroQueue.h"
#include "Control/FlowGyroWindow.h"
#pragma once
#include "Control/FlowGyroQueue.h"
#include "Control/FlowGyroWindow.h"

// Read-only capture side channel. Production gyro transport/history are untouched.
class YawTestRecorder {
public:
 using Sample=Diagnostic::FlowYawDiagnostics::Sample;
 void record(uint32_t t,float yaw,bool usable){if(_enabled.load(std::memory_order_acquire))_queue.push(t,yaw,0,usable&&std::isfinite(yaw));}
 // Serial owner; no index reset, no allocations, no waits on the producer.
 void service(uint32_t now,bool enabled){
  if(enabled!=_active){_history.clear();_active=enabled;_enabled.store(enabled,std::memory_order_release);}
  const auto loss=_queue.dropped();if(loss!=_epoch){_history.clear(FlowGyroWindow::QUEUE_OVERFLOW);_epoch=loss;}
  FlowGyroQueue::Sample s;
  for(unsigned i=0;i<FlowGyroQueue::CAPACITY&&_queue.popThrough(now,s);++i){
   if(!_active||s.lossEpoch!=_epoch)continue;
   if(s.valid())_history.add(s.timestamp,s.roll,0);else _history.clear(FlowGyroWindow::IMU_INVALID);
  }
  if(_queue.dropped()!=_epoch){_epoch=_queue.dropped();_history.clear(FlowGyroWindow::QUEUE_OVERFLOW);}
 }
 Sample integrate(uint32_t start,uint32_t end,float guardRate)const{
  const auto r=_history.integrate(start,end);Sample s;s.guardRate=guardRate;s.valid=_active&&r.valid;
  s.tail=r.tail;if(s.valid){s.delta=r.roll;s.rate=r.roll/(uint32_t(end-start)*1e-6f);}return s;
 }
private:
 std::atomic<bool> _enabled{false};bool _active=false;uint32_t _epoch=0;
 FlowGyroQueue _queue;FlowGyroWindow _history;
};

#pragma once
void yaw_diag_zero_signed_and_combined_axes(){
 for(float rate:{0.f,1.5f,-1.5f}){YawTestRecorder d;FlowGyroWindow rp;d.service(100000,true);
  for(uint32_t t=100000;t<=140000;t+=1000){d.record(t,rate,true);d.service(t,true);rp.add(t,.2f,-.3f);}
  const auto a=d.integrate(100000,140000,rate);const auto b=rp.integrate(100000,140000);
  TEST_ASSERT_TRUE(a.valid);TEST_ASSERT_FLOAT_WITHIN(1e-6,rate*.04f,a.delta);TEST_ASSERT_FLOAT_WITHIN(1e-5,rate,a.rate);
  TEST_ASSERT_FLOAT_WITHIN(1e-6,.008,b.roll);TEST_ASSERT_FLOAT_WITHIN(1e-6,-.012,b.pitch);
 }
}
void yaw_diag_wrap_invalid_gap_tail_and_overflow(){
 const uint32_t start=UINT32_MAX-20000;YawTestRecorder d;d.service(start,true);
 for(unsigned k=0;k<=40;++k){uint32_t t=start+k*1000;d.record(t,-2,true);d.service(t,true);}
 TEST_ASSERT_TRUE(d.integrate(start,start+40000,0).valid);TEST_ASSERT_FLOAT_WITHIN(1e-6,-.08,d.integrate(start,start+40000,0).delta);
 TEST_ASSERT_FALSE(d.integrate(start,start+45001,0).valid);
 d.record(start+41000,NAN,true);d.service(start+41000,true);TEST_ASSERT_FALSE(d.integrate(start,start+41000,0).valid);
 for(unsigned k=42;k<=52;++k)d.record(start+k*1000,1,true);
 d.service(start+52000,true);TEST_ASSERT_TRUE(d.integrate(start+42000,start+52000,0).valid);
 d.record(start+63001,1,true);d.service(start+63001,true);TEST_ASSERT_FALSE(d.integrate(start+52000,start+63001,0).valid);
 for(unsigned k=0;k<33;++k)d.record(start+64000+k*1000,1,true);
 d.service(start+97000,true);TEST_ASSERT_FALSE(d.integrate(start+63001,start+97000,0).valid);
 d.service(start+98000,false);TEST_ASSERT_FALSE(d.integrate(start+42000,start+52000,0).valid);
}
void yaw_diag_capture_append_only_and_no_control_mutation(){
 Rig r;r.ready();const auto v=r.m.controlVelocity;const auto settings=r.c.velocity;YawTestRecorder d;
 d.service(r.now-40000,true);for(unsigned k=0;k<=40;++k){const auto t=r.now-40000+k*1000;d.record(t,1.25,true);d.service(t,true);}
 auto yaw=d.integrate(r.now-40000,r.now,1.3);
 Diagnostic::FlowRotationCapture capture;TEST_ASSERT_TRUE(capture.start(r.now-1,1,false));capture.calibrationMode(settings,v.revision,0,0,0);
 capture.observe(v,r.now,false,&yaw);capture.tick(r.now+1000000,false);char out[2048];TEST_ASSERT_TRUE(capture.row(out,sizeof(out)));
 const auto rateText=strstr(out,"gyro_yaw_rad_s=");const auto deltaText=strstr(out,"delta_yaw_rad=");
 TEST_ASSERT_NOT_NULL(rateText);TEST_ASSERT_NOT_NULL(deltaText);
 TEST_ASSERT_FLOAT_WITHIN(1e-5,1.25,atof(rateText+strlen("gyro_yaw_rad_s=")));TEST_ASSERT_FLOAT_WITHIN(1e-6,.05,atof(deltaText+strlen("delta_yaw_rad=")));
 TEST_ASSERT_NOT_NULL(strstr(out,"yaw_integration_valid=1"));TEST_ASSERT_NOT_NULL(strstr(out,"diag_translational_x="));
 TEST_ASSERT_EQUAL_FLOAT(v.deltaRoll,capture.sample(0).deltaRoll);TEST_ASSERT_EQUAL_FLOAT(v.correctedX,capture.sample(0).correctedX);
 TEST_ASSERT_EQUAL_MEMORY(&v,&r.m.controlVelocity,sizeof(v));TEST_ASSERT_EQUAL_MEMORY(&settings,&r.c.velocity,sizeof(settings));
 auto invalid=yaw;invalid.valid=false;Diagnostic::FlowRotationCapture bad;bad.start(r.now-1,1,false);bad.calibrationMode(settings,v.revision,0,0,0);
 bad.observe(v,r.now,false,&invalid);bad.tick(r.now+1000000,false);bad.row(out,sizeof(out));TEST_ASSERT_NOT_NULL(strstr(out,"yaw_integration_valid=0"));
}

void yaw_diag_high_yaw_does_not_bypass_production_guard(){
 Rig r;r.ready();auto imu=r.m.imu;imu.timestampUs=++r.now;imu.sequence=++r.imuSeq;imu.gyro.z=3.f;r.m.predict(imu,r.now);
 YawTestRecorder d;d.service(r.now,true);const auto start=r.now;
 for(unsigned k=0;k<=40;++k){r.now=start+k*1000;imu.timestampUs=r.now;imu.sequence=++r.imuSeq;r.m.predict(imu,r.now);d.record(r.now,3.f,true);d.service(r.now,true);}
 Device::FlowSample f;f.valid=true;f.timestampUs=r.now;r.m.onFlow(f,++r.seq,{1,r.now,true,2},r.now);
 TEST_ASSERT_FALSE(r.m.controlVelocity.valid);TEST_ASSERT_EQUAL(FlowAttitudeReason::YAW_RATE_LIMIT,r.m.controlVelocity.attitudeReason);
 const auto yaw=d.integrate(start,r.now,imu.gyro.z);TEST_ASSERT_TRUE(yaw.valid);TEST_ASSERT_TRUE(r.m.controlVelocity.gyroTimingValid);
 TEST_ASSERT_FLOAT_WITHIN(1e-6,.12,yaw.delta);
}
