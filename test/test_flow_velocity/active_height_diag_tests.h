#pragma once
static FlowHoldInput heightDiagInput(Rig& r,uint16_t mm=500,uint8_t status=11,bool imu=true,float roll=0,uint32_t age=0){
 auto in=r.input();HoverInput hv;hv.config.tofEnable=1;hv.config.heightSource=1;
 TofFilter filter;filter.state.initialized=true;
 filter.sample(mm,status,r.now-age,roll,0,imu,hv.config);hv.tof=filter.state;
 auto selected=selectHoverHeight(hv.config,hv.tof,Diagnostic::HeightSample{},r.now);
 in.velocity.heightGateReason=estimatorHeightRejection(selected,in.config.velocity,r.now,Diagnostic::MotionEstimator::FRESH_US);
 in.velocity.heightGateUs=r.now;
 in.velocity.heightValid=in.velocity.heightGateReason==HeightReject::NONE;
 if(!in.velocity.heightValid){in.velocity.valid=false;in.velocity.gateReason=in.velocity.reason="height_invalid";}
 in.tofDiag.capture(hv,selected,in.config.velocity,in.velocity,r.now,in.velocity.heightGateReason);
 return in;
}
void active_height_same_snapshot_encoding_and_boundaries(){
 Rig r;r.now=400000;r.ready();auto in=heightDiagInput(r,500);FlowHold h;auto g=gates();h.update(in,g,r.now);
 int16_t d[8];h.telemetry.activeHeight.encode(d,r.now);
 TEST_ASSERT_EQUAL(500,d[0]);TEST_ASSERT_EQUAL(500,d[1]);TEST_ASSERT_EQUAL(0,d[2]);TEST_ASSERT_EQUAL(4,uint16_t(d[3])&7);
 TEST_ASSERT_TRUE(uint16_t(d[4])&(1<<7));TEST_ASSERT_TRUE(uint16_t(d[4])&(1<<9));TEST_ASSERT_TRUE(uint16_t(d[4])&(1<<10));
 in=heightDiagInput(r,500,11,true,0,120000);h.update(in,g,r.now);
 TEST_ASSERT_EQUAL(HeightReject::NONE,in.velocity.heightGateReason);TEST_ASSERT_TRUE(in.velocity.heightValid);
 h.telemetry.activeHeight.encode(d,r.now);TEST_ASSERT_EQUAL(120,d[2]);TEST_ASSERT_EQUAL(120,uint16_t(d[3])>>8);
 TEST_ASSERT_EQUAL(HeightReject::NONE,(uint16_t(d[3])>>3)&31);
 TEST_ASSERT_TRUE(uint16_t(d[4])&(1<<12));TEST_ASSERT_TRUE(uint16_t(d[4])&(1<<8));
 Diagnostic::HeightSample hs{.5f,r.now-249999,true,2};
 TEST_ASSERT_EQUAL(HeightReject::NONE,estimatorHeightRejection(hs,r.c.velocity,r.now,250000));
 --hs.timestampUs;TEST_ASSERT_EQUAL(HeightReject::SELECTED_STALE,estimatorHeightRejection(hs,r.c.velocity,r.now,250000));
 in=heightDiagInput(r,500,11,true,0,150000);h.update(in,g,r.now);h.telemetry.activeHeight.encode(d,r.now);
 TEST_ASSERT_EQUAL(INT16_MIN,d[0]);TEST_ASSERT_EQUAL(-1,d[2]);TEST_ASSERT_EQUAL(0,uint16_t(d[3])&7);
 TEST_ASSERT_EQUAL(HeightReject::STALE,(uint16_t(d[5])>>11)&31);
 TEST_ASSERT_EQUAL(AG::HEIGHT,uint16_t(d[5])&63);TEST_ASSERT_FALSE(uint16_t(d[4])&(1<<10));
}
void active_height_independent_failure_counters(){
 Rig r;r.ready();FlowHold h;auto g=gates();
 for(unsigned fault=0;fault<7;++fault){
   auto in=heightDiagInput(r,fault==0?10:fault==1?1800:500,fault==2?5:11,fault!=3,fault==4?.5f:0);
   unsigned cause=fault==0?FlowHeightContext::RAW_BELOW:fault==1?FlowHeightContext::RAW_ABOVE:fault==2?FlowHeightContext::STATUS_INVALID:fault==3?FlowHeightContext::IMU_DEPENDENCY:fault==4?FlowHeightContext::TILT_INVALID:fault==5?FlowHeightContext::BELOW_MIN:FlowHeightContext::ABOVE_MAX;
   if(fault>=5){in.tofDiag.estimatorMin=fault==5?.6f:.1f;in.tofDiag.estimatorMax=fault==6?.4f:3;
     in.tofDiag.reason=fault==5?HeightReject::ESTIMATOR_BELOW_MIN:HeightReject::ESTIMATOR_ABOVE_MAX;
     in.velocity.heightGateReason=in.tofDiag.reason;in.velocity.valid=in.velocity.heightValid=false;in.velocity.gateReason="height_invalid";}
   h.update(in,g,r.now);TEST_ASSERT_TRUE(h.telemetry.activeHeight.counts[cause]>0);
   TEST_ASSERT_TRUE(h.telemetry.activeHeight.armedInvalid[cause]>0);
   if(fault<5)TEST_ASSERT_TRUE(h.telemetry.activeHeight.context.causes&(1<<FlowHeightContext::TOF_INVALID));
 }
 auto in=heightDiagInput(r,10,5,false);h.update(in,g,r.now);
 const auto mask=h.telemetry.activeHeight.context.causes;
 TEST_ASSERT_TRUE(mask&(1<<FlowHeightContext::RAW_BELOW));TEST_ASSERT_TRUE(mask&(1<<FlowHeightContext::STATUS_INVALID));TEST_ASSERT_TRUE(mask&(1<<FlowHeightContext::IMU_DEPENDENCY));
 TEST_ASSERT_FALSE(mask&(1<<FlowHeightContext::TILT_INVALID)); // no independent tilt conclusion without IMU
 TEST_ASSERT_TRUE(h.telemetry.activeHeight.counts[FlowHeightContext::NO_SOURCE]>0);
}
void active_height_latched_failure_and_recovery(){
 Rig r;r.ready();auto in=heightDiagInput(r,10);in.heightFailure.capture(in.tofDiag,in.velocity);
 FlowHold h;auto g=gates();h.update(in,g,r.now);TEST_ASSERT_TRUE(h.telemetry.activeHeight.latched);
 const auto saved=in.heightFailure;
 auto good=heightDiagInput(r,700);in.tofDiag=good.tofDiag; // live ToF recovered, cached FLOW still invalid
 h.update(in,g,r.now+1000);int16_t d[8];h.telemetry.activeHeight.encode(d,r.now+1000);
 TEST_ASSERT_EQUAL(10,d[1]);TEST_ASSERT_TRUE(uint16_t(d[4])&(1<<14));
 TEST_ASSERT_EQUAL(HeightReject::RAW_BELOW_MIN,(uint16_t(d[5])>>11)&31);
 good.heightFailure=saved;good.velocity.sequence++;good.sequence++;h.update(good,g,r.now+2000);
 TEST_ASSERT_FALSE(h.telemetry.activeHeight.latched);h.telemetry.activeHeight.encode(d,r.now+2000);TEST_ASSERT_EQUAL(700,d[0]);
 good.velocity.valid=false;good.velocity.gateReason="height_source_change";good.velocity.heightGateReason=HeightReject::SOURCE_CHANGED;
 good.heightFailure.capture(good.tofDiag,good.velocity);h.update(good,g,r.now+3000);
 TEST_ASSERT_TRUE(h.telemetry.activeHeight.latched);TEST_ASSERT_EQUAL(1,h.telemetry.activeHeight.armedInvalid[FlowHeightContext::SOURCE_CHANGE]);
 h.telemetry.activeHeight.encode(d,r.now+3000);TEST_ASSERT_EQUAL(HeightReject::SOURCE_CHANGED,(uint16_t(d[5])>>6)&31);
 good.velocity.heightGateReason=HeightReject::SOURCE_UNAVAILABLE;good.heightFailure.capture(good.tofDiag,good.velocity);
 h.update(good,g,r.now+4000);TEST_ASSERT_EQUAL(2,h.telemetry.activeHeight.armedInvalid[FlowHeightContext::SOURCE_CHANGE]);
}
void active_height_no_sample_wrap_saturation_and_readonly(){
 Rig r;r.ready();auto in=heightDiagInput(r);FlowHold h;auto g=gates();
 in.tofDiag.source=0;in.tofDiag.flags=0;in.tofDiag.reason=HeightReject::SOURCE_UNAVAILABLE;
 h.update(in,g,r.now);int16_t d[8];h.telemetry.activeHeight.encode(d,r.now);
 TEST_ASSERT_EQUAL(-1,d[1]);TEST_ASSERT_EQUAL(255,uint16_t(d[3])>>8);
 in=heightDiagInput(r);in.tofDiag.timestampUs=100;in.tofDiag.tof.timestampUs=uint32_t(100-400000);in.tofDiag.selectedUs=uint32_t(100-40000000);
 in.tofDiag.tof.distanceMm=65535;in.tofDiag.selected=100;h.update(in,g,r.now);
 h.telemetry.activeHeight.encode(d,r.now+50000);TEST_ASSERT_EQUAL(32767,d[0]);TEST_ASSERT_EQUAL(32767,d[1]);TEST_ASSERT_EQUAL(32767,d[2]);TEST_ASSERT_EQUAL(254,uint16_t(d[3])>>8);TEST_ASSERT_TRUE(uint16_t(d[4])&0x8000);
 struct S{std::string text;void print(const char* p){text+=p;}} s;char b[2048];
 const auto before=h.telemetry.activeHeight;h.telemetry.activeHeight.print(s,b,sizeof(b),r.now);
 TEST_ASSERT_NOT_NULL(strstr(s.text.c_str(),"tof_age_us=400000"));
 TEST_ASSERT_NOT_NULL(strstr(s.text.c_str(),"height_condition=imu_invalid_dependency"));
 TEST_ASSERT_EQUAL_MEMORY(&before,&h.telemetry.activeHeight,sizeof(before));
}
