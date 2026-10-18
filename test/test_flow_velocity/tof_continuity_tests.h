#pragma once
// Runtime ordering: driver/filter -> selector -> onFlow/tick -> controller.
struct TofContinuityRig:Rig {
 HoverSettings hc;TofFilter tof;FlowGyroQueue q;FlowHold hold;FlowHoldGates g=gates();
 TofContinuityRig(){hc.tofEnable=1;hc.heightSource=1;tof.state.initialized=true;
  c.velocity.heightOverride=0;c.heightSettings.activateMs=60;sync();m.heightSourcePolicy=1;m.useProducerGyroHistory();}
 void step(uint32_t dt=20000,int mm=600,uint8_t status=11){
  const auto end=now+dt;
  while(now!=end){now+=std::min(1000u,uint32_t(end-now));Diagnostic::ImuSample s;
   s.valid=true;s.sequence=++imuSeq;s.timestampUs=now;s.attitude=Quaternion(1,0,0,0);s.accel=VectorFloat(0,0,Diagnostic::MotionEstimator::GRAVITY);
   m.predict(s,now);q.directSample(now,0,0,true);m.consumeGyro(q,now);
  }
  tof.configure(hc);tof.tick(now);if(mm>=0)tof.sample(uint16_t(mm),status,now,0,0,true,hc);
  const auto h=selectHoverHeight(hc,tof.state,{},now);m.heightSourcePolicy=hc.heightSource;m.height=h;
  Device::FlowSample f;f.valid=true;f.timestampUs=now;f.rawX=-2;f.rawY=2;
  m.onFlow(f,++seq,h,now,true);m.tick(now);
  auto in=input();in.imuValid=m.imuValid;in.imuUs=m.imu.timestampUs;
  in.tofHeightSelected=hc.heightSource==1||h.source==4;in.tofHeightValid=h.valid&&tof.state.fresh(now);
  in.tofHeight=h.meters;in.tofTimestampUs=tof.state.controlTimestampUs();hold.update(in,g,now);
 }
 void ready(){for(unsigned i=0;i<12;++i)step();TEST_ASSERT_TRUE(hold.telemetry.active);}
};
void tof_continuity_bad_startup_then_normal_activation(){
 TofContinuityRig r;r.step(20000,25);r.step(20000,23);
 TEST_ASSERT_FALSE(r.tof.state.lastValidKnown);TEST_ASSERT_FALSE(r.m.controlVelocity.heightValid);TEST_ASSERT_FALSE(r.hold.telemetry.active);
 r.step(20000,500);TEST_ASSERT_TRUE(r.m.controlVelocity.heightValid);
 for(unsigned i=0;i<12;++i)r.step(20000,500);
 TEST_ASSERT_TRUE(r.hold.telemetry.active);TEST_ASSERT_EQUAL_UINT32(1,r.hold.telemetry.activeGate.activations);
}
void tof_continuity_raw_below_min_preserves_pi_and_immediate_recovery(){
 TofContinuityRig r;r.ready();const auto resets=r.hold.telemetry.activeGate.rollResets;
 const auto pitchResets=r.hold.telemetry.activeGate.pitchResets;
 const auto stamp=r.tof.state.lastValidUs;const auto height=r.tof.state.filtered;
 const auto verticalVelocity=r.tof.state.velocity;TEST_ASSERT_TRUE(std::fabs(r.hold.telemetry.velocityIX)>0);
 for(unsigned i=0;i<2;++i){r.step(40000,25);TEST_ASSERT_TRUE(r.m.controlVelocity.heightValid);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);
  TEST_ASSERT_TRUE(r.hold.telemetry.active);TEST_ASSERT_EQUAL_FLOAT(height,r.m.controlVelocity.height);
  TEST_ASSERT_EQUAL_UINT32(stamp,r.tof.state.controlTimestampUs());TEST_ASSERT_EQUAL_FLOAT(verticalVelocity,r.tof.state.velocity);
  TEST_ASSERT_TRUE(std::fabs(r.hold.telemetry.velocityIX)>0);TEST_ASSERT_EQUAL(HeightReject::RAW_BELOW_MIN,r.tof.state.reject);
  TEST_ASSERT_EQUAL_UINT32(25,r.tof.state.distanceMm);}
 const float expected=height+(.1f/(.1f+1/(6.283185307f*r.hc.lpf)))*(.52f-height);
 r.step(20000,520);TEST_ASSERT_EQUAL_FLOAT(r.tof.state.filtered,r.m.controlVelocity.height);
 TEST_ASSERT_FLOAT_WITHIN(1e-6,expected,r.m.controlVelocity.height);TEST_ASSERT_FALSE(r.tof.state.retained);
 TEST_ASSERT_EQUAL_UINT32(r.now,r.tof.state.lastValidUs);TEST_ASSERT_TRUE(r.hold.telemetry.active);
 TEST_ASSERT_EQUAL_UINT32(resets,r.hold.telemetry.activeGate.rollResets);TEST_ASSERT_EQUAL_UINT32(pitchResets,r.hold.telemetry.activeGate.pitchResets);
 TEST_ASSERT_EQUAL_UINT32(1,r.hold.telemetry.activeGate.activations);TEST_ASSERT_EQUAL_UINT32(0,r.hold.telemetry.activeGate.deactivations);
 TEST_ASSERT_EQUAL_UINT32(2,r.tof.state.graceUses);
}
void tof_continuity_keeps_149999_expires_150000_without_velocity_stale(){
 TofContinuityRig r;r.ready();for(unsigned i=0;i<7;++i)r.step(20000,25);
 r.step(9999,25);TEST_ASSERT_TRUE(r.hold.telemetry.active);TEST_ASSERT_TRUE(r.m.controlVelocity.heightValid);
 r.step(1,-1);TEST_ASSERT_FALSE(r.m.controlVelocity.heightValid);TEST_ASSERT_FALSE(r.hold.telemetry.active);
 TEST_ASSERT_EQUAL_UINT32(1,r.tof.state.graceExpirations);r.step(20000,25);TEST_ASSERT_EQUAL_UINT32(1,r.tof.state.graceExpirations);
 // A cached ToF HeightSample cannot bypass its deadline even if a caller leaves valid=true.
 TEST_ASSERT_FALSE(r.m.validHeight({.6f,r.now-150000,true,4},r.now));
}
void tof_continuity_source_and_configuration_change_disqualify_retention(){
 TofContinuityRig r;r.ready();r.step(20000,25);TEST_ASSERT_TRUE(r.tof.state.retained);
 r.hc.heightSource=2;r.step(20000,-1);TEST_ASSERT_FALSE(r.hold.telemetry.active);TEST_ASSERT_FALSE(r.tof.state.retained);
 r.hc.heightSource=1;r.step(20000,25);TEST_ASSERT_FALSE(r.m.controlVelocity.heightValid);
 for(unsigned i=0;i<12;++i)r.step();TEST_ASSERT_TRUE(r.hold.telemetry.active);
 r.hc.minHeight=.1f;r.step(20000,25);TEST_ASSERT_FALSE(r.tof.state.retained);TEST_ASSERT_FALSE(r.hold.telemetry.active);
}
void tof_continuity_raw_failure_cannot_mask_hard_imu_or_tilt(){
 for(unsigned fault=0;fault<3;++fault){TofContinuityRig r;r.ready();
  r.tof.sample(25,4,r.now+1000,fault==0?NAN:fault==1?.5f:0,0,fault!=2,r.hc);
  TEST_ASSERT_FALSE(r.tof.state.fresh(r.now+1000));TEST_ASSERT_FALSE(r.tof.state.retained);
  TEST_ASSERT_EQUAL_UINT32(25,r.tof.state.distanceMm);
 }
}
void tof_continuity_wrap_and_estimator_range_checks(){
 TofFilter f;HoverSettings c;c.tofEnable=1;c.heightSource=1;f.state.initialized=true;
 const uint32_t start=UINT32_MAX-70000;f.sample(600,11,start,0,0,true,c);
 f.sample(25,11,start+80000,0,0,true,c);TEST_ASSERT_TRUE(f.state.fresh(start+149999));
 f.tick(start+150000);TEST_ASSERT_FALSE(f.state.fresh(start+150000));TEST_ASSERT_EQUAL_UINT32(1,f.state.graceExpirations);
 TofContinuityRig r;r.ready();r.c.velocity.maxHeight=.5f;++r.c.revision;r.sync();r.step(20000,25);
 TEST_ASSERT_FALSE(r.m.controlVelocity.heightValid);TEST_ASSERT_FALSE(r.hold.telemetry.active);
}
