#pragma once
struct RobustRig:Rig {
 ImuPipelineDiagnostics diag;FlowHold hold;FlowHoldGates g=gates();
 HoverSettings hc;TofFilter tof;FlowGyroQueue queue;
 RobustRig(){m.usePublicationDiagnostics(diag);m.useProducerGyroHistory();c.velocity.heightOverride=0;c.heightSettings.activateMs=60;sync();m.heightSourcePolicy=1;hc.tofEnable=1;hc.heightSource=1;tof.state.initialized=true;
  for(unsigned i=0;i<12;++i)step();
 }
 FlowHoldInput realInput(){auto in=input();in.imuValid=m.imuValid;in.imuUs=m.imu.timestampUs;in.gyroCoverage=m.gyroCoverage;
  const auto height=m.selectedHeight(now);in.tofHeightSelected=true;in.tofHeightValid=height.valid&&tof.state.fresh(now);in.tofHeight=height.meters;in.tofTimestampUs=tof.state.controlTimestampUs();return in;
 }
 void controller(){hold.update(realInput(),g,now);}
 void step(uint32_t dt=20000,bool reliable=true,bool badTof=false,bool softImu=false){
  const auto end=now+dt;
  while(now!=end){const auto n=std::min(uint32_t(1000),uint32_t(end-now));now+=n;
   Diagnostic::ImuSample imu;imu.timestampUs=now;imu.sequence=++imuSeq;imu.valid=!softImu;imu.attitude=Quaternion(1,0,0,0);imu.accel=VectorFloat(0,0,Diagnostic::MotionEstimator::GRAVITY);
   m.predict(imu,now);queue.directSample(now,0,0,true);m.consumeGyro(queue,now);
  }
  tof.sample(badTof?8190:600,badTof?4:11,now,0,0,true,hc);
  Device::FlowSample f;f.valid=true;f.timestampUs=now;f.rawX=-2;f.rawY=2;
  const auto height=selectHoverHeight(hc,tof.state,{},now);m.onFlow(f,++seq,height,now,reliable);m.tick(now);controller();
 }
};
void robustness_isolated_timing_hold_and_recovery_preserve_live_state(){
 RobustRig r;TEST_ASSERT_TRUE(r.hold.telemetry.active);
 const auto old=r.m.controlVelocity;const auto resets=r.hold.telemetry.activeGate.rollResets;
 const auto i=r.hold.telemetry.velocityIX,correction=r.hold.telemetry.correction;
 r.step(35000,false);TEST_ASSERT_TRUE(r.m.controlVelocity.retainedTiming);TEST_ASSERT_TRUE(r.hold.telemetry.active);
 TEST_ASSERT_EQUAL_UINT32(old.sequence,r.m.controlVelocity.sequence);TEST_ASSERT_EQUAL_UINT32(old.timestampUs,r.m.controlVelocity.timestampUs);
 TEST_ASSERT_EQUAL_FLOAT(i,r.hold.telemetry.velocityIX);TEST_ASSERT_EQUAL_FLOAT(correction,r.hold.telemetry.correction);
 TEST_ASSERT_FALSE(r.m.gyroCoverage.integral.valid);TEST_ASSERT_EQUAL_FLOAT(0,r.m.gyroCoverage.integral.roll);
 r.step(35000);TEST_ASSERT_TRUE(r.m.controlVelocity.retainedTiming);TEST_ASSERT_TRUE(r.hold.telemetry.active);
 TEST_ASSERT_EQUAL_FLOAT(i,r.hold.telemetry.velocityIX);
 r.step(35000);TEST_ASSERT_FALSE(r.m.controlVelocity.retainedTiming);TEST_ASSERT_TRUE(r.hold.telemetry.active);
 TEST_ASSERT_EQUAL_UINT32(resets,r.hold.telemetry.activeGate.rollResets);
 TEST_ASSERT_EQUAL_UINT32(0,r.hold.telemetry.activeGate.deactivations);
 TEST_ASSERT_EQUAL_UINT32(1,r.hold.telemetry.activeGate.timingRecoveredWithoutPiReset);
 TEST_ASSERT_EQUAL_UINT32(35000,r.m.gyroCoverage.integral.covered); // interval starts at trustworthy recovery anchor
}
void robustness_repeated_rejects_keep_original_age_and_expire_at_120ms(){
 RobustRig r;const auto stamp=r.m.controlVelocity.timestampUs;const auto seq=r.m.controlVelocity.sequence;
 const auto integral=r.hold.telemetry.velocityIX;
 for(unsigned k=0;k<5;++k){r.step(20000,false);TEST_ASSERT_TRUE(r.hold.telemetry.active);
  TEST_ASSERT_EQUAL_UINT32(stamp,r.m.controlVelocity.timestampUs);TEST_ASSERT_EQUAL_UINT32(seq,r.m.controlVelocity.sequence);
  TEST_ASSERT_EQUAL_FLOAT(integral,r.hold.telemetry.velocityIX);
 }
 r.step(19999,false);TEST_ASSERT_TRUE(r.hold.telemetry.active);
 r.step(1,false);TEST_ASSERT_FALSE(r.hold.telemetry.active);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
 TEST_ASSERT_EQUAL_UINT32(1,r.diag.skipped(ImuPipelineDiagnostics::VELOCITY_RETENTION_EXPIRED));
}
void robustness_all_soft_inputs_preserve_one_active_session(){
 RobustRig r;const auto resets=r.hold.telemetry.activeGate.rollResets;
 r.step(20000,true,true);TEST_ASSERT_TRUE(r.hold.telemetry.active);TEST_ASSERT_TRUE(r.tof.state.retained);
 r.step();r.step(20000,true,false,true);TEST_ASSERT_TRUE(r.hold.telemetry.active);
 r.step();r.step(20000,false);r.step();r.step();
 TEST_ASSERT_TRUE(r.hold.telemetry.active);TEST_ASSERT_EQUAL_UINT32(1,r.hold.telemetry.activeGate.activations);
 TEST_ASSERT_EQUAL_UINT32(0,r.hold.telemetry.activeGate.deactivations);
 TEST_ASSERT_EQUAL_UINT32(resets,r.hold.telemetry.activeGate.rollResets);
 TEST_ASSERT_TRUE(r.m.gyroCoverage.imuGraceUses>0);TEST_ASSERT_TRUE(r.tof.state.graceUses>0);
}
void robustness_timing_hold_does_not_mask_independent_gates(){
 for(unsigned fault=0;fault<17;++fault){RobustRig r;r.step(20000,false);auto in=r.realInput();auto g=r.g;
  if(fault==0)g.armed=false;if(fault==1)in.config.enable=0;if(fault==2)g.angleMode=false;
  if(fault==3)g.receiver=false;if(fault==4){g.noFailsafe=false;g.receiver=false;}if(fault==5)g.throttle=false;
  if(fault==6)in.imuUs=r.now-50000;if(fault==7)in.tofHeightValid=false;
  if(fault==8)++in.config.revision;if(fault==9)in.velocity.lateral=NAN;
  if(fault==10)in.velocity.gyroTimingValid=false;
  if(fault==11){in.config.velocity.rotEnable=1;in.velocity.rotationValid=false;}
  if(fault==12){in.config.timeoutMs=240;r.now=in.velocity.timestampUs+240000;in.publishedUs=in.imuUs=in.flowUs=r.now;}
  if(fault==13)in.flowValid=false;if(fault==14)g.attitude=false;
  if(fault==15)in.config.velocity.kpX=NAN;if(fault==16)in.velocity.longitudinal=INFINITY;
  r.hold.update(in,g,r.now);TEST_ASSERT_FALSE(r.hold.telemetry.active);
 }
 RobustRig r;r.step(20000,false);auto in=r.realInput();auto g=r.g;g.pilotRoll=.5f;
 r.hold.update(in,g,r.now);TEST_ASSERT_FALSE(r.hold.telemetry.active);TEST_ASSERT_TRUE(r.hold.telemetry.pitchActive);
}
void robustness_direct_gyro_loss_immediately_cancels_timing_hold(){
 RobustRig r;r.step(20000,false);r.now+=1000;r.queue.directSample(r.now,NAN,0,true);r.m.consumeGyro(r.queue,r.now);
 r.m.tick(r.now);r.controller();TEST_ASSERT_FALSE(r.m.controlVelocity.valid);TEST_ASSERT_FALSE(r.hold.telemetry.active);
 RobustRig tail;tail.step(20000,false);tail.now+=5000;tail.m.tick(tail.now);tail.controller();TEST_ASSERT_TRUE(tail.hold.telemetry.active);
 ++tail.now;tail.m.tick(tail.now);tail.controller();TEST_ASSERT_FALSE(tail.hold.telemetry.active);
 RobustRig gap;gap.step(20000,false);gap.now+=11001;gap.queue.directSample(gap.now,0,0,true);gap.m.consumeGyro(gap.queue,gap.now);
 gap.m.tick(gap.now);gap.controller();TEST_ASSERT_FALSE(gap.hold.telemetry.active);
 RobustRig loss;loss.step(20000,false);for(unsigned i=0;i<33;++i)loss.queue.directSample(++loss.now,0,0,true);
 loss.m.consumeGyro(loss.queue,loss.now);loss.m.tick(loss.now);loss.controller();TEST_ASSERT_FALSE(loss.hold.telemetry.active);
}
void robustness_exact_attitude_causes_and_hard_failures(){
 using A=FlowAttitudeReason;
 for(unsigned cause=unsigned(A::UNAVAILABLE);cause<=unsigned(A::YAW_RATE_LIMIT);++cause){
  Rig r;ImuPipelineDiagnostics d;r.m.usePublicationDiagnostics(d);r.ready();
  auto s=r.m.imu;s.sequence=++r.imuSeq;s.timestampUs=r.now;
  switch(A(cause)){
   case A::UNAVAILABLE:s.valid=false;break;case A::STALE:r.now+=50000;break;
   case A::ATTITUDE_NONFINITE:s.euler.x=NAN;break;case A::YAW_NONFINITE:s.gyro.z=INFINITY;break;
   case A::GYRO_NONFINITE:s.gyro.x=NAN;break;case A::ACCEL_NONFINITE:s.accel.x=INFINITY;break;
   case A::QUATERNION_NONFINITE:s.attitude.w=NAN;break;case A::QUATERNION_INVALID:s.attitude=Quaternion(0,0,0,0);break;
   case A::TIMESTAMP_FUTURE:++s.timestampUs;break;case A::TIMESTAMP_ORDER:--s.timestampUs;break;
   case A::ROLL_LIMIT:s.euler.x=.35f;break;case A::PITCH_LIMIT:s.euler.y=-.35f;break;case A::YAW_RATE_LIMIT:s.gyro.z=2.001f;break;
   default:break;
  }
  r.m.predict(s,r.now);r.m.tick(r.now);
  if(A(cause)==A::UNAVAILABLE){TEST_ASSERT_TRUE(r.m.controlVelocity.valid);TEST_ASSERT_TRUE(r.m.gyroCoverage.imuRetained);}
  else {TEST_ASSERT_FALSE(r.m.controlVelocity.valid);}
  TEST_ASSERT_TRUE(d.skipped(static_cast<ImuPipelineDiagnostics::Reason>(unsigned(ImuPipelineDiagnostics::ATT_UNAVAILABLE)+cause-1))>0);
 }
 Rig r;ImuPipelineDiagnostics d;r.m.usePublicationDiagnostics(d);r.ready();r.m.resetEstimator();
 TEST_ASSERT_FALSE(r.m.controlVelocity.valid);TEST_ASSERT_EQUAL_UINT32(1,d.skipped(ImuPipelineDiagnostics::ATT_RESET));
}
void robustness_soft_attitude_expiry_and_unsafe_soft_data(){
 RobustRig r;r.step(20000,true,false,true);const auto stamp=r.m.imu.timestampUs;
 r.now=stamp+49999;r.m.tick(r.now);r.controller();TEST_ASSERT_TRUE(r.m.imuValid);
 r.now=stamp+50000;r.m.tick(r.now);r.controller();TEST_ASSERT_FALSE(r.hold.telemetry.active);
 RobustRig unsafe;auto s=unsafe.m.imu;s.sequence=++unsafe.imuSeq;s.valid=false;s.gyro.z=2.1f;
 unsafe.m.predict(s,unsafe.now);unsafe.controller();TEST_ASSERT_FALSE(unsafe.hold.telemetry.active);
}

void robustness_reset_and_corruption_cannot_reuse_cached_attitude(){
 Rig r;ImuPipelineDiagnostics d;r.m.usePublicationDiagnostics(d);r.ready();
 auto s=r.m.imu;r.m.resetEstimator();r.m.predict(s,r.now);TEST_ASSERT_FALSE(r.m.imuValid);
 TEST_ASSERT_EQUAL(FlowAttitudeReason::EXPLICIT_RESET,r.m.controlVelocity.attitudeReason);
 s.sequence=++r.imuSeq;r.m.predict(s,r.now);TEST_ASSERT_TRUE(r.m.imuValid);
 auto corrupt=s;corrupt.sequence=++r.imuSeq;corrupt.timestampUs=r.now+1;
 r.m.predict(corrupt,r.now);TEST_ASSERT_FALSE(r.m.imuValid);
 s.sequence=++r.imuSeq;s.timestampUs=r.now-1;r.m.predict(s,r.now);TEST_ASSERT_FALSE(r.m.imuValid);
 TEST_ASSERT_EQUAL(FlowAttitudeReason::TIMESTAMP_ORDER,r.m.controlVelocity.attitudeReason);
 Diagnostic::MotionEstimator empty;empty.usePublicationDiagnostics(d);Diagnostic::ImuSample none;
 empty.predict(none,0);TEST_ASSERT_FALSE(empty.imuValid);TEST_ASSERT_EQUAL_UINT32(1,d.skipped(ImuPipelineDiagnostics::ATT_NO_SNAPSHOT));
 Rig overflow;overflow.m.usePublicationDiagnostics(d);overflow.ready();
 s=overflow.m.imu;s.sequence=++overflow.imuSeq;s.timestampUs=++overflow.now;s.accel.x=std::numeric_limits<float>::max();
 overflow.m.vxImu=std::numeric_limits<float>::max();overflow.m.predict(s,overflow.now);
 TEST_ASSERT_FALSE(overflow.m.imuValid);TEST_ASSERT_FALSE(overflow.m.controlVelocity.valid);
 TEST_ASSERT_TRUE(d.skipped(ImuPipelineDiagnostics::ATT_INERTIAL_INVALID)>0);
}
