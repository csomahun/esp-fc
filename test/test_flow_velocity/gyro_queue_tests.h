#pragma once
static void queueFlow(Rig& r,FlowGyroQueue& q,uint32_t t){
 Diagnostic::ImuSample imu;imu.valid=true;imu.timestampUs=t;imu.sequence=++r.imuSeq;
 imu.attitude=Quaternion(1,0,0,0);imu.accel=VectorFloat(0,0,Diagnostic::MotionEstimator::GRAVITY);
 r.m.predict(imu,t);r.m.consumeGyro(q,t);
 Device::FlowSample f;f.valid=true;f.timestampUs=t;
 r.m.onFlow(f,++r.seq,{1,t,true},t);r.now=t;
}
void gyro_queue_preserves_intermediate_samples_and_exact_integral(){
 Rig r;FlowGyroQueue q;r.m.useProducerGyroHistory();
 q.push(1000,1,2,true);queueFlow(r,q,1000);
 // Latest mailbox gyro is zero; every producer observation must still integrate.
 for(unsigned t=2000;t<=41000;t+=1000){TEST_ASSERT_TRUE(q.push(t,1,2,true));if(t==21000)r.m.consumeGyro(q,t);}
 queueFlow(r,q,41000);
 TEST_ASSERT_TRUE(r.m.gyroCoverage.integral.valid);
 TEST_ASSERT_EQUAL_UINT32(41,r.m.gyroCoverage.window.added);
 TEST_ASSERT_EQUAL_UINT32(40,r.m.gyroCoverage.integral.samples);
 TEST_ASSERT_FLOAT_WITHIN(1e-6f,.04f,r.m.gyroCoverage.integral.roll);
 TEST_ASSERT_FLOAT_WITHIN(1e-6f,.08f,r.m.gyroCoverage.integral.pitch);
 TEST_ASSERT_EQUAL_UINT32(41,r.m.gyroCoverage.queue.inserted-r.m.gyroCoverage.queue.fill);
 TEST_ASSERT_EQUAL_UINT32(19000,r.m.gyroCoverage.queue.maxLagUs);
 TEST_ASSERT_EQUAL_UINT32(0,r.m.gyroCoverage.queue.dropped);
}
void gyro_queue_ring_wrap_and_endpoint_cutoff(){
 FlowGyroQueue q;FlowGyroQueue::Sample s;
 for(unsigned batch=0;batch<50;++batch){
  for(unsigned i=0;i<32;++i)TEST_ASSERT_TRUE(q.push(batch*32+i,float(i),-float(i),true));
  for(unsigned i=0;i<32;++i){TEST_ASSERT_TRUE(q.popThrough(batch*32+i,s));TEST_ASSERT_EQUAL_FLOAT(float(i),s.roll);TEST_ASSERT_EQUAL_UINT32(batch*32+i,s.timestamp);}
 }
 TEST_ASSERT_FALSE(q.popThrough(2000,s));
 q.push(3000,1,0,true);TEST_ASSERT_FALSE(q.popThrough(2999,s));TEST_ASSERT_TRUE(q.popThrough(3000,s));
 TEST_ASSERT_EQUAL_UINT32(1601,q.snapshot().inserted-q.snapshot().fill);
}
void gyro_queue_overflow_is_explicit_and_recovers(){
 Rig r;FlowGyroQueue q;r.m.useProducerGyroHistory();
 for(unsigned i=0;i<32;++i)TEST_ASSERT_TRUE(q.push(1000+i*800,1,0,true));
 TEST_ASSERT_FALSE(q.push(26600,0,0,false)); // Lost invalid token cannot be ignored.
 queueFlow(r,q,27000);
 TEST_ASSERT_EQUAL_UINT32(1,r.m.gyroCoverage.queue.dropped);
 TEST_ASSERT_EQUAL_UINT32(32,r.m.gyroCoverage.queue.discarded);
 TEST_ASSERT_EQUAL(FlowGyroWindow::QUEUE_OVERFLOW,r.m.gyroCoverage.window.reason);
 TEST_ASSERT_FALSE(r.m.gyroCoverage.integral.valid);
 for(unsigned t=28000;t<=68000;t+=2000)q.push(t,1,0,true);
 queueFlow(r,q,68000);TEST_ASSERT_FALSE(r.m.gyroCoverage.integral.valid); // no pre-loss anchor
 for(unsigned t=69000;t<=108000;t+=2000)q.push(t,1,0,true);
 queueFlow(r,q,108000);TEST_ASSERT_TRUE(r.m.gyroCoverage.integral.valid);
 TEST_ASSERT_EQUAL_UINT32(1,r.m.gyroCoverage.queue.lossResets);
}
void gyro_queue_invalid_order_and_micros_wrap(){
 Rig r;FlowGyroQueue q;r.m.useProducerGyroHistory();
 const uint32_t start=0xfffff000u;q.push(start,1,0,true);queueFlow(r,q,start);
 for(unsigned dt=1000;dt<=40000;dt+=2000)q.push(start+dt,1,0,true);
 queueFlow(r,q,start+40000);TEST_ASSERT_TRUE(r.m.gyroCoverage.integral.valid);
 q.push(start+41000,0,0,false);q.push(start+42000,1,0,true);
 queueFlow(r,q,start+43000);TEST_ASSERT_FALSE(r.m.gyroCoverage.integral.valid);
 q.push(start+40000,1,0,true);queueFlow(r,q,start+54000);
 TEST_ASSERT_EQUAL_UINT32(1,r.m.gyroCoverage.window.orderErrors);
 TEST_ASSERT_FALSE(r.m.gyroCoverage.integral.valid);
 Diagnostic::ImuSample imu;imu.valid=true;imu.timestampUs=1;imu.attitude=Quaternion(1,0,0,0);
 TEST_ASSERT_TRUE(Diagnostic::MotionEstimator::validGyroPublication(imu,50000));
 TEST_ASSERT_FALSE(Diagnostic::MotionEstimator::validGyroPublication(imu,50001));
 imu.timestampUs=50001;imu.gyro.x=std::numeric_limits<float>::quiet_NaN();
 TEST_ASSERT_FALSE(Diagnostic::MotionEstimator::validGyroPublication(imu,50001));
}
void gyro_queue_preserves_gap_and_tail_limits(){
 FlowGyroQueue q;FlowGyroQueue::Sample s;FlowGyroWindow w;FlowGyroWindow::Diagnostics d;
 q.push(1000,1,0,true);q.push(11000,1,0,true);
 while(q.popThrough(16000,s))w.add(s.timestamp,s.roll,s.pitch);
 TEST_ASSERT_TRUE(w.integrate(1000,16000,&d).valid);
 TEST_ASSERT_FALSE(w.integrate(1000,16001,&d).valid);TEST_ASSERT_EQUAL(FlowGyroWindow::TAIL_GAP,d.reason);
 q.push(21001,1,0,true);while(q.popThrough(22000,s))w.add(s.timestamp,s.roll,s.pitch);
 TEST_ASSERT_FALSE(w.integrate(1000,22000,&d).valid);TEST_ASSERT_EQUAL(FlowGyroWindow::INTERNAL_GAP,d.reason);
}

void gyro_queue_loss_boundary_survives_endpoint_limited_drain(){
 static_assert(sizeof(FlowGyroQueue)<=576,"Bounded transport footprint changed");
 Rig r;FlowGyroQueue q;r.m.useProducerGyroHistory();
 for(unsigned i=0;i<32;++i)q.push(10000+i*1000,1,0,true);
 TEST_ASSERT_FALSE(q.push(42000,0,0,false));
 r.m.consumeGyro(q,5000); // loss observed but every queued record is still in the future
 TEST_ASSERT_EQUAL_UINT32(32,r.m.gyroCoverage.queue.fill);
 TEST_ASSERT_EQUAL_UINT32(1,r.m.gyroCoverage.queue.lossResets);
 queueFlow(r,q,41000);
 TEST_ASSERT_EQUAL_UINT32(32,r.m.gyroCoverage.queue.discarded);
 TEST_ASSERT_EQUAL_UINT32(0,r.m.gyroCoverage.window.added);
 TEST_ASSERT_EQUAL(FlowGyroWindow::QUEUE_OVERFLOW,r.m.gyroCoverage.window.reason);
 q.push(43000,1,0,true);q.push(44000,0,0,false);q.push(45000,1,0,true);
 queueFlow(r,q,50000);
 TEST_ASSERT_FALSE(r.m.gyroCoverage.integral.valid); // intermediate invalid marker clears anchor
 TEST_ASSERT_EQUAL_UINT32(45000,r.m.gyroCoverage.window.oldest);
 TEST_ASSERT_EQUAL_UINT32(1,r.m.gyroCoverage.queue.lossResets);
}

void direct_gyro_rates_timestamps_and_fusion_independence(){
 for(unsigned hz: {400u,500u,800u,1000u}) {
  FlowGyroQueue q; FlowGyroWindow w; FlowGyroQueue::Sample s;
  const uint32_t start=0xfffff000u,dt=1000000/hz;
  // No accel sequence or fusion publication is required by this producer.
  for(unsigned i=0;i<=hz/10;++i){
   const uint32_t t=start+i*dt;
   TEST_ASSERT_TRUE(q.directSample(t,1,-2,true));
   TEST_ASSERT_TRUE(q.popThrough(t,s));TEST_ASSERT_EQUAL_UINT32(t,s.timestamp);
   w.add(s.timestamp,s.roll,s.pitch);
  }
  const auto integral=w.integrate(start,start+100000);
  TEST_ASSERT_TRUE(integral.valid);TEST_ASSERT_FLOAT_WITHIN(1e-6,.1,integral.roll);
  TEST_ASSERT_FLOAT_WITHIN(1e-6,-.2,integral.pitch);
  TEST_ASSERT_EQUAL_UINT32(hz/10+1,q.snapshot().observed);
  TEST_ASSERT_EQUAL_UINT32(dt,q.snapshot().minInterval);
  TEST_ASSERT_EQUAL_UINT32(dt,q.snapshot().meanInterval);
  TEST_ASSERT_TRUE(q.snapshot().direct);
  q.directSample(start+101000,NAN,0,true);q.popThrough(start+101000,s);
  TEST_ASSERT_FALSE(s.valid());TEST_ASSERT_EQUAL_UINT32(1,q.snapshot().invalid);
  q.readFailure(start+102000);q.popThrough(start+102000,s);TEST_ASSERT_FALSE(s.valid());
 }
}

void direct_gyro_repeated_accel_and_delayed_fusion(){
 Rig r;FlowGyroQueue q;r.m.useProducerGyroHistory();
 q.directSample(1000,1,2,true);queueFlow(r,q,1000);
 Diagnostic::ImuSample imu=r.m.imu;
 // Fusion keeps publishing the identical accel sequence, then stops entirely.
 for(uint32_t t=2000;t<=41000;t+=1000){
  if(t<21000)r.m.predict(imu,t);
  q.directSample(t,1,2,true);r.m.consumeGyro(q,t);
 }
 queueFlow(r,q,41000); // delayed fresh fusion publication
 TEST_ASSERT_TRUE(r.m.gyroCoverage.integral.valid);
 TEST_ASSERT_EQUAL_UINT32(41,r.m.gyroCoverage.window.added);
 TEST_ASSERT_FLOAT_WITHIN(1e-6,.04,r.m.gyroCoverage.integral.roll);
 TEST_ASSERT_FLOAT_WITHIN(1e-6,.08,r.m.gyroCoverage.integral.pitch);
 TEST_ASSERT_TRUE(r.m.gyroCoverage.duplicateSequences>0);
 TEST_ASSERT_EQUAL_UINT32(1000,r.m.gyroCoverage.window.maxAddedGap);
}

void direct_gyro_stale_fusion_does_not_clear_history_and_read_failure_does(){
 Rig r;FlowGyroQueue q;r.m.useProducerGyroHistory();
 q.directSample(1000,1,0,true);queueFlow(r,q,1000);
 for(uint32_t t=2000;t<=81000;t+=1000){
  q.directSample(t,1,0,true);r.m.consumeGyro(q,t);
  if(t==41000)queueFlow(r,q,t);
  if(t==61000){auto stale=r.m.imu;stale.sequence=++r.imuSeq;stale.timestampUs=1000;r.m.predict(stale,t);}
 }
 Device::FlowSample f;f.valid=true;f.timestampUs=81000;
 r.m.onFlow(f,++r.seq,{1,81000,true},81000);
 TEST_ASSERT_TRUE(r.m.gyroCoverage.integral.valid);
 TEST_ASSERT_FALSE(r.m.controlVelocity.valid); // stale attitude remains ineligible
 TEST_ASSERT_EQUAL(FlowGyroWindow::IMU_INVALID,r.m.gyroCoverage.reason);
 TEST_ASSERT_FLOAT_WITHIN(1e-6,.04,r.m.gyroCoverage.integral.roll);
 for(uint32_t t=82000;t<=121000;t+=1000){
  if(t==90000)q.readFailure(t);else q.directSample(t,1,0,true);
  r.m.consumeGyro(q,t);
 }
 queueFlow(r,q,121000);
 TEST_ASSERT_FALSE(r.m.gyroCoverage.integral.valid);
 TEST_ASSERT_EQUAL(FlowGyroWindow::HISTORY_LATE,r.m.gyroCoverage.window.reason);
 TEST_ASSERT_EQUAL_UINT32(1,r.m.gyroCoverage.queue.readFailures);
 for(uint32_t t=122000;t<=161000;t+=1000){q.directSample(t,1,0,true);r.m.consumeGyro(q,t);}
 queueFlow(r,q,161000);TEST_ASSERT_TRUE(r.m.gyroCoverage.integral.valid);
 TEST_ASSERT_EQUAL_UINT32(0,r.m.gyroCoverage.queue.dropped);
 int16_t debug[8];r.m.gyroCoverage.encode(debug,161000);
 TEST_ASSERT_TRUE(uint16_t(debug[6])&0x8000u);
 TEST_ASSERT_EQUAL(FlowGyroWindow::OK,(uint16_t(debug[6])>>8)&0x7fu);
 TEST_ASSERT_EQUAL(FlowGyroWindow::OK,uint16_t(debug[6])&0xffu);
}

void imu_grace_preserves_estimator_and_expires_without_refresh(){
 Rig r;r.ready();r.m.useProducerGyroHistory();
 const auto start=r.now,stamp=r.m.imu.timestampUs,corrections=r.m.corrections;
 auto bad=r.m.imu;bad.valid=false;bad.timestampUs=start+1000; // same accel sequence, invalid publication

 r.m.predict(bad,start+1000);r.m.tick(start+1000);
 TEST_ASSERT_TRUE(r.m.imuValid);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);
 TEST_ASSERT_EQUAL_UINT32(stamp,r.m.imu.timestampUs);
 TEST_ASSERT_EQUAL_UINT32(corrections,r.m.corrections);
 bad.timestampUs=start+49999;bad.sequence=++r.imuSeq;r.m.predict(bad,start+49999);r.m.tick(start+49999);
 TEST_ASSERT_TRUE(r.m.controlVelocity.valid);TEST_ASSERT_EQUAL_UINT32(stamp,r.m.imu.timestampUs);
 r.m.tick(start+50000);TEST_ASSERT_FALSE(r.m.imuValid);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
 TEST_ASSERT_EQUAL_UINT32(1,r.m.gyroCoverage.imuGraceExpirations);
}
void imu_grace_recovers_and_hard_invalid_never_retains(){
 Rig r;r.ready();
 for(int i=0;i<3;++i){
  auto bad=r.m.imu;bad.valid=false;bad.timestampUs=r.now+1000;bad.sequence=++r.imuSeq;
  r.m.predict(bad,r.now+1000);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);
  r.frame(0,0);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);
  TEST_ASSERT_TRUE(r.m.controlVelocity.gyroTimingValid);
 }
 auto bad=r.m.imu;bad.euler.x=NAN; // same sequence must still fail hard
 r.m.predict(bad,r.now);TEST_ASSERT_FALSE(r.m.imuValid);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
 Rig recovered;recovered.ready();auto soft=recovered.m.imu;
 soft.valid=false;soft.timestampUs=recovered.now+1000;soft.sequence=++recovered.imuSeq;
 recovered.m.predict(soft,recovered.now+1000);
 soft.valid=true;soft.timestampUs=recovered.now+2000; // same sequence as rejected publication
 recovered.m.predict(soft,recovered.now+2000);recovered.m.tick(recovered.now+50000);
 TEST_ASSERT_TRUE(recovered.m.imuValid);TEST_ASSERT_TRUE(recovered.m.controlVelocity.valid);
 TEST_ASSERT_EQUAL_UINT32(recovered.now+2000,recovered.m.imu.timestampUs);
 Rig ordered;ordered.ready();auto corrupt=ordered.m.imu;
 corrupt.sequence=++ordered.imuSeq;--corrupt.timestampUs;
 ordered.m.predict(corrupt,ordered.now);TEST_ASSERT_FALSE(ordered.m.imuValid);
 Rig future;future.ready();corrupt=future.m.imu;corrupt.timestampUs=future.now+1;
 corrupt.sequence=++future.imuSeq;future.m.predict(corrupt,future.now);TEST_ASSERT_FALSE(future.m.imuValid);
 Diagnostic::MotionEstimator empty;Diagnostic::ImuSample missing;missing.valid=false;
 empty.predict(missing,1000);TEST_ASSERT_FALSE(empty.imuValid);
 Diagnostic::ImuSample last;last.valid=true;last.timestampUs=0xfffff000u;
 last.accel=VectorFloat(0,0,Diagnostic::MotionEstimator::GRAVITY);last.attitude=Quaternion(1,0,0,0);
 auto invalid=last;invalid.valid=false;invalid.timestampUs+=1000;
 TEST_ASSERT_EQUAL(Diagnostic::ImuEligibility::RETAINED,Diagnostic::retainImu(invalid,last,uint32_t(0xfffff000u+49999)));
 TEST_ASSERT_EQUAL(Diagnostic::ImuEligibility::INVALID,Diagnostic::retainImu(invalid,last,uint32_t(0xfffff000u+50000)));
}

void active_pi_survives_imu_and_tof_glitches_without_dwell_reset(){
 Rig r;r.c.velocity.heightOverride=0;r.c.heightSettings.activateMs=60;r.sync();
 r.m.heightSourcePolicy=1;r.m.useProducerGyroHistory();
 FlowHold hold;auto g=gates();HoverSettings cfg;cfg.tofEnable=1;cfg.heightSource=1;
 TofFilter tof;tof.state.initialized=true;
 FlowGyroQueue queue;uint32_t rollResets=0,pitchResets=0;
 for(unsigned frame=0;frame<14;++frame){
  const uint32_t end=r.now+20000;
  while(r.now<end){r.now+=1000;
   auto imu=r.m.imu;imu.accel=VectorFloat(0,0,Diagnostic::MotionEstimator::GRAVITY);
   imu.attitude=Quaternion(1,0,0,0);imu.euler=imu.gyro=VectorFloat(0,0,0);
   imu.timestampUs=r.now;imu.sequence=++r.imuSeq;imu.valid=!(frame==8);
   r.m.predict(imu,r.now);
   queue.directSample(r.now,0,0,true);r.m.consumeGyro(queue,r.now);
  }
  const bool bad=frame==10;
  tof.sample(bad?8190:600,bad?4:11,r.now,0,0,true,cfg);
  const auto height=selectHoverHeight(cfg,tof.state,{},r.now);
  Device::FlowSample f;f.valid=true;f.timestampUs=r.now;f.rawX=-1;f.rawY=1;
  r.m.onFlow(f,++r.seq,height,r.now);r.m.tick(r.now);
  auto in=r.input();in.imuValid=r.m.imuValid;in.imuUs=r.m.imu.timestampUs;
  in.tofHeightSelected=true;in.tofHeightValid=height.valid;in.tofHeight=height.meters;
  in.tofTimestampUs=tof.state.controlTimestampUs();
  const auto out=hold.update(in,g,r.now);
  if(frame>=7){TEST_ASSERT_TRUE(r.m.controlVelocity.valid);TEST_ASSERT_TRUE(hold.telemetry.active);TEST_ASSERT_EQUAL_UINT32(1,hold.telemetry.activeGate.activations);TEST_ASSERT_EQUAL_UINT32(0,hold.telemetry.activeGate.deactivations);}
  if(frame==7){rollResets=hold.telemetry.activeGate.rollResets;pitchResets=hold.telemetry.activeGate.pitchResets;}
  if(frame>7){TEST_ASSERT_EQUAL_UINT32(rollResets,hold.telemetry.activeGate.rollResets);TEST_ASSERT_EQUAL_UINT32(pitchResets,hold.telemetry.activeGate.pitchResets);}
  if(bad){TEST_ASSERT_TRUE(tof.state.retained);TEST_ASSERT_EQUAL_UINT32(8190,tof.state.distanceMm);}
  (void)out;
 }
 TEST_ASSERT_TRUE(r.m.gyroCoverage.imuGraceUses>0);
 TEST_ASSERT_EQUAL_UINT32(0,r.m.gyroCoverage.imuGraceExpirations);
 TEST_ASSERT_EQUAL_UINT32(1,tof.state.graceUses);
 const uint32_t expiry=r.m.imu.timestampUs+50000;
 auto bad=r.m.imu;bad.valid=false;bad.timestampUs=expiry-1;bad.sequence=++r.imuSeq;
 r.m.predict(bad,expiry-1);r.m.tick(expiry-1);
 auto in=r.input();in.imuValid=r.m.imuValid;in.imuUs=r.m.imu.timestampUs;
 hold.update(in,g,expiry-1);TEST_ASSERT_TRUE(hold.telemetry.active);
 r.m.tick(expiry);in.imuValid=r.m.imuValid;in.velocity=r.m.controlVelocity;
 hold.update(in,g,expiry);TEST_ASSERT_FALSE(hold.telemetry.active);
 TEST_ASSERT_EQUAL_UINT32(1,hold.telemetry.activeGate.deactivations);
}
