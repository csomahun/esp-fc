#pragma once
using AG=FlowActiveGateDiagnostics;
void active_gate_priority_and_estimator_detail(){
 Rig r;r.ready();auto in=r.input();auto g=gates();g.rxValid=g.noFailsafe=true;
 in.velocity.valid=false;in.velocity.reason=in.velocity.gateReason="gyro_coverage_invalid";
 in.velocity.gyroTimingValid=false;
 FlowHold h;h.update(in,g,r.now);TEST_ASSERT_EQUAL(AG::GYRO,h.telemetry.activeGate.block);
 TEST_ASSERT_EQUAL(2,h.telemetry.activeGate.stats[AG::GYRO].resets);
 g.throttle=false;h.update(in,g,++r.now);TEST_ASSERT_EQUAL(AG::THROTTLE,h.telemetry.activeGate.block);
 g.receiver=false;h.update(in,g,++r.now);TEST_ASSERT_EQUAL(AG::RECEIVER,h.telemetry.activeGate.block);
 g.angleMode=false;h.update(in,g,++r.now);TEST_ASSERT_EQUAL(AG::ANGLE,h.telemetry.activeGate.block);
 g.armed=false;h.update(in,g,++r.now);TEST_ASSERT_EQUAL(AG::DISARMED,h.telemetry.activeGate.block);
 in.config.enable=false;h.update(in,g,++r.now);TEST_ASSERT_EQUAL(AG::MASTER_DISABLED,h.telemetry.activeGate.block);
 TEST_ASSERT_EQUAL(AG::GYRO,h.telemetry.activeGate.estimator);
 for(auto reason:{"height_invalid","gyro_coverage_invalid","flow_timing","attitude_or_yaw","priming","height_source_change","scale_unconfigured","rotation_spike","velocity_outlier"}){
   in=r.input();g=gates();in.velocity.valid=false;in.velocity.reason="velocity_invalid";in.velocity.gateReason=reason;
   h.update(in,g,r.now);TEST_ASSERT_EQUAL(AG::code(reason),h.telemetry.activeGate.block);
   TEST_ASSERT_EQUAL(AG::code(reason),h.telemetry.activeGate.resetRoll);
 }
 in=r.input();in.velocity.revision++;h.update(in,g,r.now);TEST_ASSERT_EQUAL(AG::REVISION,h.telemetry.activeGate.block);
 in=r.input();in.velocity.timestampUs-=120000;h.update(in,g,r.now);TEST_ASSERT_EQUAL(AG::VELOCITY_STALE,h.telemetry.activeGate.block);
}
void active_gate_transitions_dwell_and_independent_override(){
 Rig r;r.ready();auto g=gates();FlowHold h;auto in=r.input();in.config.heightSettings.activateMs=20;
 h.update(in,g,r.now);TEST_ASSERT_EQUAL(AG::DWELL,h.telemetry.activeGate.block);
 TEST_ASSERT_TRUE(h.telemetry.activeGate.flags&(1<<7));TEST_ASSERT_FALSE(h.telemetry.activeGate.active);
 h.update(in,g,r.now+20000);TEST_ASSERT_TRUE(h.telemetry.activeGate.active);
 TEST_ASSERT_EQUAL(1,h.telemetry.activeGate.activations);TEST_ASSERT_EQUAL(AG::ACTIVATION,h.telemetry.activeGate.resetRoll);
 h.update(in,g,r.now+21000);TEST_ASSERT_EQUAL(1000,h.telemetry.activeGate.activeUs);
 TEST_ASSERT_EQUAL(AG::OK,h.telemetry.activeGate.resetRoll);
 g.pilotRoll=.5f;h.update(in,g,r.now+22000);TEST_ASSERT_TRUE(h.telemetry.activeGate.active);
 TEST_ASSERT_EQUAL(AG::OVERRIDE,h.telemetry.activeGate.rollBlock);TEST_ASSERT_EQUAL(AG::OK,h.telemetry.activeGate.pitchBlock);
 TEST_ASSERT_EQUAL(1,h.telemetry.activeGate.overrideRoll);TEST_ASSERT_EQUAL(0,h.telemetry.activeGate.overridePitch);
 h.update(in,g,r.now+23000);TEST_ASSERT_EQUAL(1,h.telemetry.activeGate.overrideRoll);
 TEST_ASSERT_EQUAL(2,h.telemetry.activeGate.overrideRollUpdates);
 g.pilotPitch=.5f;h.update(in,g,r.now+24000);TEST_ASSERT_FALSE(h.telemetry.activeGate.active);
 TEST_ASSERT_EQUAL(1,h.telemetry.activeGate.deactivations);TEST_ASSERT_EQUAL(AG::OVERRIDE,h.telemetry.activeGate.lastDeactivation);
 TEST_ASSERT_EQUAL(4000,h.telemetry.activeGate.longestActiveUs);TEST_ASSERT_EQUAL(2000,h.telemetry.activeGate.stats[AG::OVERRIDE].blockedUs);
 g.pilotRoll=g.pilotPitch=0;h.update(in,g,r.now+25000);TEST_ASSERT_TRUE(h.telemetry.activeGate.active);
 TEST_ASSERT_EQUAL(2,h.telemetry.activeGate.activations);TEST_ASSERT_EQUAL(AG::OVERRIDE,h.telemetry.activeGate.lastDeactivation);
 TEST_ASSERT_EQUAL(20000,h.telemetry.activeGate.stats[AG::DWELL].blockedUs);
}
void active_gate_real_estimator_recovery_and_resets(){
 Rig r;r.ready();FlowHold h;auto g=gates();h.update(r.input(),g,r.now);TEST_ASSERT_TRUE(h.telemetry.activeGate.active);
 const auto resets=h.telemetry.activeGate.rollResets;
 r.frame(0,0,0,0,35000,false);h.update(r.input(),g,r.now);TEST_ASSERT_TRUE(h.telemetry.activeGate.active);
 r.frame(0,0,0,0,35000);h.update(r.input(),g,r.now);TEST_ASSERT_TRUE(h.telemetry.activeGate.active);
 r.frame(0,0,0,0,35000);h.update(r.input(),g,r.now);TEST_ASSERT_TRUE(h.telemetry.activeGate.active);
 TEST_ASSERT_EQUAL_UINT32(resets,h.telemetry.activeGate.rollResets);
 TEST_ASSERT_EQUAL_UINT32(1,h.telemetry.activeGate.timingRecoveredWithoutPiReset);
 r.c.velocity.heightOverride=0;r.sync();r.m.height.valid=false;r.m.tick(r.now);
 TEST_ASSERT_EQUAL_STRING("height_invalid",r.m.controlVelocity.gateReason);
 h.update(r.input(),g,r.now);TEST_ASSERT_EQUAL(AG::HEIGHT,h.telemetry.activeGate.block);
 TEST_ASSERT_EQUAL(1,h.telemetry.activeGate.stats[AG::HEIGHT].deactivations);
}

void active_gate_actual_reset_paths_and_direct_identity(){
 Rig r;r.ready();auto g=gates();FlowHold h;auto in=r.input();h.update(in,g,r.now);
 TEST_ASSERT_EQUAL(2,h.telemetry.activeGate.stats[AG::CONFIG_RESET].resets);
 TEST_ASSERT_EQUAL(2,h.telemetry.activeGate.stats[AG::ACTIVATION].resets);
 auto resetCount=h.telemetry.activeGate.rollResets;h.update(in,g,r.now+1);
 TEST_ASSERT_EQUAL(resetCount,h.telemetry.activeGate.rollResets);
 in.velocity.dt=.001f;h.update(in,g,r.now+2);TEST_ASSERT_EQUAL(AG::PI_DT,h.telemetry.activeGate.resetRoll);
 in.velocity.dt=.04f;in.velocity.lateral=NAN;h.update(in,g,r.now+3);TEST_ASSERT_EQUAL(AG::NONFINITE,h.telemetry.activeGate.resetRoll);
 in.velocity.lateral=0;in.config.velocity.kpX=in.config.velocity.kiX=0;h.update(in,g,r.now+4);TEST_ASSERT_EQUAL(AG::GAIN,h.telemetry.activeGate.resetRoll);
 in.config.velocity.mode=0;h.update(in,g,r.now+5);TEST_ASSERT_EQUAL(AG::DIRECT,h.telemetry.activeGate.block);
 TEST_ASSERT_FALSE(h.telemetry.activeGate.active);TEST_ASSERT_EQUAL(AG::DIRECT,h.telemetry.activeGate.resetRoll);
 FlowVelocityPi p;p.update(1,.04f,1,1,0,.2f,1,true);TEST_ASSERT_TRUE(p.active);TEST_ASSERT_EQUAL_FLOAT(0,p.output);
 p.update(1,.04f,2,1,0,.2f,1,true);TEST_ASSERT_EQUAL_FLOAT(-1,p.output);TEST_ASSERT_EQUAL(1,p.resets);
 p.update(1,.04f,2,1,0,.2f,1,true);TEST_ASSERT_EQUAL_FLOAT(-1,p.output);TEST_ASSERT_EQUAL(1,p.resets);
}
void active_gate_encoding_status_time_wrap(){
 Rig r;r.ready();FlowHold h;auto g=gates();g.rxValid=g.noFailsafe=true;auto in=r.input();
 const uint32_t start=0xffffff00u;in.publishedUs=in.flowUs=in.imuUs=in.height.timestampUs=in.velocity.timestampUs=start;
 h.update(in,g,start);h.update(in,g,start+2000u);auto& d=h.telemetry.activeGate;
 TEST_ASSERT_EQUAL(2000,d.activeUs);TEST_ASSERT_EQUAL(2000,d.longestActiveUs);
 int16_t out[8];d.encode(out,start+2000u);TEST_ASSERT_EQUAL(d.flags&65535,uint16_t(out[0]));
 TEST_ASSERT_TRUE(uint16_t(out[1])&(1<<2));TEST_ASSERT_FALSE(uint16_t(out[1])&0x8000);
 TEST_ASSERT_EQUAL(2,out[7]);d.encode(out,start+52000u);TEST_ASSERT_TRUE(uint16_t(out[1])&0x8000);
 struct S{std::string text;void print(const char* p){text+=p;}} s;
 char buf[768];const auto old=d;d.print(s,buf,sizeof(buf),start+2000u);
 TEST_ASSERT_NOT_NULL(strstr(s.text.c_str(),"controller_active=1"));
 TEST_ASSERT_NOT_NULL(strstr(s.text.c_str(),"active_duration_us=2000"));
 TEST_ASSERT_NOT_NULL(strstr(s.text.c_str(),"reason=height_invalid"));
 TEST_ASSERT_EQUAL_MEMORY(&old,&d,sizeof(d));
}

void active_gate_sensor_priority_and_airborne_loss(){
 Rig r;r.ready();auto in=r.input();auto g=gates();FlowHold h;
 in.velocity.valid=false;in.velocity.gateReason="attitude_or_yaw";
 in.flowUs=r.now-120000;h.update(in,g,r.now);TEST_ASSERT_EQUAL(AG::FLOW_STALE,h.telemetry.activeGate.block);
 in.flowValid=false;h.update(in,g,r.now);TEST_ASSERT_EQUAL(AG::FLOW_INVALID,h.telemetry.activeGate.block);
 in.calibrated=false;h.update(in,g,r.now);TEST_ASSERT_EQUAL(AG::BIAS,h.telemetry.activeGate.block);
 in.imuValid=false;h.update(in,g,r.now);TEST_ASSERT_EQUAL(AG::IMU,h.telemetry.activeGate.block);
 in.publishedUs=r.now-50000;h.update(in,g,r.now);TEST_ASSERT_EQUAL(AG::SOURCE_STALE,h.telemetry.activeGate.block);
 in=r.input();h.update(in,g,r.now);TEST_ASSERT_TRUE(h.telemetry.activeGate.active);
 in.height.valid=false;h.update(in,g,r.now+1000);TEST_ASSERT_EQUAL(AG::HEIGHT,h.telemetry.activeGate.block);
 TEST_ASSERT_EQUAL(AG::HEIGHT,h.telemetry.activeGate.airborneReason);
 TEST_ASSERT_EQUAL(1,h.telemetry.activeGate.stats[AG::HEIGHT].deactivations);
 in.height.valid=true;in.height.height=0;h.update(in,g,r.now+2000);TEST_ASSERT_EQUAL(AG::BELOW_DEACTIVATE,h.telemetry.activeGate.block);
 in.height.height=(in.config.heightSettings.activate+in.config.heightSettings.deactivate)/2;
 h.update(in,g,r.now+3000);TEST_ASSERT_EQUAL(AG::BELOW_ACTIVATE,h.telemetry.activeGate.block);
 in=r.input();in.velocity.timingValid=false;h.update(in,g,r.now+4000);TEST_ASSERT_EQUAL(AG::TIMING,h.telemetry.activeGate.block);
 in.velocity.timingValid=true;in.velocity.gyroTimingValid=false;h.update(in,g,r.now+5000);TEST_ASSERT_EQUAL(AG::GYRO,h.telemetry.activeGate.block);
 in.velocity.gyroTimingValid=true;in.config.velocity.rotEnable=true;in.velocity.rotationValid=false;
 h.update(in,g,r.now+6000);TEST_ASSERT_EQUAL(AG::ROTATION,h.telemetry.activeGate.block);
}

void active_gate_latched_estimator_invalidations(){
 Rig r;r.ready();auto imu=r.m.imu;imu.valid=false;imu.euler.x=NAN;imu.sequence=++r.imuSeq;r.m.predict(imu,r.now);
 TEST_ASSERT_FALSE(r.m.controlVelocity.valid);TEST_ASSERT_EQUAL_STRING("imu_invalid",r.m.controlVelocity.gateReason);
 imu.valid=true;imu.euler.x=0;imu.sequence=++r.imuSeq;r.m.predict(imu,r.now);
 TEST_ASSERT_TRUE(r.m.imuValid);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
 FlowHold h;h.update(r.input(),gates(),r.now);TEST_ASSERT_EQUAL(AG::IMU,h.telemetry.activeGate.block);
 r.ready();r.m.imu.euler.x=.36f;r.m.tick(r.now);TEST_ASSERT_EQUAL_STRING("attitude_or_yaw",r.m.controlVelocity.gateReason);
 r.ready();r.c.velocity.heightOverride=0;r.sync();r.m.tick(r.now);
 TEST_ASSERT_EQUAL_STRING("height_source_change",r.m.controlVelocity.gateReason);
 r.ready();r.c.revision++;r.sync();TEST_ASSERT_EQUAL_STRING("revision_mismatch",r.m.controlVelocity.gateReason);
 r.ready();r.m.resetEstimator();TEST_ASSERT_EQUAL_STRING("priming",r.m.controlVelocity.gateReason);
 r.ready();r.m.resetBias();TEST_ASSERT_EQUAL_STRING("bias_uncalibrated",r.m.controlVelocity.gateReason);
}
