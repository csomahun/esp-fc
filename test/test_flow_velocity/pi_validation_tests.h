#pragma once
#include "Blackbox/FlowVelocityPiDebug.h"
static void currentPiCalibration(Rig& r){
 r.c.velocity.scaleX=r.c.velocity.scaleY=.000062f;r.c.velocity.rotEnable=1;
 r.c.velocity.rotXRoll=-1080;r.c.velocity.rotYPitch=780;r.sync();
}
void pi_estimator_transition_matrix_and_cache_boundary(){
 for(int fault=0;fault<8;++fault){Rig r;currentPiCalibration(r);r.ready();TEST_ASSERT_TRUE(r.m.controlVelocity.valid);
   if(fault==0){r.m.biasCalibrated=false;r.m.tick(r.now);}
   if(fault==1){r.c.velocity.heightOverride=0;r.sync();r.m.height.valid=false;r.m.tick(r.now);}
   if(fault==2)r.frame(0,0,0,0,120000,false); // true velocity expiry, not a soft isolated rejection
   if(fault==3){r.c.velocity.rotXRoll=0;r.sync();r.frame(0,0);}
   if(fault==4){r.c.velocity.scaleY=0;r.sync();r.frame(0,0);}
   if(fault==5){r.m.imu.valid=false;r.m.tick(r.now);}
   if(fault==6){r.m.imu.euler.x=.36f;r.m.tick(r.now);}
   if(fault==7){r.now+=40000;auto imu=r.m.imu;imu.timestampUs=r.now;imu.sequence=++r.imuSeq;r.m.predict(imu,r.now);
     Device::FlowSample f;f.valid=false;f.timestampUs=r.now;r.m.onFlow(f,++r.seq,{1,r.now,true},r.now,true);}
   TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
 }
 Rig r;r.ready(-1,1);const float held=r.m.controlVelocity.lateral;const auto start=r.now;
 for(uint32_t age:{1u,39999u,40000u,119999u}){r.m.imu.timestampUs=start+age;r.m.tick(start+age);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);TEST_ASSERT_EQUAL_FLOAT(held,r.m.controlVelocity.lateral);}
 r.m.imu.timestampUs=start+120000;r.m.tick(start+120000);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
}
void pi_gyro_gap_rejects_even_without_rotation(){
 for(int rotation:{0,1}) {Rig r;currentPiCalibration(r);r.c.velocity.rotEnable=rotation;r.sync();r.ready();TEST_ASSERT_TRUE(r.m.controlVelocity.valid);
   r.now+=40000;auto imu=r.m.imu;imu.timestampUs=r.now;imu.sequence=++r.imuSeq;r.m.predict(imu,r.now);
   Device::FlowSample f;f.valid=true;f.timestampUs=r.now;r.m.onFlow(f,++r.seq,{1,r.now,true},r.now,true);
   TEST_ASSERT_FALSE(r.m.controlVelocity.gyroTimingValid);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
   r.frame(0,0);r.frame(0,0);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);
 }
}
void pi_all_axis_mappings_and_independent_scale_dt(){
 for(bool swap:{false,true})for(bool ix:{false,true})for(bool iy:{false,true}) {
   Rig r;r.c.swapXY=swap;r.c.invertX=ix;r.c.invertY=iy;
   r.c.velocity.scaleX=.000062f;r.c.velocity.scaleY=.000031f;r.sync();r.ready();
   for(int axis=0;axis<2;++axis)for(int sign:{-1,1}) {
     r.frame(axis==0?20*sign:0,axis==1?20*sign:0);
     const auto& v=r.m.controlVelocity;
     const float expected=(axis==0?.031f:.0155f)*sign*((axis==0?ix:iy)?1:-1);
     const bool lateral=(axis==0)!=swap;
     TEST_ASSERT_FLOAT_WITHIN(1e-6,expected,lateral?v.lateralRaw:v.longitudinalRaw);
     TEST_ASSERT_FLOAT_WITHIN(1e-6,0,lateral?v.longitudinalRaw:v.lateralRaw);
     r.c.velocity.heightOverride=2;r.sync();r.frame(axis==0?20*sign:0,axis==1?20*sign:0);
     TEST_ASSERT_FLOAT_WITHIN(1e-6,2*expected,lateral?r.m.controlVelocity.lateralRaw:r.m.controlVelocity.longitudinalRaw);
     r.c.velocity.heightOverride=1;r.sync();r.frame(axis==0?20*sign:0,axis==1?20*sign:0,0,0,20000);
     TEST_ASSERT_FLOAT_WITHIN(1e-6,2*expected,lateral?r.m.controlVelocity.lateralRaw:r.m.controlVelocity.longitudinalRaw);
   }
 }
}
void pi_current_matrix_combined_rotation_and_persisted_bias(){
 for(int sign:{-1,1})for(int axes=1;axes<=3;++axes){
   Rig r;currentPiCalibration(r);FlowSavedBias b;TEST_ASSERT_TRUE(b.stage(3*sign,-2*sign,true,false,true,false));
   r.m.beginStartupCalibration(0,false,&b);
   const float roll=axes&1?1.25f:0,pitch=axes&2?-1.25f:0;
   const int rawX=3*sign+(axes&1?-54:0),rawY=-2*sign+(axes&2?-39:0);
   for(int n=0;n<4;++n)r.frame(rawX,rawY,roll,pitch);
   TEST_ASSERT_TRUE(r.m.controlVelocity.valid);TEST_ASSERT_EQUAL_STRING("PERSISTED",r.m.biasSource());
   TEST_ASSERT_FLOAT_WITHIN(1e-5,0,r.m.controlVelocity.lateralRaw);TEST_ASSERT_FLOAT_WITHIN(1e-5,0,r.m.controlVelocity.longitudinalRaw);
   for(int n=0;n<4;++n)r.frame(3*sign,-2*sign);
   TEST_ASSERT_FLOAT_WITHIN(1e-6,0,r.m.controlVelocity.translationX);TEST_ASSERT_FLOAT_WITHIN(1e-6,0,r.m.controlVelocity.translationY);
 }
}
void pi_stationary_tof_bias_jitter_noise_sequence(){
 Rig r;currentPiCalibration(r);r.c.velocity.heightOverride=0;r.sync();r.m.heightSourcePolicy=1;
 FlowSavedBias b;TEST_ASSERT_TRUE(b.stage(3,-2,true,false,true,false));r.m.beginStartupCalibration(0,false,&b);
 double x=0,y=0;unsigned count=0;
 for(unsigned n=0;n<620;++n){const int sign=n%2?1:-1;const uint32_t dt=(n/2)%2?43000:37000;
   r.frame(3+sign,-2-sign,.005f*sign,-.004f*sign,dt,true,.6f,4);
   if(n>=20){TEST_ASSERT_TRUE(r.m.controlVelocity.valid);x+=r.m.controlVelocity.lateral;y+=r.m.controlVelocity.longitudinal;++count;}
 }
 // One count is <=1.01 mm/s at .6 m and 37 ms. Mean bound .10 mm/s
 // over 600 balanced samples excludes >10% systematic one-count drift.
 TEST_ASSERT_TRUE(std::fabs(x/count)<.0001);TEST_ASSERT_TRUE(std::fabs(y/count)<.0001);
}
void pi_numeric_p_and_i_dynamics(){
 for(unsigned axis=0;axis<2;++axis){FlowVelocityPi p;const float kp=axis?.8f:.4f,ki=axis?.2f:.1f;
   p.update(0,.04,1,kp,0,.25,1,true);p.update(.1,.04,2,kp,0,.25,1,true);const float first=p.output;
   p.update(.2,.04,3,kp,0,.25,1,true);TEST_ASSERT_FLOAT_WITHIN(1e-7,first*2,p.output);
   p.reset();p.update(0,.04,1,0,ki,.25,1,true);
   for(unsigned n=1;n<=50;++n){const float before=p.i;p.update(.1,.04,n+1,0,ki,.25,1,true);TEST_ASSERT_TRUE(p.i<before);TEST_ASSERT_FLOAT_WITHIN(1e-7,-ki*.1f*.04f*n,p.i);}
   const float before=p.i;p.update(0,.04,52,0,ki,.25,1,true);TEST_ASSERT_EQUAL_FLOAT(before,p.i);
   p.update(-.1,.04,53,0,ki,.25,1,true);TEST_ASSERT_FLOAT_WITHIN(1e-7,before+ki*.1f*.04f,p.i);
 }
}
void pi_live_axis_limits_and_mode_fault_resets(){
 for(int fault=0;fault<8;++fault){Rig r;r.ready(-20,20);FlowHold h;auto g=gates();
   h.update(r.input(),g,r.now);for(int n=0;n<6;++n){r.frame(-20,20);h.update(r.input(),g,r.now);}
   TEST_ASSERT_TRUE(h.telemetry.velocityIX<0&&h.telemetry.velocityIY<0);
   auto in=r.input();
   switch(fault){case 0:in.config.velocity.mode=0;break;case 1:in.velocity.gyroTimingValid=false;break;case 2:in.velocity.timingValid=false;break;
     case 3:in.config.velocity.rotEnable=1;in.velocity.rotationValid=false;break;case 4:in.tofHeightSelected=true;in.tofHeightValid=false;break;
     case 5:g.armed=false;break;case 6:in.velocity.valid=false;break;case 7:in.flowUs-=120000;break;}
   auto out=h.update(in,g,r.now);TEST_ASSERT_EQUAL_FLOAT(0,out.roll);TEST_ASSERT_EQUAL_FLOAT(0,out.pitch);
   TEST_ASSERT_EQUAL_FLOAT(0,h.telemetry.velocityIX);TEST_ASSERT_EQUAL_FLOAT(0,h.telemetry.velocityIY);
   out=h.update(r.input(),gates(),r.now);TEST_ASSERT_EQUAL_FLOAT(0,out.roll);TEST_ASSERT_EQUAL_FLOAT(0,out.pitch);
 }
 for(int axis=0;axis<2;++axis){Rig r;r.c.velocity.kpX=r.c.velocity.kpY=5;r.c.velocity.maxRoll=.3f;r.c.velocity.maxPitch=.4f;r.sync();r.ready();FlowHold h;h.update(r.input(),gates(),r.now);
   for(int n=0;n<10;++n){r.frame(axis==0?-40:0,axis==1?40:0);h.update(r.input(),gates(),r.now);}
   TEST_ASSERT_FLOAT_WITHIN(1e-6,axis==0?-.3f:0,h.telemetry.correction);TEST_ASSERT_FLOAT_WITHIN(1e-6,axis==1?-.4f:0,h.telemetry.pitchCorrection);
 }
}
struct PiStatusText {std::string text;void print(const char* s){text+=s;}};
void pi_debug_flags_reasons_status_and_nonmutation(){
 Rig r;r.ready(-10,10);FlowHold h;h.update(r.input(),gates(),r.now);r.frame(-10,10);h.update(r.input(),gates(),r.now);
 auto t=h.telemetry;t.actualAngle=true;t.appliedRoll=t.correction;t.appliedPitch=t.pitchCorrection;
 FlowHoldTelemetry original;memcpy(&original,&t,sizeof(t));int16_t out[8];Blackbox::FlowVelocityPiDebug::encode(t,out);
 TEST_ASSERT_EQUAL_MEMORY(&original,&t,sizeof(t));TEST_ASSERT_EQUAL(Blackbox::FlowLog::q(t.velocity.lateral,1000),out[0]);TEST_ASSERT_EQUAL(-out[0],out[2]);
 TEST_ASSERT_EQUAL(Blackbox::FlowLog::q(t.appliedRoll,1000),out[4]);TEST_ASSERT_BITS(1<<14,1<<14,uint16_t(out[7]));TEST_ASSERT_BITS(0x8000,0,uint16_t(out[7]));
 t.velocity.valid=false;t.velocity.gyroTimingValid=false;t.velocity.reason="gyro_coverage_invalid";t.reason="velocity_timing_invalid";
 Blackbox::FlowVelocityPiDebug::encode(t,out);TEST_ASSERT_BITS(0x8011,0x8000,uint16_t(out[7]));TEST_ASSERT_EQUAL(33,uint16_t(out[6])>>8);
 PiStatusText s;char buf[1200];Blackbox::FlowVelocityPiDebug::status(s,buf,sizeof(buf),t,HoverSettings(),t.timestampUs);
 for(const char* key:{"invalid_reason=gyro_coverage_invalid","roll_integrator=","pitch_output_saturated=","sample_timeout_us=","current_tof_max_tilt_deg=","target_right=0"})TEST_ASSERT_NOT_NULL(strstr(s.text.c_str(),key));
 t=original;t.velocityIX=-t.velocitySettings.iLimitX;t.velocityIY=t.velocitySettings.iLimitY;t.unclamped=-3;t.pitchUnclamped=3;
 Blackbox::FlowVelocityPiDebug::encode(t,out);TEST_ASSERT_BITS(0x3c00,0x3c00,uint16_t(out[7]));TEST_ASSERT_EQUAL(129,uint16_t(out[6])>>8);TEST_ASSERT_EQUAL(127,uint16_t(out[6])&255);
 t.velocity.lateral=100;Blackbox::FlowVelocityPiDebug::encode(t,out);TEST_ASSERT_EQUAL(32767,out[0]);TEST_ASSERT_EQUAL(-32768,out[2]);
 t.controlMode=0;t.appliedRoll=1;Blackbox::FlowVelocityPiDebug::encode(t,out);TEST_ASSERT_EQUAL(0,out[4]);TEST_ASSERT_EQUAL(34,uint16_t(out[6])&255);
}
