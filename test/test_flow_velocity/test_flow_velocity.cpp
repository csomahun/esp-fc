#include <unity.h>
#include "Model.h"
#include "FlowRotationCapture.h"
#include "Utils/BufferedTx.h"
#include <string>
#include <limits>
using namespace Espfc;
void setUp(){} void tearDown(){}
struct Rig {
 Diagnostic::MotionEstimator m;
 FlowHoldConfig c;
 uint32_t now=0,seq=0,imuSeq=0;float yawRate=0;
 Rig(){c.heightSettings.activateMs=0; /* gate timing tested separately */ c.enable=1;c.invertY=1;c.revision=1;c.velocity.scaleX=c.velocity.scaleY=0.001f;c.velocity.heightOverride=1;c.velocity.mode=1;c.velocity.kpX=c.velocity.kpY=0.5f;c.velocity.kiX=c.velocity.kiY=0.1f;sync();m.biasCalibrated=true;}
 void sync(){m.configureVelocity(c.velocity,c.revision,c.swapXY,c.invertX,c.invertY);}
 void frame(int x,int y,float roll=0,float pitch=0,uint32_t dt=40000,bool reliable=true,float height=1){
   const auto end=now+dt;
   while(now!=end){uint32_t step=end-now;if(step>1000)step=1000;now+=step;
     Diagnostic::ImuSample imu;imu.timestampUs=now;imu.sequence=++imuSeq;imu.valid=true;
     imu.accel=VectorFloat(0,0,Diagnostic::MotionEstimator::GRAVITY);imu.attitude=Quaternion(1,0,0,0);imu.gyro=VectorFloat(roll,pitch,yawRate);m.predict(imu,now);
   }
   Device::FlowSample sample;sample.valid=true;sample.rawX=x;sample.rawY=y;sample.timestampUs=now;
   m.onFlow(sample,++seq,{height,now,true},now,reliable);
 }
 void ready(int x=0,int y=0){frame(x,y);frame(x,y);frame(x,y);}
 FlowHoldInput input(){FlowHoldInput in;in.config=c;in.height.valid=true;in.height.height=.5f;in.height.timestampUs=now;in.velocity=m.controlVelocity;in.sequence=seq;in.publishedUs=in.flowUs=in.imuUs=now;in.rawX=m.controlVelocity.rawX;in.rawY=m.controlVelocity.rawY;in.flowValid=in.imuValid=true;in.calibrated=m.biasCalibrated;return in;}
};
static FlowHoldGates gates(){FlowHoldGates g;g.armed=g.angleMode=g.receiver=g.throttle=g.attitude=true;return g;}
void zero_velocity_and_verified_translation_signs(){
 Rig r;r.ready();TEST_ASSERT_TRUE(r.m.controlVelocity.valid);TEST_ASSERT_EQUAL_FLOAT(0,r.m.controlVelocity.lateral);
 r.frame(-20,20);TEST_ASSERT_TRUE(r.m.controlVelocity.lateral>0);TEST_ASSERT_TRUE(r.m.controlVelocity.longitudinal>0);
 TEST_ASSERT_FLOAT_WITHIN(0.0001f,0.5f,r.m.controlVelocity.lateralRaw);TEST_ASSERT_FLOAT_WITHIN(0.0001f,0.5f,r.m.controlVelocity.longitudinalRaw);
 r.frame(20,-20);TEST_ASSERT_TRUE(r.m.controlVelocity.lateralRaw<0);TEST_ASSERT_TRUE(r.m.controlVelocity.longitudinalRaw<0);
}
void mapping_inversion_and_height_scaling(){
 Rig r;r.ready(-20,20);float v=r.m.controlVelocity.longitudinalRaw;
 r.c.velocity.heightOverride=2;++r.c.revision;r.sync();r.frame(-20,20);TEST_ASSERT_FLOAT_WITHIN(0.0001f,2*v,r.m.controlVelocity.longitudinalRaw);
 r.c.swapXY=1;++r.c.revision;r.sync();r.frame(-10,20);TEST_ASSERT_FLOAT_WITHIN(0.0001f,1,r.m.controlVelocity.lateralRaw);TEST_ASSERT_FLOAT_WITHIN(0.0001f,0.5f,r.m.controlVelocity.longitudinalRaw);
 r.c.invertY=0;++r.c.revision;r.sync();r.frame(-10,20);TEST_ASSERT_TRUE(r.m.controlVelocity.lateralRaw<0);
}
void height_sources_bounds_and_live_loss(){
 Rig r;r.ready();TEST_ASSERT_EQUAL(1,r.m.controlVelocity.heightSource);
 r.c.velocity.heightOverride=0;++r.c.revision;r.sync();r.frame(0,0);r.frame(0,0);TEST_ASSERT_EQUAL(2,r.m.controlVelocity.heightSource);
 r.frame(0,0,0,0,40000,true,0.099f);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);TEST_ASSERT_FALSE(r.m.controlVelocity.heightValid);
 r.frame(0,0,0,0,40000,true,0.1f);TEST_ASSERT_TRUE(r.m.controlVelocity.heightValid);
 r.frame(0,0,0,0,40000,true,3);TEST_ASSERT_TRUE(r.m.controlVelocity.heightValid);
 r.frame(0,0,0,0,40000,true,3.01f);TEST_ASSERT_FALSE(r.m.controlVelocity.heightValid);
 r.ready();r.m.height.valid=false;r.m.tick(r.now);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
}
void stale_bad_dt_batch_and_outliers(){
 Rig r;r.ready();r.m.tick(r.now+120000);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
 r.frame(0,0,0,0,1000);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
 r.frame(0,0,0,0,40000,false);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
 r.ready();r.frame(30000,0);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);TEST_ASSERT_EQUAL_STRING("velocity_outlier",r.m.controlVelocity.reason);
 r.frame(0,0);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);r.frame(0,0);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);TEST_ASSERT_TRUE(std::isfinite(r.m.controlVelocity.lateral));
}
void uncalibrated_scales_never_create_velocity(){
 Rig r;r.c.velocity.scaleX=0;r.sync();r.ready();TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
 r.c.velocity.scaleX=0.001f;r.sync();r.m.biasCalibrated=false;r.ready();TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
}
void pure_roll_pitch_matrix_compensation(){
 Rig r;r.c.velocity.rotEnable=1;r.c.velocity.rotXRoll=1000;r.c.velocity.rotXPitch=200;r.c.velocity.rotYRoll=-50;r.c.velocity.rotYPitch=-800;r.sync();
 r.frame(40,-2,1,0);r.frame(40,-2,1,0);r.frame(40,-2,1,0);
 TEST_ASSERT_TRUE(r.m.controlVelocity.rotationValid);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);
 TEST_ASSERT_FLOAT_WITHIN(0.0001f,0,r.m.controlVelocity.lateralRaw);TEST_ASSERT_FLOAT_WITHIN(0.0001f,0,r.m.controlVelocity.longitudinalRaw);
 r.frame(8,-32,0,1);r.frame(8,-32,0,1);r.frame(8,-32,0,1);
 TEST_ASSERT_FLOAT_WITHIN(0.0001f,0,r.m.controlVelocity.lateralRaw);TEST_ASSERT_FLOAT_WITHIN(0.0001f,0,r.m.controlVelocity.longitudinalRaw);
}
void rotation_plus_translation_and_switch(){
 Rig r;r.c.velocity.rotEnable=1;r.c.velocity.rotXRoll=1000;r.c.velocity.rotYPitch=-800;r.sync();
 r.ready();r.frame(20,20,1,0);r.frame(20,20,1,0);
 TEST_ASSERT_FLOAT_WITHIN(0.001f,0.5f,r.m.controlVelocity.lateralRaw);TEST_ASSERT_FLOAT_WITHIN(0.001f,0.5f,r.m.controlVelocity.longitudinalRaw);
 r.c.velocity.rotEnable=0;r.sync();r.frame(20,20,1,0);TEST_ASSERT_EQUAL_FLOAT(0,r.m.controlVelocity.rotX);TEST_ASSERT_TRUE(r.m.controlVelocity.lateralRaw<0);
}
void rotation_unconfigured_or_missing_gyro_is_invalid(){
 Rig r;r.c.velocity.rotEnable=1;r.sync();r.ready();TEST_ASSERT_FALSE(r.m.controlVelocity.valid);TEST_ASSERT_FALSE(r.m.controlVelocity.rotationValid);
 r.c.velocity.rotXRoll=1000;r.c.velocity.rotYPitch=1000;r.sync();r.ready();
 Device::FlowSample f;f.valid=true;f.timestampUs=r.now+40000;
 r.m.onFlow(f,++r.seq,{1,f.timestampUs,true},f.timestampUs);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
}
void pi_direction_integral_and_clamps(){
 FlowVelocityPi p;p.update(0,.04f,1,.5f,.1f,.25f,1,true);TEST_ASSERT_EQUAL_FLOAT(0,p.output);
 p.update(1,.04f,2,.5f,.1f,.25f,1,true);TEST_ASSERT_TRUE(p.output<0);TEST_ASSERT_TRUE(p.i<0);
 p.update(-1,.04f,3,.5f,.1f,.25f,1,true);TEST_ASSERT_TRUE(p.output>0);
 p.reset();for(unsigned i=1;i<300;++i)p.update(-.5f,.04f,i,0,1,.1f,1,true);
 TEST_ASSERT_FLOAT_WITHIN(.00001f,.1f,p.i);
 p.reset();for(unsigned i=1;i<300;++i)p.update(-2,.04f,i,1,1,.5f,1,true);
 TEST_ASSERT_EQUAL_FLOAT(0,p.i);TEST_ASSERT_EQUAL_FLOAT(1,p.output);
 p.reset();for(unsigned i=1;i<100;++i)p.update(-1,.04f,i,0,1,.5f,.2f,true);
 TEST_ASSERT_TRUE(p.i<=.2f);TEST_ASSERT_TRUE(p.output<=.2f);
 p.update(1,.04f,100,0,1,.5f,.2f,true);TEST_ASSERT_TRUE(p.i<.2f);
}
void pi_resets_invalid_and_does_not_integrate_duplicates(){
 FlowVelocityPi p;p.update(-1,.04f,1,.1f,1,1,1,true);float i=p.i;
 p.update(-1,.04f,1,.1f,1,1,1,true);TEST_ASSERT_EQUAL_FLOAT(i,p.i);
 p.update(-1,.04f,2,.1f,1,1,1,false);TEST_ASSERT_EQUAL_FLOAT(0,p.i);TEST_ASSERT_EQUAL_FLOAT(0,p.output);
 p.update(NAN,.04f,3,.1f,1,1,1,true);TEST_ASSERT_EQUAL_FLOAT(0,p.output);
}
void controller_axis_override_and_all_gates(){
 Rig r;r.ready(-20,20);FlowHold h;auto g=gates();h.update(r.input(),g,r.now);
 r.frame(-20,20);auto out=h.update(r.input(),g,r.now);TEST_ASSERT_TRUE(out.roll<0);TEST_ASSERT_TRUE(out.pitch<0);
 g.pilotRoll=.5f;r.frame(-20,20);out=h.update(r.input(),g,r.now);TEST_ASSERT_EQUAL_FLOAT(0,out.roll);TEST_ASSERT_TRUE(out.pitch<0);TEST_ASSERT_EQUAL_FLOAT(0,h.telemetry.velocityIX);
 g.pilotRoll=0;g.pilotPitch=.5f;r.frame(-20,20);out=h.update(r.input(),g,r.now);TEST_ASSERT_TRUE(out.roll<0);TEST_ASSERT_EQUAL_FLOAT(0,out.pitch);
 for(unsigned failure=0;failure<9;++failure){auto in=r.input();g=gates();
   switch(failure){case 0:g.armed=false;break;case 1:g.angleMode=false;break;case 2:g.receiver=false;break;case 3:in.calibrated=false;break;case 4:in.flowValid=false;break;case 5:in.velocity.heightValid=false;break;case 6:in.velocity.valid=false;break;case 7:in.config.enable=0;break;case 8:g.throttle=false;break;}
   out=h.update(in,g,r.now);TEST_ASSERT_EQUAL_FLOAT(0,out.roll);TEST_ASSERT_EQUAL_FLOAT(0,out.pitch);TEST_ASSERT_EQUAL_FLOAT(0,h.telemetry.velocityIX);TEST_ASSERT_EQUAL_FLOAT(0,h.telemetry.velocityIY);
 }
}
void controller_stale_and_changed_settings_no_kick(){
 Rig r;r.ready(-20,20);FlowHold h;h.update(r.input(),gates(),r.now);r.frame(-20,20);h.update(r.input(),gates(),r.now);
 auto in=r.input();auto out=h.update(in,gates(),r.now+120000);TEST_ASSERT_EQUAL_FLOAT(0,out.roll);TEST_ASSERT_EQUAL_FLOAT(0,h.telemetry.velocityIX);
 in.config.revision++;out=h.update(in,gates(),r.now);TEST_ASSERT_EQUAL_FLOAT(0,out.roll);
}
struct Eeprom {uint8_t bytes[2048]={};bool begin(size_t){return true;}uint8_t read(size_t i){return bytes[i];}void write(size_t i,uint8_t b){bytes[i]=b;}bool commit(){return true;}};
void migration_v2_keeps_invert_y_and_safe_new_defaults(){
 ModelConfig old;old.flowHold.enable=1;old.flowHold.invertY=1;old.flowHold.kp=.005f;old.pin[PIN_OUTPUT_0]=12;
 Eeprom e;using S=ConfigStorage<Eeprom>;S store(e);store.begin();
 e.bytes[0]=0xa5;e.bytes[1]=2;e.bytes[2]=S::V2_SIZE&255;e.bytes[3]=S::V2_SIZE>>8;memcpy(e.bytes+4,&old,S::V2_SIZE);
 Model restored;TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(restored.config));restored.postLoad();
 TEST_ASSERT_EQUAL_MEMORY(&old,&restored.config,S::V2_SIZE);TEST_ASSERT_EQUAL(1,restored.flowHoldConfig.invertY);
 TEST_ASSERT_EQUAL(0,restored.flowHoldConfig.velocity.mode);TEST_ASSERT_EQUAL(0,restored.flowHoldConfig.velocity.rotEnable);TEST_ASSERT_EQUAL_FLOAT(0,restored.flowHoldConfig.velocity.scaleX);
}
void all_new_settings_roundtrip_and_runtime_reset(){
 Model m;
 const char* names[]={"flow_hold_control_mode","flow_rot_comp_enable","flow_vel_kp_x","flow_vel_ki_x","flow_vel_kp_y","flow_vel_ki_y","flow_vel_i_limit_x","flow_vel_i_limit_y","flow_vel_max_roll_deg","flow_vel_max_pitch_deg","flow_scale_x","flow_scale_y","flow_rot_x_roll","flow_rot_x_pitch","flow_rot_y_roll","flow_rot_y_pitch","flow_min_height","flow_max_height","flow_height_override_m","flow_vel_lpf_hz","flow_vel_max_mps"};
 const float values[]={1,1,.2f,.03f,.3f,.04f,.1f,.2f,.7f,.8f,.0002f,.0003f,1000,-100,200,-2000,.2f,2.5f,1,2,1.5f};
 for(unsigned i=0;i<21;++i)TEST_ASSERT_TRUE(m.flowHoldConfig.set(names[i],values[i]));
 m.flowHoldConfig.invertY=1;m.motion.biasX=123;m.motion.biasCalibrated=true;
 Eeprom e;ConfigStorage<Eeprom> store(e);store.begin();m.save(store);
 Model restored;TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(restored.config));restored.postLoad();
 TEST_ASSERT_EQUAL_MEMORY(&m.flowHoldConfig.velocity,&restored.flowHoldConfig.velocity,sizeof(FlowVelocitySettings));
 TEST_ASSERT_EQUAL(1,restored.flowHoldConfig.invertY);TEST_ASSERT_FALSE(restored.motion.biasCalibrated);TEST_ASSERT_EQUAL_FLOAT(0,restored.motion.biasX);
 e.bytes[1]=77;TEST_ASSERT_EQUAL(STORAGE_ERR_BAD_VERSION,store.load(restored.config));
 e.bytes[1]=2;e.bytes[2]=0;TEST_ASSERT_EQUAL(STORAGE_ERR_BAD_SIZE,store.load(restored.config));
}
void settings_reject_unsafe_values(){
 FlowHoldConfig c;TEST_ASSERT_FALSE(c.set("flow_vel_max_roll_deg",20.01f));TEST_ASSERT_FALSE(c.set("flow_vel_ki_x",NAN));TEST_ASSERT_FALSE(c.set("flow_rot_comp_enable",.5f));
 TEST_ASSERT_FALSE(c.set("flow_scale_x",-1));TEST_ASSERT_FALSE(c.set("flow_min_height",0));TEST_ASSERT_FALSE(c.set("flow_max_height",.05f));
 TEST_ASSERT_EQUAL(0,c.velocity.mode);TEST_ASSERT_EQUAL(0,c.velocity.rotEnable);TEST_ASSERT_EQUAL(0,c.enable);
}
static Diagnostic::FlowRotationCapture capture;
void rotation_capture_synchronized_bounded_and_disarmed(){
 capture=Diagnostic::FlowRotationCapture();Rig r;r.ready();
 TEST_ASSERT_FALSE(capture.start(r.now,1,true));TEST_ASSERT_TRUE(capture.start(r.now,1,false));TEST_ASSERT_FALSE(capture.start(r.now,1,false));
 r.frame(20,-30,.5f,-.25f);capture.observe(r.m.controlVelocity,r.now,false);capture.observe(r.m.controlVelocity,r.now,false);
 TEST_ASSERT_EQUAL(1,capture.count);const auto& s=capture.sample(0);TEST_ASSERT_EQUAL(r.now,s.timestampUs);TEST_ASSERT_EQUAL_FLOAT(20,s.rawX);TEST_ASSERT_EQUAL_FLOAT(-30,s.rawY);
 r.frame(20,-30,.5f,-.25f);capture.observe(r.m.controlVelocity,r.now,false);TEST_ASSERT_FLOAT_WITHIN(.0001f,.02f,capture.sample(1).deltaRoll);
 char row[1024];TEST_ASSERT_FALSE(capture.row(row,sizeof(row)));capture.tick(r.now+1000000,false);TEST_ASSERT_TRUE(capture.row(row,sizeof(row)));TEST_ASSERT_NOT_NULL(strstr(row,"gyro_timing_valid="));
 capture.cancel();TEST_ASSERT_FALSE(capture.busy());TEST_ASSERT_EQUAL(0,capture.count);
 capture.start(0,10,false);FlowVelocitySample sample;
 for(unsigned i=0;i<300;++i){sample.sequence=i;capture.observe(sample,i*1000,false);}TEST_ASSERT_EQUAL(256,capture.count);TEST_ASSERT_EQUAL(44,capture.dropped);
 capture.tick(400000,true);TEST_ASSERT_EQUAL(Diagnostic::FlowRotationCapture::ABORTED_ARMED,capture.state);TEST_ASSERT_EQUAL(0,capture.count);
}
void logging_mapping_preserves_runtime_and_reconstructs_pitch(){
 Rig r;r.ready(-20,20);FlowHold h;h.update(r.input(),gates(),r.now);r.frame(-20,20);h.update(r.input(),gates(),r.now);
 auto before=h.telemetry;int16_t out[8];Blackbox::FlowLog::fill(Blackbox::FlowLog::PITCH,h.telemetry,1,2,.2f,.3f,out);
 TEST_ASSERT_EQUAL_MEMORY(&before,&h.telemetry,sizeof(before));TEST_ASSERT_EQUAL(20,out[0]);TEST_ASSERT_EQUAL(0,out[1]);TEST_ASSERT_EQUAL(0,out[2]);TEST_ASSERT_EQUAL(200,out[6]);
 TEST_ASSERT_EQUAL(Blackbox::FlowLog::q(h.telemetry.pitchCorrection,1000),out[4]);
 TEST_ASSERT_TRUE(uint16_t(out[7])&2);TEST_ASSERT_TRUE(uint16_t(out[7])&4);
 Blackbox::FlowLog::fill(Blackbox::FlowLog::PI_TERMS,h.telemetry,1,2,.2f,.3f,out);TEST_ASSERT_EQUAL(200,out[4]);TEST_ASSERT_EQUAL(300,out[5]);
 TEST_ASSERT_EQUAL(32767,Blackbox::FlowLog::q(1e9f));TEST_ASSERT_EQUAL(0,Blackbox::FlowLog::q(NAN));
}
struct Port {std::string out;size_t limit=64,calls=0;size_t write(const uint8_t* p,size_t n){++calls;if(n>limit)n=limit;out.append((const char*)p,n);return n;}};
void logging_tx_no_wait_backpressure_overflow_and_partial(){
 Utils::BufferedTx<128> tx;Port p;
 for(unsigned i=0;i<128;++i)TEST_ASSERT_EQUAL(1,tx.write(i));TEST_ASSERT_EQUAL(0,p.calls);TEST_ASSERT_EQUAL(0,tx.write(1));TEST_ASSERT_EQUAL(1,tx.dropped);
 tx.pump(p,0);TEST_ASSERT_EQUAL(0,p.calls);TEST_ASSERT_EQUAL(128,tx.size());
 p.limit=3;tx.pump(p,64);TEST_ASSERT_EQUAL(125,tx.size());
 while(tx.size())tx.pump(p,5);TEST_ASSERT_EQUAL(128,p.out.size());for(unsigned i=0;i<128;++i)TEST_ASSERT_EQUAL(i,uint8_t(p.out[i]));
}
void estimator_wrap_long_gap_tilt_and_yaw() {
 Rig r;r.now=0xffff0000u;r.ready(-10,10);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);
 r.frame(0,0,0,0,121000);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
 r.ready();r.m.imu.euler.y=.4f;r.m.tick(r.now);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
 r.ready();r.m.imu.gyro.z=.6f;r.m.tick(r.now);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
}
void wrong_direction_drift_gets_opposite_PI_and_preview_is_separate() {
 Rig r;r.ready(20,-20);FlowHold h;auto g=gates();h.update(r.input(),g,r.now);
 r.frame(20,-20);auto out=h.update(r.input(),g,r.now);TEST_ASSERT_TRUE(out.roll>0);TEST_ASSERT_TRUE(out.pitch>0);
 g.armed=false;out=h.update(r.input(),g,r.now);TEST_ASSERT_EQUAL_FLOAT(0,out.roll);TEST_ASSERT_EQUAL_FLOAT(0,out.pitch);
 TEST_ASSERT_TRUE(h.telemetry.previewRoll>0);TEST_ASSERT_TRUE(h.telemetry.previewPitch>0);TEST_ASSERT_EQUAL_FLOAT(0,h.telemetry.velocityIX);
}
void corrupt_v3_settings_fail_disabled_without_changing_other_config() {
 Model m;m.config.flowHold.enable=1;m.config.flowHold.invertY=1;m.config.flowVelocity.kpY=NAN;m.config.pin[PIN_OUTPUT_0]=12;
 Eeprom e;ConfigStorage<Eeprom> store(e);store.begin();store.write(m.config);
 Model restored;TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(restored.config));restored.postLoad();
 TEST_ASSERT_EQUAL(0,restored.flowHoldConfig.enable);TEST_ASSERT_EQUAL(1,restored.flowHoldConfig.invertY);TEST_ASSERT_EQUAL(12,restored.config.pin[PIN_OUTPUT_0]);
}
static void finishTranslation() {capture.tick(1000000,false);char row[1600];while(capture.row(row,sizeof(row))) {TEST_ASSERT_TRUE(strlen(row)<sizeof(row)-1);}}
static void translationData(float vx,float vy,unsigned invalid=0) {
 capture.cancel();TEST_ASSERT_TRUE(capture.start(0,1,false));FlowVelocitySettings c;c.scaleX=.001f;c.scaleY=.002f;
 capture.translationMode(c,1,0,0,1);
 for(unsigned i=0;i<25;++i) {FlowVelocitySample v;v.sequence=i;v.revision=1;v.dt=.04f;v.valid=i>=invalid;v.calibrated=v.timingValid=v.gyroTimingValid=v.heightValid=true;v.lateral=vx;v.longitudinal=vy;v.translationX=-vx;v.translationY=vy;capture.observe(v,i*40000,false);}
 finishTranslation();
}
void translation_bounds_summary_signs_and_noise() {
 capture.cancel();TEST_ASSERT_FALSE(capture.start(0,0,false));TEST_ASSERT_FALSE(capture.start(0,11,false));TEST_ASSERT_FALSE(capture.start(0,5,true));
 translationData(.5f,-.5f);auto a=capture.summary();TEST_ASSERT_EQUAL(25,a.valid);TEST_ASSERT_FLOAT_WITHIN(.00001,.5,a.dx);TEST_ASSERT_FLOAT_WITHIN(.00001,-.5,a.dy);
 TEST_ASSERT_FLOAT_WITHIN(.00001,.25,a.squareVx/a.valid);TEST_ASSERT_FLOAT_WITHIN(.00001,.5,a.maxVx);TEST_ASSERT_FLOAT_WITHIN(.00001,0,a.squareVx/a.valid-pow(a.sumVx/a.valid,2));
 translationData(-.5f,.5f,5);a=capture.summary();TEST_ASSERT_EQUAL(20,a.valid);TEST_ASSERT_FLOAT_WITHIN(.00001,-.4,a.dx);TEST_ASSERT_FLOAT_WITHIN(.00001,.4,a.dy);TEST_ASSERT_FLOAT_WITHIN(.00001,.2,a.invalidTime);
 translationData(0,0);a=capture.summary();TEST_ASSERT_EQUAL_FLOAT(0,a.squareVx);TEST_ASSERT_EQUAL_FLOAT(0,a.dx);
}
void translation_scale_proposals_and_rejections() {
 float old=0,measured=0,proposed=0;
 translationData(.5f,0);TEST_ASSERT_EQUAL_STRING("PROPOSAL_ONLY_not_applied",capture.analyze('X',.5,old,measured,proposed));TEST_ASSERT_FLOAT_WITHIN(.000001,.001,proposed);
 TEST_ASSERT_EQUAL_STRING("PROPOSAL_ONLY_not_applied",capture.analyze('X',1,old,measured,proposed));TEST_ASSERT_FLOAT_WITHIN(.000001,.002,proposed);
 TEST_ASSERT_EQUAL_STRING("PROPOSAL_ONLY_not_applied",capture.analyze('X',.25,old,measured,proposed));TEST_ASSERT_FLOAT_WITHIN(.000001,.0005,proposed);
 TEST_ASSERT_EQUAL_STRING("direction_mismatch",capture.analyze('X',-.5,old,measured,proposed));
 TEST_ASSERT_EQUAL_STRING("actual_distance_out_of_range",capture.analyze('X',NAN,old,measured,proposed));
 TEST_ASSERT_EQUAL_STRING("unrealistic_scale_or_ratio",capture.analyze('X',5,old,measured,proposed));
 translationData(0,-.5f);TEST_ASSERT_EQUAL_STRING("PROPOSAL_ONLY_not_applied",capture.analyze('Y',-.5,old,measured,proposed));TEST_ASSERT_TRUE(proposed>0);
 translationData(0,0);TEST_ASSERT_EQUAL_STRING("measured_distance_near_zero",capture.analyze('X',.5,old,measured,proposed));
 translationData(.5,.5,10);TEST_ASSERT_EQUAL_STRING("insufficient_valid_samples",capture.analyze('X',.5,old,measured,proposed));
 translationData(.5,.5,2);TEST_ASSERT_EQUAL_STRING("invalid_time_coverage",capture.analyze('X',.5,old,measured,proposed));
 capture.cancel();TEST_ASSERT_EQUAL_STRING("capture_incomplete_changed_or_dropped",capture.analyze('X',.5,old,measured,proposed));
}
void preview_override_timing_and_p_only_no_old_integral() {
 Rig r;r.ready(-20,20);FlowHold h;auto g=gates();g.armed=false;h.update(r.input(),g,r.now);
 TEST_ASSERT_TRUE(h.telemetry.previewRoll<0);TEST_ASSERT_TRUE(h.telemetry.previewPitch<0);TEST_ASSERT_EQUAL_FLOAT(0,h.telemetry.correction);
 g.pilotRoll=.5;h.update(r.input(),g,r.now);TEST_ASSERT_EQUAL_FLOAT(0,h.telemetry.previewRoll);TEST_ASSERT_TRUE(h.telemetry.previewPitch<0);
 auto in=r.input();in.velocity.gyroTimingValid=false;h.update(in,g,r.now);TEST_ASSERT_FALSE(h.telemetry.previewValid);
 FlowVelocityPi p;p.update(1,.04,1,.2,1,1,1,true);TEST_ASSERT_TRUE(p.i<0);p.update(1,.04,2,0,0,1,1,true);TEST_ASSERT_EQUAL_FLOAT(0,p.output);
 p.update(1,.04,3,1,0,1,1,true);TEST_ASSERT_EQUAL_FLOAT(0,p.i);TEST_ASSERT_EQUAL_FLOAT(-1,p.output);
}
void translation_overflow_cancel_config_and_wrap() {
 capture.cancel();capture.start(0,10,false);FlowVelocitySettings c;c.scaleX=c.scaleY=.001;capture.translationMode(c,2,0,0,1);
 FlowVelocitySample v;v.revision=2;
 for(unsigned i=0;i<300;++i){v.sequence=i;capture.observe(v,i*1000,false);}
 TEST_ASSERT_EQUAL(256,capture.count);TEST_ASSERT_EQUAL(44,capture.dropped);
 capture.cancel();TEST_ASSERT_EQUAL(0,capture.count);
 capture.start(0xffff0000u,1,false);capture.translationMode(c,2,0,0,1);v.sequence++;capture.observe(v,0xffff1000u,false);
 capture.tick(uint32_t(0xffff0000u+1000000u),false);TEST_ASSERT_EQUAL(Diagnostic::FlowRotationCapture::DUMPING,capture.state);
 capture.cancel();capture.start(0,1,false);capture.translationMode(c,2,0,0,1);v.revision=3;capture.observe(v,1000,false);
 TEST_ASSERT_TRUE(capture.configurationChanged);TEST_ASSERT_EQUAL(Diagnostic::FlowRotationCapture::CANCELLED,capture.state);
 capture.start(0,1,false);capture.translationMode(c,2,0,0,1);capture.tick(100,true);TEST_ASSERT_EQUAL(Diagnostic::FlowRotationCapture::ABORTED_ARMED,capture.state);
}
void preview_invalid_height_velocity_stale_clamp_and_zero() {
 Rig r;r.ready(-20,20);FlowHold h;auto g=gates();g.armed=false;r.c.velocity.kpX=r.c.velocity.kpY=5;r.c.velocity.maxRoll=r.c.velocity.maxPitch=1;
 auto in=r.input();h.update(in,g,r.now);TEST_ASSERT_FLOAT_WITHIN(.00001,-1,h.telemetry.previewRoll);TEST_ASSERT_FLOAT_WITHIN(.00001,-1,h.telemetry.previewPitch);
 in.velocity.heightValid=false;h.update(in,g,r.now);TEST_ASSERT_FALSE(h.telemetry.previewValid);TEST_ASSERT_EQUAL_FLOAT(0,h.telemetry.previewRoll);
 in=r.input();in.velocity.valid=false;h.update(in,g,r.now);TEST_ASSERT_FALSE(h.telemetry.previewValid);
 in=r.input();h.update(in,g,r.now+130000);TEST_ASSERT_FALSE(h.telemetry.previewValid);
 r.c.velocity.kpX=r.c.velocity.kpY=0;h.update(r.input(),g,r.now);TEST_ASSERT_EQUAL_FLOAT(0,h.telemetry.previewRoll);TEST_ASSERT_EQUAL_FLOAT(0,h.telemetry.previewPitch);
 r.c.velocity.kpX=r.c.velocity.kpY=.5;r.ready(20,-20);auto out=h.update(r.input(),g,r.now);TEST_ASSERT_TRUE(h.telemetry.previewRoll>0);TEST_ASSERT_TRUE(h.telemetry.previewPitch>0);TEST_ASSERT_EQUAL_FLOAT(0,out.roll);TEST_ASSERT_EQUAL_FLOAT(0,out.pitch);
}
void translation_nonconstant_noise_and_swap_scale() {
 capture.cancel();capture.start(0,1,false);FlowVelocitySettings c;c.scaleX=.001;c.scaleY=.002;capture.translationMode(c,1,1,0,1);
 for(unsigned i=0;i<25;++i){FlowVelocitySample v;v.sequence=i;v.revision=1;v.dt=.04;v.valid=v.calibrated=v.heightValid=v.timingValid=v.gyroTimingValid=true;v.longitudinal=i%2?-.5:.5;capture.observe(v,i*40000,false);}
 finishTranslation();auto a=capture.summary();TEST_ASSERT_FLOAT_WITHIN(.00001,.25,a.squareVy/a.valid);TEST_ASSERT_FLOAT_WITHIN(.00001,.02,a.sumVy/a.valid);TEST_ASSERT_FLOAT_WITHIN(.00001,.2496,a.squareVy/a.valid-pow(a.sumVy/a.valid,2));
 translationData(.5,0);capture.swapXY=1;float old,measured,proposed;TEST_ASSERT_EQUAL_STRING("PROPOSAL_ONLY_not_applied",capture.analyze('Y',.5,old,measured,proposed));TEST_ASSERT_FLOAT_WITHIN(.000001,.002,proposed);
}
void airmode_live_camera_offset_scaling() {
 Rig r;r.c.velocity.heightOverride=0;r.c.heightSettings.cameraOffset=.05f;r.sync();
 r.m.configureVelocity(r.c.velocity,r.c.revision,0,0,1,true);
 for(int i=0;i<3;++i)r.frame(-20,20,0,0,40000,true,0.f+r.c.heightSettings.cameraOffset);
 TEST_ASSERT_TRUE(r.m.controlVelocity.valid);TEST_ASSERT_EQUAL(2,r.m.controlVelocity.heightSource);
 TEST_ASSERT_FLOAT_WITHIN(.000001,.025f,r.m.controlVelocity.lateralRaw);
 FlowHold h;auto g=gates();g.airmode=true;auto in=r.input();in.height.height=0;h.update(in,g,r.now);
 r.frame(-20,20,0,0,40000,true,.05f);in=r.input();in.height.height=0;h.update(in,g,r.now);
 TEST_ASSERT_TRUE(h.telemetry.active);TEST_ASSERT_TRUE(h.telemetry.pitchActive);TEST_ASSERT_FALSE(h.telemetry.airborne);
}
void airmode_activation_height_and_transitions() {
 Rig r;r.c.heightSettings.activateMs=350;r.c.velocity.heightOverride=.05f;r.sync();
 r.m.configureVelocity(r.c.velocity,r.c.revision,0,0,1,true);r.ready(-20,20);
 TEST_ASSERT_TRUE(r.m.controlVelocity.valid);TEST_ASSERT_EQUAL_FLOAT(.05f,r.m.controlVelocity.height);
 FlowHold h;auto g=gates();auto in=r.input();in.height.height=0;
 h.update(in,g,r.now);TEST_ASSERT_FALSE(h.telemetry.active);TEST_ASSERT_FALSE(h.telemetry.activationAllowed);
 g.airmode=true;g.throttle=false; // AIRMODE permits initial takeoff, including low throttle.
 ++in.velocity.sequence;h.update(in,g,r.now);
 TEST_ASSERT_TRUE(h.telemetry.active);TEST_ASSERT_TRUE(h.telemetry.pitchActive);
 TEST_ASSERT_TRUE(h.telemetry.activationAllowed);TEST_ASSERT_FALSE(h.telemetry.airborne);TEST_ASSERT_TRUE(h.telemetry.airborneGateBypassed);
 in.height.height=.04f;++in.velocity.sequence;h.update(in,g,r.now);TEST_ASSERT_TRUE(h.telemetry.active);
 g.airmode=false;g.throttle=true;h.update(in,g,r.now);TEST_ASSERT_FALSE(h.telemetry.active);TEST_ASSERT_FALSE(h.telemetry.pitchActive);
 g.airmode=true;++in.velocity.sequence;h.update(in,g,r.now);TEST_ASSERT_TRUE(h.telemetry.active);
 auto good=in;
 in.flowValid=false;h.update(in,g,r.now);TEST_ASSERT_FALSE(h.telemetry.active);
 for(float height : {0.f,-.01f,NAN,INFINITY}) {in=good;in.velocity.height=height;h.update(in,g,r.now);TEST_ASSERT_FALSE(h.telemetry.active);TEST_ASSERT_FALSE(h.telemetry.activationAllowed);}
 in=good;in.velocity.heightValid=false;h.update(in,g,r.now);TEST_ASSERT_FALSE(h.telemetry.active);
 in=good;in.calibrated=false;h.update(in,g,r.now);TEST_ASSERT_FALSE(h.telemetry.active);
 in=good;in.velocity.gyroTimingValid=false;h.update(in,g,r.now);TEST_ASSERT_FALSE(h.telemetry.active);
 in=good;g.receiver=false;h.update(in,g,r.now);TEST_ASSERT_FALSE(h.telemetry.active);g.receiver=true;
 g.armed=false;h.update(in,g,r.now);TEST_ASSERT_FALSE(h.telemetry.active);g.armed=true;
 in=good;h.update(in,g,r.now+120000);TEST_ASSERT_FALSE(h.telemetry.active);
 char row[2048];h.telemetry.format(row,sizeof(row),r.now);TEST_ASSERT_NOT_NULL(strstr(row,"airmode_active=1"));TEST_ASSERT_NOT_NULL(strstr(row,"flow_pitch_active="));TEST_ASSERT_TRUE(strlen(row)<sizeof(row)-1);
 // Normal gate retains the configured height and full dwell.
 FlowHold normal;g.airmode=false;in=good;in.height.height=.5f;in.velocity.height=.55f;
 normal.update(in,g,r.now);TEST_ASSERT_FALSE(normal.telemetry.active);
 for(unsigned i=1;i<=9;++i){auto now=r.now+i*40000;in.publishedUs=in.flowUs=in.imuUs=in.velocity.timestampUs=in.height.timestampUs=now;++in.velocity.sequence;normal.update(in,g,now);if(i<9)TEST_ASSERT_FALSE(normal.telemetry.active);}
 TEST_ASSERT_TRUE(normal.telemetry.active);TEST_ASSERT_TRUE(normal.telemetry.pitchActive);TEST_ASSERT_TRUE(normal.telemetry.airborne);TEST_ASSERT_FALSE(normal.telemetry.airborneGateBypassed);
 // Real velocity builder and live validity refresh retain the OFF minimum.
 r.m.tick(r.now);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);
 r.m.configureVelocity(r.c.velocity,r.c.revision,0,0,1,false);r.m.tick(r.now);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
}
void height_fallback_priority_floor_age_and_controller_safety() {
 Rig r;r.c.velocity.heightOverride=0;r.sync();
 r.m.configureVelocity(r.c.velocity,r.c.revision,0,0,1,true,true,.30f);
 for(float h : {.08f,.05f,.18f,.42f}) {
   r.frame(0,0,0,0,40000,true,h);r.frame(0,0,0,0,40000,true,h);
   TEST_ASSERT_FLOAT_WITHIN(.00001,h,r.m.controlVelocity.height);
   r.m.height.valid=false;r.m.tick(r.now);
   auto selected=r.m.selectedControlHeight(r.now);
   TEST_ASSERT_FLOAT_WITHIN(.00001,fmaxf(h,.30f),selected.meters);
   TEST_ASSERT_EQUAL(h<.30f?5:4,selected.source);
 }
 r.m.height.valid=false;auto expired=r.m.selectedControlHeight(r.now+500001);
 TEST_ASSERT_EQUAL(6,expired.source);TEST_ASSERT_EQUAL_FLOAT(.30f,expired.meters);
 Diagnostic::MotionEstimator fresh;fresh.configureVelocity(r.c.velocity,1,0,0,0,true,true,.30f);
 TEST_ASSERT_EQUAL_FLOAT(.30f,fresh.selectedControlHeight(0).meters);
 auto overrideConfig=r.c.velocity;overrideConfig.heightOverride=.20f;fresh.configureVelocity(overrideConfig,1,0,0,0,true,true,.30f);
 TEST_ASSERT_EQUAL(1,fresh.selectedControlHeight(0).source);TEST_ASSERT_EQUAL_FLOAT(.20f,fresh.selectedControlHeight(0).meters);
 FlowHold hold;auto g=gates();g.airmode=true;
 // Invalid native height on every new FLOW sample, long past cache expiry.
 for(int frame=0;frame<35;++frame){
   r.frame(-2,2,0,0,40000,true,NAN);
   auto in=r.input();in.height.valid=false;hold.update(in,g,r.now);
   if(frame>2){TEST_ASSERT_TRUE(r.m.controlVelocity.valid);TEST_ASSERT_TRUE(hold.telemetry.active);TEST_ASSERT_TRUE(hold.telemetry.pitchActive);}
 }
 TEST_ASSERT_EQUAL(6,r.m.controlVelocity.heightSource);
 auto in=r.input();g.armed=false;auto out=hold.update(in,g,r.now);TEST_ASSERT_EQUAL_FLOAT(0,out.roll);TEST_ASSERT_EQUAL_FLOAT(0,out.pitch);
 g.armed=true;hold.update(in,g,r.now+150000);TEST_ASSERT_FALSE(hold.telemetry.active);
 char row[1600];r.m.controlVelocity.format(row,sizeof(row));TEST_ASSERT_NOT_NULL(strstr(row,"flow_height_source=FALLBACK"));TEST_ASSERT_NOT_NULL(strstr(row,"fallback_active=1"));
}
void fallback_config_roundtrip_and_v4_migration() {
 Model m;TEST_ASSERT_EQUAL_FLOAT(.30f,m.flowHoldConfig.heightFallback);
 TEST_ASSERT_TRUE(m.flowHoldConfig.set("flow_height_fallback_m",.4f));
 TEST_ASSERT_FALSE(m.flowHoldConfig.set("flow_height_fallback_m",.01f));TEST_ASSERT_FALSE(m.flowHoldConfig.set("flow_height_fallback_m",1.01f));
 m.config.flowHeightFallback=m.flowHoldConfig.heightFallback;Eeprom e;ConfigStorage<Eeprom> store(e);store.begin();store.write(m.config);
 Model restored;TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(restored.config));restored.postLoad();TEST_ASSERT_EQUAL_FLOAT(.4f,restored.flowHoldConfig.heightFallback);
 e.write(1,4);e.write(2,ConfigStorage<Eeprom>::V4_SIZE&255);e.write(3,ConfigStorage<Eeprom>::V4_SIZE>>8);
 TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(restored.config));restored.postLoad();TEST_ASSERT_EQUAL_FLOAT(.30f,restored.flowHoldConfig.heightFallback);
}
void sampled_velocity_persists_between_frames_and_bad_rotation() {
 Rig r;r.ready();FlowHold hold;auto g=gates();g.airmode=true;
 auto in=r.input();in.config.velocity.kpY=5;in.config.velocity.kiY=0;in.config.velocity.rotEnable=1;
 in.velocity.rotationValid=true;in.velocity.longitudinal=.18f;in.velocity.lateral=0;
 const uint32_t start=r.now;uint32_t lastGood=start;
 for(unsigned tick=0;tick<=240;++tick){ // 800 Hz, 25 Hz FLOW; invalid frames from 160 ms.
   const uint32_t now=start+tick*1250;in.publishedUs=in.imuUs=now;
   if(tick%32==0){++in.velocity.sequence;in.flowUs=now;in.velocity.timestampUs=now;
     in.velocity.valid=in.velocity.rotationValid=in.velocity.gyroTimingValid=tick<128;
     if(tick<128)lastGood=now;
   }
   auto out=hold.update(in,g,now);
   if(tick>=32&&uint32_t(now-lastGood)<=120000){TEST_ASSERT_FLOAT_WITHIN(.00001,-.9f,out.pitch);TEST_ASSERT_TRUE(hold.telemetry.pitchActive);TEST_ASSERT_TRUE(hold.telemetry.velocityValidForControl);}
   if(uint32_t(now-lastGood)>120000){TEST_ASSERT_EQUAL_FLOAT(0,out.pitch);TEST_ASSERT_FALSE(hold.telemetry.velocityValidForControl);}
   if(tick==129){TEST_ASSERT_FALSE(hold.telemetry.newVelocitySampleValid);TEST_ASSERT_TRUE(hold.telemetry.cachedVelocityValid);TEST_ASSERT_TRUE(hold.telemetry.correctionHeld);
     int16_t out[8];Blackbox::FlowLog::fill(Blackbox::FlowLog::PITCH,hold.telemetry,0,0,0,0,out);
     TEST_ASSERT_EQUAL(180,out[3]);TEST_ASSERT_EQUAL(-900,out[4]);TEST_ASSERT_TRUE(uint16_t(out[7])&(1<<9));TEST_ASSERT_TRUE(uint16_t(out[7])&(1<<10));TEST_ASSERT_TRUE(uint16_t(out[7])&(1<<11));}
 }
 const uint32_t recovered=start+320000;in.publishedUs=in.imuUs=in.flowUs=in.velocity.timestampUs=recovered;
 ++in.velocity.sequence;in.velocity.valid=in.velocity.rotationValid=in.velocity.gyroTimingValid=true;in.velocity.longitudinal=.16f;
 TEST_ASSERT_FLOAT_WITHIN(.00001,-.8f,hold.update(in,g,recovered).pitch);
 g.receiver=false;TEST_ASSERT_EQUAL_FLOAT(0,hold.update(in,g,recovered+1250).pitch);

}
void exact_gyro_interval_jitter_rejection_and_recovery() {
 Diagnostic::MotionEstimator m;m.externalGyro=true;m.biasCalibrated=true;
 FlowVelocitySettings c;c.mode=1;c.scaleX=c.scaleY=.0003f;c.heightOverride=1;c.rotEnable=1;c.rotXRoll=3200;c.rotYPitch=-4300;
 m.configureVelocity(c,1,0,0,1,true,true);
 uint32_t flowUs=0,gyroUs=0,seq=0,imuSeq=0;
 Diagnostic::FlowGyroPoint p;p.valid=true;m.gyroWindow.add(p);
 const uint32_t intervals[]={35000,40000,47000,37500,41250};
 for(unsigned i=0;i<80;++i){const uint32_t start=flowUs;flowUs+=intervals[i%5];
   while(gyroUs<flowUs){gyroUs+=1250;p.us=gyroUs;p.roll=.2f+gyroUs*1e-7f;p.pitch=-.1f;p.valid=!((i==20||i==30||i==31)&&gyroUs-start>=10000&&gyroUs-start<=20000);m.gyroWindow.add(p);
     Diagnostic::ImuSample imu;imu.valid=true;imu.timestampUs=gyroUs;imu.sequence=++imuSeq;imu.accel.z=Diagnostic::MotionEstimator::GRAVITY;imu.gyro=VectorFloat(p.roll,p.pitch,0);m.predict(imu,gyroUs);m.tick(gyroUs);
   }
   Device::FlowSample f;f.valid=true;f.timestampUs=flowUs;f.rawX=30;f.rawY=17;m.onFlow(f,++seq,{1,gyroUs,true},gyroUs);
   if(i>=3&&i!=20&&i!=30&&i!=31){TEST_ASSERT_TRUE(m.controlVelocity.valid);TEST_ASSERT_EQUAL(FlowReject::ACCEPTED,m.controlVelocity.rejection);TEST_ASSERT_FLOAT_WITHIN(.000001,intervals[i%5]*1e-6f,m.controlVelocity.gyroDt);
     const float expected=(.2f+(start+flowUs)*.5e-7f)*intervals[i%5]*1e-6f;TEST_ASSERT_FLOAT_WITHIN(.000001,expected,m.controlVelocity.deltaRoll);}
   if(i==20||i==30||i==31){TEST_ASSERT_FALSE(m.controlVelocity.valid);TEST_ASSERT_EQUAL(FlowReject::GYRO_TIMING_INVALID,m.controlVelocity.rejection);}
 }
 TEST_ASSERT_EQUAL(80,m.velocityFramesReceived);TEST_ASSERT_EQUAL(80,m.velocityFramesAccepted+m.velocityFramesRejected);TEST_ASSERT_TRUE(m.velocityRejections[unsigned(FlowReject::GYRO_TIMING_INVALID)]>=2);
}
void gyro_history_wrap_and_queue_overflow_are_bounded() {
 Diagnostic::FlowGyroWindow w;Diagnostic::FlowGyroPoint p;p.valid=true;p.roll=1;p.pitch=-2;const uint32_t start=0xfffff000u;
 for(unsigned i=0;i<42;++i){p.us=start+i*1000u;w.add(p);}float r=0,q=0;uint32_t covered=0;bool gap=false;
 TEST_ASSERT_TRUE(w.integrate(start+500,start+40500,r,q,covered,gap));TEST_ASSERT_FLOAT_WITHIN(.00001,.04,r);TEST_ASSERT_FLOAT_WITHIN(.00001,-.08,q);
 Diagnostic::FlowGyroQueue queue;for(unsigned i=0;i<130;++i){p.us=i;queue.push(p);}TEST_ASSERT_EQUAL(2,queue.dropped.load());for(unsigned i=0;i<128;++i){TEST_ASSERT_TRUE(queue.pop(p));TEST_ASSERT_EQUAL(i,p.us);}TEST_ASSERT_FALSE(queue.pop(p));
}
void valid_but_unusable_height_preview_and_fallback() {
 Rig r;r.c.velocity.heightOverride=0;r.sync();r.m.configureVelocity(r.c.velocity,1,0,0,1,true,true);
 for(int i=0;i<3;++i)r.frame(0,0,0,0,40000,true,.005f);
 TEST_ASSERT_TRUE(r.m.controlVelocity.estimatorHeightValid);TEST_ASSERT_FALSE(r.m.controlVelocity.estimatorHeightUsable);TEST_ASSERT_TRUE(r.m.controlVelocity.heightValid);TEST_ASSERT_EQUAL(6,r.m.controlVelocity.heightSource);TEST_ASSERT_EQUAL_FLOAT(.3f,r.m.controlVelocity.height);
 r.m.configureVelocity(r.c.velocity,1,0,0,1,true,false);const auto before=r.m.controlVelocity;
 auto preview=r.m.selectedControlHeight(r.now,true);TEST_ASSERT_EQUAL(6,preview.source);TEST_ASSERT_TRUE(preview.valid);TEST_ASSERT_EQUAL(before.sequence,r.m.controlVelocity.sequence);TEST_ASSERT_EQUAL(before.valid,r.m.controlVelocity.valid);
 r.frame(0,0,0,0,40000,true,.08f);TEST_ASSERT_TRUE(r.m.controlVelocity.estimatorHeightUsable);TEST_ASSERT_EQUAL_FLOAT(.08f,r.m.controlVelocity.height);
}
void calibration_quality_permissive_and_threshold_persistence() {
 Diagnostic::MotionEstimator m;m.startCalibration(0);for(unsigned i=1;i<=100;++i)m.calibrationSample(i%2?200:-200,10,true,i*40000);
 TEST_ASSERT_TRUE(m.biasCalibrated);TEST_ASSERT_EQUAL_STRING("NOISY",m.calibrationQuality());TEST_ASSERT_EQUAL_FLOAT(-200,m.zeroMinX);TEST_ASSERT_EQUAL_FLOAT(200,m.zeroMaxX);TEST_ASSERT_EQUAL(4000000,m.zeroDurationUs);
 m.zeroMaxStddev=100;m.startCalibration(5000000);for(unsigned i=1;i<=100;++i)m.calibrationSample(i%2?200:-200,10,true,5000000+i*40000);
 TEST_ASSERT_FALSE(m.biasCalibrated);TEST_ASSERT_EQUAL_STRING("INVALID",m.calibrationQuality());
 Model model;TEST_ASSERT_TRUE(model.flowHoldConfig.set("flow_zero_max_stddev",175));Eeprom e;ConfigStorage<Eeprom> store(e);store.begin();model.save(store);
 Model boot;TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(boot.config));boot.postLoad();TEST_ASSERT_EQUAL_FLOAT(175,boot.flowHoldConfig.zeroMaxStddev);
 e.write(1,5);e.write(2,ConfigStorage<Eeprom>::V5_SIZE&255);e.write(3,ConfigStorage<Eeprom>::V5_SIZE>>8);TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(boot.config));boot.postLoad();TEST_ASSERT_EQUAL_FLOAT(0,boot.flowHoldConfig.zeroMaxStddev);
}
void yaw_guard_recovery_and_migration() {
 Rig r;r.ready();TEST_ASSERT_TRUE(r.m.controlVelocity.valid);
 r.yawRate=.6f;r.frame(0,0);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);TEST_ASSERT_EQUAL(FlowReject::YAW_RATE_EXCEEDED,r.m.controlVelocity.rejection);
 r.yawRate=0;r.frame(0,0);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);
 const auto received=r.m.velocityFramesReceived;
 r.m.imu.gyro.z=.6f;r.m.tick(r.now);
 TEST_ASSERT_FALSE(r.m.controlVelocity.valid);TEST_ASSERT_EQUAL(FlowReject::YAW_RATE_EXCEEDED,r.m.controlVelocity.rejection);
 TEST_ASSERT_EQUAL(received,r.m.velocityFramesReceived);
 r.frame(0,0);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);
 r.m.yawMaxRateDps=60;r.yawRate=.6f;r.frame(0,0);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);r.m.imu.gyro.z=.6f;r.m.tick(r.now);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);
 r.m.imu.euler.x=.4f;r.m.tick(r.now);TEST_ASSERT_EQUAL(FlowReject::TILT_EXCEEDED,r.m.controlVelocity.rejection);
 r.m.imu.euler.x=0;r.m.imu.gyro.z=NAN;TEST_ASSERT_EQUAL(FlowReject::NONFINITE_RESULT,r.m.attitudeRejection());
 Model m;TEST_ASSERT_FALSE(m.flowHoldConfig.set("flow_vel_yaw_max_dps",0));TEST_ASSERT_FALSE(m.flowHoldConfig.set("flow_vel_yaw_max_dps",361));TEST_ASSERT_FALSE(m.flowHoldConfig.set("flow_vel_yaw_max_dps",NAN));
 TEST_ASSERT_TRUE(m.flowHoldConfig.set("flow_vel_yaw_max_dps",60));
 Eeprom e;ConfigStorage<Eeprom> storage(e);storage.begin();m.save(storage);
 Model boot;TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,storage.load(boot.config));boot.postLoad();TEST_ASSERT_EQUAL_FLOAT(60,boot.flowHoldConfig.yawMaxRateDps);
 e.write(1,6);e.write(2,ConfigStorage<Eeprom>::V6_SIZE&255);e.write(3,ConfigStorage<Eeprom>::V6_SIZE>>8);
 TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,storage.load(boot.config));boot.postLoad();TEST_ASSERT_FLOAT_WITHIN(.00001,28.64789f,boot.flowHoldConfig.yawMaxRateDps);
}
int main(int,char**){UNITY_BEGIN();
 RUN_TEST(yaw_guard_recovery_and_migration);RUN_TEST(exact_gyro_interval_jitter_rejection_and_recovery);RUN_TEST(gyro_history_wrap_and_queue_overflow_are_bounded);RUN_TEST(valid_but_unusable_height_preview_and_fallback);RUN_TEST(calibration_quality_permissive_and_threshold_persistence);
 RUN_TEST(sampled_velocity_persists_between_frames_and_bad_rotation);
 RUN_TEST(height_fallback_priority_floor_age_and_controller_safety);RUN_TEST(fallback_config_roundtrip_and_v4_migration);
 RUN_TEST(airmode_activation_height_and_transitions);RUN_TEST(airmode_live_camera_offset_scaling);
 RUN_TEST(translation_overflow_cancel_config_and_wrap);RUN_TEST(preview_invalid_height_velocity_stale_clamp_and_zero);RUN_TEST(translation_nonconstant_noise_and_swap_scale);
 RUN_TEST(translation_bounds_summary_signs_and_noise);RUN_TEST(translation_scale_proposals_and_rejections);RUN_TEST(preview_override_timing_and_p_only_no_old_integral);
 RUN_TEST(corrupt_v3_settings_fail_disabled_without_changing_other_config);
 RUN_TEST(estimator_wrap_long_gap_tilt_and_yaw);RUN_TEST(wrong_direction_drift_gets_opposite_PI_and_preview_is_separate);
 RUN_TEST(zero_velocity_and_verified_translation_signs);RUN_TEST(mapping_inversion_and_height_scaling);RUN_TEST(height_sources_bounds_and_live_loss);
 RUN_TEST(stale_bad_dt_batch_and_outliers);RUN_TEST(uncalibrated_scales_never_create_velocity);RUN_TEST(pure_roll_pitch_matrix_compensation);
 RUN_TEST(rotation_plus_translation_and_switch);RUN_TEST(rotation_unconfigured_or_missing_gyro_is_invalid);RUN_TEST(pi_direction_integral_and_clamps);
 RUN_TEST(pi_resets_invalid_and_does_not_integrate_duplicates);RUN_TEST(controller_axis_override_and_all_gates);RUN_TEST(controller_stale_and_changed_settings_no_kick);
 RUN_TEST(migration_v2_keeps_invert_y_and_safe_new_defaults);RUN_TEST(all_new_settings_roundtrip_and_runtime_reset);RUN_TEST(settings_reject_unsafe_values);
 RUN_TEST(rotation_capture_synchronized_bounded_and_disarmed);RUN_TEST(logging_mapping_preserves_runtime_and_reconstructs_pitch);RUN_TEST(logging_tx_no_wait_backpressure_overflow_and_partial);
 return UNITY_END();}
