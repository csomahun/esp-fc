#include <unity.h>
#include "Model.h"
#include "Control/HoverHeight.h"
#include "FlowRotationCapture.h"
#include "Utils/BufferedTx.h"
#include <string>
#include <limits>
using namespace Espfc;
void setUp(){} void tearDown(){}
struct Rig {
 Diagnostic::MotionEstimator m;
 FlowHoldConfig c;
 uint32_t now=0,seq=0,imuSeq=0;
 Rig(){c.heightSettings.activateMs=0; /* gate timing tested separately */ c.enable=1;c.invertY=1;c.revision=1;c.velocity.scaleX=c.velocity.scaleY=0.001f;c.velocity.heightOverride=1;c.velocity.mode=1;c.velocity.kpX=c.velocity.kpY=0.5f;c.velocity.kiX=c.velocity.kiY=0.1f;sync();m.biasCalibrated=true;}
 void sync(){m.configureVelocity(c.velocity,c.revision,c.swapXY,c.invertX,c.invertY,c.yaw);}
 void frame(int x,int y,float roll=0,float pitch=0,uint32_t dt=40000,bool reliable=true,float height=1,uint8_t source=2){
   const auto end=now+dt;
   while(now!=end){uint32_t step=end-now;if(step>1000)step=1000;now+=step;
     Diagnostic::ImuSample imu;imu.timestampUs=now;imu.sequence=++imuSeq;imu.valid=true;
     imu.accel=VectorFloat(0,0,Diagnostic::MotionEstimator::GRAVITY);imu.attitude=Quaternion(1,0,0,0);imu.gyro=VectorFloat(roll,pitch,0);m.predict(imu,now);
   }
   Device::FlowSample sample;sample.valid=true;sample.rawX=x;sample.rawY=y;sample.timestampUs=now;
   m.onFlow(sample,++seq,{height,now,true,source},now,reliable);
 }
 void ready(int x=0,int y=0){frame(x,y);frame(x,y);frame(x,y);}
 FlowHoldInput input(){FlowHoldInput in;in.config=c;in.height.valid=true;in.height.height=.5f;in.height.timestampUs=now;in.velocity=m.controlVelocity;in.sequence=seq;in.publishedUs=in.flowUs=in.imuUs=now;in.rawX=m.controlVelocity.rawX;in.rawY=m.controlVelocity.rawY;in.flowValid=in.imuValid=true;in.calibrated=m.biasCalibrated;return in;}
};
static FlowHoldGates gates(){FlowHoldGates g;g.armed=g.angleMode=g.receiver=g.throttle=g.attitude=true;return g;}
void flow_pi_no_height_and_no_source_resets(){
 Rig r;r.c.velocity.mode=2;r.c.velocity.heightOverride=0;r.c.velocity.rotEnable=1;r.c.velocity.rotXRoll=r.c.velocity.rotYPitch=1000;r.sync();
 r.ready(-10,10);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);float v=r.m.controlVelocity.longitudinalRaw;
 r.frame(-10,10,0,0,40000,true,0,0);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);TEST_ASSERT_FALSE(r.m.controlVelocity.heightValid);TEST_ASSERT_FLOAT_WITHIN(.00001f,v,r.m.controlVelocity.longitudinalRaw);
 r.m.height.valid=false;r.m.tick(r.now);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);
}
void flow_pi_timing_retention_rotation_and_wrap(){
 Rig r;r.now=0xffff0000u;r.c.velocity.mode=2;r.c.velocity.heightOverride=0;r.c.velocity.rotEnable=1;r.c.velocity.rotXRoll=r.c.velocity.rotYPitch=1000;r.sync();r.ready(-10,10);
 auto accepted=r.m.controlVelocity;TEST_ASSERT_TRUE(accepted.valid);
 r.frame(-10,10,0,0,40000,false,0,0);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);TEST_ASSERT_TRUE(r.m.controlVelocity.retainedTiming);TEST_ASSERT_EQUAL_UINT32(accepted.timestampUs,r.m.controlVelocity.timestampUs);TEST_ASSERT_EQUAL_UINT32(accepted.sequence,r.m.controlVelocity.sequence);
 r.m.tick(accepted.timestampUs+120000);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
 Rig noRotation;noRotation.c.velocity.mode=2;noRotation.sync();noRotation.ready();TEST_ASSERT_FALSE(noRotation.m.controlVelocity.valid);
}
void flow_pi_live_gates_preview_and_position_disabled(){
 Rig r;r.c.velocity.mode=2;r.c.velocity.rotEnable=1;r.c.velocity.rotXRoll=r.c.velocity.rotYPitch=1000;r.c.position.enable=1;r.sync();r.ready(-10,10);
 FlowHold h;auto in=r.input();in.velocity.heightValid=false;in.height.valid=false;auto g=gates();g.armed=false;h.update(in,g,r.now);r.frame(-10,10);in=r.input();in.velocity.heightValid=false;in.height.valid=false;auto off=h.update(in,g,r.now);
 TEST_ASSERT_EQUAL_FLOAT(0,off.roll);TEST_ASSERT_TRUE(h.telemetry.benchX.active);TEST_ASSERT_FALSE(h.telemetry.active);
 g.armed=true;h.update(in,g,r.now);r.frame(-10,10);in=r.input();in.velocity.heightValid=false;in.height.valid=false;h.update(in,g,r.now);TEST_ASSERT_TRUE(h.telemetry.active);TEST_ASSERT_FALSE(h.telemetry.position.active);
 g.angleMode=false;off=h.update(in,g,r.now);TEST_ASSERT_EQUAL_FLOAT(0,off.roll);TEST_ASSERT_FALSE(h.telemetry.active);
}
void flow_pi_hold_duplicate_expiry_and_mode_gain_reset(){
 Rig r;r.c.velocity.mode=2;r.c.velocity.rotEnable=1;r.c.velocity.rotXRoll=r.c.velocity.rotYPitch=1000;r.sync();r.ready(-10,10);FlowHold h;auto g=gates();h.update(r.input(),g,r.now);r.frame(-10,10);h.update(r.input(),g,r.now);float i=h.telemetry.velocityIX;
 auto in=r.input();h.update(in,g,r.now+1000);TEST_ASSERT_EQUAL_FLOAT(i,h.telemetry.velocityIX);
 h.update(in,g,r.now+120000);TEST_ASSERT_FALSE(h.telemetry.active);
 FlowVelocitySettings c;c.kpX=4;c.kiY=1;TEST_ASSERT_TRUE(c.set("flow_hold_control_mode",2));TEST_ASSERT_EQUAL_FLOAT(0,c.kpX);TEST_ASSERT_EQUAL_FLOAT(0,c.kiY);TEST_ASSERT_TRUE(c.valid());TEST_ASSERT_FALSE(c.set("flow_hold_control_mode",3));
}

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
 r.frame(0,0);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);r.frame(0,0);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);TEST_ASSERT_EQUAL_FLOAT(0,r.m.controlVelocity.lateral);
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
 g.pilotRoll=0;g.pilotPitch=.5f;r.frame(-20,20);out=h.update(r.input(),g,r.now);TEST_ASSERT_EQUAL_FLOAT(0,out.roll);r.frame(-20,20);out=h.update(r.input(),g,r.now);TEST_ASSERT_TRUE(out.roll<0);TEST_ASSERT_EQUAL_FLOAT(0,out.pitch);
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
void flow_pi_persistence_and_live_faults(){
 Model m;TEST_ASSERT_TRUE(m.flowHoldConfig.set("flow_hold_control_mode",2));TEST_ASSERT_TRUE(m.flowHoldConfig.set("flow_vel_kp_x",.2f));
 Eeprom e;ConfigStorage<Eeprom> store(e);store.begin();m.save(store);Model restored;TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(restored.config));restored.postLoad();TEST_ASSERT_EQUAL(2,restored.flowHoldConfig.velocity.mode);TEST_ASSERT_EQUAL_FLOAT(.2f,restored.flowHoldConfig.velocity.kpX);
 TEST_ASSERT_TRUE(restored.flowHoldConfig.set("flow_hold_control_mode",1));TEST_ASSERT_EQUAL_FLOAT(0,restored.flowHoldConfig.velocity.kpX);
 Rig r;r.c.velocity.mode=2;r.c.velocity.rotEnable=1;r.c.velocity.rotXRoll=r.c.velocity.rotYPitch=1000;r.sync();r.ready(-10,10);
 for(unsigned fault=0;fault<5;++fault){FlowHold h;auto in=r.input();auto g=gates();in.velocity.heightValid=false;h.update(in,g,r.now);switch(fault){case 0:g.receiver=false;break;case 1:g.throttle=false;break;case 2:in.imuValid=false;break;case 3:in.velocity.gyroTimingValid=false;break;case 4:in.velocity.rotationValid=false;break;}auto out=h.update(in,g,r.now);TEST_ASSERT_EQUAL_FLOAT(0,out.roll);TEST_ASSERT_EQUAL_FLOAT(0,out.pitch);TEST_ASSERT_FALSE(h.telemetry.active);TEST_ASSERT_EQUAL_FLOAT(0,h.telemetry.velocityIX);}
}
void settings_reject_unsafe_values(){
 FlowHoldConfig c;TEST_ASSERT_FALSE(c.set("flow_vel_max_roll_deg",5.01f));TEST_ASSERT_FALSE(c.set("flow_vel_ki_x",NAN));TEST_ASSERT_FALSE(c.set("flow_rot_comp_enable",.5f));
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
 r.ready();r.m.imu.gyro.z=2.1f;r.m.tick(r.now);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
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
 for(unsigned i=0;i<25;++i) {FlowVelocitySample v;v.sequence=i;v.revision=1;v.dt=.04f;v.valid=i>=invalid;v.calibrated=v.timingValid=v.gyroTimingValid=v.heightValid=true;v.lateral=vx;v.longitudinal=vy;v.height=1;v.translationX=-vx*.04f/.001f;v.translationY=vy*.04f/.002f;if(i<invalid)v.gyroTimingValid=false;capture.observe(v,i*40000,false);}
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
 TEST_ASSERT_EQUAL_STRING("direction_mismatch_or_no_motion",capture.analyze('X',-.5,old,measured,proposed));
 TEST_ASSERT_EQUAL_STRING("actual_distance_out_of_range",capture.analyze('X',NAN,old,measured,proposed));
 TEST_ASSERT_EQUAL_STRING("PROPOSAL_ONLY_not_applied",capture.analyze('X',5,old,measured,proposed));
 translationData(0,-.5f);TEST_ASSERT_EQUAL_STRING("PROPOSAL_ONLY_not_applied",capture.analyze('Y',-.5,old,measured,proposed));TEST_ASSERT_TRUE(proposed>0);
 translationData(0,0);TEST_ASSERT_EQUAL_STRING("direction_mismatch_or_no_motion",capture.analyze('X',.5,old,measured,proposed));
 translationData(.5,.5,10);TEST_ASSERT_EQUAL_STRING("insufficient_coverage_or_rotation_compensation",capture.analyze('X',.5,old,measured,proposed));
 translationData(.5,.5,2);TEST_ASSERT_EQUAL_STRING("insufficient_coverage_or_rotation_compensation",capture.analyze('X',.5,old,measured,proposed));
 capture.cancel();TEST_ASSERT_EQUAL_STRING("capture_incomplete",capture.analyze('X',.5,old,measured,proposed));
}
void preview_override_timing_and_p_only_no_old_integral() {
 Rig r;r.ready(-20,20);FlowHold h;auto g=gates();g.armed=false;h.update(r.input(),g,r.now);
 TEST_ASSERT_TRUE(h.telemetry.previewRoll<0);TEST_ASSERT_TRUE(h.telemetry.previewPitch<0);TEST_ASSERT_EQUAL_FLOAT(0,h.telemetry.correction);
 g.pilotRoll=.5;h.update(r.input(),g,r.now);TEST_ASSERT_EQUAL_FLOAT(0,h.telemetry.previewRoll);TEST_ASSERT_TRUE(h.telemetry.previewPitch<0);
 auto in=r.input();in.velocity.gyroTimingValid=false;h.update(in,g,r.now);TEST_ASSERT_FALSE(h.telemetry.previewValid);
 FlowVelocityPi p;p.update(1,.04,0,.2,1,1,1,true);p.update(1,.04,1,.2,1,1,1,true);TEST_ASSERT_TRUE(p.i<0);p.update(1,.04,2,0,0,1,1,true);TEST_ASSERT_EQUAL_FLOAT(0,p.output);
 p.update(1,.04,3,1,0,1,1,true);TEST_ASSERT_EQUAL_FLOAT(0,p.output);p.update(1,.04,4,1,0,1,1,true);TEST_ASSERT_EQUAL_FLOAT(0,p.i);TEST_ASSERT_EQUAL_FLOAT(-1,p.output);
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
 Rig r;r.ready(-20,20);FlowHold h;auto g=gates();g.armed=false;r.c.velocity.kpX=r.c.velocity.kpY=5;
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
 translationData(0,.5);capture.swapXY=1;float old,measured,proposed;TEST_ASSERT_EQUAL_STRING("PROPOSAL_ONLY_not_applied",capture.analyze('Y',.5,old,measured,proposed));TEST_ASSERT_FLOAT_WITHIN(.000001,.002,proposed);
}
void tof_velocity_height_scaling_and_loss() {
 Rig r;r.c.velocity.heightOverride=0;r.sync();r.m.heightSourcePolicy=1;
 for(int i=0;i<4;++i)r.frame(-20,20,0,0,40000,true,.5f,4);
 TEST_ASSERT_TRUE(r.m.controlVelocity.valid);TEST_ASSERT_EQUAL(4,r.m.controlVelocity.heightSource);
 TEST_ASSERT_FLOAT_WITHIN(.00001,.25,r.m.controlVelocity.lateralRaw);
 r.frame(-20,20,0,0,40000,true,1,4);TEST_ASSERT_FLOAT_WITHIN(.00001,.5,r.m.controlVelocity.lateralRaw);
 char row[2048];r.m.controlVelocity.format(row,sizeof(row));TEST_ASSERT_NOT_NULL(strstr(row,"height_source=TOF"));
 HoverSettings c;c.tofEnable=1;c.heightSource=1;TofState tof;tof.valid=true;tof.filtered=1;tof.timestampUs=r.now-150000;
 r.m.height=selectHoverHeight(c,tof,{1,r.now,true,2},r.now);r.m.tick(r.now);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
 for(int i=0;i<3;++i)r.frame(-20,20,0,0,40000,true,.5f,4);
 TEST_ASSERT_TRUE(r.m.controlVelocity.valid);
 r.m.height={.5f,r.now,true,2};r.m.tick(r.now);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
 r.frame(-20,20,0,0,40000,true,.5f,2);TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
 r.frame(-20,20,0,0,40000,true,.5f,2);TEST_ASSERT_TRUE(r.m.controlVelocity.valid);
}
#include "gyro_queue_tests.h"
#include "active_gate_diag_tests.h"
#include "active_height_diag_tests.h"
#include "pi_validation_tests.h"
#include "gyro_coverage_diag_tests.h"
#include "axis_diagnostics_tests.h"
#include "time_association_tests.h"
#include "gyro_angle_tests.h"
#include "rotation_consensus_tests.h"
#include "segmented_rotation_tests.h"
#include "settle_diagnostics_tests.h"
#include "imu_publication_tests.h"
#include "robustness_tests.h"
#include "tof_continuity_tests.h"
#include "yaw_diagnostics_tests.h"
#include "yaw_compensation_tests.h"
#include "position_hold_tests.h"
int main(int,char**){UNITY_BEGIN();
 RUN_TEST(position_real_controller_reads_ch7_not_neighboring_aux);RUN_TEST(position_edges_once_and_recapture);RUN_TEST(position_transforms_match_project_quaternion_axes);
 RUN_TEST(position_integrates_new_samples_and_targets_back_to_anchor);RUN_TEST(position_invalid_freeze_expiry_and_explicit_recapture);
 RUN_TEST(position_disarm_failsafe_nonfinite_and_configuration_require_recapture);
 RUN_TEST(position_existing_pi_receives_targets_and_pilot_override_keeps_position);
 RUN_TEST(position_existing_gates_authoritative_and_disabled_identity);RUN_TEST(position_settings_v15_prefix_migration_and_roundtrip);
 RUN_TEST(position_blackbox_flags_units_saturation_and_append_only);
 RUN_TEST(yaw_comp_timing_retention_requires_yaw_only_when_configured);RUN_TEST(yaw_comp_signed_residuals_and_unchanged_guard);RUN_TEST(yaw_comp_zero_missing_coverage_and_combined_axes);
 RUN_TEST(yaw_comp_shared_window_wrap_and_invalid_axes);RUN_TEST(yaw_comp_settings_persist_and_v14_migration);
 RUN_TEST(yaw_comp_capture_preserves_old_residual_and_appends_total);
 RUN_TEST(yaw_diag_high_yaw_does_not_bypass_production_guard);RUN_TEST(yaw_diag_zero_signed_and_combined_axes);RUN_TEST(yaw_diag_wrap_invalid_gap_tail_and_overflow);RUN_TEST(yaw_diag_capture_append_only_and_no_control_mutation);
 RUN_TEST(tof_continuity_bad_startup_then_normal_activation);
 RUN_TEST(tof_continuity_raw_below_min_preserves_pi_and_immediate_recovery);
 RUN_TEST(tof_continuity_keeps_149999_expires_150000_without_velocity_stale);
 RUN_TEST(tof_continuity_source_and_configuration_change_disqualify_retention);
 RUN_TEST(tof_continuity_raw_failure_cannot_mask_hard_imu_or_tilt);
 RUN_TEST(tof_continuity_wrap_and_estimator_range_checks);
 RUN_TEST(robustness_isolated_timing_hold_and_recovery_preserve_live_state);RUN_TEST(robustness_repeated_rejects_keep_original_age_and_expire_at_120ms);
 RUN_TEST(robustness_all_soft_inputs_preserve_one_active_session);RUN_TEST(robustness_timing_hold_does_not_mask_independent_gates);
 RUN_TEST(robustness_direct_gyro_loss_immediately_cancels_timing_hold);RUN_TEST(robustness_exact_attitude_causes_and_hard_failures);
 RUN_TEST(robustness_soft_attitude_expiry_and_unsafe_soft_data);RUN_TEST(robustness_reset_and_corruption_cannot_reuse_cached_attitude);
 RUN_TEST(gyro_queue_loss_boundary_survives_endpoint_limited_drain);
 RUN_TEST(publication_survives_full_control_event_queue_and_wrap);RUN_TEST(publication_retries_busy_output_without_refusion_or_timestamp_refresh);
 RUN_TEST(publication_stale_input_and_pending_expire_at_existing_50ms);RUN_TEST(publication_accounts_coalescing_invalid_accel_and_empty_input);
 RUN_TEST(flow_timing_isolated_bad_parser_frame_retains_velocity_and_reanchors);
 RUN_TEST(active_pi_survives_imu_and_tof_glitches_without_dwell_reset);
 RUN_TEST(imu_grace_preserves_estimator_and_expires_without_refresh);RUN_TEST(imu_grace_recovers_and_hard_invalid_never_retains);
 RUN_TEST(direct_gyro_repeated_accel_and_delayed_fusion);
 RUN_TEST(direct_gyro_stale_fusion_does_not_clear_history_and_read_failure_does);
 RUN_TEST(direct_gyro_rates_timestamps_and_fusion_independence);
 RUN_TEST(gyro_queue_preserves_intermediate_samples_and_exact_integral);RUN_TEST(gyro_queue_ring_wrap_and_endpoint_cutoff);
 RUN_TEST(gyro_queue_overflow_is_explicit_and_recovers);RUN_TEST(gyro_queue_invalid_order_and_micros_wrap);RUN_TEST(gyro_queue_preserves_gap_and_tail_limits);
 RUN_TEST(active_height_same_snapshot_encoding_and_boundaries);RUN_TEST(active_height_independent_failure_counters);
 RUN_TEST(active_height_latched_failure_and_recovery);RUN_TEST(active_height_no_sample_wrap_saturation_and_readonly);
 RUN_TEST(active_gate_latched_estimator_invalidations);RUN_TEST(active_gate_sensor_priority_and_airborne_loss);RUN_TEST(active_gate_priority_and_estimator_detail);RUN_TEST(active_gate_transitions_dwell_and_independent_override);
 RUN_TEST(active_gate_real_estimator_recovery_and_resets);RUN_TEST(active_gate_actual_reset_paths_and_direct_identity);RUN_TEST(active_gate_encoding_status_time_wrap);
 RUN_TEST(gyro_coverage_window_failure_reasons_and_boundaries);RUN_TEST(gyro_coverage_history_overwrite_order_and_wrap);
 RUN_TEST(gyro_coverage_spacing_and_integral_identity);RUN_TEST(gyro_coverage_estimator_priming_stale_and_counters);
 RUN_TEST(gyro_coverage_publication_consumption_and_update_gaps);RUN_TEST(gyro_coverage_encoding_cli_and_snapshot);
 RUN_TEST(pi_estimator_transition_matrix_and_cache_boundary);RUN_TEST(pi_gyro_gap_rejects_even_without_rotation);
 RUN_TEST(pi_all_axis_mappings_and_independent_scale_dt);RUN_TEST(pi_current_matrix_combined_rotation_and_persisted_bias);
 RUN_TEST(pi_stationary_tof_bias_jitter_noise_sequence);RUN_TEST(pi_numeric_p_and_i_dynamics);RUN_TEST(pi_live_axis_limits_and_mode_fault_resets);RUN_TEST(pi_debug_flags_reasons_status_and_nonmutation);
 RUN_TEST(settle_stationary_boundary_and_first_failure);RUN_TEST(settle_exact_gate_diagnostics);RUN_TEST(settle_partial_fit_is_incomplete);
 RUN_TEST(segmented_transfer_exclusion_and_boundaries);RUN_TEST(segmented_settle_and_context_failures);RUN_TEST(segmented_excitation_and_r2_unchanged);RUN_TEST(segmented_history_holdout_no_mutation);RUN_TEST(segmented_duration_and_missing_settle);
 RUN_TEST(rotation_consensus_repeatability_outlier_and_insufficient);RUN_TEST(rotation_consensus_sign_swap_singular_and_context);
 RUN_TEST(rotation_consensus_independent_holdout_no_mutation);RUN_TEST(rotation_fit_gate_diagnostics_and_nonfinite);
 RUN_TEST(calibration_rejects_noisy_nonfinite_and_shared_axis_faults);
 RUN_TEST(gyro_angle_integrates_and_freezes);RUN_TEST(gyro_angle_causal_wrap_and_duplicates);RUN_TEST(gyro_angle_rejects_missing_invalid_and_arm);RUN_TEST(gyro_angle_signed_ninety_and_input_unchanged);
 RUN_TEST(flow_time_trace_optical_frame_identity);RUN_TEST(flow_gyro_copy_timestamp_not_accel_timestamp);RUN_TEST(flow_time_trace_first_irregular_missing_delayed_and_wrap);
 RUN_TEST(gyro_window_exact_partition_and_future_clip);RUN_TEST(rotation_regression_full_matrix_and_bad_capture);RUN_TEST(translation_zero_scale_and_four_label_mapping);RUN_TEST(isolated_preview_PI_and_bumpless_reentry);RUN_TEST(quality_statistics_trace_encoding_and_no_mutation);
 RUN_TEST(tof_velocity_height_scaling_and_loss);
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
 RUN_TEST(flow_pi_persistence_and_live_faults);RUN_TEST(flow_pi_timing_retention_rotation_and_wrap);RUN_TEST(flow_pi_no_height_and_no_source_resets);RUN_TEST(flow_pi_live_gates_preview_and_position_disabled);RUN_TEST(flow_pi_hold_duplicate_expiry_and_mode_gain_reset);
 return UNITY_END();}
