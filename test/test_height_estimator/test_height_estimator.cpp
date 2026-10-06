#include <unity.h>
#include "Model.h"
#include "HeightCapture.h"
#include "HeightDiagnostics.h"
#include "HeightNativeReplay.h"
#include <vector>
#include <fstream>
#include "LegacyHeightEstimator.h"
#include <cstring>
using namespace Espfc;
using namespace Espfc::Diagnostic;
void setUp(){}void tearDown(){}
struct Rig {
 HeightEstimator e;uint32_t now=0,seq=0,bseq=0;bool armed=false;
 static float pressure(float h){return float(100000.0*pow(1-h/44330.0,1/0.19029495));}
 void imu(float a=0,bool valid=true,Quaternion q=Quaternion()) {
   now+=5000;e.context(armed,now);ImuSample s;s.sequence=++seq;s.timestampUs=now;s.valid=valid;s.attitude=q;
   s.accel=VectorFloat(0,0,MotionEstimator::GRAVITY+a).getRotated(q.getConjugate());e.imu(s,now);
 }
 void baro(float h=0,bool valid=true) {HeightPressureSample p;p.pressure=pressure(h);p.temperature=20;p.timestampUs=now;p.sequence=++bseq;p.valid=valid;e.pressure(p,now);}
 void frame(float h=0,float a=0,bool ai=true,bool bi=true) {for(unsigned i=0;i<7;++i)imu(a,ai);baro(h,bi);}
 void ready(){for(unsigned i=0;i<140;++i)frame();TEST_ASSERT_TRUE(e.state.baseline);TEST_ASSERT_TRUE(e.state.valid);}
};
void baseline_stationary_trimmed_and_frozen() {
 Rig r;r.ready();TEST_ASSERT_FLOAT_WITHIN(.01,100000,r.e.state.groundPressure);TEST_ASSERT_FLOAT_WITHIN(.005,0,r.e.state.height);
 const float p=r.e.state.groundPressure;r.armed=true;for(int i=0;i<150;++i)r.frame(.5);TEST_ASSERT_EQUAL_FLOAT(p,r.e.state.groundPressure);
 TEST_ASSERT_FLOAT_WITHIN(.1,.5,r.e.state.height);TEST_ASSERT_FALSE(r.e.calibrate(true));
 r.armed=false;r.imu();TEST_ASSERT_FALSE(r.e.state.baseline);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.velocity);
}
void baseline_movement_invalid_and_manual() {
 Rig r;for(unsigned i=0;i<80;++i)r.frame(0,2);TEST_ASSERT_FALSE(r.e.state.baseline);
 r.ready();TEST_ASSERT_TRUE(r.e.calibrate(false));TEST_ASSERT_FALSE(r.e.state.baseline);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.accelBias);
}
void baseline_pressure_trend_rejected() {Rig r;for(unsigned i=0;i<140;++i)r.frame(i*.02f);TEST_ASSERT_FALSE(r.e.state.baseline);}
void baseline_robust_single_spike() {Rig r;for(unsigned i=0;i<140;++i)r.frame(i==25?.5f:0);TEST_ASSERT_TRUE(r.e.state.baseline);TEST_ASSERT_FLOAT_WITHIN(.05,0,r.e.state.height);}
void baseline_requires_contiguous_valid_samples_and_time_wrap() {
 Rig r;for(int i=0;i<35;++i)r.frame();TEST_ASSERT_FALSE(r.e.state.baseline);r.frame(0,0,true,false);TEST_ASSERT_EQUAL(0,r.e.state.groundSamples);
 for(int i=0;i<35;++i)r.frame();TEST_ASSERT_FALSE(r.e.state.baseline);for(int i=0;i<60;++i)r.imu();r.baro();TEST_ASSERT_EQUAL(1,r.e.state.groundSamples);
 for(int i=0;i<140;++i)r.frame();TEST_ASSERT_TRUE(r.e.state.baseline);
 Rig wrap;wrap.now=0xffff0000u;wrap.ready();TEST_ASSERT_TRUE(wrap.e.state.valid);
}
void pressure_invalid_spike_median_and_reacquisition() {
 Rig r;r.ready();const float h=r.e.state.height;
 r.frame(5);TEST_ASSERT_FLOAT_WITHIN(.01,h,r.e.state.height);TEST_ASSERT_TRUE(r.e.state.outliers>0);
 r.frame();r.frame(.3);r.frame();TEST_ASSERT_FLOAT_WITHIN(.015,0,r.e.state.filtered);
 HeightPressureSample p;p.sequence=++r.bseq;p.timestampUs=r.now;p.valid=true;p.pressure=NAN;r.e.pressure(p,r.now);TEST_ASSERT_TRUE(std::isfinite(r.e.state.height));
 p.sequence=++r.bseq;p.pressure=100;r.e.pressure(p,r.now);TEST_ASSERT_TRUE(r.e.state.outliers>=3);
 r.imu(1); // Measured movement ends the accepted stationary ground interval.
 for(int i=0;i<200;++i)r.frame(2);TEST_ASSERT_FLOAT_WITHIN(.15,2,r.e.state.height);
}
void pt1_step_up_down_constant_no_rezero() {
 Rig r;r.ready();r.imu(1);r.frame(.5);TEST_ASSERT_TRUE(r.e.state.filtered<.1);
 float peak=0;for(int i=0;i<230;++i){r.frame(.5);peak=fmaxf(peak,r.e.state.height);}TEST_ASSERT_TRUE(peak<.65);TEST_ASSERT_FLOAT_WITHIN(.05,.5,r.e.state.height);TEST_ASSERT_FLOAT_WITHIN(.05,0,r.e.state.velocity);
 for(int i=0;i<230;++i)r.frame(.2);TEST_ASSERT_FLOAT_WITHIN(.05,.2,r.e.state.height);TEST_ASSERT_FLOAT_WITHIN(.05,0,r.e.state.velocity);
 for(int i=0;i<300;++i)r.frame(.2);TEST_ASSERT_FLOAT_WITHIN(.05,.2,r.e.state.height);
}
void accel_transform_and_signs() {
 Rig r;r.ready();r.imu();TEST_ASSERT_FLOAT_WITHIN(.0001,0,r.e.state.accelRaw);
 const Quaternion roll(cos(.3),sin(.3),0,0),pitch(cos(.25),0,sin(.25),0);
 r.imu(0,true,roll);TEST_ASSERT_FLOAT_WITHIN(.00001,0,r.e.state.accelRaw);
 r.imu(0,true,pitch);TEST_ASSERT_FLOAT_WITHIN(.00001,0,r.e.state.accelRaw);
 r.imu(2,true,roll);TEST_ASSERT_FLOAT_WITHIN(.00001,2,r.e.state.accelRaw);
 r.imu(-2,true,pitch);TEST_ASSERT_FLOAT_WITHIN(.00001,-2,r.e.state.accelRaw);
}
void bias_stationary_window_only() {
 Rig r;for(unsigned i=0;i<140;++i)r.frame(0,.1f);TEST_ASSERT_TRUE(r.e.state.baseline);TEST_ASSERT_FLOAT_WITHIN(.001,.1,r.e.state.accelBias);
 const float bias=r.e.state.accelBias;r.armed=true;for(int i=0;i<30;++i)r.frame(.2,1);TEST_ASSERT_EQUAL_FLOAT(bias,r.e.state.accelBias);
 r.armed=false;r.imu(2);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.accelBias);TEST_ASSERT_FALSE(r.e.state.stationary);
}
void acceleration_transient_predicts_before_baro() {
 Rig a,b;a.ready();b.ready();for(int i=0;i<15;++i){a.imu(2);b.imu();}
 TEST_ASSERT_TRUE(a.e.state.height>b.e.state.height+.002);TEST_ASSERT_TRUE(a.e.state.velocity>0);
 for(int i=0;i<450;++i)a.frame();TEST_ASSERT_FLOAT_WITHIN(.03,0,a.e.state.height);TEST_ASSERT_FLOAT_WITHIN(.03,0,a.e.state.velocity);
}
void fallback_bounded_loss_and_nan() {
 Rig r;r.ready();r.frame(.2,0,false);TEST_ASSERT_TRUE(r.e.state.valid);TEST_ASSERT_EQUAL(3,r.e.state.source);TEST_ASSERT_EQUAL_FLOAT(r.e.state.filtered,r.e.state.height);
 r.frame(.2);TEST_ASSERT_EQUAL(2,r.e.state.source);
 for(int i=0;i<35;++i)r.imu();TEST_ASSERT_FALSE(r.e.state.baroValid);TEST_ASSERT_TRUE(r.e.state.valid);
 for(int i=0;i<80;++i)r.imu();TEST_ASSERT_FALSE(r.e.state.valid);TEST_ASSERT_EQUAL(0,r.e.state.source);
 r.frame(.2);TEST_ASSERT_TRUE(r.e.state.valid);
 r.e.state.height=NAN;r.e.tick(r.now);TEST_ASSERT_FALSE(r.e.state.valid);TEST_ASSERT_FALSE(r.e.flowHeight(r.now).valid);
 r.frame(.2);TEST_ASSERT_TRUE(std::isfinite(r.e.state.height));r.imu(INFINITY);TEST_ASSERT_FALSE(r.e.state.imuValid);
}
void adaptive_trust_recovers() {
 Rig r;r.ready();for(int i=0;i<80;++i)r.frame(i%2?.5f:-.5f);TEST_ASSERT_TRUE(r.e.state.trust<.8);TEST_ASSERT_TRUE(r.e.state.trust>=.15);
 for(int i=0;i<400;++i)r.frame();TEST_ASSERT_TRUE(r.e.state.trust>.95);
}
void height_source_override_and_offset() {
 Rig r;r.ready();r.e.config.cameraOffset=.05;auto h=r.e.flowHeight(r.now);TEST_ASSERT_FLOAT_WITHIN(.001,.05,h.meters);
 MotionEstimator m;m.height=h;TEST_ASSERT_EQUAL(2,m.selectedHeight(r.now).source);m.config.heightOverride=.2;
 TEST_ASSERT_EQUAL(1,m.selectedHeight(r.now).source);TEST_ASSERT_EQUAL_FLOAT(.2,m.selectedHeight(r.now).meters);
 TEST_ASSERT_FLOAT_WITHIN(.001,0,r.e.state.height);m.config.heightOverride=0;m.height.valid=false;TEST_ASSERT_FALSE(m.selectedHeight(r.now).valid);
 r.frame(0,0,false);m.height=r.e.flowHeight(r.now);TEST_ASSERT_EQUAL(3,m.selectedHeight(r.now).source);
}
void gate_dwell_hysteresis_invalid_and_override() {
 HeightAirborneGate gate;HeightSettings c;HeightTelemetry h;h.valid=true;uint32_t now=100000;
 auto update=[&](float height,bool armed=true){h.height=height;h.timestampUs=now;return gate.update(h,c,armed,now);};
 TEST_ASSERT_FALSE(update(0));TEST_ASSERT_FALSE(update(.11));TEST_ASSERT_FALSE(update(.13));now+=200000;TEST_ASSERT_FALSE(update(.13));
 TEST_ASSERT_FALSE(update(.1));now+=200000;TEST_ASSERT_FALSE(update(.13));now+=350000;TEST_ASSERT_TRUE(update(.13));
 TEST_ASSERT_TRUE(update(.1));TEST_ASSERT_FALSE(update(.079));TEST_ASSERT_FALSE(update(.13));now+=350000;TEST_ASSERT_TRUE(update(.13));
 h.valid=false;TEST_ASSERT_FALSE(update(.5));h.valid=true;TEST_ASSERT_FALSE(update(.5,false));
 now=0xffffff00u;TEST_ASSERT_FALSE(update(.2));now+=350000;TEST_ASSERT_TRUE(update(.2));
}
void live_PI_ground_inactive_preview_unchanged() {
 FlowHold f;FlowHoldInput in;FlowHoldGates g;g.armed=g.angleMode=g.receiver=g.throttle=g.attitude=true;
 in.config.enable=1;in.config.velocity.mode=1;in.config.velocity.kpX=in.config.velocity.kpY=.5;in.config.velocity.heightOverride=.2;
 in.flowValid=in.imuValid=in.calibrated=true;in.velocity.valid=in.velocity.heightValid=in.velocity.timingValid=in.velocity.gyroTimingValid=true;
 in.velocity.lateral=in.velocity.longitudinal=.5;in.velocity.dt=.04;in.velocity.height=.2f;in.height.valid=true;
 uint32_t now=100000;
 auto run=[&](float h){in.height.height=h;in.height.timestampUs=in.flowUs=in.imuUs=in.publishedUs=in.velocity.timestampUs=now;in.velocity.sequence++;return f.update(in,g,now);};
 TEST_ASSERT_EQUAL_FLOAT(0,run(0).roll);TEST_ASSERT_FALSE(f.telemetry.airborne);
 run(.2);now+=400000;auto o=run(.2);TEST_ASSERT_TRUE(o.roll<0);TEST_ASSERT_TRUE(o.pitch<0);
 now+=40000;o=run(.05);TEST_ASSERT_EQUAL_FLOAT(0,o.roll);TEST_ASSERT_EQUAL_FLOAT(0,f.telemetry.velocityIX);
 g.armed=false;run(0);TEST_ASSERT_TRUE(f.telemetry.previewValid);TEST_ASSERT_TRUE(f.telemetry.previewRoll<0);TEST_ASSERT_EQUAL_FLOAT(0,f.telemetry.correction);
}
struct Memory {uint8_t data[2048]={};bool begin(size_t){return true;}uint8_t read(size_t i){return data[i];}void write(size_t i,uint8_t v){data[i]=v;}bool commit(){return true;}};
void settings_v3_migration_v4_roundtrip_runtime_reset() {
 Model old;old.config.flowVelocity.scaleX=.00029;old.config.flowVelocity.scaleY=.0001661;old.config.flowVelocity.kpX=.5;old.config.flowHold.invertY=1;old.config.pin[PIN_OUTPUT_0]=12;
 Memory m;using S=ConfigStorage<Memory>;S store(m);store.begin();m.data[0]=0xa5;m.data[1]=3;m.data[2]=S::V3_SIZE&255;m.data[3]=S::V3_SIZE>>8;memcpy(m.data+4,&old.config,S::V3_SIZE);
 Model restored;TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(restored.config));TEST_ASSERT_EQUAL_MEMORY(&old.config,&restored.config,S::V3_SIZE);restored.postLoad();
 TEST_ASSERT_EQUAL_FLOAT(1.5,restored.flowHoldConfig.heightSettings.baroLpf);
 const char* names[]={"height_baro_lpf_hz","height_accel_lpf_hz","height_fusion_pos_gain","height_fusion_vel_gain","height_baro_outlier_m","height_baro_noise_threshold_m","height_camera_ground_offset_m","flow_hold_activate_height_m","flow_hold_deactivate_height_m","flow_hold_activate_delay_ms","height_baro_timeout_ms"};
 float values[]={2,10,3,2,1,.2,.04,.2,.1,500,600};for(int i=0;i<11;++i)TEST_ASSERT_TRUE(restored.flowHoldConfig.set(names[i],values[i]));
 restored.heightEstimator.state.height=20;restored.heightEstimator.state.baseline=true;restored.save(store);TEST_ASSERT_EQUAL(7,m.data[1]);
 Model boot;TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(boot.config));boot.postLoad();TEST_ASSERT_EQUAL_MEMORY(&restored.flowHoldConfig.heightSettings,&boot.flowHoldConfig.heightSettings,sizeof(HeightSettings));TEST_ASSERT_FALSE(boot.heightEstimator.state.baseline);TEST_ASSERT_EQUAL_FLOAT(0,boot.heightEstimator.state.height);
 TEST_ASSERT_FALSE(boot.flowHoldConfig.set("height_baro_lpf_hz",NAN));TEST_ASSERT_FALSE(boot.flowHoldConfig.set("flow_hold_deactivate_height_m",.5));
 TEST_ASSERT_FALSE(boot.flowHoldConfig.set("height_baro_timeout_ms",1e20));
}
void capture_bound_summary_cancel_and_armed() {
 HeightCapture c;HeightTelemetry h;h.valid=h.baroValid=true;h.height=h.filtered=.2;h.velocity=0;
 TEST_ASSERT_FALSE(c.start(0,0,false));TEST_ASSERT_FALSE(c.start(0,11,false));TEST_ASSERT_FALSE(c.start(0,5,true));TEST_ASSERT_TRUE(c.start(0,10,false));TEST_ASSERT_FALSE(c.start(0,2,false));
 for(int i=0;i<100;++i)c.tick(i*100000,false,h);TEST_ASSERT_EQUAL(100,c.count);TEST_ASSERT_EQUAL(0,c.dropped);c.tick(10000000,false,h);
 char row[1600];bool summary=false;while(c.row(row,sizeof(row))){if(strstr(row,"SUMMARY")){summary=true;TEST_ASSERT_NOT_NULL(strstr(row,"mean_height=0.2"));}}TEST_ASSERT_TRUE(summary);
 c.start(0,1,false);c.tick(0,false,h);c.tick(300000,false,h);TEST_ASSERT_EQUAL(2,c.dropped);c.tick(400000,true,h);TEST_ASSERT_EQUAL(HeightCapture::ABORTED,c.state);TEST_ASSERT_EQUAL(0,c.count);c.cancel();TEST_ASSERT_FALSE(c.busy());
}
void height_log_mapping() {FlowHoldTelemetry t;t.height.raw=.2;t.height.filtered=.15;t.height.height=.18;t.height.velocity=.1;t.height.accelFiltered=1;t.height.source=2;t.height.valid=true;t.airborne=true;int16_t out[8];Blackbox::FlowLog::fill(Blackbox::FlowLog::HEIGHT_ESTIMATOR,t,0,0,0,0,out);TEST_ASSERT_EQUAL(200,out[0]);TEST_ASSERT_EQUAL(180,out[2]);TEST_ASSERT_EQUAL(1000,out[4]);TEST_ASSERT_TRUE(out[5]&16);}

void noisy_baseline_accepts_mean_not_single_sample_precision() {
 Rig r;HeightStats noise;
 for(unsigned i=0;i<145;++i){for(int j=0;j<7;++j)r.imu();HeightPressureSample p;p.valid=true;p.sequence=++r.bseq;p.timestampUs=r.now;p.pressure=98692+(i%2?4.43f:-4.43f);noise.add(p.pressure);r.e.pressure(p,r.now);}
 TEST_ASSERT_FLOAT_WITHIN(.05,4.43,noise.sd());TEST_ASSERT_TRUE(r.e.state.baseline);
 TEST_ASSERT_TRUE(r.e.ground.status.naiveSE<.5);TEST_ASSERT_TRUE(r.e.ground.status.driftOK);TEST_ASSERT_FLOAT_WITHIN(.2,98692,r.e.state.groundPressure);
 GroundPressureWindow w;bool accepted=false;
 for(unsigned i=0;i<117;++i)accepted=w.add(98692+i*.2f,i*35000,true);
 TEST_ASSERT_FALSE(accepted);TEST_ASSERT_TRUE(w.status.enough);TEST_ASSERT_TRUE(w.status.noiseOK);TEST_ASSERT_FALSE(w.status.driftOK);TEST_ASSERT_EQUAL_STRING("WINDOW_MEANS_DRIFTING",w.status.reason);
}
void invalid_baseline_never_predicts_and_initializes_exact_zero() {
 Rig r;for(int i=0;i<80;++i)r.frame(0,1);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.height);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.velocity);
 bool acquired=false;
 for(int i=0;i<150&&!acquired;++i){r.frame(i%2?.2f:-.2f);if(r.e.state.baseline){acquired=true;TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.height);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.velocity);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.accelFiltered);TEST_ASSERT_EQUAL_STRING("BASELINE_INITIALIZED",r.e.trace.event);}}
 TEST_ASSERT_TRUE(acquired);r.e.state.height=1;r.e.state.velocity=1;TEST_ASSERT_TRUE(r.e.calibrate(false));TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.height);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.velocity);TEST_ASSERT_FALSE(r.e.state.baseline);
}
void legacy_runaway_reproduced_and_fixed_sixty_second_bias_noise() {
 LegacyHeightEstimator old;Rig r;uint32_t rng=17;
 for(unsigned i=0;i<1900;++i){
   for(unsigned j=0;j<7;++j){rng=1664525u*rng+1013904223u;float a=i<145?0:.05f+(float((rng>>16)&65535)/65535.f-.5f)*.04f;
     r.imu(a);ImuSample imu;imu.valid=true;imu.sequence=r.seq;imu.timestampUs=r.now;imu.accel=VectorFloat(0,0,MotionEstimator::GRAVITY+a);old.imu(imu,r.now);
   }
   HeightPressureSample p;p.valid=true;p.timestampUs=r.now;p.sequence=++r.bseq;p.pressure=100000+(i<145?0:(float((rng>>8)&65535)/65535.f-.5f)*15.346f);r.e.pressure(p,r.now);old.pressure(p,r.now);
   if(i>145){TEST_ASSERT_TRUE(r.e.state.valid);TEST_ASSERT_TRUE(fabsf(r.e.state.height)<.5);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.velocity);TEST_ASSERT_EQUAL(0,r.e.counters.heightMath);TEST_ASSERT_EQUAL(0,r.e.counters.velocityMath);}
 }
 printf("legacy_h=%.6f legacy_v=%.6f legacy_valid=%d fixed_h=%.6f fixed_v=%.6f residual_accel=%.6f\n",old.state.height,old.state.velocity,old.state.valid,r.e.state.height,r.e.state.velocity,r.e.state.accelAfter);
 TEST_ASSERT_TRUE(old.state.height>10);TEST_ASSERT_TRUE(old.state.valid);TEST_ASSERT_FLOAT_WITHIN(.005,.05,r.e.state.accelBias);TEST_ASSERT_TRUE(fabsf(r.e.state.accelAfter)<.025);
}
void moving_observer_full_innovation_corrects_both_states() {
 Rig r;r.ready();r.armed=true;r.e.state.height=.5;r.e.state.velocity=.2;r.frame();
 const auto& t=r.e.trace;TEST_ASSERT_EQUAL_STRING("FUSION",t.event);TEST_ASSERT_TRUE(t.innovation<0);TEST_ASSERT_TRUE(t.correctionH<0);TEST_ASSERT_TRUE(t.correctionV<0);
 TEST_ASSERT_FLOAT_WITHIN(.00001,t.kh*t.innovation,t.correctionH);TEST_ASSERT_FLOAT_WITHIN(.00001,t.kv*t.innovation,t.correctionV);
 r.frame();TEST_ASSERT_FLOAT_WITHIN(.00001,r.e.trace.previousH+r.e.trace.deltaH,r.e.trace.predictedH);TEST_ASSERT_FLOAT_WITHIN(.00001,r.e.trace.previousV+r.e.trace.deltaV,r.e.trace.predictedV);
 for(int i=0;i<1800;++i)r.frame(0,.05f);
 TEST_ASSERT_TRUE(r.e.state.valid);TEST_ASSERT_TRUE(fabsf(r.e.state.height)<.15);TEST_ASSERT_TRUE(fabsf(r.e.state.velocity)<.2);
 TEST_ASSERT_EQUAL(0,r.e.counters.heightMath);TEST_ASSERT_EQUAL(0,r.e.counters.velocityMath);
}
void divergence_invalidates_flow_and_recovers_only_disarmed() {
 Rig r;r.ready();r.e.state.height=20;r.e.state.velocity=1.6;r.e.tick(r.now);TEST_ASSERT_FALSE(r.e.state.valid);TEST_ASSERT_FALSE(r.e.flowHeight(r.now).valid);TEST_ASSERT_EQUAL(1,r.e.counters.divergence);
 r.frame();TEST_ASSERT_TRUE(r.e.state.valid);TEST_ASSERT_EQUAL(1,r.e.counters.recovery);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.velocity);
 r.armed=true;r.imu();r.e.state.height=2;r.e.tick(r.now);TEST_ASSERT_FALSE(r.e.state.valid);
 for(int i=0;i<100;++i)r.frame();TEST_ASSERT_FALSE(r.e.state.valid);TEST_ASSERT_FALSE(r.e.flowHeight(r.now).valid);TEST_ASSERT_EQUAL(1,r.e.counters.recovery);
 TEST_ASSERT_FALSE(r.e.reset(true));r.armed=false;r.imu();TEST_ASSERT_FALSE(r.e.state.baseline);r.ready();TEST_ASSERT_TRUE(r.e.state.valid);
}
void reset_fallback_counters_and_large_dt() {
 Rig r;r.ready();const float baseline=r.e.state.groundPressure;r.e.reset(false);TEST_ASSERT_TRUE(r.e.state.baseline);TEST_ASSERT_EQUAL_FLOAT(baseline,r.e.state.groundPressure);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.height);TEST_ASSERT_FALSE(r.e.state.valid);r.frame(.2);TEST_ASSERT_TRUE(r.e.state.valid);
 r.frame(.2,0,false);TEST_ASSERT_EQUAL(3,r.e.state.source);TEST_ASSERT_EQUAL(1,r.e.counters.toFallback);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.velocity);
 r.frame(.2);TEST_ASSERT_EQUAL(2,r.e.state.source);TEST_ASSERT_EQUAL(1,r.e.counters.toFused);TEST_ASSERT_EQUAL_STRING("FUSED_REINITIALIZED",r.e.trace.event);
 r.now+=1000000;r.imu(5);TEST_ASSERT_FALSE(r.e.state.imuValid);TEST_ASSERT_FALSE(r.e.state.valid);TEST_ASSERT_TRUE(fabsf(r.e.state.height)<.5);r.frame(.2);TEST_ASSERT_TRUE(r.e.state.valid);
}
void sixty_second_zero_steps_and_pressure_drift() {
 Rig r;r.ready();for(int i=0;i<1800;++i)r.frame();TEST_ASSERT_FLOAT_WITHIN(.005,0,r.e.state.height);TEST_ASSERT_FLOAT_WITHIN(.000001,0,r.e.state.velocity);
 const float baseline=r.e.state.groundPressure;
 r.imu(1); // Translation, not atmospheric drift.
 const float levels[]={.2f,.5f,.2f,0.f};for(float h:levels){for(int i=0;i<300;++i)r.frame(h);TEST_ASSERT_FLOAT_WITHIN(.01,h,r.e.state.height);TEST_ASSERT_FLOAT_WITHIN(.000001,0,r.e.state.velocity);}
 for(int i=0;i<600;++i)r.frame(i*.001f);TEST_ASSERT_TRUE(r.e.state.height>.5);TEST_ASSERT_EQUAL_FLOAT(baseline,r.e.state.groundPressure);TEST_ASSERT_TRUE(r.e.state.valid);
}
void diagnostic_native_pressure_works_without_baseline_and_summaries() {
 HeightDiagnostics d;HeightEstimator e;TEST_ASSERT_FALSE(d.start(HeightDiagnostics::BARO,4,0,false,e));TEST_ASSERT_FALSE(d.start(HeightDiagnostics::BARO,31,0,false,e));TEST_ASSERT_FALSE(d.start(HeightDiagnostics::BARO,5,0,true,e));TEST_ASSERT_TRUE(d.start(HeightDiagnostics::BARO,5,0,false,e));TEST_ASSERT_FALSE(d.start(HeightDiagnostics::BARO,5,0,false,e));
 char row[1600];TEST_ASSERT_FALSE(d.row(row,sizeof(row)));
 for(unsigned i=0;i<150;++i){HeightPressureSample p;p.valid=true;p.pressure=100000+(i%2?4:-4);p.temperature=20;p.timestampUs=i*33333;p.sequence=i+1;if(e.pressure(p,p.timestampUs))d.pressure(p,e,p.timestampUs,false);TEST_ASSERT_FALSE(e.pressure(p,p.timestampUs));}
 TEST_ASSERT_FALSE(e.state.baseline);TEST_ASSERT_EQUAL(150,d.count);d.tick(5000000,false);bool summary=false,half=false,one=false,two=false;
 while(d.row(row,sizeof(row))){TEST_ASSERT_EQUAL('\n',row[strlen(row)-1]);if(strstr(row,"SUMMARY")){summary=true;TEST_ASSERT_NOT_NULL(strstr(row,"pressure_mean_pa=100000"));TEST_ASSERT_NOT_NULL(strstr(row,"actual_sample_rate_hz=30.0003"));TEST_ASSERT_NOT_NULL(strstr(row,"naive_assumes_independent_samples=1"));}if(strstr(row,"WINDOWS width_s=0.5"))half=true;if(strstr(row,"WINDOWS width_s=1.0"))one=true;if(strstr(row,"WINDOWS width_s=2.0"))two=true;}
 TEST_ASSERT_TRUE(summary&&half&&one&&two);TEST_ASSERT_EQUAL(HeightDiagnostics::COMPLETE,d.phase);
 TEST_ASSERT_TRUE(d.start(HeightDiagnostics::OBSERVER,1,0,false,e));for(unsigned i=0;i<325;++i){HeightPressureSample p;p.timestampUs=i*1000;d.pressure(p,e,p.timestampUs,false);}TEST_ASSERT_EQUAL(320,d.count);TEST_ASSERT_EQUAL(5,d.dropped);d.cancel();TEST_ASSERT_FALSE(d.busy());
 TEST_ASSERT_TRUE(d.start(HeightDiagnostics::BARO,5,0,false,e));d.tick(1,true);TEST_ASSERT_EQUAL(HeightDiagnostics::ABORTED,d.phase);TEST_ASSERT_EQUAL(0,d.count);
}
void diagnostic_accel_trace_soak_and_no_print_during_capture() {
 HeightDiagnostics d;HeightEstimator e;char row[1600];TEST_ASSERT_TRUE(d.start(HeightDiagnostics::ACCEL,5,0,false,e));
 e.state.imuValid=e.state.stationary=true;e.state.accelRaw=.05;e.state.accelAfter=.05;
 for(unsigned i=0;i<1000;++i){ImuSample s;s.sequence=i+1;s.accel.z=MotionEstimator::GRAVITY;d.imu(s,e,i*5000,false);d.imu(s,e,i*5000,false);}TEST_ASSERT_EQUAL(1000,d.count);TEST_ASSERT_FALSE(d.row(row,sizeof(row)));d.tick(5000000,false);bool drift=false;while(d.row(row,sizeof(row)))if(strstr(row,"predicted_height_drift_10s=2.5"))drift=true;TEST_ASSERT_TRUE(drift);
 TEST_ASSERT_TRUE(d.start(HeightDiagnostics::OBSERVER,1,0,false,e));e.trace.reason="STATIONARY_VELOCITY_DIVERGED";e.trace.event="DIVERGENCE_RECOVERY";HeightPressureSample p;d.pressure(p,e,0,false);d.tick(1000000,false);TEST_ASSERT_TRUE(d.row(row,sizeof(row)));TEST_ASSERT_NOT_NULL(strstr(row,"position_correction="));TEST_ASSERT_NOT_NULL(strstr(row,"event=DIVERGENCE_RECOVERY\n"));while(d.row(row,sizeof(row))){}
 e.state.valid=true;e.state.height=.1;e.state.filtered=.12;TEST_ASSERT_TRUE(d.start(HeightDiagnostics::SOAK,60,0,false,e));
 for(unsigned i=0;i<1800;++i){p.timestampUs=i*33333;d.pressure(p,e,p.timestampUs,false);}d.tick(60000000,false);unsigned buckets=0;bool summary=false;
 while(d.row(row,sizeof(row))){if(strstr(row,"HEIGHTBUCKET"))++buckets;if(strstr(row,"valid_fraction=1")){summary=true;TEST_ASSERT_NOT_NULL(strstr(row,"height_drift_m=0"));}}TEST_ASSERT_EQUAL(60,buckets);TEST_ASSERT_TRUE(summary);
}
void soak_counts_invalid_time_without_baro_frames() {
 HeightDiagnostics d;HeightEstimator e;e.state.valid=true;TEST_ASSERT_TRUE(d.start(HeightDiagnostics::SOAK,10,0,false,e));
 d.tick(5000000,false,&e);e.state.valid=false;++e.counters.invalid;d.tick(5000000,false,&e);d.tick(10000000,false,&e);
 char row[1600];bool summary=false;while(d.row(row,sizeof(row)))if(strstr(row,"HEIGHTSOAK")){summary=true;TEST_ASSERT_NOT_NULL(strstr(row,"valid_fraction=0.5"));TEST_ASSERT_NOT_NULL(strstr(row,"number_of_invalidations=1"));}TEST_ASSERT_TRUE(summary);
}
void completed_capture_analysis_and_step_reliability() {
 HeightCapture c;HeightTelemetry h;char out[1600];c.analyze(.1,out,sizeof(out));TEST_ASSERT_NOT_NULL(strstr(out,"INSUFFICIENT_VALID_DATA"));
 h.valid=h.baroValid=true;h.height=h.filtered=0;c.start(0,5,false);for(unsigned i=0;i<50;++i)c.tick(i*100000,false,h);c.tick(5000000,false,h);while(c.row(out,sizeof(out))){}c.analyze(0,out,sizeof(out));TEST_ASSERT_NOT_NULL(strstr(out,"quality=GOOD"));TEST_ASSERT_NOT_NULL(strstr(out,"percent_error=NA_ZERO_REFERENCE"));c.analyze(.2,out,sizeof(out));TEST_ASSERT_NOT_NULL(strstr(out,"quality=BIASED"));c.stepAnalyze(.2,.5,false,out,sizeof(out));TEST_ASSERT_NOT_NULL(strstr(out,"UNRELIABLE"));
 c.start(0,10,false);for(unsigned i=0;i<100;++i){h.height=h.filtered=i<25||i>=65?.2f:.5f;c.tick(i*100000,false,h);}c.tick(10000000,false,h);while(c.row(out,sizeof(out))){}c.stepAnalyze(.2,.5,false,out,sizeof(out));TEST_ASSERT_NOT_NULL(strstr(out,"result=ESTIMATED_10HZ"));c.stepAnalyze(.2,.5,true,out,sizeof(out));TEST_ASSERT_NOT_NULL(strstr(out,"path=BARO"));
 c.start(0,5,false);h.valid=false;for(unsigned i=0;i<50;++i)c.tick(i*100000,false,h);c.tick(5000000,false,h);while(c.row(out,sizeof(out))){}c.analyze(.2,out,sizeof(out));TEST_ASSERT_NOT_NULL(strstr(out,"quality=ESTIMATOR_INVALID"));
}

static float hardwarePressure(unsigned i) {
 const unsigned half=(i/15)%10;
 const float offsets[]={-4.f,4.f,3.5f,3.5f,-3.5f,-3.5f,0,0,0,0};
 const unsigned k=i%15;
 const float noise=k==14?17.f:k==13?-17.f:k==12?0.f:(k%2?3.f:-3.f);
 return 98955+offsets[half]+noise;
}
void hardware_noise_complete_long_means_accept() {
 GroundPressureWindow w;HeightStats raw,first,second,halfMeans,seconds;float values[300];bool accepted=false;unsigned acceptedAt=0;float maxHalfDifference=0,maxSecondDifference=0;double previousHalf=0,previousSecond=0;
 for(unsigned i=0;i<300;++i){values[i]=hardwarePressure(i);raw.add(values[i]);if(i<150)first.add(values[i]);else second.add(values[i]);if(w.add(values[i],i*33333u,true)&&!accepted){accepted=true;acceptedAt=i;}
   if(i%15==14){HeightStats h;for(unsigned j=i-14;j<=i;++j)h.add(values[j]);if(i>=29)maxHalfDifference=fmax(maxHalfDifference,fabs(h.mean-previousHalf));previousHalf=h.mean;halfMeans.add(h.mean);}
   if(i%30==29){HeightStats h;for(unsigned j=i-29;j<=i;++j)h.add(values[j]);if(i>=59)maxSecondDifference=fmax(maxSecondDifference,fabs(h.mean-previousSecond));previousSecond=h.mean;seconds.add(h.mean);}
 }
 float deviations[300];for(unsigned i=0;i<300;++i)deviations[i]=fabsf(values[i]-98955);std::sort(deviations,deviations+300);
 printf("hardware_fixture: mean=%.4f sd=%.4f MAD=%.4f half_max_diff=%.4f second_max_diff=%.4f five_second_diff=%.4f accepted_s=%.4f\n",raw.mean,raw.sd(),deviations[150],maxHalfDifference,maxSecondDifference,second.mean-first.mean,acceptedAt*.033333);
 TEST_ASSERT_FLOAT_WITHIN(.1,98955,raw.mean);TEST_ASSERT_FLOAT_WITHIN(1,7,raw.sd());TEST_ASSERT_FLOAT_WITHIN(.1,3,deviations[150]);TEST_ASSERT_FLOAT_WITHIN(.1,8,maxHalfDifference);TEST_ASSERT_FLOAT_WITHIN(.1,7,maxSecondDifference);TEST_ASSERT_TRUE(fabs(second.mean-first.mean)<1);
 TEST_ASSERT_TRUE(accepted);TEST_ASSERT_TRUE(acceptedAt>=120&&acceptedAt<140);TEST_ASSERT_TRUE(w.status.driftOK);TEST_ASSERT_TRUE(w.status.noiseOK);TEST_ASSERT_EQUAL(1,w.status.attemptCount);TEST_ASSERT_FLOAT_WITHIN(.5,98955,w.status.candidate);
 // Exercise the actual observer transition, not just the acquisition helper.
 Rig r;unsigned i=0;while(!r.e.state.baseline&&i<180){for(unsigned k=0;k<7;++k)r.imu();HeightPressureSample p;p.valid=true;p.sequence=++r.bseq;p.timestampUs=r.now;p.pressure=hardwarePressure(i++);r.e.pressure(p,r.now);}
 TEST_ASSERT_TRUE(r.e.state.baseline);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.height);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.velocity);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.accelFiltered);
}
void incomplete_windows_are_na_not_zero_and_never_reject() {
 GroundPressureWindow w;for(unsigned i=0;i<52;++i)TEST_ASSERT_FALSE(w.add(hardwarePressure(i),i*33738u,true));
 TEST_ASSERT_EQUAL(1,w.status.completeSecond);TEST_ASSERT_EQUAL(0,w.status.completeTwo);
 TEST_ASSERT_TRUE(std::isfinite(w.status.secondCurrent));TEST_ASSERT_TRUE(std::isnan(w.status.secondPrevious));TEST_ASSERT_TRUE(std::isnan(w.status.halvesDifference));TEST_ASSERT_TRUE(std::isnan(w.status.blockSE));TEST_ASSERT_TRUE(std::isnan(w.status.uncertainty));
 TEST_ASSERT_FALSE(w.status.enough);TEST_ASSERT_EQUAL_STRING("COLLECTING",w.status.reason);TEST_ASSERT_EQUAL(0,w.status.rejectionCount);
 char text[2400];w.status.format(text,sizeof(text),false,true,true,true);TEST_ASSERT_NOT_NULL(strstr(text,"block_standard_error=N/A\n"));TEST_ASSERT_NOT_NULL(strstr(text,"two_second_mean_difference=N/A\n"));TEST_ASSERT_NOT_NULL(strstr(text,"baseline_uncertainty_estimate=N/A\n"));TEST_ASSERT_NOT_NULL(strstr(text,"imu_stationary_ok=1\n"));TEST_ASSERT_NULL(strstr(text,"=nan"));
}
void sliding_excursion_keeps_progress_and_accepts_later_interval() {
 GroundPressureWindow w;bool accepted=false;unsigned i=0;
 for(;i<300;++i){const float p=98955+(i<60?30.f:0)+(i%2?3.f:-3.f);if(w.add(p,i*33333u,true)){accepted=true;break;}if(i==151){TEST_ASSERT_TRUE(w.status.samples>145);TEST_ASSERT_EQUAL(1,w.status.attemptCount);TEST_ASSERT_TRUE(w.status.rejectDrift>0);}}
 TEST_ASSERT_TRUE(accepted);TEST_ASSERT_TRUE(i>=150&&i<230);TEST_ASSERT_EQUAL(1,w.status.attemptCount);TEST_ASSERT_TRUE(w.status.rejectionCount>0);TEST_ASSERT_EQUAL(0,w.status.timeouts);TEST_ASSERT_FLOAT_WITHIN(.5,98955,w.status.candidate);
}
void drift_rejects_sliding_timeout_has_separate_wall_clock() {
 GroundPressureWindow w;for(unsigned i=0;i<=660;++i){TEST_ASSERT_FALSE(w.add(98955+i*.33333f,i*33333u,true));TEST_ASSERT_TRUE(w.status.samples<=GroundPressureWindow::CAPACITY);if(i==301){TEST_ASSERT_TRUE(w.status.samples>175);TEST_ASSERT_EQUAL(1,w.status.attemptCount);TEST_ASSERT_TRUE(w.status.rejectDrift>0);TEST_ASSERT_TRUE(w.status.totalElapsedUs>10000000);}}
 TEST_ASSERT_EQUAL(2,w.status.attemptCount);TEST_ASSERT_EQUAL(1,w.status.timeouts);TEST_ASSERT_TRUE(w.status.totalElapsedUs>21900000);TEST_ASSERT_TRUE(w.status.elapsedUs<2100000);TEST_ASSERT_TRUE(w.status.rejectDrift>10);TEST_ASSERT_FALSE(w.status.enough);TEST_ASSERT_EQUAL_STRING("COLLECTING",w.status.reason);TEST_ASSERT_EQUAL_STRING("WINDOW_MEANS_DRIFTING",w.status.lastRejection);
}
void gross_noise_spike_rejection_counters_and_incomplete_timeout() {
 GroundPressureWindow noisy;for(unsigned i=0;i<150;++i)TEST_ASSERT_FALSE(noisy.add(98955+(i%2?25.f:-25.f),i*33333u,true));TEST_ASSERT_TRUE(noisy.status.rejectNoise>0);TEST_ASSERT_FALSE(noisy.status.noiseOK);
 GroundPressureWindow spike;bool success=false;for(unsigned i=0;i<150&&!success;++i)success=spike.add(98955+(i==50?200.f:(i%2?3.f:-3.f)),i*33333u,true);TEST_ASSERT_TRUE(success);TEST_ASSERT_EQUAL(1,spike.status.isolatedOutliers);TEST_ASSERT_TRUE(spike.status.sd>15);TEST_ASSERT_TRUE(spike.status.noiseOK);TEST_ASSERT_FLOAT_WITHIN(.2,98955,spike.status.candidate);
 GroundPressureWindow missing;missing.tick(0);missing.tick(20000000);TEST_ASSERT_EQUAL(2,missing.status.attemptCount);TEST_ASSERT_EQUAL(1,missing.status.rejectInsufficient);TEST_ASSERT_EQUAL(1,missing.status.timeouts);TEST_ASSERT_EQUAL(20000000,missing.status.totalElapsedUs);TEST_ASSERT_EQUAL(0,missing.status.elapsedUs);
}
void stationary_interval_interruptions_reset_once_and_wrap() {
 GroundPressureWindow w;for(unsigned i=0;i<60;++i)w.add(98955,i*33333u,true);w.interrupt("IMU_MOVING",2000000);for(unsigned i=0;i<100;++i)w.interrupt("IMU_MOVING",2000000+i*5000);
 TEST_ASSERT_EQUAL(1,w.status.rejectMotion);TEST_ASSERT_EQUAL(2,w.status.attemptCount);TEST_ASSERT_EQUAL(0,w.status.samples);
 for(unsigned i=0;i<121;++i)TEST_ASSERT_FALSE(w.add(98955,3000000+i*33333u,true));TEST_ASSERT_TRUE(w.add(98955,3000000+121*33333u,true));TEST_ASSERT_TRUE(w.status.totalElapsedUs>7000000);
 w.reset();TEST_ASSERT_EQUAL(0,w.status.attemptCount);TEST_ASSERT_EQUAL(0,w.status.rejectionCount);TEST_ASSERT_TRUE(std::isnan(w.status.blockSE));
 const uint32_t base=0xffff0000u;bool accepted=false;for(unsigned i=0;i<145&&!accepted;++i)accepted=w.add(hardwarePressure(i),base+i*33333u,true);TEST_ASSERT_TRUE(accepted);TEST_ASSERT_TRUE(w.status.elapsedUs>=4000000&&w.status.elapsedUs<5000000);
 // An invalid IMU frame between barometer frames must break stationary continuity.
 Rig r;for(unsigned i=0;i<70;++i)r.frame();r.imu(0,false);TEST_ASSERT_EQUAL(0,r.e.ground.status.samples);TEST_ASSERT_EQUAL(1,r.e.ground.status.rejectMotion);for(unsigned i=0;i<100;++i)r.frame();TEST_ASSERT_FALSE(r.e.state.baseline);r.ready();TEST_ASSERT_TRUE(r.e.state.baseline);
}

void flow_height_median_pt1_is_separate_offset_once_and_invalid_safe() {
 Rig r;r.ready();r.e.config.cameraOffset=.05;r.armed=true;r.imu();r.e.state.height=.3;r.frame();
 TEST_ASSERT_TRUE(r.e.state.height>.2);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.flowFiltered);TEST_ASSERT_FLOAT_WITHIN(.00001,.05,r.e.flowHeight(r.now).meters);
 r.e.state.height=.3;r.frame();const float expected=.035f/(.4f+.035f)*r.e.state.flowMedian;TEST_ASSERT_FLOAT_WITHIN(.00001,expected,r.e.state.flowFiltered);TEST_ASSERT_TRUE(r.e.state.flowFiltered<r.e.state.height);TEST_ASSERT_FLOAT_WITHIN(.00001,expected+.05,r.e.flowHeight(r.now).meters);
 r.e.state.height=20;r.e.tick(r.now);TEST_ASSERT_FALSE(r.e.flowHeight(r.now).valid);TEST_ASSERT_EQUAL_FLOAT(20,r.e.state.height);
}
void elevated_stationary_velocity_decays_without_height_snap() {
 Rig r;r.ready();r.e.state.groundConfirmed=false;r.e.state.height=.3;r.e.state.velocity=.4;const float h=r.e.state.height,v=r.e.state.velocity;
 r.imu();const float decay=expf(-.005f/.3f);TEST_ASSERT_FLOAT_WITHIN(.000001,v*decay,r.e.state.velocity);TEST_ASSERT_FLOAT_WITHIN(.000001,h+v*.3f*(1-decay),r.e.state.height);
 r.baro(.5);TEST_ASSERT_EQUAL_STRING("STATIONARY_DAMPED",r.e.trace.event);TEST_ASSERT_EQUAL_FLOAT(0,r.e.trace.kv);TEST_ASSERT_TRUE(fabsf(r.e.trace.correctionH)<.01);TEST_ASSERT_TRUE(fabsf(r.e.state.height-r.e.state.filtered)>.05);
 for(unsigned i=0;i<400;++i)r.frame(.5);TEST_ASSERT_FLOAT_WITHIN(.01,.5,r.e.state.height);TEST_ASSERT_FLOAT_WITHIN(.01,.5,r.e.state.flowFiltered);TEST_ASSERT_TRUE(fabsf(r.e.state.velocity)<.001);TEST_ASSERT_FALSE(r.e.state.groundConfirmed);TEST_ASSERT_EQUAL(0,r.e.counters.heightMath);TEST_ASSERT_EQUAL(0,r.e.counters.velocityMath);
}
void reference_ground_evidence_lost_on_departure_not_reacquired_at_plateau() {
 Rig r;r.ready();TEST_ASSERT_TRUE(r.e.state.groundConfirmed);r.imu(1);for(unsigned i=0;i<100;++i)r.frame(.5);TEST_ASSERT_FALSE(r.e.state.groundConfirmed);for(unsigned i=0;i<300;++i)r.frame();TEST_ASSERT_FALSE(r.e.state.groundConfirmed);r.e.calibrate(false);r.ready();TEST_ASSERT_TRUE(r.e.state.groundConfirmed);
}

struct ReplayPort {std::vector<uint8_t> bytes;int availableForWrite(){return 4096;}size_t write(const uint8_t* p,size_t n){bytes.insert(bytes.end(),p,p+n);return n;}};
void native_replay_checkpoint_preserves_future_observer_state() {
 Rig r;r.ready();for(unsigned i=0;i<31;++i)r.frame(.3f,.1f);
 uint8_t bytes[2048];ReplayBytes writer(bytes,sizeof(bytes));HeightReplayCodec::checkpoint(writer,r.e);TEST_ASSERT_TRUE(writer.ok);
 HeightEstimator restored;ReplayBytes reader(bytes,writer.pos,true);HeightReplayCodec::checkpoint(reader,restored);TEST_ASSERT_TRUE(reader.ok);TEST_ASSERT_EQUAL(writer.pos,reader.pos);
 for(unsigned i=0;i<300;++i){r.now+=5000;ImuSample s;s.valid=true;s.sequence=++r.seq;s.timestampUs=r.now;s.accel.z=MotionEstimator::GRAVITY+(i<80?.4f:0);r.e.context(false,r.now);restored.context(false,r.now);r.e.imu(s,r.now);restored.imu(s,r.now);
  if(i%7==0){HeightPressureSample p;p.valid=true;p.pressure=Rig::pressure(i<150?.5:.2);p.sequence=++r.bseq;p.timestampUs=r.now;r.e.pressure(p,r.now);restored.pressure(p,r.now);}
  TEST_ASSERT_EQUAL_FLOAT(r.e.state.height,restored.state.height);TEST_ASSERT_EQUAL_FLOAT(r.e.state.velocity,restored.state.velocity);TEST_ASSERT_EQUAL_FLOAT(r.e.state.flowFiltered,restored.state.flowFiltered);TEST_ASSERT_EQUAL(r.e.state.stationaryConfirmed,restored.state.stationaryConfirmed);
 }
}
void native_replay_records_complete_ordered_input_and_rejects_unsafe_start() {
 Rig r;HeightNativeReplay log;ReplayPort port;TEST_ASSERT_FALSE(log.start(1,0,false,r.e));r.ready();TEST_ASSERT_FALSE(log.start(1,r.now,true,r.e));TEST_ASSERT_FALSE(log.start(0,r.now,false,r.e));TEST_ASSERT_TRUE(log.start(1,r.now,false,r.e));TEST_ASSERT_FALSE(log.start(1,r.now,false,r.e));
 const uint32_t begin=r.now;
 while(uint32_t(r.now-begin)<1000000){r.now+=5000;log.context(r.now,false,r.e);r.e.context(false,r.now);ImuSample s;s.valid=true;s.sequence=++r.seq;s.timestampUs=r.now;s.accel.z=MotionEstimator::GRAVITY+.15f;log.imu(s,r.now);r.e.imu(s,r.now);
  if(r.seq%7==0){HeightPressureSample p;p.valid=true;p.pressure=Rig::pressure(.3);p.sequence=++r.bseq;p.timestampUs=r.now;log.pressure(p,r.now);r.e.pressure(p,r.now);log.verify(r.now,r.e);}
  log.tick(r.now);r.e.tick(r.now);log.pump(port);
 }
 while(log.busy())log.pump(port);TEST_ASSERT_EQUAL(HeightNativeReplay::COMPLETE,log.result);TEST_ASSERT_EQUAL(0,log.dropped);TEST_ASSERT_EQUAL_MEMORY("HRP1",port.bytes.data(),4);
 std::ofstream f(".pio/height-native-test.hrp",std::ios::binary);f.write(reinterpret_cast<const char*>(port.bytes.data()),port.bytes.size());TEST_ASSERT_TRUE(f.good());
}
void native_replay_overflow_cancel_config_and_arming_are_explicit() {
 Rig r;r.ready();HeightNativeReplay log;ReplayPort port;TEST_ASSERT_TRUE(log.start(60,r.now,false,r.e));for(unsigned i=0;i<10000&&log.active;++i)log.tick(r.now+i);TEST_ASSERT_EQUAL(HeightNativeReplay::OVERFLOW,log.result);TEST_ASSERT_EQUAL(1,log.dropped);while(log.busy())log.pump(port);
 TEST_ASSERT_TRUE(log.start(1,r.now,false,r.e));log.stop();TEST_ASSERT_EQUAL(HeightNativeReplay::CANCELLED,log.result);while(log.busy())log.pump(port);
 TEST_ASSERT_TRUE(log.start(1,r.now,false,r.e));log.serviceTime(r.now,true,r.e);TEST_ASSERT_EQUAL(HeightNativeReplay::ARMED,log.result);while(log.busy())log.pump(port);
 TEST_ASSERT_TRUE(log.start(1,r.now,false,r.e));r.e.flowFilterTau=.5;log.serviceTime(r.now,false,r.e);TEST_ASSERT_EQUAL(HeightNativeReplay::CONFIG_CHANGED,log.result);while(log.busy())log.pump(port);
 TEST_ASSERT_TRUE(log.start(1,0xffff0000u,false,r.e));log.serviceTime(uint32_t(0xffff0000u+1000000u),false,r.e);TEST_ASSERT_EQUAL(HeightNativeReplay::COMPLETE,log.result);while(log.busy())log.pump(port);
 TEST_ASSERT_TRUE(log.start(1,r.now,false,r.e));r.e.state.baseline=false;log.serviceTime(r.now,false,r.e);TEST_ASSERT_EQUAL(HeightNativeReplay::BASELINE_LOST,log.result);
}
void automatic_startup_tracking_freeze_and_reacquire() {
 Rig r;r.e.config.cameraOffset=.05f;
 TEST_ASSERT_FALSE(r.e.startupGroundCalibrationDone);
 r.ready();TEST_ASSERT_TRUE(r.e.startupGroundCalibrationDone);
 TEST_ASSERT_TRUE(r.e.groundReferenceTrackingActive);
 TEST_ASSERT_FLOAT_WITHIN(.003,.05,r.e.flowHeight(r.now).meters);
 // 2 m equivalent atmospheric drift over 350 seconds, stationary on the ground.
 for(int i=0;i<10000;++i)r.frame(i*.0002f);
 TEST_ASSERT_TRUE(r.e.groundReferenceTrackingActive);
 TEST_ASSERT_FLOAT_WITHIN(.06,0,r.e.state.height);
 TEST_ASSERT_FLOAT_WITHIN(.06,.05,r.e.flowHeight(r.now).meters);
 TEST_ASSERT_TRUE(r.e.state.groundPressure<99985);
 const float reference=r.e.state.groundPressure;
 r.armed=true;r.imu();TEST_ASSERT_FALSE(r.e.groundReferenceTrackingActive);
 for(int i=0;i<200;++i)r.frame(2.5f);
 TEST_ASSERT_EQUAL_FLOAT(reference,r.e.state.groundPressure);
 TEST_ASSERT_FALSE(r.e.calibrate(false)); // stale caller flag cannot bypass armed context
 r.armed=false;r.imu();TEST_ASSERT_FALSE(r.e.state.baseline);
 for(int i=0;i<140;++i)r.frame(2.f);
 TEST_ASSERT_TRUE(r.e.state.baseline);TEST_ASSERT_TRUE(r.e.groundReferenceTrackingActive);
 TEST_ASSERT_FLOAT_WITHIN(.01,0,r.e.state.height);TEST_ASSERT_FLOAT_WITHIN(.01,.05,r.e.flowHeight(r.now).meters);
 TEST_ASSERT_TRUE(r.e.calibrate(false));TEST_ASSERT_FALSE(r.e.state.baseline);
 for(int i=0;i<140;++i)r.frame(2.f);TEST_ASSERT_TRUE(r.e.state.baseline);
 char row[600];r.e.formatGroundStatus(row,sizeof(row));TEST_ASSERT_NOT_NULL(strstr(row,"startup_ground_calibration_done=1"));TEST_ASSERT_NOT_NULL(strstr(row,"ground_reference_frozen=0"));
}
void startup_motion_noise_retry_and_partial_arm_window() {
 Rig r;for(int i=0;i<150;++i)r.frame(0,1);TEST_ASSERT_FALSE(r.e.startupGroundCalibrationDone);
 for(int i=0;i<170;++i)r.frame(i%2?4.f:-4.f);TEST_ASSERT_FALSE(r.e.state.baseline);TEST_ASSERT_FALSE(r.e.startupGroundCalibrationDone);
 for(int i=0;i<250;++i)r.frame();TEST_ASSERT_TRUE(r.e.startupGroundCalibrationDone);
 const float p=r.e.state.groundPressure;
 for(int i=0;i<100;++i)r.frame(.3f,1);TEST_ASSERT_FALSE(r.e.groundReferenceTrackingActive);TEST_ASSERT_EQUAL_FLOAT(p,r.e.state.groundPressure);
 // Arming interrupts acquisition; pre-arm samples cannot complete a later window.
 Rig a;for(int i=0;i<60;++i)a.frame();a.armed=true;for(int i=0;i<100;++i)a.frame();TEST_ASSERT_FALSE(a.e.state.baseline);
 a.armed=false;for(int i=0;i<60;++i)a.frame();TEST_ASSERT_FALSE(a.e.state.baseline);for(int i=0;i<100;++i)a.frame();TEST_ASSERT_TRUE(a.e.state.baseline);
}
void acceptance_rebases_negative_history_and_keeps_armed_flow_valid() {
 Rig r;r.e.config.cameraOffset=.05f;
 // Deliberately contaminated pre-baseline observer/filter diagnostics.
 bool accepted=false;
 for(int i=0;i<150&&!accepted;++i){
   r.e.state.height=r.e.state.filtered=r.e.state.median=-.2f;
   r.e.state.flowFiltered=r.e.state.flowMedian=-.2f;
   r.e.state.velocity=-.1f;r.e.state.noiseStd=2;r.e.state.innovation=-.2f;
   r.frame();accepted=r.e.state.baseline;
 }
 TEST_ASSERT_TRUE(accepted);TEST_ASSERT_TRUE(r.e.startupGroundCalibrationDone);
 TEST_ASSERT_TRUE(r.e.groundReferenceTrackingActive);TEST_ASSERT_TRUE(r.e.state.groundConfirmed);
 TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.height);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.velocity);
 TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.filtered);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.noiseStd);
 TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.innovation);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.flowFiltered);
 TEST_ASSERT_TRUE(r.e.flowHeight(r.now).valid);TEST_ASSERT_FLOAT_WITHIN(.00001,.05,r.e.flowHeight(r.now).meters);
 // A negative barometric excursion must not circularly lock out ground tracking.
 for(int i=0;i<1000;++i)r.frame(-.2f);
 TEST_ASSERT_TRUE(r.e.groundReferenceTrackingActive);TEST_ASSERT_TRUE(r.e.state.groundConfirmed);
 TEST_ASSERT_FLOAT_WITHIN(.003,0,r.e.state.height);TEST_ASSERT_FLOAT_WITHIN(.003,.05,r.e.flowHeight(r.now).meters);
 const float frozen=r.e.state.groundPressure;r.armed=true;
 MotionEstimator m;m.biasCalibrated=true;FlowHoldConfig c;c.enable=1;c.revision=1;c.velocity.mode=1;
 c.velocity.scaleX=c.velocity.scaleY=.001f;c.velocity.kpX=c.velocity.kpY=.5f;
 m.configureVelocity(c.velocity,c.revision,0,0,0,true,true);FlowHold hold;
 FlowHoldGates g;g.armed=g.angleMode=g.airmode=g.receiver=g.attitude=true;g.throttle=false;
 for(unsigned frame=0;frame<400;++frame){ // 14 seconds, past the observed 8.94 s failure.
   for(int j=0;j<7;++j){r.imu();ImuSample imu;imu.valid=true;imu.sequence=r.seq;imu.timestampUs=r.now;imu.accel.z=MotionEstimator::GRAVITY;m.predict(imu,r.now);}
   r.baro(-.2f);auto height=r.e.flowHeight(r.now);
   TEST_ASSERT_TRUE(height.valid);TEST_ASSERT_TRUE(height.meters>0);TEST_ASSERT_EQUAL_FLOAT(frozen,r.e.state.groundPressure);
   TEST_ASSERT_FALSE(r.e.groundReferenceTrackingActive);
   Device::FlowSample sample;sample.valid=true;sample.timestampUs=r.now;sample.rawY=2;
   m.onFlow(sample,frame+1,height,r.now);
   FlowHoldInput in;in.config=c;in.height=r.e.state;in.velocity=m.controlVelocity;
   in.publishedUs=in.flowUs=in.imuUs=r.now;in.flowValid=in.imuValid=in.calibrated=true;in.sequence=frame+1;
   hold.update(in,g,r.now);
   if(frame>3){TEST_ASSERT_TRUE(m.controlVelocity.valid);TEST_ASSERT_TRUE(hold.telemetry.active);TEST_ASSERT_TRUE(hold.telemetry.pitchActive);}
 }
}
int main(int,char**){UNITY_BEGIN();
 RUN_TEST(acceptance_rebases_negative_history_and_keeps_armed_flow_valid);
 RUN_TEST(automatic_startup_tracking_freeze_and_reacquire);RUN_TEST(startup_motion_noise_retry_and_partial_arm_window);
 RUN_TEST(native_replay_checkpoint_preserves_future_observer_state);RUN_TEST(native_replay_records_complete_ordered_input_and_rejects_unsafe_start);RUN_TEST(native_replay_overflow_cancel_config_and_arming_are_explicit);
 RUN_TEST(baseline_requires_contiguous_valid_samples_and_time_wrap);RUN_TEST(baseline_stationary_trimmed_and_frozen);RUN_TEST(baseline_movement_invalid_and_manual);RUN_TEST(baseline_pressure_trend_rejected);RUN_TEST(baseline_robust_single_spike);
 RUN_TEST(pressure_invalid_spike_median_and_reacquisition);RUN_TEST(pt1_step_up_down_constant_no_rezero);RUN_TEST(accel_transform_and_signs);RUN_TEST(bias_stationary_window_only);
 RUN_TEST(acceleration_transient_predicts_before_baro);RUN_TEST(fallback_bounded_loss_and_nan);RUN_TEST(adaptive_trust_recovers);RUN_TEST(height_source_override_and_offset);
 RUN_TEST(gate_dwell_hysteresis_invalid_and_override);RUN_TEST(live_PI_ground_inactive_preview_unchanged);RUN_TEST(settings_v3_migration_v4_roundtrip_runtime_reset);RUN_TEST(capture_bound_summary_cancel_and_armed);RUN_TEST(height_log_mapping);
 RUN_TEST(noisy_baseline_accepts_mean_not_single_sample_precision);RUN_TEST(invalid_baseline_never_predicts_and_initializes_exact_zero);
 RUN_TEST(legacy_runaway_reproduced_and_fixed_sixty_second_bias_noise);RUN_TEST(moving_observer_full_innovation_corrects_both_states);RUN_TEST(divergence_invalidates_flow_and_recovers_only_disarmed);RUN_TEST(reset_fallback_counters_and_large_dt);RUN_TEST(sixty_second_zero_steps_and_pressure_drift);
 RUN_TEST(diagnostic_native_pressure_works_without_baseline_and_summaries);RUN_TEST(diagnostic_accel_trace_soak_and_no_print_during_capture);RUN_TEST(completed_capture_analysis_and_step_reliability);RUN_TEST(soak_counts_invalid_time_without_baro_frames);
 RUN_TEST(hardware_noise_complete_long_means_accept);RUN_TEST(incomplete_windows_are_na_not_zero_and_never_reject);RUN_TEST(sliding_excursion_keeps_progress_and_accepts_later_interval);
 RUN_TEST(drift_rejects_sliding_timeout_has_separate_wall_clock);RUN_TEST(gross_noise_spike_rejection_counters_and_incomplete_timeout);RUN_TEST(stationary_interval_interruptions_reset_once_and_wrap);
 RUN_TEST(flow_height_median_pt1_is_separate_offset_once_and_invalid_safe);RUN_TEST(elevated_stationary_velocity_decays_without_height_snap);RUN_TEST(reference_ground_evidence_lost_on_departure_not_reacquired_at_plateau);
 return UNITY_END();}
