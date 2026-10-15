#include <unity.h>
#include "Model.h"
#include "HeightCapture.h"
#include "HeightDiagnostics.h"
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
 for(int i=0;i<200;++i)r.frame(2);TEST_ASSERT_FLOAT_WITHIN(.15,2,r.e.state.height);
}
void pt1_step_up_down_constant_no_rezero() {
 Rig r;r.ready();r.frame(.5);TEST_ASSERT_TRUE(r.e.state.filtered<.1);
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
 in.velocity.lateral=in.velocity.longitudinal=.5;in.velocity.dt=.04;in.height.valid=true;
 uint32_t now=100000;
 auto run=[&](float h){in.height.height=h;in.height.timestampUs=in.flowUs=in.imuUs=in.publishedUs=in.velocity.timestampUs=now;in.velocity.sequence++;return f.update(in,g,now);};
 TEST_ASSERT_EQUAL_FLOAT(0,run(0).roll);TEST_ASSERT_FALSE(f.telemetry.airborne);
 run(.2);now+=400000;auto o=run(.2);TEST_ASSERT_EQUAL_FLOAT(0,o.roll);now+=40000;o=run(.2);TEST_ASSERT_TRUE(o.roll<0);TEST_ASSERT_TRUE(o.pitch<0);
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
 restored.heightEstimator.state.height=20;restored.heightEstimator.state.baseline=true;restored.save(store);TEST_ASSERT_EQUAL(14,m.data[1]);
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
 for(unsigned i=0;i<117;++i)accepted=w.add(98692+i*.1f,i*35000,true);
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
 Rig r;r.ready();for(int i=0;i<1800;++i)r.frame();TEST_ASSERT_FLOAT_WITHIN(.005,0,r.e.state.height);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.velocity);
 const float baseline=r.e.state.groundPressure;
 const float levels[]={.2f,.5f,.2f,0.f};for(float h:levels){for(int i=0;i<180;++i)r.frame(h);TEST_ASSERT_FLOAT_WITHIN(.01,h,r.e.state.height);TEST_ASSERT_EQUAL_FLOAT(0,r.e.state.velocity);}
 for(int i=0;i<600;++i)r.frame(i*.001f);TEST_ASSERT_TRUE(r.e.state.height>.55);TEST_ASSERT_EQUAL_FLOAT(baseline,r.e.state.groundPressure);TEST_ASSERT_TRUE(r.e.state.valid);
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
 TEST_ASSERT_TRUE(d.start(HeightDiagnostics::SOAK,60,0,false,e));e.state.valid=true;e.state.height=.1;e.state.filtered=.12;
 for(unsigned i=0;i<1800;++i){p.timestampUs=i*33333;d.pressure(p,e,p.timestampUs,false);}d.tick(60000000,false);unsigned buckets=0;bool summary=false;
 while(d.row(row,sizeof(row))){if(strstr(row,"HEIGHTBUCKET"))++buckets;if(strstr(row,"valid_fraction=1")){summary=true;TEST_ASSERT_NOT_NULL(strstr(row,"height_drift_m=0"));}}TEST_ASSERT_EQUAL(60,buckets);TEST_ASSERT_TRUE(summary);
}
void completed_capture_analysis_and_step_reliability() {
 HeightCapture c;HeightTelemetry h;char out[1600];c.analyze(.1,out,sizeof(out));TEST_ASSERT_NOT_NULL(strstr(out,"INSUFFICIENT_VALID_DATA"));
 h.valid=h.baroValid=true;h.height=h.filtered=0;c.start(0,5,false);for(unsigned i=0;i<50;++i)c.tick(i*100000,false,h);c.tick(5000000,false,h);while(c.row(out,sizeof(out))){}c.analyze(0,out,sizeof(out));TEST_ASSERT_NOT_NULL(strstr(out,"quality=GOOD"));TEST_ASSERT_NOT_NULL(strstr(out,"percent_error=NA_ZERO_REFERENCE"));c.analyze(.2,out,sizeof(out));TEST_ASSERT_NOT_NULL(strstr(out,"quality=BIASED"));c.stepAnalyze(.2,.5,false,out,sizeof(out));TEST_ASSERT_NOT_NULL(strstr(out,"UNRELIABLE"));
 c.start(0,10,false);for(unsigned i=0;i<100;++i){h.height=h.filtered=i<25||i>=65?.2f:.5f;c.tick(i*100000,false,h);}c.tick(10000000,false,h);while(c.row(out,sizeof(out))){}c.stepAnalyze(.2,.5,false,out,sizeof(out));TEST_ASSERT_NOT_NULL(strstr(out,"result=ESTIMATED_10HZ"));c.stepAnalyze(.2,.5,true,out,sizeof(out));TEST_ASSERT_NOT_NULL(strstr(out,"path=BARO"));
 c.start(0,5,false);h.valid=false;for(unsigned i=0;i<50;++i)c.tick(i*100000,false,h);c.tick(5000000,false,h);while(c.row(out,sizeof(out))){}c.analyze(.2,out,sizeof(out));TEST_ASSERT_NOT_NULL(strstr(out,"quality=ESTIMATOR_INVALID"));
}
int main(int,char**){UNITY_BEGIN();
 RUN_TEST(baseline_requires_contiguous_valid_samples_and_time_wrap);RUN_TEST(baseline_stationary_trimmed_and_frozen);RUN_TEST(baseline_movement_invalid_and_manual);RUN_TEST(baseline_pressure_trend_rejected);RUN_TEST(baseline_robust_single_spike);
 RUN_TEST(pressure_invalid_spike_median_and_reacquisition);RUN_TEST(pt1_step_up_down_constant_no_rezero);RUN_TEST(accel_transform_and_signs);RUN_TEST(bias_stationary_window_only);
 RUN_TEST(acceleration_transient_predicts_before_baro);RUN_TEST(fallback_bounded_loss_and_nan);RUN_TEST(adaptive_trust_recovers);RUN_TEST(height_source_override_and_offset);
 RUN_TEST(gate_dwell_hysteresis_invalid_and_override);RUN_TEST(live_PI_ground_inactive_preview_unchanged);RUN_TEST(settings_v3_migration_v4_roundtrip_runtime_reset);RUN_TEST(capture_bound_summary_cancel_and_armed);RUN_TEST(height_log_mapping);
 RUN_TEST(noisy_baseline_accepts_mean_not_single_sample_precision);RUN_TEST(invalid_baseline_never_predicts_and_initializes_exact_zero);
 RUN_TEST(legacy_runaway_reproduced_and_fixed_sixty_second_bias_noise);RUN_TEST(moving_observer_full_innovation_corrects_both_states);RUN_TEST(divergence_invalidates_flow_and_recovers_only_disarmed);RUN_TEST(reset_fallback_counters_and_large_dt);RUN_TEST(sixty_second_zero_steps_and_pressure_drift);
 RUN_TEST(diagnostic_native_pressure_works_without_baseline_and_summaries);RUN_TEST(diagnostic_accel_trace_soak_and_no_print_during_capture);RUN_TEST(completed_capture_analysis_and_step_reliability);
 return UNITY_END();}
