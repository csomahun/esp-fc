#include "FlowQuality.h"
#include "FlowTranslationCalibration.h"
#include "Blackbox/FlowAxisTrace.h"
static Diagnostic::FlowQuality quality;
static Diagnostic::FlowTranslationCalibration mapping;
static char diagnosticText[4096];
void gyro_window_exact_partition_and_future_clip(){
 FlowGyroWindow w;for(unsigned t=0;t<=10000;t+=1000)w.add(t,t*.001f,2);
 auto a=w.integrate(1500,4500),b=w.integrate(4500,7500),all=w.integrate(1500,7500);
 TEST_ASSERT_TRUE(a.valid);TEST_ASSERT_EQUAL(3000,a.covered);TEST_ASSERT_FLOAT_WITHIN(.000001,.0075,a.roll);
 TEST_ASSERT_FLOAT_WITHIN(.000001,all.roll,a.roll+b.roll);TEST_ASSERT_FLOAT_WITHIN(.000001,.006,a.pitch);
 w.add(10000,999,999);TEST_ASSERT_FLOAT_WITHIN(.000001,.0075,w.integrate(1500,4500).roll);
 TEST_ASSERT_FALSE(w.integrate(0,16000).valid);TEST_ASSERT_TRUE(w.integrate(0,15000).valid);
 FlowGyroWindow gap;gap.add(0,1,1);gap.add(11000,1,1);TEST_ASSERT_FALSE(gap.integrate(0,11000).valid);
 FlowGyroWindow wrap;wrap.add(UINT32_MAX-999,1,2);wrap.add(0,1,2);wrap.add(1000,1,2);
 auto r=wrap.integrate(UINT32_MAX-499,500);TEST_ASSERT_TRUE(r.valid);TEST_ASSERT_EQUAL(1000,r.covered);TEST_ASSERT_FLOAT_WITHIN(.000001,.001,r.roll);
}
void rotation_regression_full_matrix_and_bad_capture(){
 capture.cancel();capture.start(0,5,false);
 for(unsigned i=0;i<100;++i){FlowVelocitySample v;v.sequence=i;v.dt=.04;v.calibrated=v.timingValid=v.gyroTimingValid=true;
   v.deltaRoll=.01f*std::sin(i*.37f);v.deltaPitch=.02f*std::cos(i*.21f);
   v.correctedX=1000*v.deltaRoll+200*v.deltaPitch;v.correctedY=-80*v.deltaRoll-700*v.deltaPitch;capture.observe(v,i*40000,false);}
 auto f=capture.fitRotation();TEST_ASSERT_EQUAL_STRING("PROPOSAL_ONLY_NOT_APPLIED",f.reason);
 TEST_ASSERT_FLOAT_WITHIN(.01,1000,f.k[0]);TEST_ASSERT_FLOAT_WITHIN(.01,200,f.k[1]);TEST_ASSERT_FLOAT_WITHIN(.01,-80,f.k[2]);TEST_ASSERT_FLOAT_WITHIN(.01,-700,f.k[3]);
 TEST_ASSERT_TRUE(f.r2[0]>.999);capture.rotationReport(diagnosticText,sizeof(diagnosticText));TEST_ASSERT_NOT_NULL(strstr(diagnosticText,"NOT APPLIED"));
 capture.cancel();capture.start(0,5,false);
 for(unsigned i=0;i<100;++i){FlowVelocitySample v;v.sequence=i;v.dt=.04;v.calibrated=v.timingValid=v.gyroTimingValid=true;v.deltaRoll=v.deltaPitch=.01;capture.observe(v,i*40000,false);}
 TEST_ASSERT_EQUAL_STRING("single_capture_needs_independent_Roll_then_Pitch_segments",capture.fitRotation().reason);
 capture.cancel();capture.start(0,5,false);TEST_ASSERT_EQUAL_STRING("too_few_samples",capture.fitRotation().reason);
}
void translation_zero_scale_and_four_label_mapping(){
 mapping.reset();const char* labels[]={"RIGHT","LEFT","FORWARD","BACKWARD"};
 for(unsigned d=0;d<4;++d){capture.cancel();uint32_t start=d*2000000;capture.start(start,1,false);FlowVelocitySettings c;capture.translationMode(c,1,0,0,1);
   for(unsigned i=0;i<25;++i){FlowVelocitySample v;v.sequence=i;v.revision=1;v.dt=.04;v.height=1;v.calibrated=v.timingValid=v.gyroTimingValid=v.heightValid=true;
     v.translationX=d<2?(d==0?-20:20):0;v.translationY=d>=2?(d==2?10:-10):0;capture.observe(v,start+i*40000,false);}
   capture.tick(start+1000000,false);while(capture.row(diagnosticText,sizeof(diagnosticText))){}
   float old=0,measured=0,proposed=0;TEST_ASSERT_EQUAL_STRING("PROPOSAL_ONLY_not_applied",capture.analyze(d<2?'X':'Y',d%2?-.5:.5,old,measured,proposed));
   TEST_ASSERT_EQUAL_FLOAT(0,old);TEST_ASSERT_FLOAT_WITHIN(.000001,d<2?.001:.002,proposed);
   TEST_ASSERT_EQUAL_STRING("RECORDED_NOT_APPLIED",mapping.add(capture,labels[d],.5));
   TEST_ASSERT_EQUAL_STRING("capture_already_labelled",mapping.add(capture,labels[d],.5));
 }
 mapping.format(diagnosticText,sizeof(diagnosticText),0,0,1);
 TEST_ASSERT_NOT_NULL(strstr(diagnosticText,"mapping_consistent=1"));TEST_ASSERT_NOT_NULL(strstr(diagnosticText,"set flow_hold_invert_y 1"));
}
void isolated_preview_PI_and_bumpless_reentry(){
 Rig r;r.ready(-20,20);FlowHold h;auto g=gates();g.armed=false;
 h.update(r.input(),g,r.now);r.frame(-20,20);h.update(r.input(),g,r.now);TEST_ASSERT_EQUAL_FLOAT(0,h.telemetry.benchX.output);
 r.frame(-20,20);auto out=h.update(r.input(),g,r.now);TEST_ASSERT_TRUE(h.telemetry.benchX.output<0);TEST_ASSERT_TRUE(h.telemetry.benchX.i<0);TEST_ASSERT_EQUAL_FLOAT(0,out.roll);
 g.armed=true;out=h.update(r.input(),g,r.now);TEST_ASSERT_EQUAL_FLOAT(0,out.roll);TEST_ASSERT_EQUAL_FLOAT(0,h.telemetry.benchX.i);
 r.frame(-20,20);out=h.update(r.input(),g,r.now);TEST_ASSERT_TRUE(out.roll<0);
 g.pilotRoll=.5;h.update(r.input(),g,r.now);g.pilotRoll=0;out=h.update(r.input(),g,r.now);TEST_ASSERT_EQUAL_FLOAT(0,out.roll);TEST_ASSERT_TRUE(out.pitch<0);
 r.frame(-20,20);out=h.update(r.input(),g,r.now);TEST_ASSERT_TRUE(out.roll<0);
}
void quality_statistics_trace_encoding_and_no_mutation(){
 Rig r;r.ready(-20,20);quality.begin(r.now,1,false);
 for(unsigned i=0;i<25;++i){r.frame(-20,20);quality.observe(r.m.controlVelocity,true,false);}
 quality.tick(r.now+1,false);TEST_ASSERT_TRUE(quality.frozen);Device::FlowState uart;
 quality.format(diagnosticText,sizeof(diagnosticText),r.now,uart,r.m);TEST_ASSERT_NOT_NULL(strstr(diagnosticText,"median=-20"));TEST_ASSERT_NOT_NULL(strstr(diagnosticText,"dropped_frames=UNKNOWN"));
 FlowHold h;h.update(r.input(),gates(),r.now);const auto before=h.telemetry;int16_t debug[8];
 Blackbox::FlowAxisTrace::encode(h.telemetry,false,debug);TEST_ASSERT_EQUAL(-20,debug[0]);TEST_ASSERT_BITS(1,1,debug[7]);
 Blackbox::FlowAxisTrace::encode(h.telemetry,true,debug);TEST_ASSERT_EQUAL(20,debug[1]);
 Blackbox::FlowAxisTrace::format(diagnosticText,sizeof(diagnosticText),h.telemetry,r.now);TEST_ASSERT_TRUE(strlen(diagnosticText)<sizeof(diagnosticText)-1);TEST_ASSERT_NOT_NULL(strstr(diagnosticText,"height_age_at_flow_ms="));
 TEST_ASSERT_EQUAL_MEMORY(&before,&h.telemetry,sizeof(before));TEST_ASSERT_EQUAL(73,DEBUG_FLOW_ESTIMATOR);TEST_ASSERT_EQUAL(74,DEBUG_FLOW_CALIBRATION);TEST_ASSERT_EQUAL(72,DEBUG_TOF_ALT_HOLD);
}

void calibration_rejects_noisy_nonfinite_and_shared_axis_faults(){
 capture.cancel();capture.start(0,5,false);
 for(unsigned i=0;i<100;++i){FlowVelocitySample v;v.sequence=i;v.dt=.04;v.calibrated=v.timingValid=v.gyroTimingValid=true;
   v.deltaRoll=.01f*sin(i*.31f);v.deltaPitch=.02f*cos(i*.17f);v.correctedX=1000*sin(i*2.7f);v.correctedY=900*cos(i*2.9f);capture.observe(v,i*40000,false);}
 TEST_ASSERT_EQUAL_STRING("poor_fit_possible_translation_or_noise",capture.fitRotation().reason);
 capture.cancel();capture.start(0,5,false);FlowVelocitySample v;v.dt=NAN;v.calibrated=v.timingValid=v.gyroTimingValid=true;
 for(unsigned i=0;i<30;++i){v.sequence=i;capture.observe(v,i*40000,false);}TEST_ASSERT_EQUAL(30,capture.fitRotation().rejected);
 for(unsigned axis=0;axis<2;++axis){Rig r;if(axis)r.c.velocity.scaleY=0;else r.c.velocity.scaleX=0;r.sync();r.ready();
   TEST_ASSERT_FALSE(r.m.controlVelocity.valid);TEST_ASSERT_EQUAL_STRING("scale_unconfigured",r.m.controlVelocity.reason);}
 Rig r;r.c.velocity.scaleY=.002;r.sync();r.ready(-20,20);TEST_ASSERT_FLOAT_WITHIN(.00001,.5,r.m.controlVelocity.lateralRaw);TEST_ASSERT_FLOAT_WITHIN(.00001,1,r.m.controlVelocity.longitudinalRaw);
}
