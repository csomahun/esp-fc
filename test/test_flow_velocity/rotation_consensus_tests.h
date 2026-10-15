#include "FlowRotationConsensus.h"
static Diagnostic::FlowRotationConsensus rotHistory;
static void rotationCapture(unsigned id,const double* k,double noise=0,bool singular=false,bool validBias=true) {
  capture.cancel();capture.start(id*11000000u,10,false);
  for(unsigned i=1;i<=249;++i){FlowVelocitySample v;v.sequence=id*1000+i;v.timestampUs=id*11000000u+i*40000u;
    v.revision=7;v.dt=.04f;v.calibrated=validBias;v.timingValid=v.gyroTimingValid=true;v.biasX=1;v.biasY=2;
    v.deltaRoll=.012f*sin(i*.31);v.deltaPitch=singular?v.deltaRoll:.015f*cos(i*.17);
    v.correctedX=k[0]*v.deltaRoll+k[1]*v.deltaPitch+noise*sin(i*1.7);
    v.correctedY=k[2]*v.deltaRoll+k[3]*v.deltaPitch+noise*cos(i*1.9);
    capture.observe(v,v.timestampUs,false);
  }
  capture.tick(id*11000000u+10000000u,false);while(capture.row(diagnosticText,sizeof(diagnosticText))){}
}
static void goodHistory(bool outlier=false) {
  rotHistory.reset();
  for(unsigned i=1;i<=5;++i){const double d=double(i)-3;double k[]={1000+d*3,100+d,-80+d,800+d*2};
    if(outlier&&i==5)k[0]=4000;
    rotationCapture(i,k,.1);TEST_ASSERT_EQUAL_STRING("eligible_candidate_recorded",rotHistory.record(capture));}
}
void rotation_consensus_repeatability_outlier_and_insufficient() {
  rotHistory.reset();TEST_ASSERT_FALSE(rotHistory.analyze().valid);
  goodHistory();auto r=rotHistory.analyze();TEST_ASSERT_TRUE(r.valid);TEST_ASSERT_EQUAL(5,r.used);
  TEST_ASSERT_FLOAT_WITHIN(.5,1000,r.k[0]);TEST_ASSERT_FALSE(rotHistory.validationPassed());
  rotHistory.format(diagnosticText,sizeof(diagnosticText),true);TEST_ASSERT_NULL(strstr(diagnosticText,"set flow_rot_"));
  TEST_ASSERT_TRUE(strlen(diagnosticText)<1600);
  goodHistory(true);r=rotHistory.analyze();TEST_ASSERT_TRUE(r.valid);TEST_ASSERT_EQUAL(1,r.outliers);TEST_ASSERT_EQUAL(4,r.used);
  TEST_ASSERT_FLOAT_WITHIN(5,1000,r.k[0]);
}
void rotation_consensus_sign_swap_singular_and_context() {
  goodHistory();double flipped[]={-1000,100,-80,800};rotationCapture(6,flipped);rotHistory.record(capture);
  TEST_ASSERT_EQUAL_STRING("coefficient_sign_inconsistent",rotHistory.analyze().reason);
  goodHistory();double swapped[]={100,1000,-800,80};rotationCapture(6,swapped);rotHistory.record(capture);
  TEST_ASSERT_EQUAL_STRING("dominant_axes_inconsistent",rotHistory.analyze().reason);
  goodHistory();double normal[]={1000,100,-80,800};rotationCapture(6,normal,0,true);rotHistory.record(capture);
  TEST_ASSERT_FALSE(rotHistory.entry(5).fit.eligible);TEST_ASSERT_TRUE(rotHistory.analyze().valid);TEST_ASSERT_EQUAL(5,rotHistory.analyze().eligible);
  TEST_ASSERT_EQUAL_STRING("duplicate_or_overlapping_capture",rotHistory.record(capture));
  TEST_ASSERT_FALSE(rotHistory.sync(8,1,2,true));TEST_ASSERT_FALSE(rotHistory.analyze().valid);
  rotHistory.reset();TEST_ASSERT_EQUAL(0,rotHistory.count());
  capture.cancel();const auto before=capture.count;
  TEST_ASSERT_EQUAL_STRING("bias_uncalibrated",capture.startRotation(1,10,false,false,false,true,0));
  TEST_ASSERT_EQUAL(before,capture.count);TEST_ASSERT_FALSE(capture.busy());
  TEST_ASSERT_EQUAL_STRING("imu_invalid_or_stale",capture.startRotation(1,10,false,true,false,true,50000));
  goodHistory();TEST_ASSERT_FALSE(rotHistory.sync(0,0,0,true,99));TEST_ASSERT_FALSE(rotHistory.analyze().valid);
}
void rotation_consensus_independent_holdout_no_mutation() {
  goodHistory();const auto settings=capture.settings;
  TEST_ASSERT_EQUAL_STRING("none",rotHistory.beginHoldout(66000000));
  const double good[]={1000,100,-80,800};rotationCapture(6,good,.1);rotHistory.finishHoldout(capture);
  TEST_ASSERT_TRUE(rotHistory.validationPassed());TEST_ASSERT_EQUAL(5,rotHistory.count());
  rotHistory.format(diagnosticText,sizeof(diagnosticText),true);TEST_ASSERT_NOT_NULL(strstr(diagnosticText,"set flow_rot_x_roll"));
  TEST_ASSERT_NOT_NULL(strstr(diagnosticText,"NOT SAVED"));
  TEST_ASSERT_EQUAL_MEMORY(&settings,&capture.settings,sizeof(settings));
  rotHistory.holdoutReport(diagnosticText,sizeof(diagnosticText));TEST_ASSERT_NOT_NULL(strstr(diagnosticText,"result=PASS"));TEST_ASSERT_TRUE(strlen(diagnosticText)<1600);
  TEST_ASSERT_EQUAL_STRING("none",rotHistory.beginHoldout(77000000));
  rotationCapture(7,good,35);rotHistory.finishHoldout(capture);TEST_ASSERT_FALSE(rotHistory.validationPassed());
  rotHistory.format(diagnosticText,sizeof(diagnosticText),true);TEST_ASSERT_NULL(strstr(diagnosticText,"set flow_rot_"));
  rotHistory.holdoutReport(diagnosticText,sizeof(diagnosticText));TEST_ASSERT_NULL(strstr(diagnosticText,"result=PASS"));
}
void rotation_fit_gate_diagnostics_and_nonfinite() {
  double good[]={1000,100,-80,800};rotationCapture(1,good,20);
  auto f=capture.fitRotation();TEST_ASSERT_TRUE(f.countOk&&f.rollOk&&f.pitchOk&&f.conditionOk);TEST_ASSERT_FALSE(f.eligible);
  TEST_ASSERT_EQUAL_STRING("poor_fit_possible_translation_or_noise",f.reason);
  capture.rotationReport(diagnosticText,sizeof(diagnosticText));TEST_ASSERT_NOT_NULL(strstr(diagnosticText,"r2_x_ok=0"));TEST_ASSERT_NOT_NULL(strstr(diagnosticText,"residual_limit=NONE"));
  TEST_ASSERT_TRUE(strlen(diagnosticText)<1600);
  FlowVelocitySample v;v.calibrated=v.gyroTimingValid=v.timingValid=true;v.dt=.04;v.attitudePitch=NAN;
  TEST_ASSERT_FALSE(Diagnostic::FlowRotationCapture::rotationRowUsable(v));
}
