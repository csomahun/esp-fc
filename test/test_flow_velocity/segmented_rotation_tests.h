static Diagnostic::FlowRotationSettle::Imu settleImu(uint32_t now,bool stationary=true,float roll=0,float pitch=0,float yaw=0){
 Diagnostic::FlowRotationSettle::Imu v;v.valid=true;v.timestamp=now;v.gyroNorm=stationary?.01f:.1f;v.accelMagnitude=9.80665f;v.roll=roll;v.pitch=pitch;v.yaw=yaw;return v;
}
// Synthetic physical model, never installed on the aircraft.
static void segmentedCapture(unsigned id,int fault=0) {
  const uint32_t start=id*15000000u;capture.cancel();
  TEST_ASSERT_TRUE(capture.start(start,14,false,true));
  FlowVelocitySettings config;capture.calibrationMode(config,7,0,0,0);
  for(unsigned t=10000;t<14000000;t+=10000){
    const bool settle=t>=7000000&&t<8000000;
    auto observation=settleImu(start+t,!(fault==1&&settle),0,0,(fault==2&&settle&&t>7500000)?.1f:0);
    if(fault==12&&t==7000000)observation=settleImu(start+t-10000,false,2,1,2);
    capture.service(start+t,false,true,0,7,1,2,observation);
    if(t%40000)continue;
    FlowVelocitySample v;v.sequence=t/40000;v.timestampUs=start+t;v.intervalStartUs=v.timestampUs-40000;
    v.revision=7;v.dt=.04f;v.calibrated=true;v.timingValid=v.gyroTimingValid=true;v.biasX=1;v.biasY=2;
    const auto phase=capture.phase(v.timestampUs);
    if(phase==Diagnostic::FlowRotationCapture::ROLL_FIT)v.deltaRoll=fault==3?0:.012f*sin(t*.00001);
    if(phase==Diagnostic::FlowRotationCapture::PITCH_FIT)v.deltaPitch=fault==4?0:.015f*cos(t*.000013);
    if(fault==13)v.deltaRoll=v.deltaPitch=0;
    v.correctedX=1000*v.deltaRoll+100*v.deltaPitch;v.correctedY=-80*v.deltaRoll+800*v.deltaPitch;
    if(fault==5)v.correctedX+=20*sin(t*.000037);
    if(fault==6)v.correctedY+=20*cos(t*.000037);
    if(fault!=13&&phase==Diagnostic::FlowRotationCapture::TRANSFER_IGNORED){v.deltaRoll=5*sin(t*.00003);v.deltaPitch=7*cos(t*.000023);v.correctedX=30000*cos(t*.00011);v.correctedY=-30000*sin(t*.00013);v.attitudeRoll=0;}
    if(fault==7&&phase==Diagnostic::FlowRotationCapture::TRANSFER_IGNORED)v.biasX=9;
    if(fault==8&&phase==Diagnostic::FlowRotationCapture::TRANSFER_IGNORED)v.revision=8;
    if(fault==9&&settle)v.timingValid=false;
    if(fault==11&&t==7000000)v.timingValid=false;
    v.rawX=v.correctedX+v.biasX;v.rawY=v.correctedY+v.biasY;v.gyroTimestampUs=v.timestampUs-1000;
    v.gyroDt=v.dt;v.gyroRoll=v.deltaRoll/v.dt;v.gyroPitch=v.deltaPitch/v.dt;
    if(fault==10&&phase==Diagnostic::FlowRotationCapture::PITCH_FIT)continue;
    capture.observe(v,start+t,false);
  }
  capture.tick(start+14000000u,false);
  while(capture.row(diagnosticText,sizeof(diagnosticText))){TEST_ASSERT_TRUE(strlen(diagnosticText)<1600);}
}
void segmented_transfer_exclusion_and_boundaries() {
  segmentedCapture(1);auto f=capture.fitRotation();TEST_ASSERT_TRUE(f.eligible);TEST_ASSERT_TRUE(capture.settlePassed);
  TEST_ASSERT_FLOAT_WITHIN(.01,1000,f.k[0]);TEST_ASSERT_FLOAT_WITHIN(.01,800,f.k[3]);
  TEST_ASSERT_TRUE(f.excitation[0]<.02&&f.excitation[1]<.02);
  TEST_ASSERT_EQUAL(349,capture.count);TEST_ASSERT_EQUAL(148,f.accepted);
  capture.segmented=false;TEST_ASSERT_FALSE(capture.fitRotation().eligible);TEST_ASSERT_TRUE(capture.fitRotation().r2[0]<.8);capture.segmented=true;
  FlowVelocitySample v;v.timestampUs=capture.captureId()+8000000;v.intervalStartUs=v.timestampUs-40000;
  TEST_ASSERT_FALSE(capture.activeRow(v));v.timestampUs+=40000;v.intervalStartUs+=40000;TEST_ASSERT_TRUE(capture.activeRow(v));
  v.timestampUs=capture.captureId()+11000000;v.intervalStartUs=v.timestampUs-40000;TEST_ASSERT_FALSE(capture.activeRow(v));
  TEST_ASSERT_EQUAL(capture.sample(110).timestampUs-1000,capture.sample(110).gyroTimestampUs);
  TEST_ASSERT_FLOAT_WITHIN(.01,capture.sample(110).correctedX+1,capture.sample(110).rawX);
  capture.segmentsReport(diagnosticText,sizeof(diagnosticText));TEST_ASSERT_NOT_NULL(strstr(diagnosticText,"transfer_rows_ignored=75"));
}
void segmented_settle_and_context_failures() {
  for(int fault: {1,2,9}){segmentedCapture(1,fault);TEST_ASSERT_FALSE(capture.fitRotation().eligible);TEST_ASSERT_EQUAL_STRING("pitch_settle_failed",capture.fitRotation().reason);}
  for(int fault: {7,8}){segmentedCapture(1,fault);TEST_ASSERT_FALSE(capture.fitRotation().eligible);TEST_ASSERT_EQUAL_STRING("configuration_or_bias_changed",capture.fitRotation().reason);}
  capture.cancel();capture.start(100,14,false,true);capture.service(200,true,true,0,7,1,2,settleImu(200));TEST_ASSERT_EQUAL(Diagnostic::FlowRotationCapture::ABORTED_ARMED,capture.state);
  capture.cancel();capture.start(100,14,false,true);capture.service(200,false,true,1,7,1,2,settleImu(200));TEST_ASSERT_EQUAL_STRING("configuration_or_bias_changed",capture.abortReason);
}
void segmented_excitation_and_r2_unchanged() {
  segmentedCapture(1,3);TEST_ASSERT_FALSE(capture.fitRotation().rollOk);TEST_ASSERT_FALSE(capture.fitRotation().eligible);
  segmentedCapture(1,4);TEST_ASSERT_FALSE(capture.fitRotation().pitchOk);TEST_ASSERT_FALSE(capture.fitRotation().eligible);
  for(int fault: {5,6}){segmentedCapture(1,fault);TEST_ASSERT_FALSE(capture.fitRotation().eligible);TEST_ASSERT_EQUAL_STRING("poor_fit_possible_translation_or_noise",capture.fitRotation().reason);}
}
void segmented_history_holdout_no_mutation() {
  rotHistory.reset();ModelConfig unchanged;const ModelConfig before=unchanged;
  for(unsigned i=1;i<=5;++i){segmentedCapture(i);TEST_ASSERT_EQUAL_STRING("eligible_candidate_recorded",rotHistory.record(capture));TEST_ASSERT_TRUE(rotHistory.entry(i-1).segmented);}
  TEST_ASSERT_TRUE(rotHistory.analyze().valid);
  TEST_ASSERT_EQUAL_STRING("none",rotHistory.beginHoldout(90000000u));segmentedCapture(6);rotHistory.finishHoldout(capture);
  TEST_ASSERT_TRUE(rotHistory.validationPassed());TEST_ASSERT_EQUAL(5,rotHistory.count());
  rotHistory.holdoutReport(diagnosticText,sizeof(diagnosticText));TEST_ASSERT_NOT_NULL(strstr(diagnosticText,"PITCH_8_TO_11_SECONDS"));
  segmentedCapture(7,5);TEST_ASSERT_EQUAL_STRING("rejected_fit_recorded",rotHistory.record(capture));TEST_ASSERT_EQUAL(5,rotHistory.analyze().eligible);
  TEST_ASSERT_FALSE(rotHistory.validationPassed());TEST_ASSERT_EQUAL_MEMORY(&before,&unchanged,sizeof(before));
  TEST_ASSERT_EQUAL_STRING("none",rotHistory.beginHoldout(120000000u));segmentedCapture(8,6);rotHistory.finishHoldout(capture);TEST_ASSERT_FALSE(rotHistory.validationPassed());TEST_ASSERT_EQUAL(6,rotHistory.count());
}
void segmented_duration_and_missing_settle() {
  segmentedCapture(286);TEST_ASSERT_TRUE(capture.fitRotation().eligible);
  segmentedCapture(1,10);TEST_ASSERT_EQUAL_STRING("missing_active_window",capture.fitRotation().reason);
  capture.cancel();TEST_ASSERT_FALSE(capture.start(1,14,false));TEST_ASSERT_FALSE(capture.start(1,10,false,true));
  TEST_ASSERT_TRUE(capture.start(1,14,false,true));capture.tick(8000001,false);TEST_ASSERT_EQUAL_STRING("pitch_settle_failed",capture.abortReason);
  capture.cancel();TEST_ASSERT_TRUE(capture.start(1,10,false));capture.tick(8000001,false);TEST_ASSERT_EQUAL(Diagnostic::FlowRotationCapture::CAPTURING,capture.state);
}
