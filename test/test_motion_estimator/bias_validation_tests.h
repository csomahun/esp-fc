#include "FlowBiasValidation.h"

static void biasFrame(MotionEstimator& m,unsigned i,int x,int y,bool reliable=true,float roll=0,float gyro=0,uint32_t base=0) {
  const uint32_t t=base+i*40000u;
  auto im=imu(t,i);im.euler.x=roll;im.gyro.x=gyro;m.predict(im,t);
  m.onFlow(flow(t,x,y),i,{},t,reliable);
}
void test_bias_hardware_contamination_then_clean_validation() {
  MotionEstimator m;m.startCalibration(0);
  for(unsigned i=1;i<=101;++i)biasFrame(m,i,-20+(i%2?60:-60),13+(i%2?60:-60));
  TEST_ASSERT_FALSE(m.biasCalibrated);
  TEST_ASSERT_EQUAL_STRING("flow_variance_too_high",m.calibrationReason);
  TEST_ASSERT_FLOAT_WITHIN(.01,60,m.stddevX);
  TEST_ASSERT_EQUAL_FLOAT(0,m.biasX); // Candidate never installed.
  m.startCalibration(5000000);
  for(unsigned i=1;i<=101;++i)biasFrame(m,i,1+(i%2?4:-4),i%2?7:-7,true,0,0,5000000);
  TEST_ASSERT_FALSE(m.biasCalibrated);TEST_ASSERT_TRUE(m.validatingBias);
  for(unsigned i=102;i<=151;++i)biasFrame(m,i,1+(i%2?4:-4),i%2?7:-7,true,0,0,5000000);
  TEST_ASSERT_TRUE(m.biasCalibrated);
  TEST_ASSERT_FLOAT_WITHIN(.001,1,m.biasX);TEST_ASSERT_FLOAT_WITHIN(.001,0,m.biasY);
  TEST_ASSERT_FLOAT_WITHIN(.001,0,m.validation.mean[0]-m.biasX);
  TEST_ASSERT_FLOAT_WITHIN(.001,0,m.validation.mean[1]-m.biasY);
}
void test_bias_independent_validation_and_mean_drift() {
  MotionEstimator m;m.startCalibration(0);
  for(unsigned i=1;i<=101;++i)biasFrame(m,i,-20,13);
  TEST_ASSERT_FALSE(m.biasCalibrated);
  for(unsigned i=102;i<=151;++i)biasFrame(m,i,1,0);
  TEST_ASSERT_FALSE(m.biasCalibrated);TEST_ASSERT_EQUAL_STRING("validation_failed",m.calibrationReason);
  TEST_ASSERT_FLOAT_WITHIN(.001,1,m.validation.mean[0]);
  m.startCalibration(7000000);
  for(unsigned i=1;i<=101;++i)biasFrame(m,i,i<=51?-4:4,0,true,0,0,7000000);
  TEST_ASSERT_FALSE(m.biasCalibrated);TEST_ASSERT_EQUAL_STRING("flow_mean_unstable",m.calibrationReason);
}
void test_bias_contiguity_motion_timing_and_attitude() {
  MotionEstimator m;m.startCalibration(0);
  for(unsigned i=1;i<=30;++i)biasFrame(m,i,1,0);
  TEST_ASSERT_EQUAL(29,m.zeroCount);
  biasFrame(m,31,1000,1000,false);TEST_ASSERT_EQUAL(0,m.zeroCount);
  for(unsigned i=32;i<=60;++i)biasFrame(m,i,1,0);
  biasFrame(m,61,1,0,true,0,.1);TEST_ASSERT_EQUAL(0,m.zeroCount);
  TEST_ASSERT_EQUAL_STRING("gyro_not_stationary",m.calibrationReason);
  biasFrame(m,62,1,0);biasFrame(m,63,1,0);
  biasFrame(m,64,1,0,true,.04,0);TEST_ASSERT_EQUAL(0,m.zeroCount);
  TEST_ASSERT_EQUAL_STRING("motion_detected",m.calibrationReason);
  biasFrame(m,65,1,0);biasFrame(m,66,1,0);
  biasFrame(m,70,1,0);TEST_ASSERT_EQUAL(0,m.zeroCount);
  TEST_ASSERT_EQUAL_STRING("insufficient_contiguous_samples",m.calibrationReason);
  TEST_ASSERT_FALSE(m.biasCalibrated);
}
void test_bias_validation_diagnostic_no_mutation() {
  MotionEstimator m;m.biasX=-20;m.biasY=13;m.biasCalibrated=true;
  biasFrame(m,1,1,0); // Prime the actual stream before diagnostic acquisition.
  FlowBiasValidation d;TEST_ASSERT_TRUE(d.begin(40000,5,m,false));
  for(unsigned i=2;i<=125;++i) {
    biasFrame(m,i,1+(i%2?4:-4),i%2?6:-6);
    d.observe(i*40000,m,true,false);
  }
  d.tick(5040000,false);char text[1600];d.format(text,sizeof(text));
  TEST_ASSERT_NOT_NULL(strstr(text,"result=FAIL"));
  TEST_ASSERT_NOT_NULL(strstr(text,"NOT_APPLIED"));
  TEST_ASSERT_EQUAL_FLOAT(-20,m.biasX);TEST_ASSERT_EQUAL_FLOAT(13,m.biasY);
  // Wrong stored bias fails even with a fully quiet, reliable stream. A warmed stream
  // with a correct bias must pass; arming always aborts the diagnostic.
  m.biasX=1;m.biasY=0;TEST_ASSERT_TRUE(d.begin(5000000,5,m,false));
  for(unsigned i=125;i<250;++i) {
    biasFrame(m,i,1+(i%2?4:-4),i%2?6:-6);
    if(i>125)d.observe(i*40000,m,true,false);
  }
  d.tick(10000000,false);d.format(text,sizeof(text));TEST_ASSERT_NOT_NULL(strstr(text,"result=PASS"));
  TEST_ASSERT_TRUE(d.begin(10000000,5,m,false));d.tick(10010000,true);d.format(text,sizeof(text));
  TEST_ASSERT_NOT_NULL(strstr(text,"result=FAIL"));TEST_ASSERT_FALSE(d.begin(0,5,m,true));
}


static void diagnosticRows(FlowBiasValidation& d, MotionEstimator& m,unsigned accepted,unsigned skipped,
                           float meanX,float meanY,float sigmaX,float sigmaY) {
  unsigned k=0,skip=0;
  for(unsigned i=1;i<=accepted+skipped;++i) {
    const uint32_t now=i*39900u;
    const bool reject=i%10==0&&skip<skipped;
    if(reject)++skip;
    auto im=imu(now,i);m.predict(im,now);
    m.measurementValid=m.frameTimingValid=true;
    auto& v=m.controlVelocity;v.timestampUs=now;
    const double phase=6.283185307179586*k/accepted;
    v.rawX=meanX+sqrt(2.)*sigmaX*cos(phase);
    v.rawY=meanY+sqrt(2.)*sigmaY*sin(phase);
    if(!reject)++k;
    // Exercise both isolated missing-IMU and timing rejections.
    if(reject&&skip%2)m.imu.valid=false;
    d.observe(now,m,!(reject&&skip%2==0),false);
  }
  TEST_ASSERT_EQUAL(accepted,k);TEST_ASSERT_EQUAL(skipped,skip);
}
void test_bias_diagnostic_hardware_skips_and_variance() {
  struct Case {unsigned n,skip,seconds;float bx,by,mx,my,sx,sy;const char* reason;};
  const Case cases[]={
    {117,8,5,2.57f,.73f,2.f,.444444f,5.139f,4.952f,"none"},
    {114,11,5,2.974f,.955444f,2.f,.444444f,5.02f,4.62f,"none"},
    {240,10,10,4.27f,.928444f,2.f,.444444f,6.12f,4.47f,"none"},
    {117,8,5,2.f,.444444f,2.f,.444444f,13.4f,32.5f,"variance_too_high"}
  };
  for(const auto& c:cases) {
    MotionEstimator m;m.biasX=c.bx;m.biasY=c.by;
    FlowBiasValidation d;TEST_ASSERT_TRUE(d.begin(0,c.seconds,m,false));
    diagnosticRows(d,m,c.n,c.skip,c.mx,c.my,c.sx,c.sy);
    // 39.9 ms cadence keeps the final accepted row near the capture deadline.
    d.tick(c.seconds*1000000u,false);
    char text[1800];d.format(text,sizeof(text));
    TEST_ASSERT_EQUAL_STRING(c.reason,d.failureReason());
    char count[40];snprintf(count,sizeof(count),"samples=%u rejected=%u",c.n,c.skip);
    TEST_ASSERT_NOT_NULL(strstr(text,count));
    TEST_ASSERT_NOT_NULL(strstr(text,"failure_reason="));
    TEST_ASSERT_EQUAL_FLOAT(c.bx,m.biasX);TEST_ASSERT_EQUAL_FLOAT(c.by,m.biasY);
  }
}
void test_bias_diagnostic_fatal_reasons_progress_and_late_query() {
  MotionEstimator m;m.biasX=m.biasY=0;FlowBiasValidation d;
  TEST_ASSERT_TRUE(d.begin(0,5,m,false));
  d.tick(30000,false);char text[1800];d.format(text,sizeof(text));
  TEST_ASSERT_NOT_NULL(strstr(text,"elapsed_ms=30 remaining_ms=4970"));
  TEST_ASSERT_EQUAL_STRING("capture_incomplete",d.failureReason());
  // Quiet stream to 4.98 s, then a late CLI read must not invent a dropout.
  for(unsigned i=1;i<=83;++i){const uint32_t now=i*60000;auto im=imu(now,i);m.predict(im,now);m.measurementValid=m.frameTimingValid=true;
    m.controlVelocity.timestampUs=now;m.controlVelocity.rawX=m.controlVelocity.rawY=0;d.observe(now,m,true,false);}
  d.tick(9000000,false);TEST_ASSERT_EQUAL_STRING("none",d.failureReason());
  d.format(text,sizeof(text));TEST_ASSERT_NOT_NULL(strstr(text,"elapsed_ms=5000 remaining_ms=0"));
  TEST_ASSERT_TRUE(d.begin(10000000,5,m,false));d.tick(10001000,true);TEST_ASSERT_EQUAL_STRING("armed",d.failureReason());
  TEST_ASSERT_TRUE(d.begin(11000000,5,m,false));d.tick(11120000,false);d.tick(16000000,false);TEST_ASSERT_EQUAL_STRING("timing_invalid",d.failureReason());
  TEST_ASSERT_TRUE(d.begin(20000000,5,m,false));
  auto im=imu(20040000,1000);im.gyro.x=.06f;m.predict(im,im.timestampUs);m.measurementValid=m.frameTimingValid=true;
  m.controlVelocity.timestampUs=im.timestampUs;d.observe(im.timestampUs,m,true,false);d.tick(25000000,false);
  TEST_ASSERT_EQUAL_STRING("motion_detected",d.failureReason());
  TEST_ASSERT_TRUE(d.begin(26000000,5,m,false));m.biasX=1;im=imu(26040000,1001);m.predict(im,im.timestampUs);
  m.controlVelocity.timestampUs=im.timestampUs;d.observe(im.timestampUs,m,true,false);d.tick(31000000,false);
  TEST_ASSERT_EQUAL_STRING("bias_changed",d.failureReason());
}
void test_bias_timeout_budget_reset_recovery_and_counters() {
  MotionEstimator m;m.beginStartupCalibration(0);m.serviceStartupCalibration(1499999,false);
  TEST_ASSERT_EQUAL(MotionEstimator::IDLE,m.calibration);
  m.serviceStartupCalibration(1500000,false);
  for(unsigned i=1;i<=151;++i)biasFrame(m,i,1,0,true,0,0,1500000);
  TEST_ASSERT_TRUE(m.biasCalibrated);TEST_ASSERT_TRUE(m.calibrationElapsedUs(7540000)<MotionEstimator::ZERO_TIMEOUT_US);
  m.startCalibration(10000000);
  // Two partial windows are discarded. A later full 6.04-second sequence can
  // finish after the former 8-second deadline, but before the new 12 seconds.
  for(unsigned i=1;i<=80;++i)biasFrame(m,i,1,0,i!=20&&i!=80,0,0,10000000);
  TEST_ASSERT_EQUAL(0,m.zeroCount);TEST_ASSERT_TRUE(m.timingRejectionCount>=2);
  for(unsigned i=81;i<=231;++i)biasFrame(m,i,1,0,true,0,0,10000000);
  TEST_ASSERT_TRUE(m.biasCalibrated);TEST_ASSERT_TRUE(m.calibrationElapsedUs(19240000)>8000000);
  m.startCalibration(21000000);
  for(unsigned i=1;i<=301;++i)biasFrame(m,i,1,0,true,0,.1f,21000000);
  TEST_ASSERT_FALSE(m.biasCalibrated);TEST_ASSERT_EQUAL(MotionEstimator::FAILED,m.calibration);
  TEST_ASSERT_TRUE(m.gyroRejectionCount>0);TEST_ASSERT_TRUE(m.zeroWindowResets>0);
  m.startCalibration(34000000);for(unsigned i=1;i<=101;++i)biasFrame(m,i,i%2?60:-60,0,true,0,0,34000000);
  TEST_ASSERT_EQUAL(1,m.varianceResetCount);
  m.startCalibration(39000000);for(unsigned i=1;i<=101;++i)biasFrame(m,i,i<=51?-4:4,0,true,0,0,39000000);
  TEST_ASSERT_EQUAL(1,m.meanStabilityResetCount);
  m.startCalibration(44000000);for(unsigned i=1;i<=101;++i)biasFrame(m,i,1,0,true,0,0,44000000);
  biasFrame(m,102,1,0,true,.04f,0,44000000);TEST_ASSERT_EQUAL(1,m.attitudeRejectionCount);TEST_ASSERT_EQUAL(1,m.validationResetCount);
}
