static Diagnostic::FlowRotationSettle settleFixture(const char* fault="none") {
  Diagnostic::FlowRotationSettle s;
  // Violent transfer must neither establish a reference nor latch a failure.
  auto violent=settleImu(6990000,false,2,1,2);violent.accelMagnitude=40;
  s.observeImu(6990000,0,violent);s.observeFlow(6990000,0,6950000,.04f,false,true);
  // First serviced snapshot is still from TRANSFER and must be ignored.
  s.observeImu(7000000,0,violent);
  uint32_t nextFlow=7030000,previousFlow=6990000;unsigned seq=0;
  for(uint32_t t=7001000;t<8000000;t+=1000){
    bool skip=(!strcmp(fault,"imu_service_gap")&&t>=7450000&&t<7510000)||
      (!strcmp(fault,"imu_first_coverage_missing")&&t<7060000)||
      (!strcmp(fault,"imu_last_coverage_missing")&&t>=7940000);
    if(!skip){auto v=settleImu(t,true,.0037f,-.072f,0);v.gyroNorm=.012f;
      if(t==7500000){
        if(!strcmp(fault,"gyro_not_stationary"))v.gyroNorm=.1f;
        if(!strcmp(fault,"accel_not_stationary"))v.accelMagnitude=11;
        if(!strcmp(fault,"attitude_changed"))v.pitch+=.04f;
        if(!strcmp(fault,"imu_stale"))v.timestamp-=60000;
        if(!strcmp(fault,"imu_invalid"))v.valid=false;
      }
      s.observeImu(t,0,v);
    }
    if(t>=nextFlow){
      bool omit=(!strcmp(fault,"flow_last_coverage_missing")&&t>=7880000)||
        (!strcmp(fault,"flow_first_coverage_missing")&&t<7130000)||
        (!strcmp(fault,"flow_gap")&&t>=7400000&&t<7530000);
      if(!omit)s.observeFlow(t,0,previousFlow,float(t-previousFlow)*1e-6f,
        t!=7030000&&!(seq==10&&!strcmp(fault,"flow_timing_invalid")),true);
      previousFlow=t;nextFlow+=seq%3==0?37000:seq%3==1?44000:40000;++seq;
    }
  }
  s.finish(8000000,0);return s;
}
void settle_stationary_boundary_and_first_failure() {
  for(int fault: {11,12,13}){segmentedCapture(1,fault);TEST_ASSERT_TRUE(capture.settlePassed);TEST_ASSERT_TRUE(capture.segmentStats(Diagnostic::FlowRotationCapture::PITCH_FIT).total>0);}

  auto s=settleFixture();TEST_ASSERT_EQUAL_STRING("none",s.reason);TEST_ASSERT_TRUE(s.reference);
  TEST_ASSERT_EQUAL(1,s.crossingIgnored);TEST_ASSERT_TRUE(s.flowLast>7950000);
  TEST_ASSERT_FLOAT_WITHIN(.0001,.0037,s.attitude[0]);TEST_ASSERT_FLOAT_WITHIN(.0001,-.072,s.attitude[1]);
  s=settleFixture("gyro_not_stationary");TEST_ASSERT_EQUAL_STRING("gyro_not_stationary",s.reason);
  TEST_ASSERT_EQUAL(7500000,s.failureTimestamp);TEST_ASSERT_FLOAT_WITHIN(.0001,.1,s.failure.gyro);
  s.report(diagnosticText,sizeof(diagnosticText),false);TEST_ASSERT_NOT_NULL(strstr(diagnosticText,"settle_failure_reason=gyro_not_stationary"));TEST_ASSERT_TRUE(strlen(diagnosticText)<1600);
}
void settle_exact_gate_diagnostics() {
  const char* reasons[]={"accel_not_stationary","attitude_changed","imu_stale","imu_invalid","imu_service_gap","flow_timing_invalid","imu_first_coverage_missing","imu_last_coverage_missing","flow_last_coverage_missing","flow_first_coverage_missing"};
  for(const auto reason:reasons){const auto s=settleFixture(reason);TEST_ASSERT_EQUAL_STRING(reason,s.reason);}
  auto s=settleFixture("accel_not_stationary");TEST_ASSERT_FLOAT_WITHIN(.001,11,s.failure.accel);
  s=settleFixture("imu_stale");TEST_ASSERT_EQUAL(60000,s.failure.age);
  // Gap in observed FLOW delivery, with individually valid frame dt.
  s=settleFixture();s.reason="none";s.observeFlow(7995000,0,7955000,.04f,true,true);
  Diagnostic::FlowRotationSettle gap;gap.observeFlow(7100000,0,7060000,.04f,true,true);gap.observeFlow(7230000,0,7190000,.04f,true,true);
  TEST_ASSERT_EQUAL_STRING("flow_gap",gap.reason);TEST_ASSERT_EQUAL(130000,gap.failure.flowGap);
}
void settle_partial_fit_is_incomplete() {
  segmentedCapture(1,1);TEST_ASSERT_FALSE(capture.settlePassed);
  TEST_ASSERT_EQUAL_STRING("gyro_not_stationary",capture.settle.reason);
  TEST_ASSERT_EQUAL(0,capture.segmentStats(Diagnostic::FlowRotationCapture::PITCH_FIT).total);
  capture.rotationReport(diagnosticText,sizeof(diagnosticText));TEST_ASSERT_NOT_NULL(strstr(diagnosticText,"status=INCOMPLETE"));
  TEST_ASSERT_NULL(strstr(diagnosticText,"k_x_pitch="));TEST_ASSERT_NULL(strstr(diagnosticText,"R2_x="));
}
