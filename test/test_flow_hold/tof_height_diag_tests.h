#pragma once
// Uses the real filter, source selector, estimator, controller and mocked bus.
struct HeightDiagRig {
  HoverInput in;TofFilter filter;Diagnostic::MotionEstimator motion;FlowVelocitySettings cfg;uint32_t now=200000;
  HeightDiagRig(){in.config.tofEnable=1;in.config.heightSource=1;filter.state.initialized=filter.state.present=true;sample();}
  void sample(uint16_t mm=500,uint8_t status=11,float roll=0,float pitch=0,bool imu=true){now+=40000;filter.sample(mm,status,now,roll,pitch,imu,in.config);in.tof=filter.state;in.publishedUs=now;}
  Diagnostic::HeightSample selected(){motion.heightSourcePolicy=in.config.heightSource;motion.config.heightOverride=cfg.heightOverride;motion.height=selectHoverHeight(in.config,in.tof,{.7f,now,true,2},now);return motion.selectedHeight(now);}
  TofHeightDiagnostics diag(){TofHeightDiagnostics d;auto h=selected();motion.configureVelocity(cfg,1,false,false,false);motion.tick(now);d.capture(in,h,cfg,motion.controlVelocity,now,TofHeightDiagnostics::selectionReason(in,h,cfg,now));return d;}
};
void tof_diag_filter_reasons(){
  HeightDiagRig r;
  struct Case{uint16_t mm;uint8_t status;float roll,pitch;bool imu;HeightReject reason;};
  const Case cases[]={{500,4,0,0,true,HeightReject::STATUS},{49,11,0,0,true,HeightReject::RAW_BELOW_MIN},
    {1501,11,0,0,true,HeightReject::RAW_ABOVE_MAX},{500,11,.4f,0,true,HeightReject::TILT},
    {500,11,0,-.4f,true,HeightReject::TILT},{500,11,0,0,false,HeightReject::IMU},
    {500,11,NAN,0,true,HeightReject::IMU},{50,11,.2f,0,true,HeightReject::VERTICAL_BELOW_MIN}};
  for(const auto& c:cases){r.sample(c.mm,c.status,c.roll,c.pitch,c.imu);auto d=r.diag();
    TEST_ASSERT_FALSE(r.filter.state.valid);TEST_ASSERT_EQUAL(unsigned(c.reason),unsigned(d.tofReason));if(r.filter.state.retained){TEST_ASSERT_EQUAL(HeightReject::NONE,d.reason);TEST_ASSERT_EQUAL(4,d.source);}
    else {TEST_ASSERT_EQUAL(unsigned(c.reason),unsigned(d.reason));TEST_ASSERT_BITS(0x00c0,0,d.flags);TEST_ASSERT_EQUAL(0,d.source);}r.sample();TEST_ASSERT_EQUAL(0,unsigned(r.diag().reason));}
  r.in.config.maxHeight=NAN;r.sample();TEST_ASSERT_EQUAL(unsigned(HeightReject::CONFIG),unsigned(r.diag().reason));
  r.in.config=HoverSettings();r.sample();TEST_ASSERT_EQUAL(unsigned(HeightReject::SENSOR_DISABLED),unsigned(r.diag().tofReason));
  r.in.config.tofEnable=1;r.filter.state.initialized=false;r.sample();TEST_ASSERT_EQUAL(unsigned(HeightReject::NOT_INITIALIZED),unsigned(r.diag().tofReason));
}
void tof_diag_no_sample_stale_and_two_timeouts(){
  HeightDiagRig r;r.in.tof=TofState();TEST_ASSERT_EQUAL(unsigned(HeightReject::NO_SAMPLE),unsigned(r.diag().reason));
  r.sample();r.now+=119999;TEST_ASSERT_EQUAL(0,unsigned(r.diag().reason));
  ++r.now;auto d=r.diag();TEST_ASSERT_EQUAL(unsigned(HeightReject::NONE),unsigned(d.reason));TEST_ASSERT_EQUAL(4,d.source);
  TEST_ASSERT_BITS(0x42,0x42,d.flags);TEST_ASSERT_BITS(0x80,0,d.flags);
  r.now+=29999;TEST_ASSERT_EQUAL(unsigned(HeightReject::NONE),unsigned(r.diag().reason));
  ++r.now;d=r.diag();TEST_ASSERT_EQUAL(unsigned(HeightReject::STALE),unsigned(d.reason));TEST_ASSERT_EQUAL(0,d.source);
  r.sample();TEST_ASSERT_EQUAL(0,unsigned(r.diag().reason));
  r.now=UINT32_MAX-20000;r.sample();TEST_ASSERT_EQUAL(0,unsigned(r.diag().reason));r.now+=150000;TEST_ASSERT_EQUAL(unsigned(HeightReject::STALE),unsigned(r.diag().reason));
}
void tof_diag_source_transitions_and_estimator_bounds(){
  HeightDiagRig r;auto d=r.diag();TEST_ASSERT_EQUAL(4,d.source);
  r.sample(500,4);TEST_ASSERT_EQUAL(4,r.diag().source);
  r.in.config.heightSource=0;d=r.diag();TEST_ASSERT_EQUAL(2,d.source);TEST_ASSERT_EQUAL(0,unsigned(d.reason));TEST_ASSERT_EQUAL(unsigned(HeightReject::STATUS),unsigned(d.tofReason));
  r.sample();TEST_ASSERT_EQUAL(4,r.diag().source);
  r.in.config.heightSource=2;TEST_ASSERT_EQUAL(2,r.diag().source);
  r.in.config.heightSource=3;r.cfg.heightOverride=.6f;TEST_ASSERT_EQUAL(1,r.diag().source);
  r.cfg.heightOverride=0;TEST_ASSERT_EQUAL(unsigned(HeightReject::SOURCE_UNAVAILABLE),unsigned(r.diag().reason));
  r.in.config.heightSource=0;r.cfg.heightOverride=.6f;TEST_ASSERT_EQUAL(1,r.diag().source);
  r.cfg.heightOverride=0;r.in.config.heightSource=1;r.filter.invalidate(TofError::STALE);r.sample(75);TEST_ASSERT_EQUAL(unsigned(HeightReject::ESTIMATOR_BELOW_MIN),unsigned(r.diag().reason));
  r.filter.invalidate(TofError::STALE);r.sample(500);r.cfg.maxHeight=.4f;TEST_ASSERT_EQUAL(unsigned(HeightReject::ESTIMATOR_ABOVE_MAX),unsigned(r.diag().reason));
  Diagnostic::HeightSample bad={NAN,r.now,true,4};TEST_ASSERT_EQUAL(unsigned(HeightReject::NONFINITE),unsigned(TofHeightDiagnostics::selectionReason(r.in,bad,r.cfg,r.now)));
  bad={.5f,r.now,true,2};TEST_ASSERT_EQUAL(unsigned(HeightReject::SELECTION_FAILURE),unsigned(TofHeightDiagnostics::selectionReason(r.in,bad,r.cfg,r.now)));
  bad={0,r.now,false,0};r.sample();TEST_ASSERT_EQUAL(unsigned(HeightReject::SELECTION_FAILURE),unsigned(TofHeightDiagnostics::selectionReason(r.in,bad,r.cfg,r.now)));
  r.in.config.heightSource=2;TEST_ASSERT_EQUAL(unsigned(HeightReject::SOURCE_UNAVAILABLE),unsigned(TofHeightDiagnostics::selectionReason(r.in,bad,r.cfg,r.now)));
  r.cfg.maxHeight=3;auto fallback=selectHoverHeight(r.in.config,r.in.tof,{.8f,r.now,true,3},r.now);TEST_ASSERT_EQUAL(3,fallback.source);TEST_ASSERT_EQUAL(0,unsigned(TofHeightDiagnostics::selectionReason(r.in,fallback,r.cfg,r.now)));
  r.in.config.heightSource=9;TEST_ASSERT_EQUAL(unsigned(HeightReject::SELECTION_FAILURE),unsigned(TofHeightDiagnostics::selectionReason(r.in,bad,r.cfg,r.now)));
}
void tof_diag_bus_phases_and_scheduler_observations(){
  for(unsigned phase=0;phase<4;++phase){TofBus bus;Device::TofDevice device;HoverSettings c;c.tofEnable=1;nowUs=100000;device.begin(&bus,c);
    for(unsigned i=0;i<(phase==3?0:phase);++i){nowUs+=6000;device.update(nowUs,c,0,0,true);}
    if(phase==3){c.tofEnable=0;device.update(nowUs,c,0,0,true);c.tofEnable=1;}
    bus.fail=true;nowUs+=6000;device.update(nowUs,c,0,0,true);
    const auto& s=device.filter.state;TEST_ASSERT_EQUAL(1,s.busFailures);TEST_ASSERT_EQUAL(phase,s.lastFailurePhase);TEST_ASSERT_FALSE(s.initialized);
    HoverInput in;in.config=c;in.tof=s;TEST_ASSERT_EQUAL(unsigned(HeightReject::BUS),unsigned(TofHeightDiagnostics::tofRejection(in,nowUs)));
    unsigned calls=bus.calls;nowUs+=100000;device.update(nowUs,c,0,0,true);TEST_ASSERT_EQUAL(calls,bus.calls);TEST_ASSERT_EQUAL(100000,s.lastUpdateGapUs);
  }
  TofBus bus;Device::TofDevice device;HoverSettings c;c.tofEnable=1;nowUs=100000;device.begin(&bus,c);
  nowUs+=6000;device.update(nowUs,c,0,0,true);nowUs+=60000;device.update(nowUs,c,0,0,true);nowUs+=6000;device.update(nowUs,c,0,0,true);
  TEST_ASSERT_EQUAL(60000,device.filter.state.maxUpdateGapUs);TEST_ASSERT_EQUAL(66000,device.filter.state.completionLatencyUs);TEST_ASSERT_TRUE(device.filter.state.valid);
  bus.ready=false;nowUs+=160000;device.update(nowUs,c,0,0,true);TEST_ASSERT_EQUAL(1,device.filter.state.notReadyCount);TEST_ASSERT_EQUAL(unsigned(HeightReject::UPDATE_TIMEOUT),unsigned(device.filter.state.reject));
}
struct TofDiagText{std::string value;void print(const char* s){value+=s;}};
void tof_diag_encode_cli_and_controller_copy(){
  HeightDiagRig r;auto d=r.diag();d.frameReason=HeightReject::STATUS;d.frameUs=r.now-40000;
  TofHeightDiagnostics saved;memcpy(&saved,&d,sizeof(d));int16_t fields[8];d.encode(fields,r.now);
  TEST_ASSERT_EQUAL_MEMORY(&saved,&d,sizeof(d));TEST_ASSERT_EQUAL(500,fields[0]);TEST_ASSERT_EQUAL(500,fields[1]);TEST_ASSERT_EQUAL(0,fields[2]);TEST_ASSERT_EQUAL(11,fields[3]);TEST_ASSERT_EQUAL(4,fields[5]);TEST_ASSERT_EQUAL(unsigned(HeightReject::STATUS),uint16_t(fields[6])>>10);
  TofDiagText out;char b[1200];d.print(out,b,sizeof(b),r.now);TEST_ASSERT_EQUAL_MEMORY(&saved,&d,sizeof(d));
  for(const char* key:{"frame_reason=sensor_status_invalid","tof_fresh_age=1","raw_status_valid=1","selected_valid=1","max_update_gap_us=","bus_failures=","last_failure_phase=","estimator_tof_timeout_us=150000"})TEST_ASSERT_NOT_NULL(strstr(out.value.c_str(),key));
  d.encode(fields,r.now+50000);TEST_ASSERT_BITS(0x8000,0x8000,uint16_t(fields[7]));
  Rig control;control.in.tofDiag=d;control.tick();TEST_ASSERT_EQUAL_MEMORY(&d,&control.hold.telemetry.tofDiag,sizeof(d));
  HoverSettings changed=r.in.config;changed.heightSource=2;Diagnostic::HeightSample baro={.7f,r.now,true,2};
  TEST_ASSERT_EQUAL(unsigned(HeightReject::SELECTION_FAILURE),unsigned(TofHeightDiagnostics::selectionReason(r.in,baro,r.cfg,r.now)));
  TEST_ASSERT_EQUAL(0,unsigned(TofHeightDiagnostics::selectionReason(r.in,baro,r.cfg,r.now,&changed)));
  r.sample(8190,4);d=r.diag();d.encode(fields,r.now);TEST_ASSERT_EQUAL(unsigned(HeightReject::NONE),uint16_t(fields[6])&31);TEST_ASSERT_EQUAL(unsigned(HeightReject::STATUS),(uint16_t(fields[6])>>5)&31);
  d.tof.sequence=0;d.encode(fields,r.now);TEST_ASSERT_EQUAL(-1,fields[2]);TEST_ASSERT_EQUAL(-1,fields[3]);TEST_ASSERT_EQUAL(-1,fields[4]);
}
