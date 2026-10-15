#pragma once
void yaw_trim_zero_identity() {
  using Output::YawTrim;
  ModelConfig defaults;TEST_ASSERT_EQUAL_FLOAT(0,defaults.yawStaticTrim);
  for(float pid:{-0.f,0.f,-.66f,.66f,.12345f}) {
    float actual=YawTrim::request(pid,0,true);TEST_ASSERT_EQUAL_MEMORY(&pid,&actual,sizeof(pid));
  }
  // Pre-trim built-in QUADX distribution and allocation, exact operation order.
  for(bool priority:{false,true})for(int limit:{50,100})for(float thrust:{-.9f,0.f,.9f}) {
    allocationSetup(.21f,-.12f,.037f,thrust,limit);model.config.mixerAttitudePriority=priority;
    float out[OUTPUT_CHANNELS];allocationRun(out);
    float ref[4]={};const float src[]={.21f*1.25f,-.12f*1.15f,.037f*-1.f};
    const float signs[3][4]={{-1,-1,1,1},{1,-1,1,-1},{-1,1,1,-1}};
    for(int a=0;a<3;++a)for(int i=0;i<4;++i)ref[i]+=src[a]*signs[a][i];
    if(priority)thrust=Output::allocateMotors(ref,4,thrust,-1,limit<100?limit*.02f-1:1).thrust;
    Output::Mixer mixer(model);
    for(int i=0;i<4;++i){ref[i]+=thrust;ref[i]=mixer.limitOutput(ref[i],model.config.output.channel[i],limit);}
    TEST_ASSERT_EQUAL_MEMORY(ref,out,sizeof(ref));
  }
}
void yaw_trim_sign_pilot_and_pid_isolation() {
  for(int geometry:{FC_MIXER_QUADX,FC_MIXER_QUADX_1234})for(bool reverse:{false,true})for(float trim:{-.04f,.04f}) {
    allocationSetup(0,0,0,0);model.config.mixerType=geometry;model.config.yawReverse=reverse;model.config.yawStaticTrim=trim;
    model.state.innerPid[2].iTerm=-.1f;model.state.input[2]=.25f;model.state.desiredRate[2]=-.5f;model.state.gyro.z=.7f;
    for(float pilotPid:{-.2f,0.f,.2f}) {
      model.state.output[2]=pilotPid;float out[OUTPUT_CHANNELS];allocationRun(out);
      const float request=pilotPid+trim;
      for(int i=0;i<4;++i){const float sign=geometry==FC_MIXER_QUADX?((i==0||i==3)?-1.f:1.f):((i==0||i==2)?-1.f:1.f);
        TEST_ASSERT_FLOAT_WITHIN(1e-6,request*(reverse?1.f:-1.f)*sign,out[i]);}
      TEST_ASSERT_EQUAL_FLOAT(-.1f,model.state.innerPid[2].iTerm);
      TEST_ASSERT_EQUAL_FLOAT(.25f,model.state.input[2]);TEST_ASSERT_EQUAL_FLOAT(-.5f,model.state.desiredRate[2]);TEST_ASSERT_EQUAL_FLOAT(.7f,model.state.gyro.z);
      TEST_ASSERT_EQUAL_FLOAT(pilotPid,model.state.output[2]);
      TEST_ASSERT_FLOAT_WITHIN(1e-6,request,model.yawTrimControlStatus.applied);
    }
  }
}
void yaw_trim_limits_and_allocation() {
  for(bool priority:{false,true})for(bool air:{false,true})for(int limit:{30,100})for(float thrust:{-1.f,1.f}) {
    allocationSetup(.6f,-.5f,-.66f,thrust,limit);model.config.mixerAttitudePriority=priority;
    if(air)model.state.modeMask|=1<<MODE_AIRMODE;
    model.config.yawStaticTrim=-.1f;float trimmed[OUTPUT_CHANNELS];allocationRun(trimmed);
    int16_t pwm[4];for(int i=0;i<4;++i){pwm[i]=model.state.outputUs[i];TEST_ASSERT_TRUE(pwm[i]>=1130&&pwm[i]<=1920);
      const int maxPwm=lrintf(1130+790*limit*.01f);TEST_ASSERT_TRUE(pwm[i]<=maxPwm);}
    const bool saturated=model.state.outputSaturated;
    TEST_ASSERT_EQUAL(saturated,model.state.innerPid[2].outputSaturated);
    model.config.yawStaticTrim=0;model.state.output[2]=-.66f+(-.1f);
    float reference[OUTPUT_CHANNELS];allocationRun(reference);
    TEST_ASSERT_EQUAL_MEMORY(trimmed,reference,4*sizeof(float));
    for(int i=0;i<4;++i)TEST_ASSERT_EQUAL(pwm[i],model.state.outputUs[i]);
    TEST_ASSERT_EQUAL(saturated,model.state.outputSaturated);
  }
}
void yaw_trim_disarm_stop_and_failsafe() {
  for(float trim:{-.1f,.1f}) {
    allocationSetup(0,0,0,0);model.config.yawStaticTrim=trim;
    for(int i=0;i<4;++i)model.state.outputDisarmed[i]=1000;
    model.state.modeMask=0;float out[OUTPUT_CHANNELS];allocationRun(out);
    TEST_ASSERT_EQUAL_FLOAT(0,model.yawTrimControlStatus.requested);
    for(int i=0;i<4;++i)TEST_ASSERT_EQUAL(1000,model.state.outputUs[i]);
    model.state.modeMask=1<<MODE_ARMED;model.config.featureMask|=FEATURE_MOTOR_STOP;model.state.inputUs[3]=900;allocationRun(out);
    for(int i=0;i<4;++i)TEST_ASSERT_EQUAL(1000,model.state.outputUs[i]);
    TEST_ASSERT_EQUAL_FLOAT(0,model.yawTrimControlStatus.applied);
    model.disarm(DISARM_REASON_FAILSAFE);allocationRun(out); // Existing failsafe's disarm endpoint
    for(int i=0;i<4;++i)TEST_ASSERT_EQUAL(1000,model.state.outputUs[i]);
  }
}
void yaw_trim_persistence_migration_and_input_guards() {
  using Output::YawTrim;float value=0;
  TEST_ASSERT_FALSE(YawTrim::set(value,-.04f,true));
  for(float bad:{NAN,INFINITY,-INFINITY,-40.f,.101f})TEST_ASSERT_FALSE(YawTrim::set(value,bad,false));
  TEST_ASSERT_TRUE(YawTrim::set(value,-.04f,false));
  MemoryEeprom e;using Store=ConfigStorage<MemoryEeprom>;Store store(e);store.begin();Model writer;
  writer.config.yawStaticTrim=value;writer.config.flowSavedBias=savedExample();writer.save(store);e.begin(2048);
  Model loaded;TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(loaded.config));loaded.postLoad();
  TEST_ASSERT_EQUAL_FLOAT(value,loaded.config.yawStaticTrim);TEST_ASSERT_TRUE(loaded.config.flowSavedBias.valid());
  for(int version:{1,12,13}) {
    const size_t n=version==1?Store::LEGACY_SIZE:version==12?Store::V12_SIZE:Store::V13_SIZE;
    memcpy(e.bytes+4,&writer.config,n);e.bytes[0]=0xa5;e.bytes[1]=version;e.bytes[2]=n&255;e.bytes[3]=n>>8;
    loaded.config.yawStaticTrim=.08f;TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(loaded.config));TEST_ASSERT_EQUAL_FLOAT(0,loaded.config.yawStaticTrim);
    if(version==13)TEST_ASSERT_TRUE(loaded.config.flowSavedBias.valid());
  }
  for(float bad:{NAN,INFINITY,40.f}){writer.config.yawStaticTrim=bad;writer.save(store);
    TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(loaded.config));TEST_ASSERT_EQUAL_FLOAT(0,loaded.config.yawStaticTrim);}
  TEST_ASSERT_EQUAL_FLOAT(.1f,YawTrim::request(.1f,NAN,true));
}
void yaw_trim_diagnostics() {
  allocationSetup(0,0,-.02f,0);model.config.yawStaticTrim=-.04f;model.config.debugMode=DEBUG_YAW_TRIM;
  model.state.innerPid[2].pTerm=.03f;model.state.innerPid[2].iTerm=-.1f;model.state.innerPid[2].dTerm=.01f;
  float out[OUTPUT_CHANNELS];allocationRun(out);
  TEST_ASSERT_EQUAL(-40,model.state.debug[0]);TEST_ASSERT_EQUAL(30,model.state.debug[1]);TEST_ASSERT_EQUAL(-100,model.state.debug[2]);
  TEST_ASSERT_EQUAL(10,model.state.debug[3]);TEST_ASSERT_EQUAL(-20,model.state.debug[4]);TEST_ASSERT_EQUAL(-60,model.state.debug[5]);TEST_ASSERT_EQUAL(-60,model.state.debug[6]);
  Output::YawTrimStatus snap;TEST_ASSERT_TRUE(model.yawTrimMailbox.read(snap));TEST_ASSERT_EQUAL(nowUs,snap.timestampUs);
  for(int i=0;i<4;++i)TEST_ASSERT_EQUAL(model.state.outputUs[i],snap.motors[i]);
  model.config.output.channel[0].servo=true;allocationRun(out);
  TEST_ASSERT_FALSE(model.yawTrimControlStatus.flags&Output::YawTrimStatus::APPLIED_KNOWN);TEST_ASSERT_EQUAL(INT16_MIN,model.state.debug[6]);
}
