#pragma once
struct YawCompRig:Rig {
 FlowGyroQueue queue;
 YawCompRig(){m.useProducerGyroHistory();c.velocity.rotEnable=1;c.velocity.rotXRoll=-1080;c.velocity.rotYPitch=780;sync();}
 void frameYaw(float yaw,int x,int y,uint32_t dt=100000,float roll=0,float pitch=0,bool haveYaw=true,bool reliable=true){
  queue.directSample(now,roll,pitch,true,haveYaw?yaw:NAN);m.consumeGyro(queue,now);
  const auto end=now+dt;
  while(now!=end){now+=std::min(1000u,uint32_t(end-now));Diagnostic::ImuSample s;
   s.valid=true;s.timestampUs=now;s.sequence=++imuSeq;s.attitude=Quaternion(1,0,0,0);s.accel=VectorFloat(0,0,Diagnostic::MotionEstimator::GRAVITY);
   s.gyro=VectorFloat(roll,pitch,yaw);m.predict(s,now);queue.directSample(now,roll,pitch,true,haveYaw?yaw:NAN);m.consumeGyro(queue,now);}
  Device::FlowSample f;f.valid=true;f.timestampUs=now;f.rawX=x;f.rawY=y;m.onFlow(f,++seq,{1,now,true,2},now,reliable);
 }
};
void yaw_comp_signed_residuals_and_unchanged_guard(){
 for(float rate:{.3f,-.3f}){YawCompRig r;r.c.yaw.y=-1700;++r.c.revision;r.sync();
  r.frameYaw(rate,0,rate>0?-51:51);r.frameYaw(rate,0,rate>0?-51:51);r.frameYaw(rate,0,rate>0?-51:51);
  const auto& v=r.m.controlVelocity;TEST_ASSERT_TRUE(v.valid);TEST_ASSERT_TRUE(v.yawTimingValid);
  TEST_ASSERT_FLOAT_WITHIN(1e-6,rate*.1f,v.deltaYaw);TEST_ASSERT_FLOAT_WITHIN(.001,rate>0?-51:51,v.rotYawY);
  TEST_ASSERT_FLOAT_WITHIN(.001,0,v.translationY);TEST_ASSERT_FLOAT_WITHIN(.001,v.rotYawY,v.rotY);
 }
 YawCompRig r;r.c.yaw.y=-1700;++r.c.revision;r.sync();r.frameYaw(3,0,-51,10000);r.frameYaw(3,0,-51,10000);
 TEST_ASSERT_FALSE(r.m.controlVelocity.valid);TEST_ASSERT_EQUAL(FlowAttitudeReason::YAW_RATE_LIMIT,r.m.controlVelocity.attitudeReason);
 TEST_ASSERT_FLOAT_WITHIN(.001,-51,r.m.controlVelocity.rotYawY);
}
void yaw_comp_zero_missing_coverage_and_combined_axes(){
 YawCompRig old,newer;old.frameYaw(.2,12,8,40000,.1,-.2,false);newer.frameYaw(.2,12,8,40000,.1,-.2,true);
 old.frameYaw(.2,12,8,40000,.1,-.2,false);newer.frameYaw(.2,12,8,40000,.1,-.2,true);
 TEST_ASSERT_EQUAL_FLOAT(old.m.controlVelocity.rotX,newer.m.controlVelocity.rotX);
 TEST_ASSERT_EQUAL_FLOAT(old.m.controlVelocity.rotY,newer.m.controlVelocity.rotY);TEST_ASSERT_TRUE(old.m.controlVelocity.rotationValid);
 YawCompRig missing;missing.c.yaw.y=-1700;++missing.c.revision;missing.sync();missing.frameYaw(.2,0,0,40000,0,0,false);missing.frameYaw(.2,0,0,40000,0,0,false);
 TEST_ASSERT_FALSE(missing.m.controlVelocity.rotationValid);TEST_ASSERT_FALSE(missing.m.controlVelocity.valid);
 TEST_ASSERT_FALSE(missing.m.controlVelocity.yawTimingValid);TEST_ASSERT_TRUE(missing.m.controlVelocity.gyroTimingValid);
 YawCompRig r;r.c.yaw.x=200;r.c.yaw.y=-1700;++r.c.revision;r.sync();r.frameYaw(.3,0,0,100000,.1,-.2);r.frameYaw(.3,0,0,100000,.1,-.2);
 const auto& v=r.m.controlVelocity;TEST_ASSERT_FLOAT_WITHIN(.001,-1080*.01+200*.03,v.rotX);
 TEST_ASSERT_FLOAT_WITHIN(.001,780*(-.02)-1700*.03,v.rotY);
 TEST_ASSERT_FLOAT_WITHIN(.001,-v.rotX,v.translationX);TEST_ASSERT_FLOAT_WITHIN(.001,-v.rotY,v.translationY);
}
void yaw_comp_shared_window_wrap_and_invalid_axes(){
 FlowGyroWindow w;const uint32_t start=UINT32_MAX-20000;
 for(unsigned k=0;k<=40;++k)w.add(start+k*1000,.1,-.2,-.75);
 auto v=w.integrate(start,start+40000);TEST_ASSERT_TRUE(v.valid);TEST_ASSERT_TRUE(v.yawValid);
 TEST_ASSERT_FLOAT_WITHIN(1e-6,-.03,v.yaw);TEST_ASSERT_FLOAT_WITHIN(1e-6,.004,v.roll);TEST_ASSERT_FLOAT_WITHIN(1e-6,-.008,v.pitch);
 w.add(start+41000,0,0,NAN);w.add(start+42000,0,0,NAN);v=w.integrate(start+40000,start+42000);
 TEST_ASSERT_TRUE(v.valid);TEST_ASSERT_FALSE(v.yawValid);TEST_ASSERT_FALSE(w.integrate(start,start+47001).valid);
}
void yaw_comp_settings_persist_and_v14_migration(){
 FlowHoldConfig c;TEST_ASSERT_EQUAL_FLOAT(0,c.yaw.x);TEST_ASSERT_EQUAL_FLOAT(0,c.yaw.y);
 TEST_ASSERT_TRUE(c.set("flow_rot_y_yaw",-1700));TEST_ASSERT_TRUE(c.set("flow_rot_x_yaw",10000));
 for(float bad:{10001.f,-10001.f,NAN,INFINITY})TEST_ASSERT_FALSE(c.set("flow_rot_y_yaw",bad));
 TEST_ASSERT_EQUAL_FLOAT(-1700,c.yaw.y);
 Eeprom e;ConfigStorage<Eeprom> store(e);store.begin();Model m;
 m.flowHoldConfig.enable=1;m.config.yawStaticTrim=.025f;m.config.pin[PIN_OUTPUT_0]=12;m.flowHoldConfig.yaw=c.yaw;m.preSave();store.write(m.config);
 Model loaded;TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(loaded.config));loaded.postLoad();
 TEST_ASSERT_EQUAL_FLOAT(-1700,loaded.flowHoldConfig.yaw.y);TEST_ASSERT_EQUAL_FLOAT(10000,loaded.flowHoldConfig.yaw.x);
 // Exact v14 prefix; appended bytes must not be interpreted as existing configuration.
 e.bytes[1]=14;e.bytes[2]=store.V14_SIZE&255;e.bytes[3]=store.V14_SIZE>>8;
 ModelConfig migrated;TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(migrated));
 TEST_ASSERT_EQUAL_MEMORY(&m.config,&migrated,store.V14_SIZE);TEST_ASSERT_EQUAL_FLOAT(0,migrated.flowYaw.x);TEST_ASSERT_EQUAL_FLOAT(0,migrated.flowYaw.y);
 e.bytes[1]=16;e.bytes[2]=sizeof(ModelConfig)&255;e.bytes[3]=sizeof(ModelConfig)>>8;
 auto corrupted=m.config;corrupted.flowYaw.y=NAN;store.write(corrupted);TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(migrated));
 TEST_ASSERT_EQUAL_FLOAT(0,migrated.flowYaw.y);TEST_ASSERT_EQUAL(0,migrated.flowHold.enable);
}
void yaw_comp_capture_preserves_old_residual_and_appends_total(){
 YawCompRig r;r.c.yaw.y=-1700;++r.c.revision;r.sync();r.frameYaw(.3,0,-51);r.frameYaw(.3,0,-51);
 const auto v=r.m.controlVelocity;Diagnostic::FlowRotationCapture capture;capture.start(r.now-1,1,false);
 capture.calibrationMode(r.c.velocity,v.revision,0,0,0);capture.yawSettings=r.c.yaw;
 Diagnostic::FlowYawDiagnostics::Sample yaw;yaw.valid=true;yaw.delta=v.deltaYaw;yaw.rate=.3;
 capture.observe(v,r.now,false,&yaw);capture.tick(r.now+1000000,false);char out[4096];capture.row(out,sizeof(out));
 TEST_ASSERT_NOT_NULL(strstr(out,"diag_translational_y=-51"));TEST_ASSERT_NOT_NULL(strstr(out,"yaw_compensation_valid=1"));
 const auto residual=strstr(out,",translation_y=");TEST_ASSERT_NOT_NULL(residual);
 TEST_ASSERT_FLOAT_WITHIN(.001,0,atof(residual+strlen(",translation_y=")));
 TEST_ASSERT_EQUAL_MEMORY(&v,&r.m.controlVelocity,sizeof(v));
}

void yaw_comp_timing_retention_requires_yaw_only_when_configured(){
 for(bool enabled:{false,true}){YawCompRig r;if(enabled){r.c.yaw.y=-1700;++r.c.revision;r.sync();}
  for(unsigned k=0;k<3;++k)r.frameYaw(.3,0,enabled?-51:0);
  TEST_ASSERT_TRUE(r.m.controlVelocity.valid);
  r.frameYaw(.3,0,0,20000,0,0,false,false);
  if(enabled)TEST_ASSERT_FALSE(r.m.controlVelocity.valid);
  else {TEST_ASSERT_TRUE(r.m.controlVelocity.valid);TEST_ASSERT_TRUE(r.m.controlVelocity.retainedTiming);}
 }
}
