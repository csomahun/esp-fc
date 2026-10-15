#pragma once
#include "FlowBiasCommands.h"

static FlowSavedBias savedExample() {
  FlowSavedBias b; TEST_ASSERT_TRUE(b.stage(1.25f,-2.75f,true,false,true,false));return b;
}
void saved_bias_boot_precedence_and_gates() {
  auto b=savedExample();
  for(bool enabled:{false,true}) {
    Motion m;m.beginStartupCalibration(100,enabled,&b);
    TEST_ASSERT_EQUAL_FLOAT(1.25f,m.biasX);TEST_ASSERT_EQUAL_FLOAT(-2.75f,m.biasY);
    TEST_ASSERT_TRUE(m.biasCalibrated);TEST_ASSERT_TRUE(m.startupCalibrationComplete());
    TEST_ASSERT_EQUAL(Motion::COMPLETE,m.calibration);
    TEST_ASSERT_EQUAL_STRING("READY",m.startupCalibrationPhase());
    TEST_ASSERT_EQUAL_STRING("loaded_saved_bias",m.lastCalibrationResult);
    TEST_ASSERT_EQUAL_STRING("none",m.lastCalibrationFailure);
    TEST_ASSERT_EQUAL_STRING("PERSISTED",m.biasSource());
    TEST_ASSERT_FALSE(m.heightValid);TEST_ASSERT_FALSE(m.frameTimingValid);
    TEST_ASSERT_FALSE(m.velocityValid);TEST_ASSERT_FALSE(m.controlVelocity.valid);
    TEST_ASSERT_FALSE(m.controlVelocity.heightValid);TEST_ASSERT_FALSE(m.controlVelocity.gyroTimingValid);
    TEST_ASSERT_FALSE(m.controlVelocity.rotationValid);
    m.serviceStartupCalibration(20000000,false);
    TEST_ASSERT_EQUAL_UINT(0,m.calibrationAttempts);TEST_ASSERT_EQUAL_FLOAT(1.25f,m.biasX);
    Device::FlowSample sample;sample.valid=true;sample.rawX=10;sample.rawY=-20;sample.timestampUs=20000001;
    m.onFlow(sample,999,{},sample.timestampUs,true);
    TEST_ASSERT_EQUAL_FLOAT(8.75f,m.correctedX);TEST_ASSERT_EQUAL_FLOAT(-17.25f,m.correctedY);
    TEST_ASSERT_TRUE(m.controlVelocity.calibrated);TEST_ASSERT_FALSE(m.controlVelocity.valid);
    TEST_ASSERT_TRUE(m.startCalibration(21000000));
    TEST_ASSERT_EQUAL_STRING("NONE",m.biasSource());
    startupFrames(m,21000000);
    TEST_ASSERT_TRUE(m.biasCalibrated);TEST_ASSERT_EQUAL_STRING("RUNTIME_CALIBRATION",m.biasSource());
    TEST_ASSERT_EQUAL_FLOAT(1.25f,b.flow_saved_bias_x); // no implicit overwrite
  }
}
void saved_bias_invalid_fallback() {
  for(int kind=0;kind<6;++kind) {
    auto b=savedExample();
    if(kind==0)b=FlowSavedBias();
    if(kind==1)b.flow_saved_bias_x=std::numeric_limits<float>::quiet_NaN();
    if(kind==2)b.flow_saved_bias_y=std::numeric_limits<float>::infinity();
    if(kind==3)b.flow_saved_bias_x=100.01f;
    if(kind==4)b.flow_saved_bias_valid=2;
    if(kind==5)b.checksum^=1;
    if(kind!=5)b.checksum=b.digest(); // sane/range/valid checks independent of checksum
    TEST_ASSERT_FALSE(b.valid());
    for(bool enabled:{false,true}) {
      Motion m;m.beginStartupCalibration(0,enabled,&b);
      TEST_ASSERT_FALSE(m.biasCalibrated);TEST_ASSERT_FALSE(m.startupCalibrationComplete());
      startupTick(m,1500000);startupFrames(m,1500000);
      TEST_ASSERT_EQUAL(enabled,m.biasCalibrated);
    }
  }
}
static void validateSavedBias(Diagnostic::FlowBiasValidation& v,Motion& m) {
  TEST_ASSERT_TRUE(v.begin(0,3,m,false));
  for(uint32_t t=40000;t<3000000;t+=40000) {
    m.imuValid=m.imu.valid=true;m.imu.timestampUs=t;
    m.imu.gyro=VectorFloat(0,0,0);m.imu.accel=VectorFloat(0,0,Motion::GRAVITY);m.imu.euler=VectorFloat(0,0,0);
    m.measurementValid=m.frameTimingValid=true;
    m.controlVelocity.rawX=m.biasX;m.controlVelocity.rawY=m.biasY;m.controlVelocity.timestampUs=t;
    v.observe(t,m,true,false);
  }
  v.tick(3000000,false);TEST_ASSERT_EQUAL_STRING("none",v.failureReason());
}
struct BiasCommandModel {
  ModelConfig config;Motion motion;bool active=false,requested=false;
  bool isActive(int)const{return active;}bool isSwitchActive(int)const{return requested;}
};
struct BiasCommandStream {
  std::string output;
  void println(const __FlashStringHelper* s){println(reinterpret_cast<const char*>(s));}
  void println(const char* s){output+=s;output+='\n';}
};
void saved_bias_cli_guards_and_validation_epoch() {
  BiasCommandModel m;BiasCommandStream s;Diagnostic::FlowBiasValidation v;
  auto command=[&](const char* c){flowBiasCommand(m,v,s,c,nullptr);};
  command("flow_bias_store");TEST_ASSERT_FALSE(m.config.flowSavedBias.valid());
  m.motion.biasX=1.25f;m.motion.biasY=-2.75f;m.motion.biasCalibrated=true;m.motion.calibration=Motion::COMPLETE;
  command("flow_bias_store");TEST_ASSERT_FALSE(m.config.flowSavedBias.valid()); // no independent PASS
  validateSavedBias(v,m.motion);TEST_ASSERT_TRUE(v.passedFor(m.motion));
  for(int armed=0;armed<2;++armed) {
    m.active=armed==0;m.requested=armed==1;
    command("flow_bias_store");TEST_ASSERT_FALSE(m.config.flowSavedBias.valid());
  }
  m.active=m.requested=false;command("flow_bias_store");TEST_ASSERT_TRUE(m.config.flowSavedBias.valid());
  TEST_ASSERT_TRUE(s.output.find("NOT COMMITTED")!=std::string::npos);
  const auto before=m.config.flowSavedBias;
  for(int armed=0;armed<2;++armed) {
    m.active=armed==0;m.requested=armed==1;command("flow_bias_clear");
    TEST_ASSERT_EQUAL_MEMORY(&before,&m.config.flowSavedBias,sizeof(before));
  }
  m.active=m.requested=false;
  m.motion.calibration=Motion::COLLECTING;TEST_ASSERT_FALSE(v.passedFor(m.motion));
  m.motion.calibration=Motion::COMPLETE;++m.motion.calibrationAttempts;
  TEST_ASSERT_FALSE(v.passedFor(m.motion));command("flow_bias_store");
  TEST_ASSERT_EQUAL_MEMORY(&before,&m.config.flowSavedBias,sizeof(before));
  command("flow_bias_clear");TEST_ASSERT_FALSE(m.config.flowSavedBias.valid());
  TEST_ASSERT_TRUE(m.motion.biasCalibrated); // clear only saved config
  auto b=savedExample();
  TEST_ASSERT_FALSE(b.stage(101,0,true,false,true,false));
  TEST_ASSERT_FALSE(b.stage(NAN,0,true,false,true,false));
  TEST_ASSERT_FALSE(b.stage(1,2,false,false,true,false));
  TEST_ASSERT_FALSE(b.stage(1,2,true,true,true,false));
}
void saved_bias_storage_reboot_clear_and_migration() {
  MemoryEeprom e;using Store=ConfigStorage<MemoryEeprom>;Store store(e);store.begin();
  Model writer;writer.config.flowSavedBias=savedExample();writer.config.flowAutoZeroOnBoot=0;
  TEST_ASSERT_EQUAL_UINT(0,e.commits);writer.save(store);TEST_ASSERT_EQUAL_UINT(1,e.commits);
  e.begin(2048);ModelConfig loaded;TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(loaded));
  TEST_ASSERT_TRUE(loaded.flowSavedBias.valid());
  Motion m;m.beginStartupCalibration(0,loaded.flowAutoZeroOnBoot,&loaded.flowSavedBias);
  TEST_ASSERT_TRUE(m.biasCalibrated);TEST_ASSERT_EQUAL_FLOAT(1.25f,m.biasX);
  writer.config.flowSavedBias.clear(false);
  e.begin(2048);TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(loaded));TEST_ASSERT_TRUE(loaded.flowSavedBias.valid()); // unsaved clear lost
  writer.config.flowAutoZeroOnBoot=1;writer.save(store);e.begin(2048);
  TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(loaded));TEST_ASSERT_FALSE(loaded.flowSavedBias.valid());
  m.beginStartupCalibration(0,loaded.flowAutoZeroOnBoot,&loaded.flowSavedBias);startupTick(m,1500000);
  TEST_ASSERT_EQUAL(Motion::COLLECTING,m.calibration);
  for(int version:{1,10,11,12}) {
    ModelConfig old;old.output.minThrottle=1130;
    const size_t n=version==1?Store::LEGACY_SIZE:version==10?Store::V10_SIZE:version==11?Store::V11_SIZE:Store::V12_SIZE;
    memcpy(e.bytes+4,&old,n);e.bytes[0]=0xa5;e.bytes[1]=version;e.bytes[2]=n&255;e.bytes[3]=n>>8;
    loaded.flowSavedBias=savedExample();
    TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(loaded));TEST_ASSERT_FALSE(loaded.flowSavedBias.valid());
    TEST_ASSERT_EQUAL(1130,loaded.output.minThrottle);
  }
  writer.config.flowSavedBias=savedExample();writer.save(store);
  e.bytes[4+Store::V12_SIZE+4]^=1; // finite float corruption must fail checksum
  TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(loaded));TEST_ASSERT_FALSE(loaded.flowSavedBias.valid());
}
