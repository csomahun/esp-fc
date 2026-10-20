// Included after the real-controller and bounded EEPROM test fixtures.
#include "Control/HoverHeight.h"
#include "Control/HoverDiagnostics.h"
#include "Device/TofDevice.h"

struct HoverRig {
  HoverSettings c;TofFilter f;AltitudeHold a;uint32_t time=100000;
  HoverRig(){c.tofEnable=c.altEnable=1;c.kpHeight=1;c.kpVelocity=.5f;c.kiVelocity=.2f;f.state.initialized=true;sample(500);sample(500);}
  void sample(unsigned mm){time+=40000;f.sample(mm,11,time,0,0,true,c);}
  float step(float throttle=0,bool armed=true,bool rx=true,bool imu=true,bool angle=true){return a.update(c,f.state,time,throttle,armed,rx,imu,angle);}
};
void tof_range_and_status() {
  HoverRig r;TEST_ASSERT_TRUE(r.f.state.valid);TEST_ASSERT_EQUAL_FLOAT(.5f,r.f.state.distance);
  for(unsigned mm:{0u,49u,1501u,8190u}){r.sample(mm);TEST_ASSERT_FALSE(r.f.state.valid);}
  r.sample(50);TEST_ASSERT_TRUE(r.f.state.valid);r.sample(1500);TEST_ASSERT_TRUE(r.f.state.valid);
  r.f.sample(500,4,r.time+40000,0,0,true,r.c);TEST_ASSERT_FALSE(r.f.state.valid);TEST_ASSERT_EQUAL(4,r.f.state.rangeStatus);
}
void tof_tilt_and_imu() {
  HoverRig r;const float roll=.2f,pitch=-.1f;
  r.f.sample(1000,11,r.time+40000,roll,pitch,true,r.c);
  TEST_ASSERT_FLOAT_WITHIN(.000001,std::cos(roll)*std::cos(pitch),r.f.state.vertical);
  r.f.sample(1000,11,r.time+80000,-roll,-pitch,true,r.c);TEST_ASSERT_TRUE(r.f.state.valid);
  r.f.sample(1000,11,r.time+120000,.4f,0,true,r.c);TEST_ASSERT_FALSE(r.f.state.valid);
  r.f.sample(1000,11,r.time+160000,0,0,false,r.c);TEST_ASSERT_FALSE(r.f.state.valid);
  r.f.sample(1000,11,r.time+200000,NAN,0,true,r.c);TEST_ASSERT_FALSE(r.f.state.valid);
}
void tof_freshness_recovery_wrap() {
  HoverRig r;r.f.tick(r.time+149999);TEST_ASSERT_TRUE(r.f.state.valid);
  r.f.tick(r.time+150000);TEST_ASSERT_FALSE(r.f.state.valid);TEST_ASSERT_FALSE(r.f.state.velocityValid);
  r.time+=200000;r.sample(800);TEST_ASSERT_TRUE(r.f.state.valid);TEST_ASSERT_FALSE(r.f.state.velocityValid);TEST_ASSERT_EQUAL_FLOAT(.8f,r.f.state.filtered);
  r.time=UINT32_MAX-20000;r.sample(800);r.sample(800);TEST_ASSERT_TRUE(r.f.state.velocityValid);
}
void tof_filter_velocity_sign() {
  HoverRig r;r.sample(600);TEST_ASSERT_TRUE(r.f.state.filtered>.5f&&r.f.state.filtered<.6f);TEST_ASSERT_TRUE(r.f.state.velocity>0);
  for(int i=0;i<20;++i)r.sample(400);TEST_ASSERT_TRUE(r.f.state.velocity<0);TEST_ASSERT_TRUE(r.f.state.filtered>=.4f);
  r.f.sample(600,11,r.time+1000,0,0,true,r.c);TEST_ASSERT_FALSE(r.f.state.velocityValid);
}
void altitude_capture_and_directions() {
  for(float baseline:{.25f,.75f}){
    HoverRig h;TEST_ASSERT_EQUAL_FLOAT(baseline,h.step(baseline));TEST_ASSERT_TRUE(h.a.state.active);
    TEST_ASSERT_EQUAL_FLOAT(baseline,h.a.state.throttleBaseline);
    TEST_ASSERT_EQUAL_FLOAT(baseline,h.step(baseline+.01f)); // deadband holds captured base
    h.sample(450);TEST_ASSERT_TRUE(h.step(baseline)>baseline);
    h.c.altEnable=0;h.step(baseline);h.c.altEnable=1;h.sample(500);h.step(baseline);
    h.sample(600);TEST_ASSERT_TRUE(h.step(baseline)<baseline);
  }
  {HoverRig h;h.f.state.filtered=.12f;h.step(.75f);TEST_ASSERT_FALSE(h.a.state.active);
   TEST_ASSERT_EQUAL_STRING("below_activation_height",h.a.state.reason);
   h.f.state.filtered=.121f;h.step(.75f);TEST_ASSERT_TRUE(h.a.state.active);}

  HoverRig r;TEST_ASSERT_EQUAL_FLOAT(0,r.step());TEST_ASSERT_TRUE(r.a.state.active);TEST_ASSERT_EQUAL_FLOAT(.5f,r.a.state.target);
  r.sample(450);TEST_ASSERT_TRUE(r.step()>0);TEST_ASSERT_TRUE(r.a.state.error>0);
  r.c.altEnable=0;TEST_ASSERT_EQUAL_FLOAT(0,r.step());r.c.altEnable=1;r.sample(500);r.step();
  r.sample(600);TEST_ASSERT_TRUE(r.step()<0);TEST_ASSERT_TRUE(r.a.state.error<0);
}
void altitude_limit_antiwindup() {
  HoverRig r;r.c.kpVelocity=2;r.c.kiVelocity=2;r.c.maxCorrection=.02f;r.step();
  for(int i=0;i<60;++i){r.sample(150);TEST_ASSERT_TRUE(r.step()<=.02f);TEST_ASSERT_TRUE(std::fabs(r.a.state.i)<.001f);}
  TEST_ASSERT_FLOAT_WITHIN(.00001,.02,r.a.state.correction);
}
void altitude_safety_gates() {
  for(unsigned gate=0;gate<10;++gate){HoverRig r;r.step();r.sample(400);TEST_ASSERT_TRUE(r.step()>0);
    float output=0;
    switch(gate){case 0:output=r.step(0,false);break;case 1:output=r.step(0,true,false);break;
      case 2:output=r.step(0,true,true,false);break;case 3:output=r.step(0,true,true,true,false);break;
      case 4:r.f.invalidate(TofError::BUS);output=r.step();break;case 5:r.time+=150000;output=r.step();break;
      case 6:r.c.tofEnable=0;output=r.step();break;case 7:r.c.altEnable=0;output=r.step();break;
      case 8:r.f.state.filtered=NAN;output=r.step();break;case 9:r.f.state.velocity=INFINITY;output=r.step();break;}
    TEST_ASSERT_EQUAL_FLOAT(0,output);TEST_ASSERT_FALSE(r.a.state.active);TEST_ASSERT_FALSE(r.a.state.baselineValid);TEST_ASSERT_EQUAL_FLOAT(0,r.a.state.i);TEST_ASSERT_EQUAL_FLOAT(0,r.a.state.correction);
  }
}
void altitude_pilot_override_and_disabled_identity() {
  HoverRig r;r.step();r.sample(400);r.step();TEST_ASSERT_EQUAL_FLOAT(.2f,r.step(.2f));TEST_ASSERT_FALSE(r.a.state.active);
  r.sample(700);TEST_ASSERT_EQUAL_FLOAT(.4f,r.step(.4f));TEST_ASSERT_TRUE(r.a.state.recapturePending);
  for(int j=0;j<7;++j){r.sample(700);TEST_ASSERT_EQUAL_FLOAT(.4f,r.step(.4f));TEST_ASSERT_FALSE(r.a.state.active);}
  r.sample(700);TEST_ASSERT_EQUAL_FLOAT(.4f,r.step(.4f));TEST_ASSERT_TRUE(r.a.state.active);
  TEST_ASSERT_EQUAL_FLOAT(r.f.state.filtered,r.a.state.target);TEST_ASSERT_TRUE(r.a.state.target>.5f);TEST_ASSERT_EQUAL_FLOAT(.4f,r.a.state.throttleBaseline);
  r.c.altEnable=0;for(float t:{-1.f,-.9f,-.1f,0.f,.1f,.9f,1.f})TEST_ASSERT_EQUAL_FLOAT(t,r.step(t));
}
void hover_height_source_policies() {
  HoverRig r;Diagnostic::HeightSample baro(.8f,r.time,true,2);
  for(int source=0;source<4;++source){r.c.heightSource=source;
    if(source==1)TEST_ASSERT_FALSE(selectHoverHeight(r.c,r.f.state,baro,r.time).valid);
    r.sample(500);auto h=selectHoverHeight(r.c,r.f.state,baro,r.time);
    if(source==0||source==1){TEST_ASSERT_EQUAL(4,h.source);TEST_ASSERT_EQUAL_FLOAT(.5f,h.meters);}
    else if(source==2){TEST_ASSERT_EQUAL(2,h.source);TEST_ASSERT_EQUAL_FLOAT(.8f,h.meters);}else TEST_ASSERT_FALSE(h.valid);
  }
  r.c.heightSource=1;TEST_ASSERT_FALSE(selectHoverHeight(r.c,r.f.state,baro,r.time+150000).valid);
  r.c.heightSource=0;TEST_ASSERT_EQUAL(2,selectHoverHeight(r.c,r.f.state,baro,r.time+150000).source);
  Diagnostic::MotionEstimator m;m.config.heightOverride=1;m.height={.5f,r.time,true,4};
  m.heightSourcePolicy=1;TEST_ASSERT_EQUAL(4,m.selectedHeight(r.time).source);
  m.heightSourcePolicy=0;TEST_ASSERT_EQUAL(1,m.selectedHeight(r.time).source);
  m.heightSourcePolicy=3;m.config.heightOverride=0;TEST_ASSERT_FALSE(m.selectedHeight(r.time).valid);
}
void hover_settings_persistence_migration() {
  MemoryEeprom e;ConfigStorage<MemoryEeprom> store(e);store.begin();ModelConfig c;
  c.hover.tofEnable=1;c.hover.altEnable=1;c.hover.heightSource=1;c.hover.kpHeight=.8f;c.hover.kpVelocity=.2f;c.hover.kiVelocity=.1f;
  TEST_ASSERT_EQUAL(STORAGE_SAVE_SUCCESS,store.write(c));ModelConfig restored;TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(restored));
  TEST_ASSERT_EQUAL_MEMORY(&c.hover,&restored.hover,sizeof(HoverSettings));TEST_ASSERT_EQUAL(16,e.bytes[1]);
  e.bytes[1]=11;e.bytes[2]=store.V11_SIZE&255;e.bytes[3]=store.V11_SIZE>>8;
  restored.hover.minActivationHeight=.9f;restored.hover.recaptureMs=999;
  TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(restored));TEST_ASSERT_EQUAL_MEMORY(&c,&restored,store.V11_SIZE);
  TEST_ASSERT_EQUAL_FLOAT(.12f,restored.hover.minActivationHeight);TEST_ASSERT_EQUAL(300,restored.hover.recaptureMs);
  e.bytes[1]=10;e.bytes[2]=store.V10_SIZE&255;e.bytes[3]=store.V10_SIZE>>8;
  TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(restored));TEST_ASSERT_EQUAL_MEMORY(&c,&restored,store.V10_SIZE);
  TEST_ASSERT_EQUAL(0,restored.hover.altEnable);TEST_ASSERT_EQUAL(0,restored.hover.tofEnable);
  c.hover.minActivationHeight=.25f;c.hover.recaptureMs=600;store.write(c);store.load(restored);
  TEST_ASSERT_EQUAL_FLOAT(.25f,restored.hover.minActivationHeight);TEST_ASSERT_EQUAL(600,restored.hover.recaptureMs);
  c.hover.kpHeight=NAN;store.write(c);store.load(restored);TEST_ASSERT_TRUE(restored.hover.valid());TEST_ASSERT_EQUAL(0,restored.hover.altEnable);
}
void hover_setting_validation() {
  HoverSettings c;TEST_ASSERT_TRUE(c.valid());
  TEST_ASSERT_FALSE(c.set("alt_hold_recapture_ms",1.5f));TEST_ASSERT_FALSE(c.set("alt_hold_recapture_ms",5001));
  TEST_ASSERT_FALSE(c.set("alt_hold_min_activation_height_m",NAN));
  TEST_ASSERT_TRUE(c.set("alt_hold_recapture_ms",300));TEST_ASSERT_FALSE(c.set("tof_enable",.5f));TEST_ASSERT_FALSE(c.set("flow_height_source",4));
  TEST_ASSERT_TRUE(c.set("flow_height_source",1));TEST_ASSERT_FALSE(c.set("tof_max_height_m",0));TEST_ASSERT_FALSE(c.set("alt_hold_kp_height",NAN));
  TEST_ASSERT_FALSE(c.set("alt_hold_max_throttle_correction",1));TEST_ASSERT_TRUE(c.set("alt_hold_stick_deadband",.1f));
}
void hover_debug_and_status() {
  HoverRig r;r.step();r.sample(450);r.step();HoverInput in;in.config=r.c;in.tof=r.f.state;
  int16_t d[8];encodeHover(d,in,r.a.state,r.time);
  TEST_ASSERT_EQUAL(450,d[0]);TEST_ASSERT_EQUAL(500,d[3]);TEST_ASSERT_TRUE(d[4]>0);TEST_ASSERT_BITS(127,127,d[7]);
  TEST_ASSERT_EQUAL(32767,hoverLogValue(1e9));TEST_ASSERT_EQUAL(-32768,hoverLogValue(-1e9));TEST_ASSERT_EQUAL(0,hoverLogValue(NAN));
  char text[2048];formatTof(text,sizeof(text),in,r.time);TEST_ASSERT_NOT_NULL(strstr(text,"source=HC_SR04"));
  formatAlt(text,sizeof(text),r.a.state,r.time);TEST_ASSERT_NOT_NULL(strstr(text,"active=1"));
  TEST_ASSERT_EQUAL(69,DEBUG_MOTOR_ALLOCATION);TEST_ASSERT_EQUAL(70,DEBUG_FLOW_HOLD);TEST_ASSERT_EQUAL(71,DEBUG_MOTOR_OUTPUT);TEST_ASSERT_EQUAL(72,DEBUG_TOF_ALT_HOLD);
}
void hover_actual_controller_combinations() {
  for(int tof=0;tof<2;++tof)for(int alt=0;alt<2;++alt)for(int flow=0;flow<2;++flow)for(int pi=0;pi<2;++pi){
    setupModel();model.state.input[AXIS_THRUST]=0;Controller controller(model);controller.begin();Rig r;HoverRig h;
    h.c.tofEnable=tof;h.c.altEnable=alt;r.in.config.enable=flow;r.in.config.kpY=.01f;r.in.rawY=-100;
    r.in.config.velocity.mode=pi;r.in.config.velocity.kpX=r.in.config.velocity.kpY=.5f;r.in.config.heightSettings.activateMs=0;
    for(int frame=0;frame<7;++frame){r.frame();nowUs=r.now;h.time=r.now-40000;h.sample(frame<3?500:450);
      r.in.height.valid=true;r.in.height.height=.5f;r.in.height.timestampUs=nowUs;
      r.in.tofHeightSelected=tof&&pi;r.in.tofHeightValid=h.f.state.fresh(nowUs);r.in.tofHeight=h.f.state.filtered;r.in.tofTimestampUs=h.f.state.timestampUs;
      if(r.in.tofHeightSelected)r.in.height.valid=false; // no barometer baseline required for ToF PI.
      auto& v=r.in.velocity;v.valid=v.heightValid=v.timingValid=v.gyroTimingValid=true;v.timestampUs=nowUs;v.sequence=r.in.sequence;v.revision=r.in.config.revision;v.dt=.04f;v.lateral=v.longitudinal=.2f;
      HoverInput hi;hi.config=h.c;hi.tof=h.f.state;hi.publishedUs=nowUs;
      model.hoverMailbox.publish(hi);model.flowHoldInputMailbox.publish(r.in);controller.outerLoop();controller.innerLoop();
    }
    const auto& t=model.flowHoldControlTelemetry;AltState a;model.altMailbox.read(a);
    if(tof&&alt){TEST_ASSERT_TRUE(a.active);TEST_ASSERT_TRUE(model.state.output[AXIS_THRUST]>0);TEST_ASSERT_EQUAL_FLOAT(.5f,a.target);}
    else TEST_ASSERT_EQUAL_FLOAT(0,model.state.output[AXIS_THRUST]);
    if(flow){TEST_ASSERT_TRUE(t.active);TEST_ASSERT_TRUE(t.pitchActive);TEST_ASSERT_TRUE(model.state.desiredAngle.x<0);TEST_ASSERT_TRUE(model.state.desiredAngle.y<0);}
    else {TEST_ASSERT_EQUAL_FLOAT(0,model.state.desiredAngle.x);TEST_ASSERT_EQUAL_FLOAT(0,model.state.desiredAngle.y);}
  }
  // Leave the shared model's mailboxes disabled for unrelated regression cases.
  model.hoverMailbox.publish(HoverInput());
}
struct TofBus:Device::BusDevice {
  uint8_t regs[256]={};unsigned calls=0;bool fail=false,ready=true;
  BusType getType()const override{return BUS_I2C;}
  int8_t readFast(uint8_t a,uint8_t r,uint8_t n,uint8_t* d)override{return read(a,r,n,d);}
  int8_t read(uint8_t a,uint8_t r,uint8_t n,uint8_t* d)override{
    TEST_ASSERT_EQUAL(0x29,a);++calls;if(fail)return -1;
    for(unsigned i=0;i<n;++i)d[i]=regs[uint8_t(r+i)];
    if(r==0xc0)d[0]=0xee;if(r==0x83)d[0]=1;if(r==0x13)d[0]=ready?7:0;
    if(r==0x14&&n==12){memset(d,0,n);d[0]=11<<3;d[10]=1;d[11]=244;}return n;
  }
  bool write(uint8_t a,uint8_t r,uint8_t n,const uint8_t* d)override{TEST_ASSERT_EQUAL(0x29,a);++calls;if(fail)return false;for(unsigned i=0;i<n;++i)regs[uint8_t(r+i)]=d[i];return true;}
};
void tof_driver_nonblocking_and_failure() {
  TofBus bus;Device::TofDevice d;HoverSettings c;c.tofEnable=1;nowUs=100000;d.begin(&bus,c);TEST_ASSERT_TRUE(d.filter.state.initialized);
  for(unsigned i=0;i<3;++i){nowUs+=6000;unsigned before=bus.calls;TEST_ASSERT_TRUE(d.update(nowUs,c,0,0,true));TEST_ASSERT_EQUAL(before+1,bus.calls);}
  TEST_ASSERT_TRUE(d.filter.state.valid);TEST_ASSERT_EQUAL(500,d.filter.state.distanceMm);
  c.tofEnable=0;d.update(nowUs,c,0,0,true);c.tofEnable=1;nowUs+=6000;
  d.update(nowUs,c,0,0,true);TEST_ASSERT_EQUAL(1,d.filter.state.sequence);TEST_ASSERT_FALSE(d.filter.state.valid);
  for(unsigned i=0;i<3;++i){nowUs+=6000;d.update(nowUs,c,0,0,true);}TEST_ASSERT_EQUAL(2,d.filter.state.sequence);TEST_ASSERT_TRUE(d.filter.state.valid);
  bus.ready=false;nowUs+=160000;unsigned before=bus.calls;d.update(nowUs,c,0,0,true);TEST_ASSERT_EQUAL(before+1,bus.calls);TEST_ASSERT_FALSE(d.filter.state.valid);TEST_ASSERT_EQUAL(1,d.filter.state.timeoutCount);
  bus.fail=true;nowUs+=6000;d.update(nowUs,c,0,0,true);TEST_ASSERT_FALSE(d.filter.state.initialized);before=bus.calls;
  for(int i=0;i<100;++i){nowUs+=10000;d.update(nowUs,c,0,0,true);}TEST_ASSERT_EQUAL(before,bus.calls);
  Device::TofDevice off;c.tofEnable=0;off.begin(&bus,c);TEST_ASSERT_EQUAL(before,bus.calls);
}

void altitude_recapture_stability_and_wrap() {
  HoverRig r;r.step(.25f);r.step(.5f);
  for(int j=0;j<3;++j){r.sample(600);r.step(.5f);}
  r.step(.7f);TEST_ASSERT_EQUAL(0,r.a.state.recaptureElapsedMs);
  for(int j=0;j<7;++j){r.sample(600);r.step(.7f);TEST_ASSERT_FALSE(r.a.state.active);}
  r.sample(600);r.step(.7f);TEST_ASSERT_TRUE(r.a.state.active);TEST_ASSERT_EQUAL_FLOAT(.7f,r.a.state.throttleBaseline);
  // Safety gates cancel pending debounce and invalidate its old baseline.
  r.step(.4f);r.step(.4f,false);TEST_ASSERT_FALSE(r.a.state.baselineValid);TEST_ASSERT_FALSE(r.a.state.recapturePending);
  r.time=UINT32_MAX-100000;r.f.state.timestampUs=r.time;r.step(.25f);r.step(.5f);
  for(int j=0;j<8;++j){r.sample(600);r.step(.5f);}
  TEST_ASSERT_TRUE(r.a.state.active);TEST_ASSERT_EQUAL_FLOAT(.5f,r.a.state.throttleBaseline);
}
void altitude_baseline_headroom() {
  HoverRig r;r.c.maxCorrection=.3f;r.c.kpVelocity=2;r.step(.98f);
  r.sample(200);TEST_ASSERT_FLOAT_WITHIN(.00001,1,r.step(.98f));
  TEST_ASSERT_FLOAT_WITHIN(.00001,.02f,r.a.state.correction);TEST_ASSERT_EQUAL_FLOAT(0,r.a.state.i);
  r.step(.98f,false);r.sample(500);r.step(-.98f);r.sample(800);
  TEST_ASSERT_FLOAT_WITHIN(.00001,-1,r.step(-.98f));TEST_ASSERT_EQUAL_FLOAT(0,r.a.state.i);
}

void tof_grace_raw_rejection_and_strict_expiry(){
 HoverRig r;r.sample(600);r.sample(600);
 const float filtered=r.f.state.filtered,velocity=r.f.state.velocity;
 const uint32_t last=r.time;
 r.f.sample(8190,4,last+40000,0,0,true,r.c);
 TEST_ASSERT_FALSE(r.f.state.valid);TEST_ASSERT_TRUE(r.f.state.retained);
 TEST_ASSERT_EQUAL_UINT32(8190,r.f.state.distanceMm);
 TEST_ASSERT_EQUAL(TofError::RANGE_STATUS,r.f.state.error);
 TEST_ASSERT_EQUAL_FLOAT(filtered,r.f.state.filtered);TEST_ASSERT_EQUAL_FLOAT(velocity,r.f.state.velocity);
 const auto h=selectHoverHeight(r.c,r.f.state,{},last+40000);
 TEST_ASSERT_TRUE(h.valid);TEST_ASSERT_EQUAL_UINT32(last,h.timestampUs);
 TEST_ASSERT_EQUAL_FLOAT(filtered,h.meters);
 r.f.sample(8190,4,last+149999,0,0,true,r.c);
 TEST_ASSERT_TRUE(r.f.state.fresh(last+149999));
 r.f.tick(last+150000);TEST_ASSERT_FALSE(r.f.state.fresh(last+150000));
 TEST_ASSERT_FALSE(selectHoverHeight(r.c,r.f.state,{},last+150000).valid);
 TEST_ASSERT_EQUAL_UINT32(1,r.f.state.graceExpirations);
 TEST_ASSERT_EQUAL_UINT32(last,r.f.state.controlTimestampUs());
 TEST_ASSERT_EQUAL(TofError::RANGE_STATUS,r.f.state.error);
}
void tof_grace_recovery_preserves_filter(){
 HoverRig r;r.sample(600);const auto last=r.time;const float filtered=r.f.state.filtered;
 r.f.sample(8190,4,last+40000,0,0,true,r.c);
 r.f.sample(600,11,last+80000,0,0,true,r.c);
 TEST_ASSERT_TRUE(r.f.state.valid);TEST_ASSERT_FALSE(r.f.state.retained);
 TEST_ASSERT_TRUE(r.f.state.velocityValid);
 TEST_ASSERT_FLOAT_WITHIN(1e-6,filtered+(.08f/(.08f+1/(6.283185307f*r.c.lpf)))*(.6f-filtered),r.f.state.filtered);
 TEST_ASSERT_EQUAL_UINT32(last+80000,r.f.state.lastValidUs);
 r.f.sample(600,11,last+90000,NAN,0,false,r.c);
 TEST_ASSERT_FALSE(r.f.state.fresh(last+90000));
 r.f.sample(8190,4,last+100000,0,0,true,r.c);
 TEST_ASSERT_FALSE(r.f.state.retained); // a soft failure must not resurrect a hard-invalid episode

}
