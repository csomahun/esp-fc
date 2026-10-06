#include <unity.h>
#include <ArduinoFake.h>
#include "Controller.h"
#include "Output/Mixer.h"
#include "MotionStream.h"
#include "FlowHoldCapture.h"
#include <limits>
#include <string>

using namespace Espfc;
using namespace fakeit;
static uint32_t nowUs;
static Model model;
void setUp() {
  ArduinoFakeReset();
  When(Method(ArduinoFake(), micros)).AlwaysDo([] { return (unsigned long)nowUs; });
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  When(Method(ArduinoFake(), delay)).AlwaysReturn();
}
void tearDown() {}

struct Rig {
  FlowHold hold;
  FlowHoldInput in;
  FlowHoldGates gates;
  uint32_t now = 100000;
  Rig() {
    in.config.enable=1; in.config.kp=0.01f; in.rawX=-100;
    in.flowValid=in.imuValid=in.calibrated=true;
    gates.armed=gates.angleMode=gates.receiver=gates.throttle=gates.attitude=true;
    frame(); frame(); frame();
  }
  float tick() { in.publishedUs=in.imuUs=now; return hold.update(in,gates,now).roll; }
  float frame(uint32_t dt=40000) { now+=dt; in.flowUs=now; ++in.sequence; return tick(); }
};
void disabled() { Rig r; r.in.config.enable=0; TEST_ASSERT_EQUAL_FLOAT(0,r.tick()); }
void invalid_flow() { Rig r; r.in.flowValid=false; TEST_ASSERT_EQUAL_FLOAT(0,r.tick()); }
void stale_flow() { Rig r; r.now+=120000; TEST_ASSERT_EQUAL_FLOAT(0,r.tick()); }
void disarmed() { Rig r; r.gates.armed=false; TEST_ASSERT_EQUAL_FLOAT(0,r.tick()); }
void pilot_override() {
  Rig r; r.gates.pilotRoll=0.051f; TEST_ASSERT_EQUAL_FLOAT(0,r.tick());
  r.gates.pilotRoll=0; TEST_ASSERT_EQUAL_FLOAT(0,r.tick());
  TEST_ASSERT_EQUAL_FLOAT(0,r.frame()); TEST_ASSERT_TRUE(r.frame() < 0.f);
}
void active_centered() { Rig r; TEST_ASSERT_TRUE(r.hold.telemetry.active); TEST_ASSERT_TRUE(r.tick() < 0.f); }
void zero_corrected() { Rig r; r.in.biasX=r.in.rawX; r.tick(); r.frame(); TEST_ASSERT_EQUAL_FLOAT(0,r.frame()); }
void right_drift_left_roll() { Rig r; TEST_ASSERT_TRUE(r.tick() < 0.f); }
void left_drift_right_roll() { Rig r; r.in.rawX=100; for(int i=0;i<20;++i) r.frame(); TEST_ASSERT_TRUE(r.tick() > 0.f); }
void clamp() { Rig r; r.in.rawX=-32000; TEST_ASSERT_EQUAL_FLOAT(-1,r.frame()); r.in.rawX=32000; for(int i=0;i<20;++i)r.frame(); TEST_ASSERT_EQUAL_FLOAT(1,r.tick()); }
void clean_enable() {
  Rig r; r.in.config.set("flow_hold_enable",0); r.tick();
  r.in.config.set("flow_hold_enable",1); TEST_ASSERT_EQUAL_FLOAT(0,r.tick());
  TEST_ASSERT_EQUAL_FLOAT(0,r.tick()); TEST_ASSERT_EQUAL_FLOAT(0,r.frame());
  TEST_ASSERT_FLOAT_WITHIN(0.00001f,-0.429870f,r.frame());
}
void disable_clears() { Rig r; TEST_ASSERT_TRUE(r.tick() < 0.f); r.in.config.set("flow_hold_enable",0); TEST_ASSERT_EQUAL_FLOAT(0,r.tick()); TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.filteredX); }
void actual_dt() {
  Rig r; r.in.config.set("flow_hold_kp_x",0.01f); r.tick(); r.frame();
  const float dt=0.08f, alpha=dt/(dt+1.f/(2.f*3.141592653589793f*3.f));
  TEST_ASSERT_FLOAT_WITHIN(0.000001f,-alpha,r.frame(80000));
  const float before=r.tick(); r.now+=1000; TEST_ASSERT_EQUAL_FLOAT(before,r.tick());
}
void additional_gates() {
  { Rig r; r.in.imuValid=false; TEST_ASSERT_EQUAL_FLOAT(0,r.tick()); }
  { Rig r; r.gates.attitude=false; TEST_ASSERT_EQUAL_FLOAT(0,r.tick()); }
  { Rig r; r.gates.angleMode=false; TEST_ASSERT_EQUAL_FLOAT(0,r.tick()); }
  { Rig r; r.gates.receiver=false; TEST_ASSERT_EQUAL_FLOAT(0,r.tick()); }
  { Rig r; r.gates.throttle=false; TEST_ASSERT_EQUAL_FLOAT(0,r.tick()); }
  { Rig r; r.in.calibrated=false; TEST_ASSERT_EQUAL_FLOAT(0,r.tick()); }
  { Rig r; TEST_ASSERT_EQUAL_FLOAT(0,r.hold.update(r.in,r.gates,r.now+50000).roll); }
  { Rig r; r.in.imuUs=r.now-50000; TEST_ASSERT_EQUAL_FLOAT(0,r.hold.update(r.in,r.gates,r.now).roll); }
}
void deadband() { Rig r; r.in.config.set("flow_hold_deadband_x",5); r.in.rawX=4; r.tick(); r.frame(); TEST_ASSERT_EQUAL_FLOAT(0,r.frame()); r.in.rawX=-10; r.frame(); TEST_ASSERT_EQUAL_FLOAT(-5,r.hold.telemetry.deadbandedX); }
void limits() {
  FlowHoldConfig c; TEST_ASSERT_FALSE(c.set("flow_hold_enable",2)); TEST_ASSERT_FALSE(c.set("flow_hold_max_roll_deg",5.01f));
  TEST_ASSERT_FALSE(c.set("flow_hold_kp_x",-1)); TEST_ASSERT_FALSE(c.set("flow_hold_lpf_hz",0));
  TEST_ASSERT_FALSE(c.set("flow_hold_stick_deadband",1)); TEST_ASSERT_FALSE(c.set("flow_hold_sample_timeout_ms",151));
  TEST_ASSERT_FALSE(c.set("flow_hold_kp_x",std::numeric_limits<float>::quiet_NaN()));
  TEST_ASSERT_TRUE(c.set("flow_hold_max_roll_deg",5)); TEST_ASSERT_EQUAL_FLOAT(5,c.maxRoll);
}
void rollover() { Rig r; r.now=0xffff0000u; r.in.config.set("flow_hold_enable",1); r.in.flowUs=r.now; r.tick(); r.frame(); TEST_ASSERT_TRUE(r.frame() < 0.f); r.now+=120000; TEST_ASSERT_EQUAL_FLOAT(0,r.tick()); }

static void setupModel() {
  model.initialize(); nowUs=100000;
  model.state.modeMask=(1<<MODE_ANGLE)|(1<<MODE_ARMED);
  model.state.inputChannelsValid=true; model.state.inputUs[AXIS_THRUST]=1500;
  model.state.loopTimer.rate=1000;
  model.config.tpaScale=0;
  for(unsigned i=0;i<3;++i) {
    model.state.outerPid[i].rate=model.state.innerPid[i].rate=1000;
    model.state.outerPid[i].Kp=2; model.state.innerPid[i].Kp=0.2f;
    model.state.outerPid[i].Ki=0.3f; model.state.innerPid[i].Ki=0.02f;
    model.state.outerPid[i].begin(); model.state.innerPid[i].begin();
  }
}
void disabled_original_pid_and_mixer_inputs() {
  setupModel(); FlowHoldInput in; model.flowHoldInputMailbox.publish(in);
  Controller c(model); c.begin();
  Control::Pid outer[3],inner[3];
  for(unsigned i=0;i<3;++i) { outer[i]=model.state.outerPid[i]; inner[i]=model.state.innerPid[i]; }
  for(int step=0;step<30;++step) {
    model.state.input[0]=0.1f+0.001f*step; model.state.input[1]=-0.2f;
    model.state.input[2]=0.3f; model.state.input[3]=0.1f;
    const float roll=model.state.input[0]*radians(model.config.angleLimit);
    const float pitch=model.state.input[1]*radians(model.config.angleLimit);
    float rates[3]={outer[0].update(roll,model.state.angle[0]),outer[1].update(pitch,model.state.angle[1]),c.calculateSetpointRate(2,model.state.input[2])};
    inner[0].fScale=inner[1].fScale=0;
    float expected[3]; for(unsigned i=0;i<3;++i) expected[i]=inner[i].update(rates[i],model.state.gyro[i]);
    c.outerLoop(); c.innerLoop();
    TEST_ASSERT_EQUAL_FLOAT(roll,model.state.desiredAngle[0]);
    for(unsigned i=0;i<3;++i) TEST_ASSERT_EQUAL_FLOAT(expected[i],model.state.output[i]);
    TEST_ASSERT_EQUAL_FLOAT(0.1f,model.state.output[3]);
  }
}
void integration_offset_and_live_override() {
  setupModel(); Controller c(model); c.begin(); Rig r;
  for(int i=0;i<3;++i) { r.frame(); nowUs=r.now; model.flowHoldInputMailbox.publish(r.in); c.outerLoop(); }
  FlowHoldTelemetry t; model.flowHoldTelemetryMailbox.read(t);
  TEST_ASSERT_TRUE(t.active); TEST_ASSERT_TRUE(model.state.desiredAngle[0] < 0.f);
  TEST_ASSERT_FLOAT_WITHIN(0.000001f,radians(t.correction),model.state.desiredAngle[0]);
  TEST_ASSERT_EQUAL_FLOAT(0,model.state.desiredAngle[1]);
  model.state.input[0]=0.1f; c.outerLoop(); model.flowHoldTelemetryMailbox.read(t);
  TEST_ASSERT_EQUAL_FLOAT(0,t.correction); TEST_ASSERT_EQUAL_STRING("pilot_override",t.reason);
  TEST_ASSERT_EQUAL_FLOAT(0.1f*radians(model.config.angleLimit),model.state.desiredAngle[0]);
}
void disabled_mixer_outputs_match_legacy() {
  setupModel(); FlowHoldInput in; model.flowHoldInputMailbox.publish(in);
  Controller c(model); c.begin(); Output::Mixer mixer(model);
  auto config=Output::Mixers::getMixer(FC_MIXER_QUADX,model.state.customMixer);
  model.state.input[0]=0.02f; model.state.input[1]=-0.01f; model.state.input[3]=0.2f;
  auto rollPid=model.state.outerPid[0], pitchPid=model.state.outerPid[1];
  float rates[3]={rollPid.update(model.state.input[0]*radians(model.config.angleLimit),0),pitchPid.update(model.state.input[1]*radians(model.config.angleLimit),0),0};
  float legacy[4];
  for(unsigned i=0;i<3;++i) { auto pid=model.state.innerPid[i]; if(i<2)pid.fScale=0; legacy[i]=pid.update(rates[i],0); }
  legacy[3]=model.state.input[3];
  c.outerLoop(); c.innerLoop();
  float actual[OUTPUT_CHANNELS], expected[OUTPUT_CHANNELS];
  mixer.updateMixer(config,actual);
  for(unsigned i=0;i<4;++i)model.state.output[i]=legacy[i];
  mixer.updateMixer(config,expected);
  for(unsigned i=0;i<OUTPUT_CHANNELS;++i)TEST_ASSERT_EQUAL_FLOAT(expected[i],actual[i]);
  model.state.minThrottle=1070; model.state.maxThrottle=2000;
  mixer.writeOutput(config,actual);
  int16_t motorCommands[OUTPUT_CHANNELS];
  for(unsigned i=0;i<OUTPUT_CHANNELS;++i)motorCommands[i]=model.state.outputUs[i];
  mixer.writeOutput(config,expected);
  TEST_ASSERT_EQUAL_INT16_ARRAY(motorCommands,model.state.outputUs,OUTPUT_CHANNELS);
}
struct Port { std::string text; int availableForWrite(){return 64;} size_t write(const uint8_t* p,size_t n){text.append((const char*)p,n);return n;} };
void timed_stream() {
  Diagnostic::MotionStream s; Diagnostic::MotionEstimator m; Device::FlowState f; Rig r; Port p;
  TEST_ASSERT_TRUE(s.startHold(100000,1)); TEST_ASSERT_TRUE(s.schedule(100000,100,m,f,&r.hold.telemetry));
  while(s.pending())s.pump(p);
  TEST_ASSERT_NOT_EQUAL(std::string::npos,p.text.find("FLOWHOLD"));
  TEST_ASSERT_FALSE(s.schedule(299999,299,m,f,&r.hold.telemetry));
  TEST_ASSERT_TRUE(s.schedule(300000,300,m,f,&r.hold.telemetry));
  while(s.pending())s.pump(p);
  s.tick(1100000); while(s.pending())s.pump(p);
  TEST_ASSERT_FALSE(s.enabled()); TEST_ASSERT_NOT_EQUAL(std::string::npos,p.text.find("FLOW hold stream AUTO STOP, duration=1 s"));
  TEST_ASSERT_TRUE(r.hold.telemetry.active);
}
static void twoAxis(Rig& r, float x=100, float y=50) {
  r.in.rawX=x; r.in.rawY=y;
  TEST_ASSERT_TRUE(r.in.config.set("flow_hold_kp_y",0.01f));
  r.tick(); r.frame(); r.frame();
}
void y_positive_negative_and_bias() {
  Rig r; twoAxis(r,0,100);
  TEST_ASSERT_TRUE(r.hold.telemetry.pitchActive);
  TEST_ASSERT_TRUE(r.hold.telemetry.pitchCorrection>0);
  TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.correction);
  r.in.rawY=-100; for(int i=0;i<20;++i)r.frame();
  TEST_ASSERT_TRUE(r.hold.telemetry.pitchCorrection<0);
  r.in.biasY=-100; r.tick(); r.frame(); r.frame();
  TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.pitchCorrection);
}
void swap_and_all_inversions() {
  for(int swap=0;swap<2;++swap)for(int ix=0;ix<2;++ix)for(int iy=0;iy<2;++iy) {
    Rig r;
    r.in.config.set("flow_hold_swap_xy",swap);
    r.in.config.set("flow_hold_invert_x",ix);
    r.in.config.set("flow_hold_invert_y",iy);
    twoAxis(r,100,50);
    const auto& t=r.hold.telemetry;
    const float x=ix ? -100.f:100.f, y=iy ? -50.f:50.f;
    TEST_ASSERT_EQUAL_FLOAT(swap ? y:x,t.mappedLateral);
    TEST_ASSERT_EQUAL_FLOAT(swap ? x:y,t.mappedLongitudinal);
    TEST_ASSERT_TRUE(t.correction*t.mappedLateral>0);
    TEST_ASSERT_TRUE(t.pitchCorrection*t.mappedLongitudinal>0);
    TEST_ASSERT_EQUAL_FLOAT(100,t.correctedX); TEST_ASSERT_EQUAL_FLOAT(50,t.correctedY);
  }
}
void axis_gains_follow_swap() {
  Rig r; r.in.config.set("flow_hold_swap_xy",1);
  r.in.rawX=100; r.in.rawY=100;
  r.tick(); r.frame(); r.frame();
  TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.correction); // Y gain defaults zero.
  TEST_ASSERT_TRUE(r.hold.telemetry.pitchCorrection>0); // X gain follows X to pitch.
}
void destination_clamps_with_swap() {
  for(int swap=0;swap<2;++swap)for(int sign=-1;sign<=1;sign+=2) {
    Rig r; r.in.config.set("flow_hold_swap_xy",swap);
    r.in.config.set("flow_hold_max_roll_deg",0.2f);
    r.in.config.set("flow_hold_max_pitch_deg",0.7f);
    twoAxis(r,sign*32000,sign*32000);
    TEST_ASSERT_EQUAL_FLOAT(sign*0.2f,r.hold.telemetry.correction);
    TEST_ASSERT_EQUAL_FLOAT(sign*0.7f,r.hold.telemetry.pitchCorrection);
  }
}
void independent_stick_override_with_swap() {
  for(int swap=0;swap<2;++swap) {
    Rig r; r.in.config.set("flow_hold_swap_xy",swap); twoAxis(r);
    const float pitch=r.hold.telemetry.pitchCorrection;
    r.gates.pilotRoll=0.06f; r.tick();
    TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.correction);
    TEST_ASSERT_EQUAL_FLOAT(pitch,r.hold.telemetry.pitchCorrection);
    TEST_ASSERT_TRUE(r.hold.telemetry.pitchActive);
    r.gates.pilotRoll=0; r.tick(); TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.correction);
    r.frame(); TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.correction);
    r.frame(); const float roll=r.hold.telemetry.correction; TEST_ASSERT_TRUE(roll>0);
    r.gates.pilotPitch=-0.06f; r.tick();
    TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.pitchCorrection);
    TEST_ASSERT_EQUAL_FLOAT(roll,r.hold.telemetry.correction);
    TEST_ASSERT_TRUE(r.hold.telemetry.active);
    r.gates.pilotPitch=0; r.tick(); TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.pitchCorrection);
    r.frame(); TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.pitchCorrection);
    r.frame(); TEST_ASSERT_TRUE(r.hold.telemetry.pitchCorrection>0);
  }
}
void both_axes_fail_closed() {
  for(int gate=0;gate<10;++gate) {
    Rig r; twoAxis(r);
    switch(gate) {
      case 0: r.in.config.enable=0; break;
      case 1: r.in.flowValid=false; break;
      case 2: r.now+=120000; break;
      case 3: r.gates.armed=false; break;
      case 4: r.gates.angleMode=false; break;
      case 5: r.gates.receiver=false; break;
      case 6: r.gates.throttle=false; break;
      case 7: r.in.imuValid=false; break;
      case 8: r.in.calibrated=false; break;
      case 9: r.in.rawY=std::numeric_limits<float>::quiet_NaN(); break;
    }
    r.tick(); TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.correction);
    TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.pitchCorrection);
    TEST_ASSERT_FALSE(r.hold.telemetry.active); TEST_ASSERT_FALSE(r.hold.telemetry.pitchActive);
  }
}
void independent_filter_dt_and_deadband() {
  Rig r; r.in.config.set("flow_hold_lpf_hz_x",2); r.in.config.set("flow_hold_lpf_hz_y",5);
  r.in.config.set("flow_hold_deadband_y",10); r.in.config.set("flow_hold_kp_y",0.01f);
  r.in.rawX=50; r.in.rawY=-60; r.tick(); r.frame(); r.frame(80000);
  const float ax=0.08f/(0.08f+1.f/(2.f*3.141592653589793f*2.f));
  const float ay=0.08f/(0.08f+1.f/(2.f*3.141592653589793f*5.f));
  TEST_ASSERT_FLOAT_WITHIN(0.00001f,50*ax,r.hold.telemetry.filteredX);
  TEST_ASSERT_FLOAT_WITHIN(0.00001f,-50*ay,r.hold.telemetry.filteredY);
  TEST_ASSERT_EQUAL_FLOAT(-50,r.hold.telemetry.deadbandedY);
  const float before=r.hold.telemetry.filteredY; r.tick(); TEST_ASSERT_EQUAL_FLOAT(before,r.hold.telemetry.filteredY);
}
void mapping_change_clears_both_axes() {
  Rig r; twoAxis(r); r.in.config.set("flow_hold_swap_xy",1); r.tick();
  TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.correction); TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.pitchCorrection);
  r.frame(); TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.pitchCorrection);
  r.frame(); TEST_ASSERT_TRUE(r.hold.telemetry.pitchActive);
}
void preview_disarmed_disabled_and_no_state_transfer() {
  Rig r; twoAxis(r,-100,100);
  r.gates.armed=false; r.gates.receiver=false; r.gates.throttle=false; r.gates.angleMode=false;
  r.in.config.set("flow_hold_enable",0); r.tick(); r.frame(); r.frame();
  TEST_ASSERT_TRUE(r.hold.telemetry.previewValid);
  TEST_ASSERT_TRUE(r.hold.telemetry.previewRoll<0); TEST_ASSERT_TRUE(r.hold.telemetry.previewPitch>0);
  TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.correction); TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.pitchCorrection);
  r.gates.armed=r.gates.receiver=r.gates.throttle=r.gates.angleMode=true;
  r.in.config.set("flow_hold_enable",1); r.tick();
  TEST_ASSERT_FALSE(r.hold.telemetry.previewValid);
  TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.previewRoll); TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.previewPitch);
  TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.correction); TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.pitchCorrection);
  r.frame(); TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.pitchCorrection);
  r.frame(); TEST_ASSERT_TRUE(r.hold.telemetry.pitchActive);
}
void preview_rejects_bad_sensors() {
  for(int gate=0;gate<4;++gate) {
    Rig r; twoAxis(r); r.gates.armed=false; r.tick(); r.frame(); r.frame();
    TEST_ASSERT_TRUE(r.hold.telemetry.previewValid);
    if(gate==0)r.in.flowValid=false;
    if(gate==1)r.in.calibrated=false;
    if(gate==2)r.in.imuValid=false;
    if(gate==3)r.now+=120000;
    r.tick(); TEST_ASSERT_FALSE(r.hold.telemetry.previewValid);
    TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.previewRoll); TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.previewPitch);
  }
}
void two_axis_controller_injection_and_preview_isolation() {
  setupModel(); Controller c(model); c.begin(); Rig r; twoAxis(r,-100,100);
  for(int i=0;i<3;++i) { r.frame(); nowUs=r.now; model.flowHoldInputMailbox.publish(r.in); c.outerLoop(); }
  FlowHoldTelemetry t; model.flowHoldTelemetryMailbox.read(t);
  TEST_ASSERT_FLOAT_WITHIN(0.000001f,radians(t.correction),model.state.desiredAngle.x);
  TEST_ASSERT_FLOAT_WITHIN(0.000001f,radians(t.pitchCorrection),model.state.desiredAngle.y);
  TEST_ASSERT_TRUE(model.state.desiredAngle.y>0);
  model.state.input[1]=0.2f; c.outerLoop(); model.flowHoldTelemetryMailbox.read(t);
  TEST_ASSERT_TRUE(t.active); TEST_ASSERT_EQUAL_FLOAT(0,t.pitchCorrection);
  TEST_ASSERT_EQUAL_FLOAT(0.2f*radians(model.config.angleLimit),model.state.desiredAngle.y);
  model.state.modeMask=(1<<MODE_ANGLE); model.state.input[1]=0;
  for(int i=0;i<3;++i) { r.frame(); nowUs=r.now; model.flowHoldInputMailbox.publish(r.in); c.outerLoop(); }
  model.flowHoldTelemetryMailbox.read(t); TEST_ASSERT_TRUE(t.previewValid);
  TEST_ASSERT_EQUAL_FLOAT(0,model.state.desiredAngle.x); TEST_ASSERT_EQUAL_FLOAT(0,model.state.desiredAngle.y);
  c.innerLoop(); Output::Mixer mixer(model);
  auto config=Output::Mixers::getMixer(FC_MIXER_QUADX,model.state.customMixer);
  for(unsigned i=0;i<OUTPUT_CHANNELS;++i)model.state.outputDisarmed[i]=1000;
  float outputs[OUTPUT_CHANNELS]; mixer.updateMixer(config,outputs); mixer.writeOutput(config,outputs);
  for(unsigned i=0;i<4;++i)TEST_ASSERT_EQUAL_INT16(1000,model.state.outputUs[i]);
}
void two_axis_real_pid_mixer_motor_directions() {
  for(int axis=0;axis<2;++axis)for(int sign=-1;sign<=1;sign+=2) {
    setupModel(); Controller c(model); c.begin(); Rig r;
    twoAxis(r,axis==0 ? sign*100:0,axis==1 ? sign*100:0);
    for(int i=0;i<3;++i) { r.frame(); nowUs=r.now; model.flowHoldInputMailbox.publish(r.in); c.outerLoop(); }
    c.innerLoop(); Output::Mixer mixer(model);
    auto config=Output::Mixers::getMixer(FC_MIXER_QUADX,model.state.customMixer);
    float outputs[OUTPUT_CHANNELS]; mixer.updateMixer(config,outputs);
    const int rollCoefficients[4]={-1,-1,1,1}, pitchCoefficients[4]={1,-1,1,-1};
    for(unsigned i=0;i<4;++i)TEST_ASSERT_TRUE(outputs[i]*sign*(axis==0 ? rollCoefficients[i]:pitchCoefficients[i])>0);
  }
}
void v2_setting_validation_and_defaults() {
  FlowHoldConfig c;
  TEST_ASSERT_EQUAL(0,c.enable); TEST_ASSERT_EQUAL_FLOAT(0,c.kpY);
  TEST_ASSERT_EQUAL(0,c.swapXY); TEST_ASSERT_EQUAL(0,c.invertX); TEST_ASSERT_EQUAL(0,c.invertY);
  TEST_ASSERT_FALSE(c.set("flow_hold_swap_xy",2)); TEST_ASSERT_FALSE(c.set("flow_hold_invert_x",-1));
  TEST_ASSERT_FALSE(c.set("flow_hold_invert_y",0.5f)); TEST_ASSERT_FALSE(c.set("flow_hold_kp_y",-1));
  TEST_ASSERT_FALSE(c.set("flow_hold_max_pitch_deg",5.1f)); TEST_ASSERT_FALSE(c.set("flow_hold_lpf_hz_y",0));
  TEST_ASSERT_FALSE(c.set("flow_hold_deadband_y",-1));
  TEST_ASSERT_TRUE(c.set("flow_hold_lpf_hz",4)); TEST_ASSERT_EQUAL_FLOAT(4,c.lpfHz);
  TEST_ASSERT_TRUE(c.set("flow_hold_lpf_hz_x",2)); TEST_ASSERT_EQUAL_FLOAT(2,c.lpfHz);
}
void v2_debug_fields_fit_and_stream() {
  Rig r; twoAxis(r); r.gates.armed=false; r.tick(); r.frame(); r.frame();
  char row[2048]; const int length=r.hold.telemetry.format(row,sizeof(row),r.now);
  TEST_ASSERT_TRUE(length>0 && size_t(length)<sizeof(row)); TEST_ASSERT_EQUAL_CHAR('\n',row[length-1]);
  for(const char * field:{"raw_y=","bias_x=","bias_y=","filtered_y=","pitch_correction_deg=","roll_active=","pitch_active=","mapped_lateral=","mapped_longitudinal=","roll_stick_centered=","pitch_stick_centered=","preview_roll_deg=","preview_pitch_deg="})
    TEST_ASSERT_NOT_NULL(strstr(row,field));
  Diagnostic::MotionStream s; Diagnostic::MotionEstimator m; Device::FlowState f; Port port;
  s.startHold(r.now,1); TEST_ASSERT_TRUE(s.schedule(r.now,r.now/1000,m,f,&r.hold.telemetry));
  while(s.pending())s.pump(port);
  TEST_ASSERT_EQUAL_STRING(row,port.text.c_str());
}
using Capture = Espfc::Diagnostic::FlowHoldCapture;
static FlowHoldTelemetry captureTelemetry(uint32_t ms) {
  FlowHoldTelemetry t;
  t.timestampUs=ms*1000u; t.rawX=10; t.rawY=-20; t.biasX=1; t.biasY=2;
  t.correctedX=9; t.correctedY=-22; t.filteredX=3; t.filteredY=-4;
  t.mappedLateral=-22; t.mappedLongitudinal=-9;
  t.previewRoll=-0.2f; t.previewPitch=-0.1f;
  t.flowValid=t.previewValid=true; t.flowAgeMs=5;
  t.swapXY=1; t.invertX=1; return t;
}
void capture_start_disarmed_and_invalid_duration() {
  Capture c;
  TEST_ASSERT_FALSE(c.start(0,3,true)); TEST_ASSERT_FALSE(c.busy());
  TEST_ASSERT_FALSE(c.start(0,0,false)); TEST_ASSERT_FALSE(c.start(0,11,false));
  TEST_ASSERT_TRUE(c.start(1000,3,false));
  TEST_ASSERT_FALSE(c.start(2000,1,false)); // Preserve existing window.
  char row[768]; TEST_ASSERT_FALSE(c.nextRow(row,sizeof(row)));
  c.status(row,sizeof(row),2000); TEST_ASSERT_NOT_NULL(strstr(row,"remaining_ms=2000"));
}
void capture_rate_capacity_finish_and_frozen_rows() {
  Capture c; TEST_ASSERT_TRUE(c.start(1000,10,false));
  for(uint32_t ms=1000;ms<11000;++ms) {
    auto t=captureTelemetry(ms); c.tick(ms,ms*1000,false,t,120);
    char row[768]; TEST_ASSERT_FALSE(c.nextRow(row,sizeof(row))); // Silent until finish.
  }
  TEST_ASSERT_EQUAL_UINT(100,c.count());
  TEST_ASSERT_EQUAL_UINT32(1000,c.sample(0).timestampMs);
  TEST_ASSERT_EQUAL_UINT32(10900,c.sample(99).timestampMs);
  c.tick(11000,11000000,false,captureTelemetry(11000),120);
  TEST_ASSERT_EQUAL(Capture::DUMPING,c.state()); TEST_ASSERT_FALSE(c.start(11000,1,false));
  c.tick(12000,12000000,false,captureTelemetry(12000),120);
  TEST_ASSERT_EQUAL_UINT32(10900,c.sample(99).timestampMs);
  char row[768]; unsigned rows=0; while(c.nextRow(row,sizeof(row)))++rows;
  TEST_ASSERT_EQUAL_UINT(101,rows); TEST_ASSERT_NOT_NULL(strstr(row,"COMPLETE, samples=100"));
  TEST_ASSERT_EQUAL(Capture::COMPLETE,c.state()); TEST_ASSERT_TRUE(c.start(13000,1,false));
}
void capture_cancel_and_restart() {
  Capture c; c.start(0,3,false); c.tick(0,0,false,captureTelemetry(0),120);
  c.cancel(); TEST_ASSERT_EQUAL_UINT(0,c.count()); TEST_ASSERT_EQUAL(Capture::CANCELLED,c.state());
  c.tick(4000,4000000,false,captureTelemetry(4000),120);
  char row[768]; TEST_ASSERT_FALSE(c.nextRow(row,sizeof(row)));
  TEST_ASSERT_TRUE(c.start(5000,1,false)); c.tick(6000,6000000,false,captureTelemetry(6000),120);
  TEST_ASSERT_EQUAL(Capture::DUMPING,c.state()); c.cancel(); TEST_ASSERT_FALSE(c.nextRow(row,sizeof(row)));
}
void capture_abort_if_armed_during_record_or_dump() {
  for(int dumping=0;dumping<2;++dumping) {
    Capture c; c.start(0,1,false); c.tick(0,0,false,captureTelemetry(0),120);
    if(dumping)c.tick(1000,1000000,false,captureTelemetry(1000),120);
    c.tick(1100,1100000,true,captureTelemetry(1100),120);
    TEST_ASSERT_EQUAL(Capture::ABORTED_ARMED,c.state()); TEST_ASSERT_EQUAL_UINT(0,c.count());
    char row[768]; TEST_ASSERT_FALSE(c.nextRow(row,sizeof(row)));
  }
}
void capture_fields_and_telemetry_unchanged() {
  Capture c; auto t=captureTelemetry(1000); const auto before=t;
  c.start(1000,1,false); c.tick(1000,1000000,false,t,120);
  const auto& s=c.sample(0);
  TEST_ASSERT_EQUAL_FLOAT(t.rawX,s.rawX); TEST_ASSERT_EQUAL_FLOAT(t.rawY,s.rawY);
  TEST_ASSERT_EQUAL_FLOAT(t.biasY,s.biasY); TEST_ASSERT_EQUAL_FLOAT(t.correctedY,s.correctedY);
  TEST_ASSERT_EQUAL_FLOAT(t.filteredY,s.filteredY); TEST_ASSERT_EQUAL_FLOAT(t.mappedLateral,s.lateral);
  TEST_ASSERT_EQUAL_FLOAT(t.previewPitch,s.previewPitch); TEST_ASSERT_TRUE(s.previewValid);
  TEST_ASSERT_EQUAL_MEMORY(&before,&t,sizeof(t));
  c.tick(2000,2000000,false,t,120); char row[768]; TEST_ASSERT_TRUE(c.nextRow(row,sizeof(row)));
  for(const char* key:{"timestamp_ms=1000","raw_x=10","raw_y=-20","bias_x=1","bias_y=2","corrected_x=9","corrected_y=-22","filtered_x=3","filtered_y=-4","mapped_lateral=-22","mapped_longitudinal=-9","preview_roll_deg=","preview_pitch_deg=","flow_valid=1","flow_age_ms=5","flow_hold_swap_xy=1","flow_hold_invert_x=1","flow_hold_invert_y=0"})
    TEST_ASSERT_NOT_NULL(strstr(row,key));
  TEST_ASSERT_EQUAL_CHAR('\n',row[strlen(row)-1]);
}
void capture_stale_snapshot_marked_invalid() {
  Capture c; c.start(1000,1,false); auto t=captureTelemetry(900);
  c.tick(1000,1000000,false,t,120);
  TEST_ASSERT_FALSE(c.sample(0).valid); TEST_ASSERT_FALSE(c.sample(0).previewValid);
  TEST_ASSERT_EQUAL_UINT32(100,c.sample(0).snapshotAgeMs); TEST_ASSERT_EQUAL_UINT32(105,c.sample(0).flowAgeMs);
}
void capture_clock_wrap_and_no_catchup() {
  Capture c; const uint32_t start=0xffffff00u; c.start(start,1,false);
  c.tick(start,start*1000u,false,captureTelemetry(start),120);
  const uint32_t later=start+500u; c.tick(later,later*1000u,false,captureTelemetry(later),120);
  TEST_ASSERT_EQUAL_UINT(2,c.count()); // Missed samples are never fabricated.
  c.tick(start+1000u,(start+1000u)*1000u,false,captureTelemetry(start+1000u),120);
  TEST_ASSERT_EQUAL(Capture::DUMPING,c.state());
}
struct MemoryEeprom {
  uint8_t bytes[2048], saved[2048]; unsigned commits=0;
  MemoryEeprom() { memset(saved,0xff,sizeof(saved)); begin(2048); }
  bool begin(size_t size) { TEST_ASSERT_EQUAL_UINT(2048,size); memcpy(bytes,saved,sizeof(bytes)); return true; }
  uint8_t read(unsigned i) { TEST_ASSERT_LESS_THAN_UINT(2048,i); return bytes[i]; }
  void write(unsigned i,uint8_t v) { TEST_ASSERT_LESS_THAN_UINT(2048,i); bytes[i]=v; }
  bool commit() { memcpy(saved,bytes,sizeof(bytes)); ++commits; return true; }
};
static void testedSettings(FlowHoldConfig& c) {
  const char* names[]={"flow_hold_enable","flow_hold_kp_x","flow_hold_kp_y","flow_hold_deadband_x","flow_hold_deadband_y","flow_hold_lpf_hz_x","flow_hold_lpf_hz_y","flow_hold_max_roll_deg","flow_hold_max_pitch_deg","flow_hold_swap_xy","flow_hold_invert_x","flow_hold_invert_y","flow_hold_stick_deadband","flow_hold_sample_timeout_ms"};
  const float values[]={1,0.005f,0.005f,50,75,3,3,1,1,0,0,1,0.05f,120};
  for(unsigned i=0;i<14;++i)TEST_ASSERT_TRUE(c.set(names[i],values[i]));
}
void persistent_settings_save_power_cycle_restore() {
  Model writer; testedSettings(writer.flowHoldConfig);
  writer.motion.biasX=123; writer.motion.biasY=-456; writer.motion.biasCalibrated=true;
  const auto expected=static_cast<const FlowHoldSettings&>(writer.flowHoldConfig);
  MemoryEeprom eeprom; ConfigStorage<MemoryEeprom> store(eeprom); store.begin();
  writer.save(store); TEST_ASSERT_EQUAL_UINT(1,eeprom.commits);
  TEST_ASSERT_EQUAL_HEX8(7,eeprom.saved[1]);
  memset(eeprom.bytes,0,sizeof(eeprom.bytes)); store.begin(); // Simulated power loss: committed bytes only.
  Model restored;
  TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(restored.config)); restored.postLoad();
  TEST_ASSERT_EQUAL_MEMORY(&expected,&restored.config.flowHold,sizeof(expected));
  TEST_ASSERT_EQUAL_MEMORY(&expected,static_cast<const FlowHoldSettings*>(&restored.flowHoldConfig),sizeof(expected));
  TEST_ASSERT_EQUAL_UINT(1,restored.flowHoldConfig.revision); // Not saved 14-setting revision.
  TEST_ASSERT_FALSE(restored.motion.biasCalibrated);
  TEST_ASSERT_EQUAL_FLOAT(0,restored.motion.biasX); TEST_ASSERT_EQUAL_FLOAT(0,restored.motion.biasY);
}
void persistent_nondefault_axes_and_alias() {
  Model writer; testedSettings(writer.flowHoldConfig);
  writer.flowHoldConfig.set("flow_hold_swap_xy",1); writer.flowHoldConfig.set("flow_hold_invert_x",1);
  writer.flowHoldConfig.set("flow_hold_invert_y",0); writer.flowHoldConfig.set("flow_hold_lpf_hz",4);
  writer.flowHoldConfig.set("flow_hold_lpf_hz_y",5); writer.flowHoldConfig.set("flow_hold_max_pitch_deg",2);
  MemoryEeprom e; ConfigStorage<MemoryEeprom> s(e); writer.save(s);
  Model restored; s.load(restored.config); restored.postLoad();
  TEST_ASSERT_EQUAL_MEMORY(&writer.config.flowHold,&restored.config.flowHold,sizeof(FlowHoldSettings));
}
void persistent_fresh_and_defaults_disabled() {
  Model m; MemoryEeprom e; ConfigStorage<MemoryEeprom> s(e);
  TEST_ASSERT_EQUAL(STORAGE_ERR_BAD_MAGIC,s.load(m.config)); m.postLoad();
  TEST_ASSERT_EQUAL(0,m.flowHoldConfig.enable);
  testedSettings(m.flowHoldConfig); m.initialize(); m.save(s);
  TEST_ASSERT_EQUAL(0,m.config.flowHold.enable);
  ModelConfig c; TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,s.load(c)); TEST_ASSERT_EQUAL(0,c.flowHold.enable);
}
void legacy_config_migration_preserves_entire_prefix() {
  ModelConfig old; old.pin[PIN_OUTPUT_0]=12; old.pin[PIN_OUTPUT_1]=13;
  old.pin[PIN_OUTPUT_2]=21; old.pin[PIN_OUTPUT_3]=14; old.angleLimit=23;
  MemoryEeprom e; using Store=ConfigStorage<MemoryEeprom>; Store s(e);
  e.bytes[0]=0xa5; e.bytes[1]=1; e.bytes[2]=Store::LEGACY_SIZE&255; e.bytes[3]=Store::LEGACY_SIZE>>8;
  memcpy(e.bytes+4,&old,Store::LEGACY_SIZE); e.commit(); s.begin();
  Model m; testedSettings(m.flowHoldConfig); m.config.flowHold.enable=1;
  TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,s.load(m.config));
  TEST_ASSERT_EQUAL_MEMORY(&old,&m.config,Store::LEGACY_SIZE);
  m.postLoad(); TEST_ASSERT_EQUAL(0,m.flowHoldConfig.enable); TEST_ASSERT_EQUAL_FLOAT(0,m.flowHoldConfig.kpY);
  TEST_ASSERT_EQUAL_UINT(1,e.commits); // Load never rewrites EEPROM automatically.
  m.save(s); TEST_ASSERT_EQUAL_HEX8(7,e.saved[1]);
  ModelConfig roundtrip; TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,s.load(roundtrip));
  TEST_ASSERT_EQUAL(12,roundtrip.pin[PIN_OUTPUT_0]); TEST_ASSERT_EQUAL(23,roundtrip.angleLimit);
}
void persistent_reject_unknown_version_and_sizes() {
  MemoryEeprom e; ConfigStorage<MemoryEeprom> s(e); ModelConfig c;
  s.write(c); e.bytes[1]=77; TEST_ASSERT_EQUAL(STORAGE_ERR_BAD_VERSION,s.load(c));
  e.bytes[1]=2; e.bytes[2]=0; e.bytes[3]=0; TEST_ASSERT_EQUAL(STORAGE_ERR_BAD_SIZE,s.load(c));
  s.write(c); e.bytes[1]=1; TEST_ASSERT_EQUAL(STORAGE_ERR_BAD_SIZE,s.load(c)); // v1 cannot claim v2 size.
}
void persistent_invalid_settings_fail_disabled_keep_other_config() {
  MemoryEeprom e; ConfigStorage<MemoryEeprom> s(e); ModelConfig c;
  c.pin[PIN_OUTPUT_0]=12; c.flowHold.enable=1;
  c.flowHold.kpY=std::numeric_limits<float>::quiet_NaN(); s.write(c);
  ModelConfig restored; TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,s.load(restored));
  TEST_ASSERT_EQUAL(0,restored.flowHold.enable); TEST_ASSERT_EQUAL_FLOAT(0,restored.flowHold.kpY);
  TEST_ASSERT_EQUAL(12,restored.pin[PIN_OUTPUT_0]);
}
using Motion = Espfc::Diagnostic::MotionEstimator;
static void startupTick(Motion& m,uint32_t now,bool armed=false) {
  m.tick(now); m.serviceStartupCalibration(now,armed);
}
static void startupFrames(Motion& m,uint32_t start,int x=10,int y=-20,unsigned count=100) {
  for(unsigned i=1;i<=count;++i) {
    const uint32_t now=start+i*40000u;
    Device::FlowSample sample; sample.rawX=x; sample.rawY=y; sample.valid=true; sample.timestampUs=now;
    m.onFlow(sample,i,{},now,true); startupTick(m,now);
  }
}
void startup_invalid_delay_and_success_once() {
  Motion m; m.biasCalibrated=true; m.biasX=999;
  m.beginStartupCalibration(1000);
  TEST_ASSERT_FALSE(m.biasCalibrated); TEST_ASSERT_EQUAL_FLOAT(0,m.biasX);
  startupTick(m,1500999); TEST_ASSERT_EQUAL(Motion::IDLE,m.calibration);
  startupTick(m,1501000); TEST_ASSERT_EQUAL(Motion::COLLECTING,m.calibration);
  startupFrames(m,1501000);
  TEST_ASSERT_TRUE(m.biasCalibrated); TEST_ASSERT_TRUE(m.startupCalibrationComplete());
  TEST_ASSERT_EQUAL_UINT(100,m.zeroCount); TEST_ASSERT_EQUAL_FLOAT(10,m.biasX);
  TEST_ASSERT_EQUAL_FLOAT(-20,m.biasY); TEST_ASSERT_EQUAL_FLOAT(0,m.stddevX);
  for(unsigned i=0;i<500;++i) {
    const uint32_t now=6000000+i*40000; Device::FlowSample s;
    s.rawX=30000; s.rawY=-30000; s.valid=true; s.timestampUs=now;
    m.onFlow(s,101+i,{},now); startupTick(m,now,i%2);
  }
  TEST_ASSERT_EQUAL_UINT(100,m.zeroCount); TEST_ASSERT_EQUAL_FLOAT(10,m.biasX);
  TEST_ASSERT_EQUAL(Motion::COMPLETE,m.calibration);
}
void startup_timeout_retries_after_delay() {
  Motion m; m.beginStartupCalibration(0); startupTick(m,1500000);
  startupTick(m,9500000); TEST_ASSERT_FALSE(m.biasCalibrated);
  TEST_ASSERT_EQUAL_STRING("timeout",m.lastCalibrationResult);
  startupTick(m,10499999); TEST_ASSERT_EQUAL(Motion::FAILED,m.calibration);
  startupTick(m,10500000); TEST_ASSERT_EQUAL(Motion::COLLECTING,m.calibration);
  startupFrames(m,10500000); TEST_ASSERT_TRUE(m.biasCalibrated);
}
void startup_invalid_data_and_excess_spread_retry() {
  Motion m; m.zeroMaxStddev=100; m.beginStartupCalibration(0); startupTick(m,1500000);
  for(unsigned i=1;i<=100;++i)m.calibrationSample(10,-20,false,1500000+i*40000);
  TEST_ASSERT_EQUAL_UINT(0,m.zeroCount); startupTick(m,9500000);
  TEST_ASSERT_FALSE(m.biasCalibrated); TEST_ASSERT_EQUAL_STRING("timeout_invalid_samples",m.lastCalibrationResult);
  startupTick(m,10500000);
  for(unsigned i=1;i<=100;++i)m.calibrationSample(i%2 ? -101:101,0,true,10500000+i*40000);
  startupTick(m,14500000); TEST_ASSERT_FALSE(m.biasCalibrated);
  TEST_ASSERT_EQUAL_STRING("sample_spread",m.lastCalibrationResult);
  TEST_ASSERT_FLOAT_WITHIN(0.001,101,m.stddevX);
  startupTick(m,15500000); startupFrames(m,15500000);
  TEST_ASSERT_TRUE(m.biasCalibrated);
}
void calibration_spread_boundary_both_axes() {
  Motion m; m.zeroMaxStddev=100; m.startCalibration(0);
  for(unsigned i=1;i<=100;++i)m.calibrationSample(i%2 ? -100:100,i%2 ? 100:-100,true,i*40000);
  TEST_ASSERT_TRUE(m.biasCalibrated); TEST_ASSERT_FLOAT_WITHIN(0.001,100,m.stddevY);
  m.startCalibration(5000000);
  for(unsigned i=1;i<=100;++i)m.calibrationSample(0,i%2 ? -101:101,true,5000000+i*40000);
  TEST_ASSERT_FALSE(m.biasCalibrated); TEST_ASSERT_EQUAL_STRING("sample_spread",m.calibrationReason);
}
void startup_manual_override_after_success_no_automatic_restart() {
  Motion m; m.beginStartupCalibration(0); startupTick(m,1500000); startupFrames(m,1500000);
  m.startCalibration(6000000); TEST_ASSERT_FALSE(m.biasCalibrated);
  for(unsigned i=1;i<=100;++i)m.calibrationSample(30,40,true,6000000+i*40000);
  TEST_ASSERT_TRUE(m.biasCalibrated); TEST_ASSERT_EQUAL_FLOAT(30,m.biasX);
  m.startCalibration(11000000); startupTick(m,19000000);
  TEST_ASSERT_FALSE(m.biasCalibrated); startupTick(m,100000000);
  TEST_ASSERT_EQUAL(Motion::FAILED,m.calibration); // Explicit retry required after boot success.
  m.resetBias(); startupTick(m,200000000); TEST_ASSERT_EQUAL(Motion::IDLE,m.calibration);
}
void startup_manual_success_during_settling_and_failed_retry_wait() {
  Motion m; m.beginStartupCalibration(0); m.startCalibration(500000);
  startupFrames(m,500000); startupTick(m,10000000);
  TEST_ASSERT_TRUE(m.startupCalibrationComplete()); TEST_ASSERT_EQUAL_FLOAT(10,m.biasX);
  m.beginStartupCalibration(0); startupTick(m,1500000); startupTick(m,9500000);
  m.startCalibration(9700000); startupTick(m,17700000);
  startupTick(m,18699999); TEST_ASSERT_EQUAL(Motion::FAILED,m.calibration);
  startupTick(m,18700000); TEST_ASSERT_EQUAL(Motion::COLLECTING,m.calibration);
}
void startup_armed_inhibits_attempt_and_aborts_collection() {
  Motion m; m.beginStartupCalibration(0); startupTick(m,2000000,true);
  TEST_ASSERT_EQUAL(Motion::IDLE,m.calibration); startupTick(m,3500000);
  TEST_ASSERT_EQUAL(Motion::COLLECTING,m.calibration); startupTick(m,4000000,true);
  TEST_ASSERT_FALSE(m.biasCalibrated); TEST_ASSERT_EQUAL_STRING("armed_during_startup",m.lastCalibrationResult);
  startupTick(m,5000000,true); TEST_ASSERT_EQUAL(Motion::FAILED,m.calibration);
  startupTick(m,6000000); TEST_ASSERT_EQUAL(Motion::COLLECTING,m.calibration);
}
void startup_clock_wrap() {
  Motion m; const uint32_t boot=0xffff0000u;
  m.beginStartupCalibration(boot); startupTick(m,boot+1499999u);
  TEST_ASSERT_EQUAL(Motion::IDLE,m.calibration); startupTick(m,boot+1500000u);
  startupFrames(m,boot+1500000u); TEST_ASSERT_TRUE(m.biasCalibrated);
}
void startup_gate_blocks_then_real_controller_operates() {
  Motion m; m.beginStartupCalibration(0);
  Rig r; twoAxis(r,-90,80); r.in.calibrated=m.biasCalibrated; r.tick();
  TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.correction); TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.pitchCorrection);
  startupTick(m,1500000); startupFrames(m,1500000);
  TEST_ASSERT_TRUE(m.biasCalibrated);
  setupModel(); Controller c(model); c.begin();
  r.in.biasX=m.biasX; r.in.biasY=m.biasY; r.in.calibrated=m.biasCalibrated;
  for(int i=0;i<3;++i) { r.frame(); nowUs=r.now; model.flowHoldInputMailbox.publish(r.in); c.outerLoop(); }
  TEST_ASSERT_TRUE(model.state.desiredAngle.x<0); TEST_ASSERT_TRUE(model.state.desiredAngle.y>0);
  m.startCalibration(6000000); r.in.calibrated=m.biasCalibrated;
  model.flowHoldInputMailbox.publish(r.in); c.outerLoop();
  TEST_ASSERT_EQUAL_FLOAT(0,model.state.desiredAngle.x); TEST_ASSERT_EQUAL_FLOAT(0,model.state.desiredAngle.y);
}
struct RollDiagRig {
 Controller controller;
 FlowHoldInput in;
 RollDiagRig():controller(model) {
   setupModel();model.state.modeMaskSwitch=1<<MODE_AIRMODE;controller.begin();
   in.config.enable=1;in.config.velocity.mode=1;in.config.velocity.kpX=5;in.config.velocity.maxRoll=5;
   in.config.velocity.scaleX=in.config.velocity.scaleY=.001f;in.config.revision=1;
   in.flowValid=in.imuValid=in.calibrated=true;
   in.velocity.valid=in.velocity.heightValid=in.velocity.calibrated=in.velocity.timingValid=in.velocity.gyroTimingValid=true;
   in.velocity.height=1;in.velocity.dt=.04f;in.velocity.revision=1;in.velocity.rejection=FlowReject::ACCEPTED;
   step();step();
 }
 void step(bool newFrame=true,uint32_t dt=40000) {
   nowUs+=dt;in.publishedUs=in.flowUs=in.imuUs=nowUs;
   if(newFrame){++in.velocity.sequence;in.velocity.timestampUs=nowUs;++in.sequence;}
   model.flowHoldInputMailbox.publish(in);controller.outerLoop();
 }
};
void flow_roll_actual_injection_and_signs() {
 RollDiagRig r;r.in.velocity.lateral=.4f;r.step();int16_t d[8];model.flowRollDiag.fill(d);
 TEST_ASSERT_EQUAL(400,d[0]);TEST_ASSERT_EQUAL(-2000,d[1]);TEST_ASSERT_EQUAL(0,d[2]);TEST_ASSERT_EQUAL(-200,d[3]);TEST_ASSERT_TRUE(d[7]&16);
 TEST_ASSERT_FLOAT_WITHIN(.00001,radians(-2),model.state.desiredAngle.x);
 model.state.input[AXIS_ROLL]=.02f;r.step();model.flowRollDiag.fill(d);
 TEST_ASSERT_FLOAT_WITHIN(.0001,model.flowRollDiag.base+model.flowRollDiag.correction,model.flowRollDiag.final);
 TEST_ASSERT_FLOAT_WITHIN(.0001,.02f*model.config.angleLimit,model.flowRollDiag.base);
 r.in.velocity.lateral=-.4f;r.step();TEST_ASSERT_FLOAT_WITHIN(.0001,2,model.flowRollDiag.correction);
 Blackbox::FlowRollDiag copy;TEST_ASSERT_TRUE(model.flowRollDiagMailbox.read(copy));TEST_ASSERT_EQUAL_MEMORY(&model.flowRollDiag,&copy,sizeof(copy));
}
void flow_roll_disabled_mode_and_cache_flags() {
 for(int gate=0;gate<3;++gate){RollDiagRig r;r.in.velocity.lateral=.4f;r.step();
   if(gate==0)r.in.config.enable=0;
   if(gate==1)r.in.config.velocity.mode=0;
   if(gate==2)model.state.modeMask&=~(1<<MODE_ANGLE);
   r.step();TEST_ASSERT_FALSE(model.flowRollDiag.flags&16);
   if(gate!=1)TEST_ASSERT_EQUAL_FLOAT(0,model.flowRollDiag.correction);
   if(gate==2){TEST_ASSERT_FALSE(model.flowRollDiag.flags&32);TEST_ASSERT_TRUE(model.flowRollDiag.flags&64);}
 }
 RollDiagRig r;r.in.velocity.lateral=.4f;r.step();r.step(false,1250);
 TEST_ASSERT_TRUE(model.flowRollDiag.flags&8);TEST_ASSERT_TRUE(model.flowRollDiag.flags&128);
 r.in.velocity.valid=false;r.in.velocity.rejection=FlowReject::YAW_RATE_EXCEEDED;r.step(false,1250);
 int16_t d[8];model.flowRollDiag.fill(d);TEST_ASSERT_EQUAL(18,d[5]);TEST_ASSERT_FALSE(d[7]&4);TEST_ASSERT_TRUE(d[7]&16);
 r.step(false,130000);TEST_ASSERT_FALSE(model.flowRollDiag.flags&16);TEST_ASSERT_FALSE(model.flowRollDiag.flags&8);TEST_ASSERT_EQUAL_FLOAT(0,model.flowRollDiag.correction);
 r.in.velocity.rejection=FlowReject::TILT_EXCEEDED;r.step(false,1250);model.flowRollDiag.fill(d);TEST_ASSERT_EQUAL(19,d[5]);
 r.in.velocity.valid=true;r.in.velocity.rejection=FlowReject::ACCEPTED;r.step();TEST_ASSERT_TRUE(model.flowRollDiag.flags&16);TEST_ASSERT_TRUE(model.flowRollDiag.correction<0);
}
void flow_roll_quantization_and_nonmutation() {
 Blackbox::FlowRollDiag d;d.lateral=d.base=d.measured=1e30f;d.correction=d.final=-1e30f;
 d.flags=255;d.rejection=FlowReject::TILT_EXCEEDED;int16_t out[8];const auto before=d;d.fill(out);
 TEST_ASSERT_EQUAL_MEMORY(&before,&d,sizeof(d));
 const int16_t expected[]={32767,-32768,32767,-32768,32767,19,32767,255};TEST_ASSERT_EQUAL_INT16_ARRAY(expected,out,8);
 d.lateral=NAN;d.correction=INFINITY;d.fill(out);TEST_ASSERT_EQUAL(0,out[0]);TEST_ASSERT_EQUAL(0,out[1]);
 TEST_ASSERT_EQUAL(72,DEBUG_FLOW_ROLL);TEST_ASSERT_EQUAL(63,DEBUG_FLOW_PITCH);TEST_ASSERT_EQUAL(71,DEBUG_PITCH_AUTHORITY);
}
void elapsed_pid_and_filters() {
 Control::Pid p;p.rate=800;p.begin();p.Kp=0;p.Ki=1;p.Kd=1;p.Kf=0;p.iLimit=100;p.oLimit=100;
 p.setElapsed(.002f);p.update(1,0);TEST_ASSERT_FLOAT_WITHIN(.00001,.002,p.iTerm);
 p.setElapsed(.004f);p.update(1,.004f);TEST_ASSERT_FLOAT_WITHIN(.00001,-1,p.dTerm);
 Filter f;f.begin(FilterConfig(FILTER_PT1,10),800);
 float a=f.updateTimed(1,.002f);float k=.002f/(.002f+1.f/(2.f*3.14159265359f*10));
 TEST_ASSERT_FLOAT_WITHIN(.00001,k,a);
 float b=f.updateTimed(1,.004f);k=.004f/(.004f+1.f/(2.f*3.14159265359f*10));
 TEST_ASSERT_FLOAT_WITHIN(.00001,a+k*(1-a),b);
 Filter nominal,timed;nominal.begin(FilterConfig(FILTER_PT1,100),800);timed.begin(FilterConfig(FILTER_PT1,100),800);
 for(int i=0;i<100;i++)TEST_ASSERT_FLOAT_WITHIN(.00001,nominal.update(i%3),timed.updateTimed(i%3,.00125f));
}

void control_timing_real_controller_guard() {
 setupModel();Controller c(model);c.begin();
 model.controlTiming=Diagnostic::ControlTiming();
 model.sensorHealth.monitoring=true;model.sensorHealth.gyro.enabled=true;
 model.state.modeMask=0;nowUs=100000;
 model.sensorHealth.gyro.result(1,nowUs);
 model.sensorHealth.filteredGyroUs=nowUs;
 model.sensorHealth.filteredGyroSequence=100;
 model.controlTiming.freshGyro(nowUs,100);
 TEST_ASSERT_EQUAL(1,c.update());
 nowUs+=1250;TEST_ASSERT_EQUAL(0,c.update());
 TEST_ASSERT_EQUAL_UINT32(1,model.controlTiming.pidUpdates);
 TEST_ASSERT_EQUAL_UINT32(1,model.controlTiming.withoutFresh);
 nowUs+=1250;model.sensorHealth.gyro.result(1,nowUs);
 model.sensorHealth.filteredGyroUs=nowUs;
 model.sensorHealth.filteredGyroSequence=101;
 model.controlTiming.freshGyro(nowUs,101);
 TEST_ASSERT_EQUAL(1,c.update());
 TEST_ASSERT_EQUAL_UINT32(2500,model.controlTiming.pid.dt);
 TEST_ASSERT_FLOAT_WITHIN(.000001,.0025f,model.state.innerPid[0].dt);
 TEST_ASSERT_EQUAL_UINT32(0,model.controlTiming.pidReused);
 Diagnostic::ControlTiming copy;TEST_ASSERT_TRUE(model.controlTimingMailbox.read(copy));
 TEST_ASSERT_EQUAL_UINT32(3,copy.cycles);
 TEST_ASSERT_EQUAL(73,DEBUG_CONTROL_TIMING);TEST_ASSERT_EQUAL(72,DEBUG_FLOW_ROLL);
 model.sensorHealth.monitoring=false;
}
int main() {

  UNITY_BEGIN();
  RUN_TEST(elapsed_pid_and_filters);
  RUN_TEST(control_timing_real_controller_guard);
  RUN_TEST(flow_roll_actual_injection_and_signs);RUN_TEST(flow_roll_disabled_mode_and_cache_flags);RUN_TEST(flow_roll_quantization_and_nonmutation);
  RUN_TEST(disabled); RUN_TEST(invalid_flow); RUN_TEST(stale_flow); RUN_TEST(disarmed); RUN_TEST(pilot_override);
  RUN_TEST(active_centered); RUN_TEST(zero_corrected); RUN_TEST(right_drift_left_roll); RUN_TEST(left_drift_right_roll);
  RUN_TEST(clamp); RUN_TEST(clean_enable); RUN_TEST(disable_clears); RUN_TEST(actual_dt); RUN_TEST(additional_gates);
  RUN_TEST(deadband); RUN_TEST(limits); RUN_TEST(rollover); RUN_TEST(disabled_original_pid_and_mixer_inputs);
  RUN_TEST(integration_offset_and_live_override); RUN_TEST(timed_stream);
  RUN_TEST(disabled_mixer_outputs_match_legacy);
  RUN_TEST(y_positive_negative_and_bias); RUN_TEST(swap_and_all_inversions); RUN_TEST(axis_gains_follow_swap);
  RUN_TEST(destination_clamps_with_swap); RUN_TEST(independent_stick_override_with_swap); RUN_TEST(both_axes_fail_closed);
  RUN_TEST(independent_filter_dt_and_deadband); RUN_TEST(mapping_change_clears_both_axes);
  RUN_TEST(preview_disarmed_disabled_and_no_state_transfer); RUN_TEST(preview_rejects_bad_sensors);
  RUN_TEST(two_axis_controller_injection_and_preview_isolation); RUN_TEST(two_axis_real_pid_mixer_motor_directions);
  RUN_TEST(v2_setting_validation_and_defaults); RUN_TEST(v2_debug_fields_fit_and_stream);
  RUN_TEST(capture_start_disarmed_and_invalid_duration); RUN_TEST(capture_rate_capacity_finish_and_frozen_rows);
  RUN_TEST(capture_cancel_and_restart); RUN_TEST(capture_abort_if_armed_during_record_or_dump);
  RUN_TEST(capture_fields_and_telemetry_unchanged); RUN_TEST(capture_stale_snapshot_marked_invalid);
  RUN_TEST(capture_clock_wrap_and_no_catchup);
  RUN_TEST(persistent_settings_save_power_cycle_restore); RUN_TEST(persistent_nondefault_axes_and_alias);
  RUN_TEST(persistent_fresh_and_defaults_disabled); RUN_TEST(legacy_config_migration_preserves_entire_prefix);
  RUN_TEST(persistent_reject_unknown_version_and_sizes); RUN_TEST(persistent_invalid_settings_fail_disabled_keep_other_config);
  RUN_TEST(startup_invalid_delay_and_success_once); RUN_TEST(startup_timeout_retries_after_delay);
  RUN_TEST(startup_invalid_data_and_excess_spread_retry); RUN_TEST(calibration_spread_boundary_both_axes);
  RUN_TEST(startup_manual_override_after_success_no_automatic_restart);
  RUN_TEST(startup_manual_success_during_settling_and_failed_retry_wait);
  RUN_TEST(startup_armed_inhibits_attempt_and_aborts_collection); RUN_TEST(startup_clock_wrap);
  RUN_TEST(startup_gate_blocks_then_real_controller_operates);
  return UNITY_END();
}
