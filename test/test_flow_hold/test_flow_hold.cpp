#include <unity.h>
#include <ArduinoFake.h>
#include "Controller.h"
#include "Fusion.h"
#include "Device/GyroMPU6050.h"
#include "Device/GyroBMI160.h"
#include "Device/GyroLSM6DSO.h"
#include "Output/Mixer.h"
#include "MotionStream.h"
#include "FlowHoldCapture.h"
#include "Blackbox/MotorLog.h"
#include "Device/FlowUart.h"
#include "Device/SonarDevice.h"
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
  TEST_ASSERT_FALSE(c.set("flow_hold_kp_x",-1.01f)); TEST_ASSERT_FALSE(c.set("flow_hold_lpf_hz",0));
  TEST_ASSERT_FALSE(c.set("flow_hold_stick_deadband",1)); TEST_ASSERT_FALSE(c.set("flow_hold_sample_timeout_ms",301));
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
  TEST_ASSERT_FALSE(c.set("flow_hold_invert_y",0.5f)); TEST_ASSERT_FALSE(c.set("flow_hold_kp_y",-1.01f));
  TEST_ASSERT_FALSE(c.set("flow_hold_max_pitch_deg",5.1f)); TEST_ASSERT_FALSE(c.set("flow_hold_lpf_hz_y",0));
  TEST_ASSERT_FALSE(c.set("flow_hold_deadband_y",-1));
  TEST_ASSERT_TRUE(c.set("flow_hold_lpf_hz",4)); TEST_ASSERT_EQUAL_FLOAT(4,c.lpfHz);
  TEST_ASSERT_TRUE(c.set("flow_hold_lpf_hz_x",2)); TEST_ASSERT_EQUAL_FLOAT(2,c.lpfHz);
}
void v2_debug_fields_fit_and_stream() {
  Rig r; twoAxis(r); r.gates.armed=false; r.tick(); r.frame(); r.frame();
  char row[2048]; const int length=r.hold.telemetry.format(row,sizeof(row),r.now);
  TEST_ASSERT_TRUE(length>0 && size_t(length)<sizeof(row)); TEST_ASSERT_EQUAL_CHAR('\n',row[length-1]);
  for(const char * field:{"raw_y=","bias_x=","bias_y=","filtered_y=","pitch_correction_deg=","roll_active=","pitch_active=","mapped_lateral=","mapped_longitudinal=","roll_stick_centered=","pitch_stick_centered=","preview_roll_deg=","preview_pitch_deg=","x_active=","y_active=","sample_valid=","sample_age_ms=","roll_stick_override=","pitch_stick_override="})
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
void save_regression_modes_runtime_and_reload() {
  // Production Model::save(Store&) and ConfigStorage codec, bounded EEPROM mock.
  // Native UNIT_TEST CLI save does not use EEPROM; this is persistence coverage,
  // not a claim of executing Espressif NVS or reproducing the RTOS stack fault.
  for(int scenario=0;scenario<7;++scenario) {
    Model writer; MemoryEeprom e;ConfigStorage<MemoryEeprom> store(e);store.begin();
    if(scenario==1) {const auto read=writer.config.debugMode;TEST_ASSERT_EQUAL(read,writer.config.debugMode);}
    if(scenario==2)writer.config.debugMode=DEBUG_MOTOR_ALLOCATION;
    if(scenario==3)writer.config.debugMode=DEBUG_FLOW_HOLD;
    if(scenario==5) {writer.motion.biasCalibrated=true;writer.motion.biasX=23;writer.motion.zeroCount=100;}
    if(scenario==6) {writer.flowHoldControlTelemetry.rawX=99;writer.flowHoldDebug.capture(writer.flowHoldControlTelemetry,false,0,0);}
    writer.save(store);if(scenario==4)writer.save(store);
    TEST_ASSERT_EQUAL_UINT(scenario==4?2:1,e.commits);
    store.begin();Model restored;TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(restored.config));restored.postLoad();
    TEST_ASSERT_EQUAL(writer.config.debugMode,restored.config.debugMode);
    TEST_ASSERT_EQUAL(writer.config.flowAutoZeroOnBoot,restored.config.flowAutoZeroOnBoot);
    TEST_ASSERT_FALSE(restored.motion.biasCalibrated);
    TEST_ASSERT_EQUAL_HEX8(0xff,e.saved[4+sizeof(ModelConfig)]);
  }
}
void persistent_settings_save_power_cycle_restore() {
  Model writer; testedSettings(writer.flowHoldConfig);
  writer.motion.biasX=123; writer.motion.biasY=-456; writer.motion.biasCalibrated=true;
  const auto expected=static_cast<const FlowHoldSettings&>(writer.flowHoldConfig);
  MemoryEeprom eeprom; ConfigStorage<MemoryEeprom> store(eeprom); store.begin();
  writer.save(store); TEST_ASSERT_EQUAL_UINT(1,eeprom.commits);
  TEST_ASSERT_EQUAL_HEX8(16,eeprom.saved[1]);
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
  m.save(s); TEST_ASSERT_EQUAL_HEX8(16,e.saved[1]);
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
static void startupFrames(Motion& m,uint32_t start,int x=10,int y=-20,unsigned count=151) {
  for(unsigned i=1;i<=count;++i) {
    const uint32_t now=start+i*40000u;
    Device::FlowSample sample; sample.rawX=x; sample.rawY=y; sample.valid=true; sample.timestampUs=now;
    Diagnostic::ImuSample imu;imu.valid=true;imu.timestampUs=now;imu.sequence=i;imu.accel.z=Motion::GRAVITY;
    m.predict(imu,now);m.onFlow(sample,i,{},now,true); startupTick(m,now);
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
  startupTick(m,13500000); TEST_ASSERT_FALSE(m.biasCalibrated);
  TEST_ASSERT_EQUAL_STRING("timeout",m.lastCalibrationResult);
  startupTick(m,14499999); TEST_ASSERT_EQUAL(Motion::FAILED,m.calibration);
  startupTick(m,14500000); TEST_ASSERT_EQUAL(Motion::COLLECTING,m.calibration);
  startupFrames(m,14500000); TEST_ASSERT_TRUE(m.biasCalibrated);
}
void startup_invalid_data_and_excess_spread_retry() {
  Motion m; m.beginStartupCalibration(0); startupTick(m,1500000);
  for(unsigned i=1;i<=100;++i)m.calibrationSample(10,-20,false,1500000+i*40000);
  TEST_ASSERT_EQUAL_UINT(0,m.zeroCount); startupTick(m,13500000);
  TEST_ASSERT_FALSE(m.biasCalibrated); TEST_ASSERT_EQUAL_STRING("timeout_invalid_samples",m.lastCalibrationResult);
  startupTick(m,14500000);
  for(unsigned i=1;i<=100;++i)m.calibrationSample(i%2 ? -101:101,0,true,14500000+i*40000);
  startupTick(m,18500000); TEST_ASSERT_FALSE(m.biasCalibrated);
  TEST_ASSERT_EQUAL_STRING("flow_variance_too_high",m.lastCalibrationResult);
  TEST_ASSERT_FLOAT_WITHIN(0.001,101,m.stddevX);
  startupTick(m,113500000); startupFrames(m,113500000);
  TEST_ASSERT_TRUE(m.biasCalibrated);
}
void calibration_spread_boundary_both_axes() {
  Motion m; m.startCalibration(0);
  for(unsigned i=1;i<=150;++i)m.calibrationSample(i%2 ? -10:10,i%2 ? 10:-10,true,i*40000);
  TEST_ASSERT_TRUE(m.biasCalibrated); TEST_ASSERT_FLOAT_WITHIN(0.001,10,m.stddevY);
  m.startCalibration(5000000);
  for(unsigned i=1;i<=100;++i)m.calibrationSample(0,i%2 ? -101:101,true,5000000+i*40000);
  TEST_ASSERT_FALSE(m.biasCalibrated); TEST_ASSERT_EQUAL_STRING("flow_variance_too_high",m.calibrationReason);
}
void startup_manual_override_after_success_no_automatic_restart() {
  Motion m; m.beginStartupCalibration(0); startupTick(m,1500000); startupFrames(m,1500000);
  m.startCalibration(6000000); TEST_ASSERT_FALSE(m.biasCalibrated);
  for(unsigned i=1;i<=150;++i)m.calibrationSample(30,40,true,6000000+i*40000);
  TEST_ASSERT_TRUE(m.biasCalibrated); TEST_ASSERT_EQUAL_FLOAT(30,m.biasX);
  m.startCalibration(11000000); startupTick(m,23000000);
  TEST_ASSERT_FALSE(m.biasCalibrated); startupTick(m,100000000);
  TEST_ASSERT_EQUAL(Motion::FAILED,m.calibration); // Explicit retry required after boot success.
  m.resetBias(); startupTick(m,200000000); TEST_ASSERT_EQUAL(Motion::IDLE,m.calibration);
}
void startup_manual_success_during_settling_and_failed_retry_wait() {
  Motion m; m.beginStartupCalibration(0); m.startCalibration(500000);
  startupFrames(m,500000); startupTick(m,10000000);
  TEST_ASSERT_TRUE(m.startupCalibrationComplete()); TEST_ASSERT_EQUAL_FLOAT(10,m.biasX);
  m.beginStartupCalibration(0); startupTick(m,1500000); startupTick(m,13500000);
  m.startCalibration(13700000); startupTick(m,25700000);
  startupTick(m,26699999); TEST_ASSERT_EQUAL(Motion::FAILED,m.calibration);
  startupTick(m,26700000); TEST_ASSERT_EQUAL(Motion::FAILED,m.calibration); // manual takeover disables auto retries
}
void startup_armed_inhibits_attempt_and_aborts_collection() {
  Motion m;m.beginStartupCalibration(0);startupTick(m,2000000,true);
  startupTick(m,3500000);TEST_ASSERT_EQUAL(Motion::IDLE,m.calibration);
  m.beginStartupCalibration(0);startupTick(m,1500000);startupTick(m,1600000,true);
  TEST_ASSERT_EQUAL_STRING("armed_during_calibration",m.lastCalibrationResult);
  startupTick(m,6000000);TEST_ASSERT_EQUAL(Motion::FAILED,m.calibration);
  TEST_ASSERT_FALSE(m.biasCalibrated);TEST_ASSERT_FALSE(m.calibrationRetryPending());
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

// Exercise production QUADX allocation and final PWM mapping, not a replica.
static void allocationSetup(float roll, float pitch, float yaw, float thrust, int limit=100) {
  setupModel();
  model.config.mixerType=FC_MIXER_QUADX;
  model.config.mixerAttitudePriority=true;
  model.config.yawReverse=0;
  model.config.output.motorLimit=limit;
  model.config.output.throttleLimitType=THROTTLE_LIMIT_TYPE_NONE;
  model.config.debugMode=DEBUG_MOTOR_ALLOCATION;
  for(unsigned i=0;i<4;++i) model.config.output.channel[i].servo=false;
  model.state.output[0]=roll; model.state.output[1]=pitch;
  model.state.output[2]=yaw; model.state.output[3]=thrust;
  model.state.minThrottle=1130; model.state.maxThrottle=1920;
}
static void allocationRun(float* out) {
  Output::Mixer mixer(model);
  auto config=Output::Mixers::getMixer(static_cast<MixerType>(model.config.mixerType),model.state.customMixer);
  mixer.updateMixer(config,out); mixer.writeOutput(config,out);
}
void allocation_neutral() {
  allocationSetup(0,0,0,0); float out[OUTPUT_CHANNELS]; allocationRun(out);
  for(int i=0;i<4;++i) TEST_ASSERT_EQUAL_FLOAT(0,out[i]);
  TEST_ASSERT_FALSE(model.state.outputSaturated);
}
void allocation_roll_unsaturated() {
  allocationSetup(.32f,0,0,0); float out[OUTPUT_CHANNELS]; allocationRun(out);
  for(int i=0;i<4;++i) TEST_ASSERT_FLOAT_WITHIN(1e-6f,i<2?-.4f:.4f,out[i]);
}
void allocation_high_throttle() {
  allocationSetup(.32f,0,0,.9f); float out[OUTPUT_CHANNELS]; allocationRun(out);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f,.2f,out[0]); TEST_ASSERT_FLOAT_WITHIN(1e-6f,1,out[2]);
  TEST_ASSERT_EQUAL_INT(1920,model.state.outputUs[2]);
  TEST_ASSERT_FALSE(model.state.outputSaturated);
  TEST_ASSERT_EQUAL_INT(600,model.state.debug[1]); TEST_ASSERT_BITS(4|16,4|16,model.state.debug[7]);
}
void allocation_low_throttle() {
  allocationSetup(.32f,0,0,-.9f); float out[OUTPUT_CHANNELS]; allocationRun(out);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f,-1,out[0]); TEST_ASSERT_FLOAT_WITHIN(1e-6f,-.2f,out[2]);
  TEST_ASSERT_EQUAL_INT(1130,model.state.outputUs[0]); TEST_ASSERT_FALSE(model.state.outputSaturated);
  TEST_ASSERT_BITS(4|8,4|8,model.state.debug[7]);
}
void allocation_excess_span_and_antiwindup() {
  allocationSetup(.64f,.6f,0,.4f); float out[OUTPUT_CHANNELS]; allocationRun(out);
  const float scale=1.f/(.8f+.69f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f,-1,out[1]); TEST_ASSERT_FLOAT_WITHIN(1e-6f,1,out[2]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f,(-.8f+.69f)*scale,out[0]);
  TEST_ASSERT_TRUE(model.state.outputSaturated); TEST_ASSERT_BITS(2,2,model.state.debug[7]);
  auto& pid=model.state.innerPid[0]; const float before=pid.iTerm;
  pid.update(1,0); TEST_ASSERT_EQUAL_FLOAT(before,pid.iTerm);
  model.state.output[0]=.32f; model.state.output[1]=0; model.state.output[3]=.9f;
  allocationRun(out); TEST_ASSERT_FALSE(pid.outputSaturated);
  pid.update(1,0); TEST_ASSERT_TRUE(pid.iTerm>before);
}
void allocation_combined_asymmetric_extrema() {
  allocationSetup(.32f,.2f,.1f,.9f); float out[OUTPUT_CHANNELS]; allocationRun(out);
  // R=.4, P=.23, mixer yaw=-.1: q=[-.07,-.73,.53,.27].
  const float expected[]={.4f,-.26f,1.f,.74f};
  for(int i=0;i<4;++i) TEST_ASSERT_FLOAT_WITHIN(1e-6f,expected[i],out[i]);
  TEST_ASSERT_FALSE(model.state.outputSaturated);
}
void allocation_output_limit() {
  allocationSetup(.32f,0,0,.8f,50); float out[OUTPUT_CHANNELS]; allocationRun(out);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f,-.8f,out[0]); TEST_ASSERT_FLOAT_WITHIN(1e-6f,0,out[2]);
  TEST_ASSERT_FALSE(model.state.outputSaturated); TEST_ASSERT_EQUAL_INT(1525,model.state.outputUs[2]);
  model.state.output[0]=.64f; allocationRun(out);
  TEST_ASSERT_TRUE(model.state.outputSaturated);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f,-1,out[0]); TEST_ASSERT_FLOAT_WITHIN(1e-6f,0,out[2]);
}
void allocation_bounds_sweep_and_modes() {
  for(int air=0;air<2;++air) for(int limit : {30,100})
  for(int r=-2;r<=2;++r) for(int p=-2;p<=2;++p) for(int y=-2;y<=2;++y) {
    allocationSetup(r*.3f,p*.3f,y*.3f,.85f,limit);
    if(air) model.state.modeMask |= 1<<MODE_AIRMODE;
    float out[OUTPUT_CHANNELS]; allocationRun(out);
    for(int i=0;i<4;++i) {
      TEST_ASSERT_TRUE(out[i]>=-1.000001f); TEST_ASSERT_TRUE(out[i]<=limit*.02f-1+1e-6f);
      TEST_ASSERT_TRUE(model.state.outputUs[i]>=1130);
      TEST_ASSERT_TRUE(model.state.outputUs[i]<=1130+790*limit/100);
    }
  }
}
void allocation_disarm_override() {
  allocationSetup(.6f,.6f,.6f,.9f); model.state.modeMask=0;
  for(int i=0;i<4;++i) model.state.outputDisarmed[i]=1000;
  float out[OUTPUT_CHANNELS]; allocationRun(out);
  for(int i=0;i<4;++i) TEST_ASSERT_EQUAL_INT(1000,model.state.outputUs[i]);
}
void allocation_pitch_yaw_geometry() {
  float out[OUTPUT_CHANNELS]; allocationSetup(0,.2f,0,0); allocationRun(out);
  for(int i=0;i<4;++i) TEST_ASSERT_FLOAT_WITHIN(1e-6f,i%2?-.23f:.23f,out[i]);
  allocationSetup(0,0,.2f,0); allocationRun(out);
  for(int i=0;i<4;++i) TEST_ASSERT_FLOAT_WITHIN(1e-6f,i==0||i==3?.2f:-.2f,out[i]);
}
void dterm_measurement_derivative_sign() {
  Control::Pid pid; pid.Kp=pid.Ki=0; pid.Kd=.01f; pid.rate=100; pid.begin();
  pid.update(1,0); TEST_ASSERT_EQUAL_FLOAT(0,pid.dTerm);
  pid.update(1,.2f); TEST_ASSERT_TRUE(pid.dTerm<0);
  pid.update(1,.2f); TEST_ASSERT_EQUAL_FLOAT(0,pid.dTerm);
  pid.update(-1,.2f); TEST_ASSERT_EQUAL_FLOAT(0,pid.dTerm); // No derivative kick from target.
  pid.update(-1,0); TEST_ASSERT_TRUE(pid.dTerm>0);
}

void allocation_ab_full_throttle() {
  float on[OUTPUT_CHANNELS],off[OUTPUT_CHANNELS];
  allocationSetup(.32f,0,0,1); allocationRun(on);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f,.2f,on[0]);
  TEST_ASSERT_BITS(64,64,model.state.debug[7]);
  model.config.mixerAttitudePriority=false; allocationRun(off);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f,.6f,off[0]);
  TEST_ASSERT_EQUAL_INT(1762,model.state.outputUs[0]);
  TEST_ASSERT_EQUAL_INT(1920,model.state.outputUs[2]);
  TEST_ASSERT_TRUE(model.state.outputSaturated);
  TEST_ASSERT_BITS(64|1,0,model.state.debug[7]);
  TEST_ASSERT_EQUAL_INT(0,model.state.debug[3]);
  TEST_ASSERT_EQUAL_INT(1000,model.state.debug[1]);
  model.state.modeMask |= 1<<MODE_AIRMODE; allocationRun(off);
  for(int i=0;i<4;++i)TEST_ASSERT_FLOAT_WITHIN(1e-6f,on[i],off[i]);
  TEST_ASSERT_TRUE(model.state.outputSaturated); // Exact legacy endpoint freeze.
}
void allocation_legacy_reference_sweep() {
  // Pre-allocation mixer equations from b10b428, with current source gains.
  for(int air=0;air<2;++air) for(int limit: {50,100})
  for(int r=-2;r<=2;++r)for(int p=-2;p<=2;++p)for(int y=-2;y<=2;++y) {
    allocationSetup(r*.3f,p*.3f,y*.3f,.9f,limit);
    model.config.mixerAttitudePriority=false;
    if(air)model.state.modeMask|=1<<MODE_AIRMODE;
    float out[OUTPUT_CHANNELS]; allocationRun(out);
    const float R=r*.3f*1.25f,P=p*.3f*1.15f,Y=-y*.3f;
    float q[]={-R+P-Y,-R-P+Y,R+P+Y,R-P-Y};
    float thrust=.9f,lo=0,hi=0;
    for(float v:q){lo=std::min(lo,v);hi=std::max(hi,v);}
    const float range=(hi-lo)*.5f;
    if(air) {
      if(range>1){for(float& v:q)v/=range;thrust=0;}
      else thrust=Math::clamp(thrust,-1+range,1-range);
    }
    bool saturated=false;
    for(int i=0;i<4;++i) {
      float v=q[i]+thrust; saturated|=v>=.98f;
      if(limit<100)v=Math::clamp(v+1,0.f,limit*.02f)-1;
      TEST_ASSERT_FLOAT_WITHIN(1e-6f,v,out[i]);
      const int pwm=lrintf(1525+395*Math::clamp(v,-1.f,1.f));
      TEST_ASSERT_EQUAL_INT(pwm,model.state.outputUs[i]);
    }
    TEST_ASSERT_EQUAL(saturated,model.state.outputSaturated);
  }
}
void allocation_ab_order_and_stop() {
  for(int enabled=0;enabled<2;++enabled) for(int geometry: {FC_MIXER_QUADX,FC_MIXER_QUADX_1234}) {
    allocationSetup(.16f,0,0,0); model.config.mixerAttitudePriority=enabled;
    model.config.mixerType=geometry;
    float out[OUTPUT_CHANNELS]; allocationRun(out);
    for(int i=0;i<4;++i){
      const bool right=geometry==FC_MIXER_QUADX ? i<2 : i==1||i==2;
      TEST_ASSERT_FLOAT_WITHIN(1e-6f,right?-.2f:.2f,out[i]);
      model.state.outputDisarmed[i]=1000;
    }
    model.state.modeMask=0;allocationRun(out);
    for(int i=0;i<4;++i)TEST_ASSERT_EQUAL_INT(1000,model.state.outputUs[i]);
    model.state.modeMask=1<<MODE_ARMED;
    model.config.featureMask |= FEATURE_MOTOR_STOP;
    model.state.inputUs[AXIS_THRUST]=900; allocationRun(out);
    for(int i=0;i<4;++i)TEST_ASSERT_EQUAL_INT(1000,model.state.outputUs[i]);
  }
}

void direct_signed_gains_height_independent() {
  for(int sign: {-1,1}) {
    Rig r;
    TEST_ASSERT_TRUE(r.in.config.set("flow_hold_kp_x",sign*.02f));
    TEST_ASSERT_TRUE(r.in.config.set("flow_hold_kp_y",sign*.03f));
    TEST_ASSERT_TRUE(r.in.config.valid());
    r.in.rawX=100; r.in.rawY=-100;
    r.in.height.valid=false; r.in.velocity.valid=false;
    r.tick();r.frame();r.frame();
    TEST_ASSERT_TRUE(r.hold.telemetry.correction*sign>0);
    TEST_ASSERT_TRUE(r.hold.telemetry.pitchCorrection*sign<0);
    TEST_ASSERT_TRUE(fabsf(r.hold.telemetry.correction)<=1);
    TEST_ASSERT_TRUE(fabsf(r.hold.telemetry.pitchCorrection)<=1);
    r.gates.pilotRoll=.1f; r.tick();
    TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.correction);
    TEST_ASSERT_TRUE(r.hold.telemetry.pitchActive);
    r.gates.pilotRoll=0;r.tick();
    TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.correction);
    r.frame();r.frame();TEST_ASSERT_TRUE(r.hold.telemetry.active);
    r.gates.pilotPitch=.1f;r.tick();
    TEST_ASSERT_TRUE(r.hold.telemetry.active);
    TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.pitchCorrection);
    r.in.flowValid=false;r.tick();
    TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.correction);
    TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.pitchCorrection);
  }
}
void direct_signed_gain_save_load() {
  Model writer; testedSettings(writer.flowHoldConfig);
  TEST_ASSERT_TRUE(writer.flowHoldConfig.set("flow_hold_kp_x",-.005f));
  TEST_ASSERT_TRUE(writer.flowHoldConfig.set("flow_hold_kp_y",-.007f));
  MemoryEeprom e;ConfigStorage<MemoryEeprom> store(e);store.begin();writer.save(store);
  store.begin();Model restored;TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(restored.config));restored.postLoad();
  TEST_ASSERT_EQUAL_FLOAT(-.005f,restored.flowHoldConfig.kp);
  TEST_ASSERT_EQUAL_FLOAT(-.007f,restored.flowHoldConfig.kpY);
}
void direct_single_axis_actual_target_isolation() {
  for(int axis=0;axis<2;++axis) {
    setupModel();Controller c(model);c.begin();Rig r;
    r.in.config.kp=axis==0?.01f:0;r.in.config.kpY=axis==1?-.01f:0;
    r.in.rawX=100;r.in.rawY=100;
    for(int i=0;i<4;++i){r.frame();nowUs=r.now;model.flowHoldInputMailbox.publish(r.in);c.outerLoop();}
    TEST_ASSERT_TRUE(fabsf(model.state.desiredAngle[axis])>0);
    TEST_ASSERT_EQUAL_FLOAT(0,model.state.desiredAngle[1-axis]);
    model.state.modeMask=0;c.outerLoop();
    TEST_ASSERT_EQUAL_FLOAT(0,model.flowHoldControlTelemetry.correction);
    TEST_ASSERT_EQUAL_FLOAT(0,model.flowHoldControlTelemetry.pitchCorrection);
  }
}
void flow_hold_debug_uart_to_target() {
  for(int sign : {-1,1}) for(int invert : {0,1}) for(int swap : {0,1}) {
    setupModel(); model.config.debugMode=DEBUG_FLOW_HOLD;
    Controller c(model);c.begin();Rig r;
    Device::FlowState state;Device::FlowUart parser(state);parser.begin(0);
    const int16_t y=sign*100;
    uint8_t packet[14]={0x77,14,0,0,uint8_t(y&255),uint8_t((uint16_t(y)>>8)&255),0,0,0,uint8_t(y&255),uint8_t((uint16_t(y)>>8)&255),0,0,0x99};
    for(auto b:packet)parser.push(b,r.now);
    TEST_ASSERT_EQUAL(y,state.sample.rawY);
    r.in.rawX=state.sample.rawX;r.in.rawY=state.sample.rawY;
    r.in.biasY=sign*20;r.in.config.kpY=.01f;r.in.config.invertY=invert;r.in.config.swapXY=swap;
    for(int i=0;i<5;++i){r.frame();nowUs=r.now;model.flowHoldInputMailbox.publish(r.in);c.outerLoop();}
    const auto& t=model.flowHoldControlTelemetry;const auto& d=model.flowHoldDebug;
    int axis=swap?0:1;
    TEST_ASSERT_TRUE(model.state.desiredAngle[axis]*(invert?-sign:sign)>0);
    TEST_ASSERT_EQUAL_FLOAT(0,model.state.desiredAngle[1-axis]);
    TEST_ASSERT_EQUAL(Blackbox::FlowLog::q(swap?t.filteredY:t.filteredX),d.fields[0]);
    TEST_ASSERT_EQUAL(Blackbox::FlowLog::q(swap?t.filteredX:t.filteredY),d.fields[1]);
    TEST_ASSERT_EQUAL(Blackbox::FlowLog::q(t.correction,1000),d.fields[2]);
    TEST_ASSERT_EQUAL(Blackbox::FlowLog::q(t.pitchCorrection,1000),d.fields[3]);
    TEST_ASSERT_EQUAL(0,(d.fields[7]>>3)&63);TEST_ASSERT_EQUAL(0,(d.fields[7]>>9)&63);
    TEST_ASSERT_BITS(3,3,d.fields[6]);
    model.state.modeMask=1<<MODE_ARMED;c.outerLoop();
    TEST_ASSERT_EQUAL(0,d.fields[2]);TEST_ASSERT_EQUAL(0,d.fields[3]);
    TEST_ASSERT_EQUAL(3,(d.fields[7]>>9)&63);TEST_ASSERT_BITS(3,0,d.fields[6]);
  }
}
void flow_hold_debug_gates_and_timeout() {
  for(int gate=0;gate<9;++gate) {
    Rig r;r.in.config.kpY=.01f;r.in.rawY=100;r.frame();r.frame();
    const int expected[]={1,2,3,4,5,8,9,11,10};
    switch(gate) {
      case 0:r.in.config.enable=0;break;case 1:r.gates.armed=false;break;
      case 2:r.gates.angleMode=false;break;case 3:r.gates.receiver=false;break;
      case 4:r.gates.throttle=false;break;case 5:r.in.calibrated=false;break;
      case 6:r.in.flowValid=false;break;case 7:r.gates.pilotPitch=.1f;break;
      case 8:r.now+=120000;break;
    }
    r.tick();Blackbox::FlowHoldDebug d;
    d.capture(r.hold.telemetry,r.gates.angleMode,r.hold.telemetry.correction,r.hold.telemetry.pitchCorrection);
    TEST_ASSERT_EQUAL(expected[gate],(d.fields[7]>>9)&63);TEST_ASSERT_EQUAL(0,d.fields[3]);
    TEST_ASSERT_BITS(2,0,d.fields[6]);
  }
  Rig r;Blackbox::FlowHoldDebug d;
  r.hold.update(r.in,r.gates,r.now+50000);
  d.capture(r.hold.telemetry,true,0,0);TEST_ASSERT_EQUAL(6,(d.fields[7]>>9)&63);
  r.in.publishedUs=r.now;r.in.imuUs=r.now-50000;
  r.hold.update(r.in,r.gates,r.now);
  d.capture(r.hold.telemetry,true,0,0);TEST_ASSERT_EQUAL(7,(d.fields[7]>>9)&63);
}
void flow_hold_debug_encoding_nonmutation() {
  FlowHoldTelemetry t;t.enabled=true;t.controlMode=1;t.rawX=1e9f;t.rawY=-1e9f;t.velocity.lateral=1e9f;t.velocity.longitudinal=-1e9f;
  t.reason="new_unknown";t.pitchReason="pilot_override";t.velocity.reason="attitude_or_yaw";
  Blackbox::FlowHoldDebug d;d.capture(t,true,std::numeric_limits<float>::quiet_NaN(),-5);
  TEST_ASSERT_EQUAL(32767,d.fields[0]);TEST_ASSERT_EQUAL(-32768,d.fields[1]);
  TEST_ASSERT_EQUAL(0,d.fields[2]);TEST_ASSERT_EQUAL(-5000,d.fields[3]);
  TEST_ASSERT_EQUAL(63,(d.fields[7]>>3)&63);TEST_ASSERT_EQUAL(11,(d.fields[7]>>9)&63);TEST_ASSERT_BITS(4,4,d.fields[7]);
  TEST_ASSERT_EQUAL_FLOAT(1e9f,t.rawX);TEST_ASSERT_EQUAL_FLOAT(0,t.pitchCorrection);
  TEST_ASSERT_EQUAL(69,DEBUG_MOTOR_ALLOCATION);TEST_ASSERT_EQUAL(70,DEBUG_FLOW_HOLD);TEST_ASSERT_EQUAL(71,DEBUG_MOTOR_OUTPUT);
}
void flow_hold_comprehensive_flags_and_pi() {
  Rig r;r.gates.rxValid=true;r.gates.noFailsafe=true;
  r.in.rawX=100;r.in.rawY=-100;r.in.config.kp=1;r.in.config.kpY=1;
  r.in.config.deadband=5;r.in.config.deadbandY=5;
  r.in.diagnostics.calibrationState=2;r.in.diagnostics.autoZero=true;
  for(int i=0;i<5;++i)r.frame();
  const auto t=r.hold.telemetry;Blackbox::FlowHoldDebug d;d.capture(t,true,t.correction,t.pitchCorrection);
  TEST_ASSERT_EQUAL(0x7fff,d.fields[5]);TEST_ASSERT_BITS(3,3,d.fields[7]);
  TEST_ASSERT_BITS(0x70,0x50,d.fields[6]);
  TEST_ASSERT_EQUAL_FLOAT(95,t.deadbandedX);TEST_ASSERT_EQUAL_FLOAT(-95,t.deadbandedY);
  TEST_ASSERT_TRUE(t.filteredX>0 && t.filteredX<95);
  TEST_ASSERT_TRUE(t.filteredY<0 && t.filteredY>-95);
  TEST_ASSERT_TRUE(t.newFrame);r.tick();TEST_ASSERT_FALSE(r.hold.telemetry.newFrame);
  r.gates.noFailsafe=false;r.gates.receiver=false;r.tick();
  d.capture(r.hold.telemetry,true,0,0);TEST_ASSERT_BITS(1<<7,0,d.fields[5]);TEST_ASSERT_BITS(3,0,d.fields[6]);
  FlowHoldTelemetry pi;pi.controlMode=1;pi.velocity.lateral=.123f;pi.velocity.longitudinal=-.456f;
  pi.velocity.valid=pi.velocity.timingValid=pi.velocity.gyroTimingValid=pi.velocity.rotationValid=true;
  pi.active=pi.pitchActive=true;pi.velocityPX=1;pi.velocityIX=.5f;pi.velocityPY=-2;pi.velocityIY=-.25f;
  pi.unclamped=pi.correction=1.5f;pi.pitchUnclamped=pi.pitchCorrection=-2.25f;
  d.capture(pi,true,pi.correction,pi.pitchCorrection);
  TEST_ASSERT_EQUAL(123,d.fields[0]);TEST_ASSERT_EQUAL(-456,d.fields[1]);
  TEST_ASSERT_EQUAL(1500,d.fields[2]);TEST_ASSERT_EQUAL(-2250,d.fields[3]);TEST_ASSERT_BITS(0xf07,0xf07,d.fields[6]);
  TEST_ASSERT_EQUAL_FLOAT(1,pi.velocityPX);TEST_ASSERT_EQUAL_FLOAT(.5f,pi.velocityIX);
  pi.flowAgeMs=UINT32_MAX;d.capture(pi,true,0,0);TEST_ASSERT_EQUAL(32767,d.fields[4]);
  Rig v;v.in.config.velocity.mode=1;v.in.config.heightSettings.activateMs=0;
  v.in.config.velocity.kpX=v.in.config.velocity.kpY=.5f;
  v.in.config.velocity.kiX=v.in.config.velocity.kiY=.1f;
  v.in.velocity.valid=v.in.velocity.heightValid=v.in.velocity.timingValid=v.in.velocity.gyroTimingValid=v.in.velocity.rotationValid=true;
  v.in.velocity.lateral=.2f;v.in.velocity.longitudinal=-.3f;v.in.velocity.dt=.04f;
  v.in.height.valid=true;v.in.height.height=.5f;
  for(int i=0;i<4;++i) {
    v.in.velocity.timestampUs=v.in.height.timestampUs=v.now+40000;
    ++v.in.velocity.sequence;v.frame();
  }
  const auto& actual=v.hold.telemetry;
  TEST_ASSERT_TRUE(actual.active);TEST_ASSERT_TRUE(actual.pitchActive);
  TEST_ASSERT_EQUAL_FLOAT(-.2f,actual.errorX);TEST_ASSERT_EQUAL_FLOAT(.3f,actual.errorY);
  TEST_ASSERT_EQUAL_FLOAT(-.1f,actual.velocityPX);TEST_ASSERT_EQUAL_FLOAT(.15f,actual.velocityPY);
  TEST_ASSERT_TRUE(actual.velocityIX<0);TEST_ASSERT_TRUE(actual.velocityIY>0);
  TEST_ASSERT_FLOAT_WITHIN(.000001f,actual.velocityPX+actual.velocityIX,actual.unclamped);
  TEST_ASSERT_FLOAT_WITHIN(.000001f,actual.velocityPY+actual.velocityIY,actual.pitchUnclamped);
  d.capture(actual,true,actual.correction,actual.pitchCorrection);
  TEST_ASSERT_EQUAL(200,d.fields[0]);TEST_ASSERT_EQUAL(-300,d.fields[1]);
  TEST_ASSERT_EQUAL(Blackbox::FlowLog::q(actual.correction,1000),d.fields[2]);

}
void motor_log_preserves_extended_pwm() {
  using Blackbox::MotorLog;
  for(int v=1000;v<=2100;++v) TEST_ASSERT_EQUAL(v,MotorLog::command(v,false,2100));
  TEST_ASSERT_EQUAL(2100,MotorLog::high(false,2100));
  TEST_ASSERT_EQUAL(2000,MotorLog::high(true,2100));
  TEST_ASSERT_EQUAL(2000,MotorLog::command(2100,true,2100));
  TEST_ASSERT_EQUAL(2000,MotorLog::high(false,1920));
  TEST_ASSERT_EQUAL(1000,MotorLog::command(1000,false,2100));
}
void motor_output_stage_debug() {
  allocationSetup(0,0,0,0);model.state.maxThrottle=2100;
  for(int i=0;i<4;++i)model.state.outputDisarmed[i]=1000;
  model.config.debugMode=DEBUG_MOTOR_OUTPUT;Output::Mixer m(model);
  auto config=Output::Mixers::getMixer(FC_MIXER_QUADX,model.state.customMixer);
  float out[OUTPUT_CHANNELS]={1,.9f,0,-1};
  m.writeOutput(config,out);
  TEST_ASSERT_EQUAL(2100,model.state.outputUs[0]);
  for(int i=0;i<4;++i){TEST_ASSERT_EQUAL(model.state.outputUs[i],model.state.debug[i]);TEST_ASSERT_EQUAL(0,model.state.debug[i+4]);}
  model.state.modeMask=0;m.writeOutput(config,out);
  for(int i=0;i<4;++i){TEST_ASSERT_EQUAL(1000,model.state.debug[i]);TEST_ASSERT_EQUAL(0,model.state.debug[i+4]);}
}
void auto_zero_policy_persistence_and_reboot() {
  using Store=ConfigStorage<MemoryEeprom>;MemoryEeprom e;Store store(e);store.begin();
  ModelConfig old;old.flowHold.enable=0;old.output.minThrottle=1130;
  memcpy(e.bytes+4,&old,Store::V9_SIZE);e.bytes[0]=0xa5;e.bytes[1]=9;
  e.bytes[2]=Store::V9_SIZE&255;e.bytes[3]=Store::V9_SIZE>>8;
  ModelConfig loaded;loaded.flowAutoZeroOnBoot=0;
  TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(loaded));
  TEST_ASSERT_EQUAL(1,loaded.flowAutoZeroOnBoot);TEST_ASSERT_EQUAL_MEMORY(&old,&loaded,Store::V9_SIZE);
  for(int enabled : {0,1}) {
    loaded.flowAutoZeroOnBoot=enabled;store.write(loaded);ModelConfig restored;
    TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(restored));TEST_ASSERT_EQUAL(enabled,restored.flowAutoZeroOnBoot);
    Motion m;m.beginStartupCalibration(0,enabled);startupTick(m,1500000);startupFrames(m,1500000);
    TEST_ASSERT_EQUAL(enabled,m.biasCalibrated);
    TEST_ASSERT_EQUAL(0,restored.flowHold.enable);
    if(!enabled){TEST_ASSERT_TRUE(m.startCalibration(9000000));startupFrames(m,9000000);TEST_ASSERT_TRUE(m.biasCalibrated);}
    m.beginStartupCalibration(0,enabled);TEST_ASSERT_FALSE(m.biasCalibrated);TEST_ASSERT_EQUAL_FLOAT(0,m.biasX);
  }
}
void auto_zero_motion_and_manual_arm_guards() {
  Motion m;m.beginStartupCalibration(0);startupTick(m,1500000);startupFrames(m,1500000,10,-20,20);
  TEST_ASSERT_EQUAL(19,m.zeroCount);TEST_ASSERT_FALSE(m.biasCalibrated);
  m.imu.gyro.x=.2f;m.imu.timestampUs=2340000;
  startupTick(m,2340000);TEST_ASSERT_EQUAL(Motion::COLLECTING,m.calibration);
  TEST_ASSERT_EQUAL(0,m.zeroCount);
  TEST_ASSERT_EQUAL_STRING("gyro_not_stationary",m.calibrationReason);
  TEST_ASSERT_FALSE(m.biasCalibrated);
  startupTick(m,4000000,true);TEST_ASSERT_FALSE(m.startCalibration(4000000,true));
  startupTick(m,5000000);TEST_ASSERT_TRUE(m.startCalibration(5000000));
  startupFrames(m,5000000,30,40);TEST_ASSERT_TRUE(m.biasCalibrated);
  m.resetBias();startupTick(m,10000000);TEST_ASSERT_EQUAL(Motion::IDLE,m.calibration);
}
void auto_zero_bias_reaches_direct_and_timeout() {
  Motion m;m.beginStartupCalibration(0);startupTick(m,1500000);startupFrames(m,1500000,30,-40);
  setupModel();Controller c(model);c.begin();Rig r;r.in.rawX=30;r.in.rawY=-40;
  r.in.biasX=m.biasX;r.in.biasY=m.biasY;r.in.calibrated=m.biasCalibrated;r.in.config.kpY=.01f;
  for(int i=0;i<4;++i){r.frame();nowUs=r.now;model.flowHoldInputMailbox.publish(r.in);c.outerLoop();}
  TEST_ASSERT_EQUAL_FLOAT(0,model.flowHoldControlTelemetry.correctedX);
  TEST_ASSERT_EQUAL_FLOAT(0,model.flowHoldControlTelemetry.correctedY);
  TEST_ASSERT_TRUE(model.flowHoldControlTelemetry.active);
  nowUs+=120000;r.in.publishedUs=r.in.imuUs=nowUs;model.flowHoldInputMailbox.publish(r.in);c.outerLoop();
  TEST_ASSERT_FALSE(model.flowHoldControlTelemetry.active);
  TEST_ASSERT_EQUAL_FLOAT(0,model.flowHoldControlTelemetry.correction);
}
void auto_zero_parser_noise_and_unique_samples() {
  Motion m;m.beginStartupCalibration(0);startupTick(m,1500000);
  Device::FlowState state;Device::FlowUart parser(state);parser.begin(0);
  for(unsigned i=0;i<101;++i) {
    const uint32_t now=1540000+i*40000;
    Diagnostic::ImuSample imu;imu.valid=true;imu.timestampUs=now;imu.sequence=i+1;imu.accel.z=Motion::GRAVITY;
    m.predict(imu,now);startupTick(m,now);
    int16_t x=30+(i%2?50:-50),y=-40+(i%2?-50:50);
    uint8_t packet[14]={0x77,14,uint8_t(x&255),uint8_t(uint16_t(x)>>8),uint8_t(y&255),uint8_t(uint16_t(y)>>8),0,0,0,0,0,0,0,0};
    for(auto b:packet)parser.push(b,now);
    TEST_ASSERT_EQUAL(i,state.validFrames);TEST_ASSERT_EQUAL(i?i-1:0,m.zeroCount);
    packet[13]=0x99;for(auto b:packet)parser.push(b,now);
    m.onFlow(state.sample,state.validFrames,{},now,true);
    m.onFlow(state.sample,state.validFrames,{},now,true); // cannot double count
    TEST_ASSERT_EQUAL(i,m.zeroCount);
  }
  TEST_ASSERT_FALSE(m.biasCalibrated);TEST_ASSERT_EQUAL_STRING("flow_variance_too_high",m.calibrationReason);
  TEST_ASSERT_EQUAL_FLOAT(0,m.biasX);TEST_ASSERT_EQUAL_FLOAT(0,m.biasY);
  TEST_ASSERT_FLOAT_WITHIN(.001,50,m.stddevX);TEST_ASSERT_FLOAT_WITHIN(.001,50,m.stddevY);
  TEST_ASSERT_TRUE(state.invalidFrames>=100);
}
#include "hover_tests.h"
#include "tof_height_diag_tests.h"
#include "saved_bias_tests.h"
#include "yaw_trim_tests.h"
void accel_drivers_report_failed_and_short_reads_without_changing_sample(){
 struct Bus:Device::BusDevice {
  int8_t length=6;
  BusType getType()const override{return BUS_SPI;}
  int8_t read(uint8_t,uint8_t,uint8_t n,uint8_t* out)override{for(int i=0;i<length&&i<n;++i)out[i]=uint8_t(i+1);return length;}
  int8_t readFast(uint8_t a,uint8_t r,uint8_t n,uint8_t* out)override{return read(a,r,n,out);}
  bool write(uint8_t,uint8_t,uint8_t,const uint8_t*)override{return true;}
 } bus;
 Device::GyroMPU6050 mpu;Device::GyroBMI160 bmi;Device::GyroLSM6DSO lsm;
 for(Device::GyroDevice* dev:{static_cast<Device::GyroDevice*>(&mpu),static_cast<Device::GyroDevice*>(&bmi),static_cast<Device::GyroDevice*>(&lsm)}){
  dev->setBus(&bus,0x68);
  for(int n=-1;n<6;++n){bus.length=n;VectorInt16 v(101,202,303);
   TEST_ASSERT_EQUAL(0,dev->readAccel(v));TEST_ASSERT_EQUAL(101,v.x);TEST_ASSERT_EQUAL(202,v.y);TEST_ASSERT_EQUAL(303,v.z);
  }
  bus.length=6;VectorInt16 v;TEST_ASSERT_EQUAL(1,dev->readAccel(v));TEST_ASSERT_TRUE(v.x!=0&&v.y!=0&&v.z!=0);
 }
}

void fusion_uses_coherent_accel_snapshot_not_live_accel(){
 model.initialize();model.state.accelPresent=true;model.state.accelTimer.setRate(400);
 model.state.gyroImu=VectorFloat(0,0,0);model.state.accel=VectorFloat(NAN,NAN,NAN);
 for(auto mode:{FUSION_MAHONY,FUSION_MADGWICK}){
  model.config.fusion.mode=mode;Fusion fusion(model);fusion.begin();
  for(unsigned i=0;i<20;++i)fusion.update(VectorFloat(0,0,Diagnostic::MotionEstimator::GRAVITY));
  TEST_ASSERT_TRUE(std::isfinite(model.state.angleQ.getMagnitude()));
  TEST_ASSERT_TRUE(Diagnostic::MotionEstimator::finite(model.state.angle));
 }
}

void sonar_pulse_conversion_timeout_and_wrap(){
  Device::HcSr04Pulse p;uint32_t width=0,stamp=0;
  TEST_ASSERT_TRUE(p.start(100));TEST_ASSERT_FALSE(p.start(101));
  p.edge(false,110);p.edge(true,200);p.edge(false,3700);
  TEST_ASSERT_EQUAL(1,p.poll(3800,width,stamp));TEST_ASSERT_EQUAL(3500,width);TEST_ASSERT_EQUAL(3700,stamp);
  TEST_ASSERT_EQUAL(600,Device::HcSr04Pulse::millimeters(width));
  TEST_ASSERT_TRUE(p.start(5000));TEST_ASSERT_EQUAL(0,p.poll(29999,width,stamp));TEST_ASSERT_EQUAL(-1,p.poll(30000,width,stamp));
  TEST_ASSERT_TRUE(p.start(40000));p.edge(true,40100);TEST_ASSERT_EQUAL(-1,p.poll(65000,width,stamp));p.edge(false,65001);TEST_ASSERT_EQUAL(0,p.poll(65002,width,stamp));
  TEST_ASSERT_TRUE(p.start(UINT32_MAX-1000));p.edge(true,UINT32_MAX-500);p.edge(false,499);
  TEST_ASSERT_EQUAL(1,p.poll(600,width,stamp));TEST_ASSERT_EQUAL(1000,width);TEST_ASSERT_EQUAL(499,stamp);
}
void sonar_pin_guard_and_existing_height_filter(){
  Device::SonarDevice sonar;HoverSettings c;c.tofEnable=1;
  int8_t conflict[]={17,18,39};sonar.begin(c,conflict,3);
  TEST_ASSERT_TRUE(sonar.filter.state.sonarPinConflict);TEST_ASSERT_FALSE(sonar.filter.state.initialized);
  TEST_ASSERT_FALSE(sonar.update(100,c,0,0,true));
  TofFilter f;f.state.initialized=true;f.sample(600,11,1000,0,0,true,c);
  TEST_ASSERT_TRUE(f.state.valid);const float height=f.state.filtered;
  f.sample(4000,0,51000,0,0,true,c);TEST_ASSERT_FALSE(f.state.valid);TEST_ASSERT_TRUE(f.state.fresh(51000));TEST_ASSERT_EQUAL_FLOAT(height,f.state.filtered);
  TEST_ASSERT_FALSE(f.state.fresh(151000));
  f.sample(600,11,201000,.2f,.1f,true,c);TEST_ASSERT_FLOAT_WITHIN(.0001f,.6f*std::cos(.2f)*std::cos(.1f),f.state.filtered);
}
int main() {
  UNITY_BEGIN();
  RUN_TEST(sonar_pulse_conversion_timeout_and_wrap);RUN_TEST(sonar_pin_guard_and_existing_height_filter);
  RUN_TEST(accel_drivers_report_failed_and_short_reads_without_changing_sample);
  RUN_TEST(fusion_uses_coherent_accel_snapshot_not_live_accel);
  RUN_TEST(tof_diag_filter_reasons);RUN_TEST(tof_diag_no_sample_stale_and_two_timeouts);
  RUN_TEST(tof_diag_source_transitions_and_estimator_bounds);RUN_TEST(tof_diag_bus_phases_and_scheduler_observations);
  RUN_TEST(tof_diag_encode_cli_and_controller_copy);
  RUN_TEST(yaw_trim_zero_identity);RUN_TEST(yaw_trim_sign_pilot_and_pid_isolation);RUN_TEST(yaw_trim_limits_and_allocation);
  RUN_TEST(yaw_trim_disarm_stop_and_failsafe);RUN_TEST(yaw_trim_persistence_migration_and_input_guards);RUN_TEST(yaw_trim_diagnostics);
  RUN_TEST(saved_bias_boot_precedence_and_gates);RUN_TEST(saved_bias_invalid_fallback);
  RUN_TEST(saved_bias_cli_guards_and_validation_epoch);RUN_TEST(saved_bias_storage_reboot_clear_and_migration);
  RUN_TEST(tof_grace_raw_rejection_and_strict_expiry);RUN_TEST(tof_grace_recovery_preserves_filter);
  RUN_TEST(tof_range_and_status);RUN_TEST(tof_tilt_and_imu);RUN_TEST(tof_freshness_recovery_wrap);RUN_TEST(tof_filter_velocity_sign);
  RUN_TEST(altitude_capture_and_directions);
  RUN_TEST(altitude_recapture_stability_and_wrap);
  RUN_TEST(altitude_baseline_headroom);RUN_TEST(altitude_limit_antiwindup);RUN_TEST(altitude_safety_gates);RUN_TEST(altitude_pilot_override_and_disabled_identity);
  RUN_TEST(hover_height_source_policies);RUN_TEST(hover_settings_persistence_migration);RUN_TEST(hover_setting_validation);RUN_TEST(hover_debug_and_status);
  RUN_TEST(hover_actual_controller_combinations);RUN_TEST(tof_driver_nonblocking_and_failure);
  RUN_TEST(auto_zero_parser_noise_and_unique_samples);
  RUN_TEST(auto_zero_policy_persistence_and_reboot);RUN_TEST(auto_zero_motion_and_manual_arm_guards);
  RUN_TEST(auto_zero_bias_reaches_direct_and_timeout);
  RUN_TEST(flow_hold_debug_uart_to_target);RUN_TEST(flow_hold_debug_gates_and_timeout);
  RUN_TEST(flow_hold_comprehensive_flags_and_pi);RUN_TEST(flow_hold_debug_encoding_nonmutation);RUN_TEST(motor_log_preserves_extended_pwm);RUN_TEST(motor_output_stage_debug);
  RUN_TEST(direct_signed_gains_height_independent);
  RUN_TEST(direct_signed_gain_save_load);RUN_TEST(direct_single_axis_actual_target_isolation);
  RUN_TEST(allocation_ab_full_throttle);RUN_TEST(allocation_legacy_reference_sweep);RUN_TEST(allocation_ab_order_and_stop);
  RUN_TEST(allocation_neutral); RUN_TEST(allocation_roll_unsaturated);
  RUN_TEST(allocation_high_throttle); RUN_TEST(allocation_low_throttle);
  RUN_TEST(allocation_excess_span_and_antiwindup); RUN_TEST(allocation_combined_asymmetric_extrema);
  RUN_TEST(allocation_output_limit); RUN_TEST(allocation_bounds_sweep_and_modes);
  RUN_TEST(allocation_disarm_override); RUN_TEST(allocation_pitch_yaw_geometry);
  RUN_TEST(dterm_measurement_derivative_sign);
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
  RUN_TEST(save_regression_modes_runtime_and_reload);RUN_TEST(persistent_settings_save_power_cycle_restore); RUN_TEST(persistent_nondefault_axes_and_alias);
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
