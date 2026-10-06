#include <unity.h>
#include <ArduinoFake.h>
#include "Output/Mixer.h"
#include "Output/Mixers.h"
#include <cstring>
using namespace Espfc;
using namespace fakeit;
static Model model;
static const int pins[4] = {12, 13, 21, 14};
void setUp() {
  ArduinoFakeReset();
  When(Method(ArduinoFake(), micros)).AlwaysReturn(100000UL);
  When(Method(ArduinoFake(), millis)).AlwaysReturn(100UL);
  model.initialize();
}
void tearDown() {}
static void checkPins(const ModelConfig& c, const int* expected) {
  for(int i=0;i<4;++i) TEST_ASSERT_EQUAL(expected[i], c.pin[PIN_OUTPUT_0+i]);
}
void fresh_s3_defaults() {
  ModelConfig c;
  TEST_ASSERT_EQUAL(FC_MIXER_QUADX, c.mixerType);
  checkPins(c, pins);
}
struct Memory {
  uint8_t bytes[2048];
  Memory() { memset(bytes, 0xff, sizeof(bytes)); }
  void begin(size_t) {}
  uint8_t read(int a) { return bytes[a]; }
  void write(int a, uint8_t v) { bytes[a]=v; }
  void commit() {}
};
void storage_defaults_and_saved_precedence() {
  Memory mem; ConfigStorage<Memory> store(mem); store.begin();
  ModelConfig c;
  TEST_ASSERT_EQUAL(STORAGE_ERR_BAD_MAGIC, store.load(c)); checkPins(c,pins);
  mem.bytes[0]=0xa5; mem.bytes[1]=99;
  TEST_ASSERT_EQUAL(STORAGE_ERR_BAD_VERSION, store.load(c)); checkPins(c,pins);
  mem.bytes[1]=7; mem.bytes[2]=0; mem.bytes[3]=0;
  TEST_ASSERT_EQUAL(STORAGE_ERR_BAD_SIZE, store.load(c)); checkPins(c,pins);
  const int alternate[4]={21,14,12,13};
  // A deliberately different saved map must survive too: no automatic migration/remap.
  for(const int* expected : {pins,alternate}) {
    ModelConfig saved;
    for(int i=0;i<4;++i) saved.pin[PIN_OUTPUT_0+i]=expected[i];
    store.write(saved);
    TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(model.config));
    model.postLoad(); checkPins(model.config,expected);
    const size_t sizes[]={store.LEGACY_SIZE,store.V2_SIZE,store.V3_SIZE,store.V4_SIZE,store.V5_SIZE,store.V6_SIZE};
    for(int v=1;v<=6;++v) {
      mem.bytes[1]=v; mem.bytes[2]=sizes[v-1]&255; mem.bytes[3]=sizes[v-1]>>8;
      model.initialize();
      TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(model.config));
      model.postLoad(); checkPins(model.config,expected);
    }
  }
}
void quadx_to_driver_channels() {
  model.config.output.protocol=ESC_PROTOCOL_ONESHOT125;
  model.config.output.minThrottle=1130; model.config.output.maxThrottle=2000;
  model.config.output.servoRate=0; model.config.output.motorLimit=100;
  model.config.output.throttleLimitType=THROTTLE_LIMIT_TYPE_NONE;
  model.state.modeMask=1<<MODE_ARMED;
  Output::Mixer mixer(model); mixer.begin();
  const int signs[3][4]={{-1,-1,1,1},{1,-1,1,-1},{-1,1,1,-1}};
  for(int reverse=0;reverse<=1;++reverse) {
    model.config.yawReverse=reverse;
    for(int axis=0;axis<3;++axis) {
      for(int a=0;a<4;++a) model.state.output[a]=0;
      model.state.output[axis]=.1f;
      float out[OUTPUT_CHANNELS];
      mixer.updateMixer(model.state.currentMixer,out);
      mixer.writeOutput(model.state.currentMixer,out);
      for(int i=0;i<4;++i) {
        const float expected=.1f*signs[axis][i]*(axis==AXIS_YAW && !reverse ? -1 : 1);
        TEST_ASSERT_FLOAT_WITHIN(.00001f,expected,out[i]);
        const int pulse=lrintf(1130.f+(expected+1.f)*435.f);
        TEST_ASSERT_EQUAL(pulse,model.state.outputUs[i]);
        TEST_ASSERT_EQUAL(pulse,model.state.escMotor->testPulses[i]);
        TEST_ASSERT_EQUAL(pins[i],model.state.escMotor->pin(i));
      }
    }
  }
  // Distinct disarmed motor-test commands expose swaps hidden by symmetric axis tests.
  model.state.modeMask=0;
  for(int i=0;i<4;++i) model.state.outputDisarmed[i]=1140+137*i;
  float out[OUTPUT_CHANNELS]={};
  mixer.writeOutput(model.state.currentMixer,out);
  for(int i=0;i<4;++i) {
    TEST_ASSERT_EQUAL(1140+137*i,model.state.outputUs[i]);
    TEST_ASSERT_EQUAL(1140+137*i,model.state.escMotor->testPulses[i]);
    TEST_ASSERT_EQUAL(pins[i],model.state.escMotor->pin(i));
  }
}
int main() {
  UNITY_BEGIN();
  RUN_TEST(fresh_s3_defaults);
  RUN_TEST(storage_defaults_and_saved_precedence);
  RUN_TEST(quadx_to_driver_channels);
  return UNITY_END();
}
