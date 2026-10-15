#include <unity.h>
#include <cstring>
#include <string>
#include "Control/RcDeadband.h"
#include "Storage.h"
#include <ArduinoFake.h>
#include "Input.h"
#include "Hal/Pgm.h"
struct CliTestStream {
  int printed=-1;
  void print(bool v) { printed=v; }
  template<class T> void print(const T&) {}
  template<class T> void print(const T&, int) {}
};
#include "cli_param.h"
using namespace Espfc;
using Control::RcDeadband;
void setUp() { ArduinoFakeReset(); fakeit::When(Method(ArduinoFake(), micros)).AlwaysReturn(1000); }
void tearDown() {}
struct Eeprom {
  uint8_t bytes[2048] = {};
  bool begin(size_t) { return true; }
  uint8_t read(size_t i) { return bytes[i]; }
  void write(size_t i,uint8_t b) { bytes[i]=b; }
  bool commit() { return true; }
};
using Store=ConfigStorage<Eeprom>;
namespace Espfc {
struct ReceiverHarness {
  Model& _model;
  Device::InputDevice* _device;
  Filter _filter[INPUT_CHANNELS];
  ReceiverHarness(Model& m, Device::InputDevice* d):_model(m),_device(d) {
    for(auto& f:_filter) f.begin(FilterConfig(FILTER_NONE,0),800);
  }
  void processInputs();
  int16_t getFailsafeValue(uint8_t c);
};
#include "receiver_methods.h"
}
struct Receiver: Device::InputDevice {
  uint16_t values[4]={1501,1497,1488,1200};
  InputStatus update() override {return INPUT_RECEIVED;}
  uint16_t get(uint8_t c) const override {return values[c];}
  void get(uint16_t* out,size_t n) const override {memcpy(out,values,n*sizeof(uint16_t));}
  size_t getChannelCount() const override {return 4;}
  bool needAverage() const override {return false;}
};
void actual_receiver_preserves_raw() {
  Model m;Receiver d;ReceiverHarness h(m,&d);
  m.config.input.deadband=5;m.config.inputYawDeadband=15;m.config.input.midRc=1500;
  m.state.inputFrameCount=5;m.state.inputChannelCount=4;
  for(int i=0;i<4;++i){m.config.input.channel[i].map=i;m.config.input.channel[i].min=1000;m.config.input.channel[i].max=2000;}
  h.processInputs();
  for(int i=0;i<3;++i) TEST_ASSERT_EQUAL(1500,m.state.inputBuffer[i]);
  TEST_ASSERT_EQUAL(1200,m.state.inputBuffer[AXIS_THRUST]);
  TEST_ASSERT_EQUAL(1488,m.state.inputRaw[AXIS_YAW]);
  TEST_ASSERT_EQUAL(1501,m.state.inputRaw[AXIS_ROLL]);
  TEST_ASSERT_TRUE(m.state.inputChannelsValid);
  d.values[2]=1484;h.processInputs();TEST_ASSERT_EQUAL(1499,m.state.inputBuffer[AXIS_YAW]);
  m.config.input.midRc=1490;d.values[2]=1475;h.processInputs();
  TEST_ASSERT_EQUAL(1500,m.state.inputBuffer[AXIS_YAW]);
  TEST_ASSERT_EQUAL(1475,m.state.inputRaw[AXIS_YAW]);
}
void boundaries_and_independence() {
  ModelConfig c; c.input.deadband=5; c.inputYawDeadband=15;
  for(int v: {1500,1501,1497,1499,1495,1505}) {
    TEST_ASSERT_EQUAL(1500,RcDeadband::apply(c,AXIS_ROLL,v));
    TEST_ASSERT_EQUAL(1500,RcDeadband::apply(c,AXIS_PITCH,v));
  }
  for(int v: {1485,1488,1489,1500,1515}) TEST_ASSERT_EQUAL(1500,RcDeadband::apply(c,AXIS_YAW,v));
  TEST_ASSERT_EQUAL(1499,RcDeadband::apply(c,AXIS_YAW,1484));
  TEST_ASSERT_EQUAL(1501,RcDeadband::apply(c,AXIS_YAW,1516));
  TEST_ASSERT_EQUAL(1499,RcDeadband::apply(c,AXIS_ROLL,1494));
  TEST_ASSERT_EQUAL(1501,RcDeadband::apply(c,AXIS_PITCH,1506));
  TEST_ASSERT_EQUAL(1488,RcDeadband::apply(c,AXIS_THRUST,1488));
  TEST_ASSERT_EQUAL(1501,RcDeadband::apply(c,AXIS_AUX_1,1501));
  c.inputYawDeadband=0;
  TEST_ASSERT_EQUAL(1488,RcDeadband::apply(c,AXIS_YAW,1488));
  TEST_ASSERT_EQUAL(1500,RcDeadband::apply(c,AXIS_ROLL,1501));
}
void msp_save_reboot_read() {
  ModelConfig c; Msp::MspMessage m;
  uint8_t payload[]={5,15,0,0,0}; memcpy(m.buffer,payload,5);m.received=5;
  TEST_ASSERT_TRUE(RcDeadband::readMsp(c,m));
  Eeprom e;Store store(e);store.begin();TEST_ASSERT_EQUAL(STORAGE_SAVE_SUCCESS,store.write(c));
  ModelConfig loaded;TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(loaded));
  Msp::MspResponse r;RcDeadband::writeMsp(loaded,r);
  TEST_ASSERT_EQUAL(5,r.len);TEST_ASSERT_EQUAL_MEMORY(payload,r.data,5);
  m.read=0;m.buffer[0]=7;TEST_ASSERT_TRUE(RcDeadband::readMsp(loaded,m));
  TEST_ASSERT_EQUAL(7,loaded.input.deadband);TEST_ASSERT_EQUAL(15,loaded.inputYawDeadband);
  m.read=0;m.buffer[1]=20;TEST_ASSERT_TRUE(RcDeadband::readMsp(loaded,m));
  TEST_ASSERT_EQUAL(7,loaded.input.deadband);TEST_ASSERT_EQUAL(20,loaded.inputYawDeadband);
}
void malformed_msp_is_atomic() {
  ModelConfig c;c.input.deadband=5;c.inputYawDeadband=15;
  Msp::MspMessage m;m.buffer[0]=7;m.buffer[1]=22;
  for(int n=0;n<5;++n){m.received=n;m.read=0;TEST_ASSERT_FALSE(RcDeadband::readMsp(c,m));}
  m.received=5;m.buffer[0]=255;TEST_ASSERT_FALSE(RcDeadband::readMsp(c,m));
  TEST_ASSERT_EQUAL(5,c.input.deadband);TEST_ASSERT_EQUAL(15,c.inputYawDeadband);
}
void legacy_migration_preserves_prefix() {
  for(unsigned version=1;version<=7;++version) {
    ModelConfig old;old.input.deadband=9;old.input.midRc=1499;old.pin[PIN_OUTPUT_0]=12;
    Eeprom e;Store store(e);store.begin();
    size_t size=version==1?Store::LEGACY_SIZE:version==2?Store::V2_SIZE:version==3?Store::V3_SIZE:Store::V4_SIZE+(version-4)*4;
    e.bytes[0]=0xa5;e.bytes[1]=version;e.bytes[2]=size&255;e.bytes[3]=size>>8;
    const size_t prefix=version>=4?Store::V4_SIZE:size;
    memcpy(e.bytes+4,&old,prefix);
    ModelConfig loaded;loaded.inputYawDeadband=99;
    TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(loaded));
    TEST_ASSERT_EQUAL_MEMORY(&old,&loaded,prefix);
    TEST_ASSERT_EQUAL(9,loaded.inputYawDeadband);
    store.write(loaded);TEST_ASSERT_EQUAL(14,e.bytes[1]);
  }
}
void defaults_and_size_rejection() {
  ModelConfig c;TEST_ASSERT_EQUAL(c.input.deadband,c.inputYawDeadband);
  Eeprom e;Store store(e);store.begin();store.write(c);
  e.bytes[2]^=1;TEST_ASSERT_EQUAL(STORAGE_ERR_BAD_SIZE,store.load(c));
}
void priority_cli_persistence() {
  ModelConfig c; TEST_ASSERT_TRUE(c.mixerAttitudePriority);
  Eeprom e; Store store(e); store.begin();
  for(const char* value: {"0", "1"}) {
    auto param=CliParamHarness::priority(c);
    const char* args[]={"set","mixer_attitude_priority",value,nullptr};
    param.update(args);
    CliTestStream output; param.print(output);
    TEST_ASSERT_EQUAL_INT(value[0]-'0',output.printed);
    TEST_ASSERT_EQUAL(STORAGE_SAVE_SUCCESS,store.write(c));
    ModelConfig loaded; loaded.mixerAttitudePriority=!c.mixerAttitudePriority;
    TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(loaded));
    TEST_ASSERT_EQUAL(c.mixerAttitudePriority,loaded.mixerAttitudePriority);
  }
}
void priority_v8_migration_and_invalid_byte() {
  Eeprom e; Store store(e); store.begin(); ModelConfig old;
  old.inputYawDeadband=17; old.output.minThrottle=1130; old.output.maxThrottle=1920;
  memcpy(e.bytes+4,&old,Store::V8_SIZE);
  e.bytes[0]=0xa5; e.bytes[1]=8; e.bytes[2]=Store::V8_SIZE&255; e.bytes[3]=Store::V8_SIZE>>8;
  ModelConfig loaded; loaded.mixerAttitudePriority=false;
  TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(loaded));
  TEST_ASSERT_TRUE(loaded.mixerAttitudePriority);
  TEST_ASSERT_EQUAL_MEMORY(&old,&loaded,Store::V8_SIZE);
  store.write(loaded); e.bytes[4+Store::V8_SIZE]=255;
  TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(loaded));
  TEST_ASSERT_TRUE(loaded.mixerAttitudePriority);
}
int main() {
  UNITY_BEGIN();RUN_TEST(priority_cli_persistence);RUN_TEST(priority_v8_migration_and_invalid_byte);RUN_TEST(boundaries_and_independence);RUN_TEST(msp_save_reboot_read);
  RUN_TEST(actual_receiver_preserves_raw);
  RUN_TEST(malformed_msp_is_atomic);RUN_TEST(legacy_migration_preserves_prefix);
  RUN_TEST(defaults_and_size_rejection);return UNITY_END();
}
