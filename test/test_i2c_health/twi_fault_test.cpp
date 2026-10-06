#include <ArduinoFake.h>
#include <unity.h>
#include <vector>
#define ESPFC_TWI_FAULT_TEST
#include "../../lib/EspWire/src/esp_twi.cpp"
using namespace fakeit;
static bool sdaReleased,sclReleased,stuckSda,stuckScl;
static unsigned pulses,releaseAfter,failAfter,readIndex,clockNow;
static std::vector<bool> scripted;
void twiTestSda(bool release){sdaReleased=release;}
void twiTestScl(bool release){if(release&&!sclReleased)++pulses;sclReleased=release;}
bool twiTestReadScl(){return sclReleased&&!stuckScl&&(!failAfter||pulses<failAfter);}
bool twiTestReadSda(){if(readIndex<scripted.size())return scripted[readIndex++];return sdaReleased&&(!stuckSda||(releaseAfter&&pulses>=releaseAfter));}
static void setupPins(){ArduinoFakeReset();sdaReleased=sclReleased=true;stuckSda=stuckScl=false;pulses=releaseAfter=failAfter=readIndex=clockNow=0;scripted.clear();When(Method(ArduinoFake(),micros)).AlwaysDo([]{return (unsigned long)clockNow++;});When(Method(ArduinoFake(),pinMode)).AlwaysReturn();When(Method(ArduinoFake(),delayMicroseconds)).AlwaysReturn();esp_twi_init(1,2);}
void twi_stuck_scl_is_timeout_and_bounded(){setupPins();stuckScl=true;uint8_t b=42;TEST_ASSERT_EQUAL(5,esp_twi_readFrom(0x69,&b,1,true));TEST_ASSERT_TRUE(clockNow<500);TEST_ASSERT_TRUE(sclReleased&&sdaReleased);}
void twi_stuck_sda_recovery_is_nine_pulses_and_status_is_read_only(){setupPins();stuckSda=true;uint8_t b=42;TEST_ASSERT_EQUAL(4,esp_twi_readFrom(0x69,&b,1,true));TEST_ASSERT_EQUAL(I2C_SDA_HELD_LOW,esp_twi_status());TEST_ASSERT_EQUAL(0,pulses);TEST_ASSERT_FALSE(esp_twi_recover());TEST_ASSERT_EQUAL(10,pulses);/* nine recovery clocks plus STOP clock */TEST_ASSERT_TRUE(clockNow<2000);}
void twi_slave_releases_after_three_clocks(){setupPins();stuckSda=true;releaseAfter=3;TEST_ASSERT_TRUE(esp_twi_recover());TEST_ASSERT_EQUAL(4,pulses);TEST_ASSERT_EQUAL(I2C_OK,esp_twi_status());}
void twi_clock_failure_mid_transfer_never_returns_success(){setupPins();failAfter=3;uint8_t b=42;TEST_ASSERT_EQUAL(5,esp_twi_readFrom(0x69,&b,1,true));TEST_ASSERT_TRUE(sclReleased&&sdaReleased);}
void twi_healthy_read_and_nack_are_distinct(){setupPins();uint8_t b=0;scripted={true,false,false,true,false,true,true,false,true,false,true};TEST_ASSERT_EQUAL(0,esp_twi_readFrom(0x69,&b,1,true));TEST_ASSERT_EQUAL_HEX8(0x5A,b);setupPins();TEST_ASSERT_EQUAL(2,esp_twi_readFrom(0x69,&b,1,true));}
void twi_transaction_budget_expires_with_scl_high(){setupPins();When(Method(ArduinoFake(),micros)).AlwaysDo([]{clockNow+=300;return (unsigned long)clockNow;});uint8_t b=42;TEST_ASSERT_EQUAL(5,esp_twi_readFrom(0x69,&b,1,true));TEST_ASSERT_TRUE(clockNow<4000);}
void runTwiTests(){RUN_TEST(twi_transaction_budget_expires_with_scl_high);RUN_TEST(twi_stuck_scl_is_timeout_and_bounded);RUN_TEST(twi_stuck_sda_recovery_is_nine_pulses_and_status_is_read_only);RUN_TEST(twi_slave_releases_after_three_clocks);RUN_TEST(twi_clock_failure_mid_transfer_never_returns_success);RUN_TEST(twi_healthy_read_and_nack_are_distinct);}
