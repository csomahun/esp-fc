#include "GyroAngleTest.h"
static Diagnostic::ImuSample angleSample(uint32_t t,uint32_t seq,float r=1,float p=-2,float y=.5f){
 Diagnostic::ImuSample s;s.valid=true;s.sequence=seq;s.gyroTimestampValid=true;s.gyroTimestampUs=t;s.timestampUs=t-3000;s.gyro=VectorFloat(r,p,y);return s;
}
void gyro_angle_integrates_and_freezes(){
 Diagnostic::GyroAngleTest g;TEST_ASSERT_TRUE(g.start(1000,false,true));
 for(unsigned i=0;i<=1000;++i)g.observe(angleSample(1000+i*1000,i+1),1000+i*1000,false,true);
 TEST_ASSERT_FLOAT_WITHIN(.000001,1,g.angle[0]);TEST_ASSERT_FLOAT_WITHIN(.000001,-2,g.angle[1]);TEST_ASSERT_FLOAT_WITHIN(.000001,.5,g.angle[2]);
 TEST_ASSERT_EQUAL_UINT32(1000000,g.coveredUs);TEST_ASSERT_EQUAL_UINT32(1001,g.samples);
 g.stop(1002500,false,true);TEST_ASSERT_FALSE(g.active);
 g.observe(angleSample(1003000,1002,100),1003000,false,true);TEST_ASSERT_FLOAT_WITHIN(.000001,1,g.angle[0]);
 char text[1024];g.format(text,sizeof(text),5000000);TEST_ASSERT_NOT_NULL(strstr(text,"quality=VALID"));TEST_ASSERT_NOT_NULL(strstr(text,"trailing_us=1500"));
}
void gyro_angle_causal_wrap_and_duplicates(){
 Diagnostic::GyroAngleTest g;const uint32_t start=UINT32_MAX-1500;g.start(start,false,true);
 g.observe(angleSample(start-1,1),start,false,true);TEST_ASSERT_EQUAL(0,g.samples);
 g.observe(angleSample(start,2,1),start,false,true);g.observe(angleSample(start,2,99),start+500,false,true);
 g.observe(angleSample(start+2000,3,9),start+2000,false,true);
 TEST_ASSERT_FLOAT_WITHIN(1e-8,.002,g.angle[0]);TEST_ASSERT_EQUAL(2,g.samples);TEST_ASSERT_EQUAL(2000,g.maxGap);
 TEST_ASSERT_FALSE(g.start(start+2100,false,true));
 g.stop(start+2500,false,true);TEST_ASSERT_TRUE(g.start(5000,false,true));TEST_ASSERT_EQUAL(0,g.samples);TEST_ASSERT_EQUAL_FLOAT(0,g.angle[0]);
}
void gyro_angle_rejects_missing_invalid_and_arm(){
 Diagnostic::GyroAngleTest g;TEST_ASSERT_FALSE(g.start(0,true,true));TEST_ASSERT_FALSE(g.start(0,false,false));
 g.start(0,false,true);g.observe(angleSample(0,1),0,false,true);g.observe(angleSample(11000,2),11000,false,true);
 TEST_ASSERT_FALSE(g.active);TEST_ASSERT_EQUAL(1,g.gaps);TEST_ASSERT_EQUAL_FLOAT(0,g.angle[0]);
 g.start(20000,false,true);g.tick(30001,false,true);TEST_ASSERT_FALSE(g.active);TEST_ASSERT_EQUAL(1,g.gaps);
 g.start(40000,false,true);auto s=angleSample(40000,1);s.gyro.x=NAN;g.observe(s,40000,false,true);TEST_ASSERT_EQUAL(1,g.invalid);
 g.start(50000,false,true);g.tick(50001,true,true);TEST_ASSERT_FALSE(g.active);
 g.start(60000,false,true);g.tick(60001,false,false);TEST_ASSERT_FALSE(g.active);
 g.start(65000,false,true);g.observe(angleSample(65000,1),75001,false,true);TEST_ASSERT_EQUAL(1,g.invalid);
 g.start(65000,false,true);g.observe(angleSample(65000,1),65000,false,true);g.observe(angleSample(65000,2),65001,false,true);TEST_ASSERT_EQUAL(1,g.invalid);
 g.start(70000,false,true);s=angleSample(70000,1);s.gyroTimestampValid=false;g.observe(s,70000,false,true);TEST_ASSERT_EQUAL(1,g.invalid);
}
void gyro_angle_signed_ninety_and_input_unchanged(){
 for(unsigned axis=0;axis<2;++axis)for(int sign=-1;sign<=1;sign+=2){
  Diagnostic::GyroAngleTest g;g.start(1000,false,true);
  for(unsigned i=0;i<=2000;++i){auto s=angleSample(1000+i*1000,i+1,axis==0?sign*.785398163f:0,axis==1?sign*.785398163f:0,0);unsigned char before[sizeof(s)];memcpy(before,&s,sizeof(s));g.observe(s,s.gyroTimestampUs,false,true);TEST_ASSERT_EQUAL_MEMORY(before,&s,sizeof(s));}
  g.stop(2001000,false,true);TEST_ASSERT_FLOAT_WITHIN(1e-6,sign*1.570796326,g.angle[axis]);
 }
}
