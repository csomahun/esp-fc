#pragma once
#include "Controller.h"
#include <ArduinoFake.h>
using namespace fakeit;
static uint32_t positionClock;
struct PositionRig {
 FlowPositionHold hold;FlowPositionSettings c;uint32_t now=100000,seq=1,rev=1;
 PositionRig(){c.enable=1;c.kpX=c.kpY=1;}
 bool step(uint16_t aux,float right=0,float forward=0,float yaw=0,bool valid=true,uint32_t dt=40000,bool armed=true,bool receiver=true){
  now+=dt;++seq;return hold.update(c,rev,now,armed,receiver,true,aux,valid,seq,now,.04,right,forward,yaw,yaw);
 }
 void anchor(){step(1000);step(1900);TEST_ASSERT_TRUE(hold.state.valid);}
};
void position_edges_once_and_recapture(){
 PositionRig r;r.step(1700);TEST_ASSERT_FALSE(r.hold.state.anchored);r.step(1701);
 TEST_ASSERT_EQUAL_UINT32(1,r.hold.state.activations);TEST_ASSERT_EQUAL_FLOAT(0,r.hold.state.x);TEST_ASSERT_EQUAL_FLOAT(0,r.hold.state.y);
 r.step(1900,1,0);TEST_ASSERT_FLOAT_WITHIN(1e-6,.04,r.hold.state.y);r.step(1900,1,0);
 TEST_ASSERT_FLOAT_WITHIN(1e-6,.08,r.hold.state.y);TEST_ASSERT_EQUAL_UINT32(1,r.hold.state.activations);
 r.step(1000);TEST_ASSERT_FALSE(r.hold.state.active);r.step(1900,1,0);TEST_ASSERT_EQUAL_FLOAT(0,r.hold.state.y);
 TEST_ASSERT_EQUAL_UINT32(2,r.hold.state.activations);
 r.c.enable=0;++r.rev;r.step(1900);TEST_ASSERT_FALSE(r.step(1000)); // no delayed PI reset after feature disable
 PositionRig boot;boot.step(1900);TEST_ASSERT_FALSE(boot.hold.state.valid);
 boot.step(1000);boot.step(1900);TEST_ASSERT_TRUE(boot.hold.state.valid);
}
void position_transforms_match_project_quaternion_axes(){
 const float pi=3.141592653589793f;
 for(float yaw:{0.f,pi/2,-pi/2})for(unsigned axis=0;axis<2;++axis){const float f=axis?0:1,r=axis?1:0;
  const auto world=VectorFloat(f,-r,0).getRotated(VectorFloat(0,0,yaw).eulerToQuaternion());float x,y,ff,rr;
  FlowPositionHold::bodyToLocal(f,r,yaw,x,y);TEST_ASSERT_FLOAT_WITHIN(2e-5,world.x,x);TEST_ASSERT_FLOAT_WITHIN(2e-5,-world.y,y);
  FlowPositionHold::localToBody(x,y,yaw,ff,rr);TEST_ASSERT_FLOAT_WITHIN(1e-6,f,ff);TEST_ASSERT_FLOAT_WITHIN(1e-6,r,rr);
 }
 float x,y;FlowPositionHold::bodyToLocal(1,0,pi/2,x,y);TEST_ASSERT_FLOAT_WITHIN(1e-6,0,x);TEST_ASSERT_FLOAT_WITHIN(1e-6,-1,y);
}
void position_integrates_new_samples_and_targets_back_to_anchor(){
 for(float sign:{-1.f,1.f})for(unsigned axis=0;axis<2;++axis){PositionRig r;r.anchor();
  for(unsigned k=0;k<10;++k)r.step(1900,axis?sign:0,axis?0:sign);
  TEST_ASSERT_FLOAT_WITHIN(1e-6,axis?0:sign*.4f,r.hold.state.x);TEST_ASSERT_FLOAT_WITHIN(1e-6,axis?sign*.4f:0,r.hold.state.y);
  TEST_ASSERT_FLOAT_WITHIN(1e-6,axis?0:-sign*.25f,r.hold.state.targetX);TEST_ASSERT_FLOAT_WITHIN(1e-6,axis?-sign*.25f:0,r.hold.state.targetY);
  const auto old=r.hold.state;
  for(unsigned k=0;k<20;++k)r.hold.update(r.c,r.rev,r.now+1000,true,true,true,1900,true,r.seq,r.now,.04,sign,sign,0,0);
  TEST_ASSERT_EQUAL_FLOAT(old.x,r.hold.state.x);TEST_ASSERT_EQUAL_FLOAT(old.y,r.hold.state.y);
 }
 PositionRig yaw;yaw.anchor();yaw.step(1900,0,1,3.14159265f/2);TEST_ASSERT_FLOAT_WITHIN(1e-6,-.04,yaw.hold.state.y);
}
void position_invalid_freeze_expiry_and_explicit_recapture(){
 PositionRig r;r.anchor();r.step(1900,1,1);const auto old=r.hold.state;
 r.step(1900,100,100,0,false,100000);TEST_ASSERT_TRUE(r.hold.state.valid);TEST_ASSERT_EQUAL_FLOAT(old.x,r.hold.state.x);
 TEST_ASSERT_FALSE(r.hold.state.active);TEST_ASSERT_EQUAL_FLOAT(0,r.hold.state.bodyRight);
 r.step(1900,1,1);TEST_ASSERT_TRUE(r.hold.state.active);TEST_ASSERT_EQUAL_UINT32(1,r.hold.state.activations);
 const auto stamp=r.hold.state.lastGoodUs;
 r.hold.update(r.c,r.rev,stamp+249999,true,true,true,1900,false,r.seq,stamp,.04,0,0,0,0);TEST_ASSERT_TRUE(r.hold.state.valid);
 r.hold.update(r.c,r.rev,stamp+250000,true,true,true,1900,true,r.seq+1,stamp+250000,.04,0,0,0,0);TEST_ASSERT_FALSE(r.hold.state.valid);
 TEST_ASSERT_EQUAL_UINT32(1,r.hold.state.losses);r.now=stamp+250000;r.step(1900);TEST_ASSERT_FALSE(r.hold.state.valid);
 r.step(1000);r.step(1900);TEST_ASSERT_TRUE(r.hold.state.valid);TEST_ASSERT_EQUAL_FLOAT(0,r.hold.state.x);
}
void position_disarm_failsafe_nonfinite_and_configuration_require_recapture(){
 for(unsigned fault=0;fault<6;++fault){PositionRig r;r.anchor();
  if(fault==0)r.step(1900,0,0,0,true,40000,false,true);
  if(fault==1)r.step(1900,0,0,0,true,40000,true,false);
  if(fault==2){++r.rev;r.step(1900);}
  if(fault==3)r.step(1900,NAN,0);
  if(fault==4)r.step(1900,0,INFINITY);
  if(fault==5)r.step(1900,0,0,NAN);
  TEST_ASSERT_FALSE(r.hold.state.active);TEST_ASSERT_EQUAL_FLOAT(0,r.hold.state.bodyRight);TEST_ASSERT_TRUE(std::isfinite(r.hold.state.x));
  if(fault<3){r.step(1900);TEST_ASSERT_FALSE(r.hold.state.valid);r.step(1000);r.step(1900);TEST_ASSERT_TRUE(r.hold.state.valid);}
 }
 PositionRig wrap;wrap.now=UINT32_MAX-100000;wrap.anchor();wrap.step(1900,1,0);TEST_ASSERT_FLOAT_WITHIN(1e-6,.04,wrap.hold.state.y);
}
struct PositionControlRig:Rig {
 FlowHold hold;FlowHoldGates g=gates();
 PositionControlRig(){c.position.enable=1;c.position.kpX=c.position.kpY=1;c.velocity.rotEnable=1;c.velocity.rotXRoll=c.velocity.rotYPitch=100;
  ++c.revision;sync();ready(-4,4);g.positionChannelPresent=true;g.positionAux=1000;control();g.positionAux=1900;control();}
 void control(){hold.update(input(),g,now);}
 void step(){frame(-4,4);control();}
};
void position_existing_pi_receives_targets_and_pilot_override_keeps_position(){
 PositionControlRig r;TEST_ASSERT_TRUE(r.hold.telemetry.position.valid);TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.position.x);r.step();
 auto t=r.hold.telemetry;TEST_ASSERT_TRUE(t.targetRightVelocity<0);TEST_ASSERT_TRUE(t.targetForwardVelocity<0);
 TEST_ASSERT_FLOAT_WITHIN(1e-6,t.targetRightVelocity-t.velocity.lateral,t.errorX);
 TEST_ASSERT_FLOAT_WITHIN(1e-6,t.targetForwardVelocity-t.velocity.longitudinal,t.errorY);
 const auto oldX=t.position.x,oldY=t.position.y;r.g.pilotRoll=.5f;r.step();t=r.hold.telemetry;
 TEST_ASSERT_FALSE(t.active);TEST_ASSERT_TRUE(t.pitchActive);TEST_ASSERT_TRUE(t.position.x>oldX);TEST_ASSERT_TRUE(t.position.y>oldY);
 TEST_ASSERT_EQUAL_FLOAT(0,t.targetRightVelocity);TEST_ASSERT_TRUE(t.targetForwardVelocity<0);
 r.g.pilotRoll=0;r.g.pilotPitch=.5f;r.step();t=r.hold.telemetry;TEST_ASSERT_TRUE(t.active);TEST_ASSERT_FALSE(t.pitchActive);
 TEST_ASSERT_TRUE(t.position.y>oldY);TEST_ASSERT_EQUAL_UINT32(1,t.position.activations);
 FlowVelocityPi badTarget;badTarget.update(0,.04,1,1,1,1,1,true,NAN);TEST_ASSERT_FALSE(badTarget.active);TEST_ASSERT_EQUAL_FLOAT(0,badTarget.output);TEST_ASSERT_EQUAL(FlowVelocityPi::NONFINITE,badTarget.lastReset);
 r.g.positionAux=1000;r.control();TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.targetRightVelocity);TEST_ASSERT_EQUAL_FLOAT(0,r.hold.telemetry.targetForwardVelocity);
}
void position_existing_gates_authoritative_and_disabled_identity(){
 for(unsigned fault=0;fault<10;++fault){PositionControlRig r;r.step();auto in=r.input();auto g=r.g;const auto old=r.hold.telemetry.position;
  switch(fault){case 0:in.flowValid=false;break;case 1:in.imuValid=false;break;case 2:in.velocity.heightValid=false;break;
   case 3:in.velocity.timingValid=false;break;case 4:in.velocity.gyroTimingValid=false;break;case 5:in.velocity.rotationValid=false;break;
   case 6:in.velocity.valid=false;break;case 7:g.armed=false;break;case 8:g.receiver=false;break;case 9:in.velocity.lateral=NAN;break;}
  in.velocity.sequence++;r.hold.update(in,g,r.now);const auto& t=r.hold.telemetry;
  TEST_ASSERT_FALSE(t.position.active);TEST_ASSERT_EQUAL_FLOAT(old.x,t.position.x);TEST_ASSERT_EQUAL_FLOAT(old.y,t.position.y);
  TEST_ASSERT_EQUAL_FLOAT(0,t.targetRightVelocity);TEST_ASSERT_EQUAL_FLOAT(0,t.targetForwardVelocity);
 }
 Rig r;r.ready(-4,4);FlowHold a,b;auto low=gates(),high=gates();low.positionChannelPresent=high.positionChannelPresent=true;low.positionAux=1000;high.positionAux=1900;
 for(unsigned i=0;i<5;++i){r.frame(-4,4);const auto in=r.input();auto x=a.update(in,low,r.now),y=b.update(in,high,r.now);
  TEST_ASSERT_EQUAL_FLOAT(x.roll,y.roll);TEST_ASSERT_EQUAL_FLOAT(x.pitch,y.pitch);TEST_ASSERT_EQUAL_FLOAT(a.telemetry.velocityIX,b.telemetry.velocityIX);
  if(i)TEST_ASSERT_EQUAL_FLOAT(-in.velocity.lateral,a.telemetry.errorX);TEST_ASSERT_EQUAL_FLOAT(0,a.telemetry.targetRightVelocity);}
}
void position_settings_v15_prefix_migration_and_roundtrip(){
 FlowHoldConfig c;TEST_ASSERT_EQUAL(0,c.position.enable);TEST_ASSERT_EQUAL_FLOAT(0,c.position.kpX);TEST_ASSERT_EQUAL(6,c.position.auxChannel);
 TEST_ASSERT_EQUAL(1700,c.position.auxThreshold);TEST_ASSERT_EQUAL_FLOAT(.25,c.position.maxSpeed);
 TEST_ASSERT_TRUE(c.set("flow_pos_hold_enable",1));TEST_ASSERT_TRUE(c.set("flow_pos_kp_x",.5));TEST_ASSERT_TRUE(c.set("flow_pos_kp_y",.75));
 TEST_ASSERT_FALSE(c.set("flow_pos_kp_x",NAN));TEST_ASSERT_FALSE(c.set("flow_pos_kp_y",INFINITY));TEST_ASSERT_FALSE(c.set("flow_pos_aux_channel",16));TEST_ASSERT_FALSE(c.set("flow_pos_hold_enable",1e30f));
 Eeprom e;ConfigStorage<Eeprom> store(e);store.begin();Model m;m.flowHoldConfig.position=c.position;m.flowHoldConfig.yaw.y=-1700;m.config.yawStaticTrim=.04;m.preSave();store.write(m.config);
 Model load;TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(load.config));load.postLoad();TEST_ASSERT_EQUAL_MEMORY(&c.position,&load.flowHoldConfig.position,sizeof(c.position));
 e.bytes[1]=15;e.bytes[2]=store.V15_SIZE&255;e.bytes[3]=store.V15_SIZE>>8;ModelConfig old;TEST_ASSERT_EQUAL(STORAGE_LOAD_SUCCESS,store.load(old));
 TEST_ASSERT_EQUAL_MEMORY(&m.config,&old,store.V15_SIZE);TEST_ASSERT_EQUAL(0,old.flowPosition.enable);TEST_ASSERT_EQUAL_FLOAT(0,old.flowPosition.kpX);TEST_ASSERT_EQUAL_FLOAT(-1700,old.flowYaw.y);
}
void position_blackbox_flags_units_saturation_and_append_only(){
 PositionControlRig r;r.step();auto t=r.hold.telemetry;int16_t d[8];encodeFlowPosition(t,d);
 TEST_ASSERT_EQUAL(flowPositionQ(t.position.x),d[0]);TEST_ASSERT_EQUAL(flowPositionQ(t.targetRightVelocity),d[4]);
 TEST_ASSERT_BITS(0x2f,0x2f,uint16_t(d[6]));TEST_ASSERT_EQUAL_UINT16(uint16_t(t.position.sequence)&1023,uint16_t(d[7])&1023);
 t.position.x=40;t.position.y=-40;encodeFlowPosition(t,d);TEST_ASSERT_EQUAL(32767,d[0]);TEST_ASSERT_EQUAL(-32767,d[1]);
 t.activeGate.block=FlowActiveGateDiagnostics::GYRO;encodeFlowPosition(t,d);TEST_ASSERT_EQUAL(FlowActiveGateDiagnostics::GYRO,uint16_t(d[7])>>10);
 TEST_ASSERT_EQUAL(DEBUG_FLOW_ACTIVE_HEIGHT_DIAG+1,DEBUG_FLOW_POSITION);TEST_ASSERT_EQUAL(81,DEBUG_FLOW_POSITION);
 TEST_ASSERT_NOT_NULL(strstr(Blackbox::FlowLog::mapping(Blackbox::FlowLog::POSITION),"PI_target_right_mm_s"));
}

void position_real_controller_reads_ch7_not_neighboring_aux(){
 ArduinoFakeReset();When(Method(ArduinoFake(), micros)).AlwaysDo([] {return (unsigned long)positionClock;});
 static Model model;model.initialize();model.state.modeMask=(1<<MODE_ANGLE)|(1<<MODE_ARMED);
 model.state.inputChannelsValid=true;model.state.inputChannelCount=8;model.state.inputUs[AXIS_THRUST]=1500;
 model.state.loopTimer.rate=1000;model.config.tpaScale=0;
 for(unsigned i=0;i<3;++i){model.state.outerPid[i].rate=model.state.innerPid[i].rate=1000;model.state.outerPid[i].Kp=2;model.state.innerPid[i].Kp=.2;
  model.state.outerPid[i].begin();model.state.innerPid[i].begin();}
 Controller controller(model);controller.begin();PositionControlRig r;
 model.state.inputUs[5]=model.state.inputUs[7]=1900;model.state.inputUs[6]=1000;
 positionClock=r.now;model.flowHoldInputMailbox.publish(r.input());controller.outerLoop();FlowHoldTelemetry t;model.flowHoldTelemetryMailbox.read(t);
 TEST_ASSERT_FALSE(t.position.requested);TEST_ASSERT_EQUAL_UINT16(1000,t.position.auxRaw);
 model.state.inputUs[6]=1900;controller.outerLoop();model.flowHoldTelemetryMailbox.read(t);TEST_ASSERT_TRUE(t.position.valid);
 TEST_ASSERT_EQUAL_UINT32(1,t.position.activations);r.frame(-4,4);positionClock=r.now;model.flowHoldInputMailbox.publish(r.input());controller.outerLoop();model.flowHoldTelemetryMailbox.read(t);
 TEST_ASSERT_TRUE(t.position.y>0);TEST_ASSERT_TRUE(t.targetRightVelocity<0);TEST_ASSERT_TRUE(t.targetForwardVelocity<0);
 TEST_ASSERT_FLOAT_WITHIN(1e-6,t.targetRightVelocity-t.velocity.lateral,t.errorX);
 model.state.inputChannelCount=6;controller.outerLoop();model.flowHoldTelemetryMailbox.read(t);TEST_ASSERT_FALSE(t.position.channelPresent);TEST_ASSERT_FALSE(t.position.active);
}
