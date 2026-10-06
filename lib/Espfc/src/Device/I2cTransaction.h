#pragma once
#include <cstdint>
#include <cstring>
namespace Espfc { namespace Device {
// Shared by the real bus and native fault-injection tests. A failed register
// pointer write must never be followed by a read from the old pointer.
struct I2cTransaction {
 template<class Wire> static uint8_t read(Wire& w,uint8_t addr,uint8_t reg,uint8_t n,uint8_t* out,uint8_t* stage=nullptr){
  if(stage)*stage=1;
  if(!n||n>64||!out)return 6;
  w.beginTransmission(addr);if(w.write(reg)!=1){w.endTransmission();return 1;}
  uint8_t error=w.endTransmission();if(error)return error;
  if(stage)*stage=2;
  if(w.requestFrom(addr,n)!=n)return 6;
  if(stage)*stage=3;
  uint8_t bytes[64];for(unsigned i=0;i<n;++i){if(!w.available())return 6;int v=w.read();if(v<0)return 6;bytes[i]=uint8_t(v);}
  std::memcpy(out,bytes,n);return 0;
 }
 template<class Wire> static uint8_t write(Wire& w,uint8_t addr,uint8_t reg,uint8_t n,const uint8_t* data){
  if(n&&!data)return 1;
  w.beginTransmission(addr);bool ok=w.write(reg)==1;
  for(unsigned i=0;i<n;++i)if(w.write(data[i])!=1)ok=false;
  const uint8_t status=w.endTransmission();return status?status:ok?0:1;
 }
};
}}
