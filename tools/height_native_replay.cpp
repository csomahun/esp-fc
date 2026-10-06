// Build with matching firmware source. Does not infer missing inputs.
#include "HeightReplayCodec.h"
#include <fstream>
#include <vector>
#include <iostream>
#include <iomanip>
#include <stdexcept>
using namespace Espfc::Diagnostic;
int main(int argc,char** argv){try{
 if(argc!=3)throw std::runtime_error("usage: height_native_replay input.hrp output.csv");
 std::ifstream in(argv[1],std::ios::binary);std::vector<uint8_t> data((std::istreambuf_iterator<char>(in)),{});
 if(data.size()<4||std::memcmp(data.data(),"HRP1",4))throw std::runtime_error("missing HRP1");
 HeightEstimator e;uint32_t hash=2166136261u,records=0,checks=0;bool initialized=false,ended=false;float maxError=0;
 std::ofstream out(argv[2]);out<<std::setprecision(9)<<"timestamp_us,height_m,velocity_mps,median_m,flow_m,camera_m,stationary,ground,valid\n";
 for(size_t pos=4;pos<data.size();){
  if(pos+3>data.size())throw std::runtime_error("truncated header");
  const uint8_t type=data[pos];const size_t n=data[pos+1]+256u*data[pos+2];const size_t next=pos+3+n;
  if(next>data.size())throw std::runtime_error("truncated payload");
  ReplayBytes b(data.data()+pos+3,n,true);uint32_t now=0;
  if(type==255){uint32_t count=0,drop=0,sum=0;uint8_t result=0;b.value(count);b.value(drop);b.value(sum);b.value(result);
   if(!initialized||!checks||count!=records||drop||sum!=hash||result||next!=data.size())throw std::runtime_error("incomplete/aborted/overflow/corrupt recording");ended=true;
  }else{
   if(!initialized&&type!=1)throw std::runtime_error("checkpoint must be first");
   for(size_t i=pos;i<next;++i){hash^=data[i];hash*=16777619u;}++records;
   switch(type){
    case 1:if(initialized)throw std::runtime_error("duplicate checkpoint");HeightReplayCodec::checkpoint(b,e);initialized=true;break;
    case 2:{bool armed=false;b.value(now);b.value(armed);if(armed)throw std::runtime_error("armed input");if(b.ok)e.context(armed,now);break;}
    case 3:{ImuSample s;HeightReplayCodec::imu(b,now,s);if(b.ok)e.imu(s,now);break;}
    case 4:{HeightPressureSample s;HeightReplayCodec::pressure(b,now,s);if(b.ok)e.pressure(s,now);break;}
    case 5:b.value(now);if(b.ok)e.tick(now);break;
    case 6:{b.value(now);float actual[]={e.state.height,e.state.velocity,e.state.flowMedian,e.state.flowFiltered,e.state.filtered,e.state.accelBias};
     for(float v:actual){float expected=0;b.value(expected);float err=fabsf(expected-v);if(!std::isfinite(err))throw std::runtime_error("nonfinite verification");maxError=std::max(maxError,err);}
     bool valid=false,stationary=false,ground=false;uint8_t source=0;b.value(valid);b.value(stationary);b.value(ground);b.value(source);
     if(valid!=e.state.valid||stationary!=e.state.stationaryConfirmed||ground!=e.state.groundConfirmed||source!=e.state.source)throw std::runtime_error("state flag mismatch");++checks;
     out<<now<<','<<e.state.height<<','<<e.state.velocity<<','<<e.state.flowMedian<<','<<e.state.flowFiltered<<','<<e.state.flowFiltered+e.config.cameraOffset<<','<<stationary<<','<<ground<<','<<valid<<'\n';break;}
    default:throw std::runtime_error("unknown record type");
   }
  }
  if(!b.ok||b.pos!=n)throw std::runtime_error("invalid record layout/checkpoint schema");pos=next;
 }
 if(!ended)throw std::runtime_error("missing complete footer");
 if(maxError>0.0001f)throw std::runtime_error("observer mismatch > 1e-4; use matching firmware source/math");
 std::cout<<"Complete: records="<<records<<" verified="<<checks<<" max_float_error="<<maxError<<"\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}}
