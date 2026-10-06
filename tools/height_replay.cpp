// Host-only raw sensor replay. Uses the production observer, never firmware I/O.
#include "HeightEstimator.h"
#include "replay/HeightEstimatorBeforeFlowSmoothing.h"
#include <fstream>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <string>
#include <vector>
using namespace Espfc;
using namespace Espfc::Diagnostic;
static std::vector<std::string> fields(const std::string& line) {
  std::vector<std::string> result;std::stringstream stream(line);std::string value;
  while(std::getline(stream,value,','))result.push_back(value);
  return result;
}
static float number(const std::string& s) {size_t end=0;float n=std::stof(s,&end);if(end!=s.size())throw std::runtime_error("Invalid numeric field");return n;}
int main(int argc,char** argv) {
 try {
  if(argc<2)throw std::runtime_error("usage: height_replay input.csv [height_setting=value ...]");
  HeightEstimator e;HeightEstimatorBeforeFlowSmoothing before;
  for(int i=2;i<argc;++i){std::string a=argv[i];auto p=a.find('=');if(p==std::string::npos)throw std::runtime_error("Expected setting=value");const auto name=a.substr(0,p);const float v=number(a.substr(p+1));
    if(name=="height_flow_filter_tau"||name=="height_stationary_damping_tau"||name=="height_stationary_position_tau"){
      const bool position=name=="height_stationary_position_tau";if(!std::isfinite(v)||v<(position?.5f:.05f)||v>(position?10.f:2.f))throw std::runtime_error("Invalid diagnostic tau");
      if(name=="height_flow_filter_tau")e.flowFilterTau=v;else if(position)e.stationaryPositionTau=v;else e.stationaryVelocityTau=v;
    }else if(!e.config.set(name.c_str(),v))throw std::runtime_error("Invalid height setting: "+a);
  }
  before.config=e.config;
  std::ifstream input(argv[1]);if(!input)throw std::runtime_error("Cannot open input");
  std::string line;std::getline(input,line);if(!line.empty()&&line.back()=='\r')line.pop_back();
  const std::string header="timestamp_us,pressure_pa,temperature_c,accel_x,accel_y,accel_z,q_w,q_x,q_y,q_z,gyro_x,gyro_y,gyro_z,imu_valid,baro_valid,armed";
  if(line!=header)throw std::runtime_error("Expected header: "+header);
  std::cout<<"timestamp_us,dt_s,baseline,pressure_pa,filtered_baro_m,accel_before,bias,accel_after,previous_h,previous_v,delta_h,delta_v,predicted_h,predicted_v,innovation,kh,kv,correction_h,correction_v,final_h,final_v,valid,source,reason,event,flow_filtered_h,before_h,before_v\n"<<std::setprecision(9);
  uint32_t imuSeq=0,baroSeq=0,previous=0;unsigned row=1;
  while(std::getline(input,line)) {
   ++row;if(!line.empty()&&line.back()=='\r')line.pop_back();if(line.empty())continue;auto v=fields(line);if(v.size()!=16)throw std::runtime_error("Expected 16 fields at row "+std::to_string(row));
   size_t used=0;unsigned long long stamp=std::stoull(v[0],&used);if(stamp>UINT32_MAX||used!=v[0].size())throw std::runtime_error("Invalid timestamp");uint32_t now=uint32_t(stamp);
   if(imuSeq&&(!uint32_t(now-previous)||uint32_t(now-previous)>0x7fffffffu))throw std::runtime_error("Timestamps must advance (uint32 wrap allowed)");previous=now;
   for(unsigned i=13;i<16;++i)if(v[i]!="0"&&v[i]!="1")throw std::runtime_error("Validity/armed fields must be 0 or 1");
   ImuSample s;s.sequence=++imuSeq;s.timestampUs=now;s.valid=v[13]=="1";s.accel=VectorFloat(number(v[3]),number(v[4]),number(v[5]));s.attitude=Quaternion(number(v[6]),number(v[7]),number(v[8]),number(v[9]));s.gyro=VectorFloat(number(v[10]),number(v[11]),number(v[12]));
   e.context(v[15]=="1",now);e.imu(s,now);before.context(v[15]=="1",now);before.imu(s,now);
   // Empty pressure means no NEW pressure sample on this IMU row.
   if(v[1].empty())continue;
   HeightPressureSample p;p.sequence=++baroSeq;p.timestampUs=now;p.pressure=number(v[1]);p.temperature=number(v[2]);p.valid=v[14]=="1";e.pressure(p,now);before.pressure(p,now);const auto& t=e.trace;
   std::cout<<now<<','<<t.dt<<','<<t.baseline<<','<<p.pressure<<','<<t.filtered<<','<<t.accelBefore<<','<<t.bias<<','<<t.accelAfter<<','<<t.previousH<<','<<t.previousV<<','<<t.deltaH<<','<<t.deltaV<<','<<t.predictedH<<','<<t.predictedV<<','<<t.innovation<<','<<t.kh<<','<<t.kv<<','<<t.correctionH<<','<<t.correctionV<<','<<t.finalH<<','<<t.finalV<<','<<t.valid<<','<<unsigned(t.source)<<','<<t.reason<<','<<t.event<<','<<e.state.flowFiltered<<','<<before.state.height<<','<<before.state.velocity<<'\n';
  }
  if(!imuSeq)throw std::runtime_error("No data rows");return 0;
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
