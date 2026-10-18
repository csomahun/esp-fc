#pragma once
#include <cmath>
#include <cstring>
namespace Espfc {
// v15 append-only configuration: aggregate sensor counts per radian.
struct FlowYawSettings {
 float x=0,y=0;
 bool valid()const{return std::isfinite(x)&&std::isfinite(y)&&std::fabs(x)<=10000&&std::fabs(y)<=10000;}
 bool required()const{return x!=0||y!=0;}
 bool set(const char* name,float value){auto c=*this;
  if(!std::strcmp(name,"flow_rot_x_yaw"))c.x=value;
  else if(!std::strcmp(name,"flow_rot_y_yaw"))c.y=value;else return false;
  if(!c.valid())return false;
  *this=c;return true;
 }
};
}
