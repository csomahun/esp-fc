#pragma once
#include "FlowRotationCapture.h"
namespace Espfc { namespace Diagnostic {
class FlowTranslationCalibration {
  struct Move {unsigned direction=0,axis=0;double distance=0,height=0,counts=0,scale=0;bool invert=false;};
  Move moves[32]={};unsigned count=0;uint32_t lastId=0,revision=0;bool have=false;
public:
  const char* add(const FlowRotationCapture& cap,const char* label,float distance){
    const char* names[]={"RIGHT","LEFT","FORWARD","BACKWARD"};unsigned d=0;while(d<4&&strcmp(names[d],label))++d;
    if(d==4||!std::isfinite(distance)||distance<.05f||distance>10)return "use_RIGHT_LEFT_FORWARD_BACKWARD_and_positive_distance_m";
    const auto f=cap.translationFit();if(strcmp(f.reason,"ready"))return f.reason;
    if(have&&lastId==cap.captureId())return "capture_already_labelled";
    if(have&&revision!=cap.revision){count=0;}
    const unsigned axis=fabs(f.weighted[1])>fabs(f.weighted[0]);
    const double main=f.weighted[axis],cross=f.weighted[1-axis];if(fabs(main)<1e-6||fabs(cross)>.35*fabs(main))return "ambiguous_axes_repeat_pure_translation";
    const double scale=distance/fabs(main);if(scale<=0||scale>.1)return "scale_out_of_range";
    if(count==32)return "series_full_restart_with_flow_axis_calibrate_reset";
    auto& move=moves[count++];move.direction=d;move.axis=axis;move.distance=distance;move.height=f.height;
    move.counts=f.counts[axis];move.scale=scale;move.invert=(main*(d%2?-1:1))>0;
    have=true;lastId=cap.captureId();revision=cap.revision;return "RECORDED_NOT_APPLIED";
  }
  void reset(){count=0;have=false;}
  void format(char* out,size_t n,int swap,int ix,int iy) const {
    size_t used=std::snprintf(out,n,"FLOWAXISCAL moves=%u current_swap_xy=%d current_invert_x=%d current_invert_y=%d NOT_APPLIED\n",count,swap,ix,iy);
    bool seen[4]={},consistent=true;int axes[4]={-1,-1,-1,-1},inv[2]={-1,-1};
    double sums[2][2]={},sq[2]={};unsigned ns[2][2]={};
    const char* names[]={"RIGHT","LEFT","FORWARD","BACKWARD"};
    for(unsigned j=0;j<count;++j){const auto& m=moves[j];seen[m.direction]=true;
      if(axes[m.direction]>=0&&axes[m.direction]!=int(m.axis))consistent=false;
      if(inv[m.axis]>=0&&inv[m.axis]!=int(m.invert))consistent=false;
      axes[m.direction]=m.axis;inv[m.axis]=m.invert;sums[m.axis][m.direction%2]+=m.scale;++ns[m.axis][m.direction%2];sq[m.axis]+=m.scale*m.scale;
      if(used<n)used+=std::snprintf(out+used,n-used,"direction=%s known_distance_m=%.7g average_height_m=%.7g sensor_axis=%c summed_translation_counts=%.7g estimated_scale_rad_per_count=%.9g\n",names[m.direction],m.distance,m.height,m.axis?'Y':'X',m.counts,m.scale);
    }
    for(unsigned a=0;a<2;++a){unsigned c=ns[a][0]+ns[a][1];double mean=c?(sums[a][0]+sums[a][1])/c:0,sd=c?sqrt(fmax(0,sq[a]/c-mean*mean)):0;
      double pos=ns[a][0]?sums[a][0]/ns[a][0]:0,neg=ns[a][1]?sums[a][1]/ns[a][1]:0;
      if(used<n)used+=std::snprintf(out+used,n-used,"axis=%c scale_positive=%.9g scale_negative=%.9g scale_mean=%.9g stddev=%.9g repeatability_CV_percent=%.7g direction_asymmetry_percent=%.7g both_directions=%d\n",a?'Y':'X',pos,neg,mean,sd,mean?100*sd/mean:0,(pos+neg)>0?200*fabs(pos-neg)/(pos+neg):0,int(ns[a][0]&&ns[a][1]));
    }
    const bool complete=seen[0]&&seen[1]&&seen[2]&&seen[3];consistent=consistent&&axes[0]==axes[1]&&axes[2]==axes[3]&&axes[0]!=axes[2];
    if(used<n)used+=std::snprintf(out+used,n-used,"four_directions_complete=%d mapping_consistent=%d\n",int(complete),int(consistent));
    if(complete&&consistent&&used<n)std::snprintf(out+used,n-used,"# Suggested only NOT APPLIED\nset flow_hold_swap_xy %d\nset flow_hold_invert_x %d\nset flow_hold_invert_y %d\nset flow_scale_x %.9g\nset flow_scale_y %.9g\n",axes[0],inv[0],inv[1],(sums[0][0]+sums[0][1])/(ns[0][0]+ns[0][1]),(sums[1][0]+sums[1][1])/(ns[1][0]+ns[1][1]));
  }
};
}}
