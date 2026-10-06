#pragma once
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <cstring>

namespace Espfc { namespace Diagnostic {

struct IrConfig {
  int8_t enable=1, obstacleIsLong=1;
  int16_t blockCount=2, clearCount=4, timeoutMs=350;
  bool set(const char* name, const char* text) {
    if(!text || !*text) return false;
    unsigned value=0;
    for(const char* p=text; *p; ++p) {
      if(*p<'0'||*p>'9') return false;
      value=value*10+unsigned(*p-'0'); if(value>5000) return false;
    }
    if(!std::strcmp(name,"ir_enable") && value<=1) enable=value;
    else if(!std::strcmp(name,"ir_obstacle_is_long") && value<=1) obstacleIsLong=value;
    else if(!std::strcmp(name,"ir_block_count") && value>=1 && value<=100) blockCount=value;
    else if(!std::strcmp(name,"ir_clear_count") && value>=1 && value<=100) clearCount=value;
    else if(!std::strcmp(name,"ir_timeout_ms") && value>=50 && value<=5000) timeoutMs=value;
    else return false;
    return true;
  }
};
struct IrFrame {
  uint16_t width[4]={};
  uint8_t longMask=0;
  uint32_t timestampUs=0, sequence=0;
  bool valid=false;
};

// Single auxiliary-task owner. Hardware ISR only queues integer edge records.
class IrObstacle {
public:
  static constexpr int PIN=9;
  static constexpr uint32_t GAP_US=10000;
  IrConfig config;
  IrFrame raw;
  bool active=false, valid=false, resetRequested=false;
  const char* conflict="NONE";
  uint32_t validFrames=0, invalidFrames=0, invalidPulses=0, resyncs=0, droppedEdges=0;
  uint32_t lastValidUs=0, updateMaxUs=0;
  uint8_t filteredMask=0, hit[4]={}, clear[4]={};
  const char* reason() const {
    return std::strcmp(conflict,"NONE") ? "PIN_CONFLICT" :
      (!_supported ? "UNSUPPORTED_TARGET" : (!config.enable ? "DISABLED" :
      (!active ? "NOT_STARTED" : (valid ? "OK" : (_seenValid?"STALE":"WAITING_FRAME")))));
  }
  void begin(const char* pinConflict, bool supported) {
    conflict=pinConflict; _supported=supported;
    active=supported && !std::strcmp(conflict,"NONE") && config.enable;
    reset();
  }
  // Clear latest frame, decoder synchronization, counters AND filter history.
  // Configuration and boot pin admission are retained.
  void reset() {
    raw=IrFrame(); valid=false; _seenValid=_fresh=false; lastValidUs=0;
    validFrames=invalidFrames=invalidPulses=resyncs=droppedEdges=updateMaxUs=0;
    _synced=_low=_haveRise=false; _count=0; _bad=false;
    resetFilter();
  }
  void resetFilter() { filteredMask=0; for(unsigned i=0;i<4;++i) hit[i]=clear[i]=0; }
  void loseEdges(uint32_t count) {
    droppedEdges+=count; ++resyncs; _synced=_low=_haveRise=false;
    _count=0; valid=false; _seenValid=_fresh=false; raw.valid=false; resetFilter();
  }
  static int classify(uint32_t width) {
    if(width>=250 && width<=550) return 0;
    if(width>=650 && width<=950) return 1;
    return -1;
  }
  void edge(uint32_t now, bool high) {
    if(!active) return;
    if(!high) {
      if(_low) { _bad=true; return; }
      if(_haveRise && uint32_t(now-_rise)>=GAP_US) {
        finish(); _synced=true; _count=0; _bad=false; _work=IrFrame();
      }
      _fall=now; _low=true;
    } else {
      if(_low && _synced) {
        const uint32_t width=now-_fall;
        const int type=classify(width);
        if(type<0) { ++invalidPulses; _bad=true; }
        if(_count<4) {
          _work.width[_count]=width>65535?65535:width;
          if(type==1) _work.longMask|=1u<<_count;
        } else _bad=true;
        if(_count<255) ++_count;
        _work.timestampUs=now;
      }
      _low=false; _haveRise=true; _rise=now;
    }
  }
  // Called after draining edges, and only when the hardware queue is empty.
  // A HIGH gap can finish the last frame even if the panel stops transmitting.
  void tick(uint32_t now, bool queueEmpty=true) {
    if(queueEmpty && !_low && _haveRise && uint32_t(now-_rise)>=GAP_US) {
      finish(); _synced=true; _count=0; _bad=false; _work=IrFrame();
    }
    valid=active && _fresh && uint32_t(now-lastValidUs)<uint32_t(config.timeoutMs)*1000u;
    if(!valid) { _fresh=false; resetFilter(); }
  }
  uint32_t ageMs(uint32_t now) const { return _seenValid?(now-lastValidUs)/1000u:UINT32_MAX; }
  void code(char (&out)[5]) const {
    for(unsigned i=0;i<4;++i) out[i]=classify(raw.width[i])<0?'?':((raw.longMask&(1u<<i))?'L':'S');
    out[4]=0;
  }
  void status(char* out,size_t size,uint32_t now) const {
    char bits[5]; code(bits);
    std::snprintf(out,size,"active=%d pin=9 valid=%d conflict=%s reason=%s age_ms=%lu code=%s raw_valid=%d filtered_mask=0x%02X sequence=%lu valid_frames=%lu invalid_frames=%lu invalid_pulses=%lu resyncs=%lu dropped_edges=%lu last_frame_us=%lu update_max_us=%lu\n",
      int(active),int(valid),conflict,reason(),(unsigned long)ageMs(now),bits,int(raw.valid),unsigned(filteredMask),
      (unsigned long)raw.sequence,(unsigned long)validFrames,(unsigned long)invalidFrames,(unsigned long)invalidPulses,
      (unsigned long)resyncs,(unsigned long)droppedEdges,(unsigned long)raw.timestampUs,(unsigned long)updateMaxUs);
  }
private:
  void finish() {
    if(!_synced || !_count) return;
    _work.valid=_count==4 && !_bad;
    _work.sequence=raw.sequence+1;
    raw=_work;
    _count=0;
    if(!raw.valid) {
      ++invalidFrames; ++resyncs;
      // Invalid frame cannot change filtered state, but breaks consecutive evidence.
      for(unsigned i=0;i<4;++i) hit[i]=clear[i]=0;
      return;
    }
    if(!_seenValid || uint32_t(raw.timestampUs-lastValidUs)>=uint32_t(config.timeoutMs)*1000u) resetFilter();
    ++validFrames; _seenValid=_fresh=true; lastValidUs=raw.timestampUs; valid=true;
    for(unsigned i=0;i<4;++i) {
      const bool blocked=bool(raw.longMask&(1u<<i))==bool(config.obstacleIsLong);
      if(blocked) { clear[i]=0; if(hit[i]<255) ++hit[i]; if(hit[i]>=config.blockCount) filteredMask|=1u<<i; }
      else { hit[i]=0; if(clear[i]<255) ++clear[i]; if(clear[i]>=config.clearCount) filteredMask&=~(1u<<i); }
    }
  }
  bool _supported=false, _seenValid=false, _fresh=false, _synced=false, _low=false, _haveRise=false, _bad=false;
  uint8_t _count=0;
  uint32_t _fall=0, _rise=0;
  IrFrame _work;
};

// Fixed one-row TX buffer; hardware UART ring capacity is supplied by Cli.
class IrStream {
public:
  bool enabled=false;
  bool pending() const { return offset<size; }
  bool busy() const { return enabled||pending()||notice; }
  bool start(uint32_t now,uint32_t seconds) {
    if(seconds<1||seconds>3600) return false;
    stop(); enabled=true; started=now; duration=seconds*1000000u; last=now-100000u; first=true; return true;
  }
  void stop() { enabled=notice=false; size=offset=0; }
  uint32_t remaining(uint32_t now) const { return enabled && uint32_t(now-started)<duration?(duration-uint32_t(now-started))/1000u:0; }
  void tick(uint32_t now) {
    if(enabled && uint32_t(now-started)>=duration) { enabled=false; notice=true; }
    if(notice && !pending()) { size=std::snprintf(buffer,sizeof(buffer),"IR stream AUTO STOP\n"); offset=0; notice=false; }
  }
  void schedule(uint32_t now,uint32_t ms,const IrObstacle& ir) {
    tick(now);
    if(!enabled||pending()||uint32_t(now-last)<100000u) return;
    const uint32_t key=uint32_t(ir.raw.longMask)|(uint32_t(ir.filteredMask)<<4)|(uint32_t(ir.valid)<<8)|(uint32_t(ir.raw.valid)<<9)|(uint32_t(ir.active)<<10);
    if(!first && key==lastKey && uint32_t(now-last)<1000000u) return;
    first=false; lastKey=key; last=now;
    char code[5]; ir.code(code);
    int n=std::snprintf(buffer,sizeof(buffer),"IR,%lu,%lu,%s,%02X,%u,%u,%u,%u,%d\n",(unsigned long)ms,(unsigned long)ir.raw.sequence,code,unsigned(ir.filteredMask),unsigned(ir.raw.width[0]),unsigned(ir.raw.width[1]),unsigned(ir.raw.width[2]),unsigned(ir.raw.width[3]),int(ir.valid));
    offset=0; size=n>0 && size_t(n)<sizeof(buffer)?size_t(n):0;
  }
  template<typename Port> void pump(Port& port,int room) {
    if(room<=0||!pending()) return;
    size_t n=size-offset; if(n>64)n=64; if(n>size_t(room))n=room;
    size_t written=port.write(reinterpret_cast<const uint8_t*>(buffer+offset),n);
    offset+=written<n?written:n;
  }
private:
  char buffer[160]={}; size_t size=0,offset=0;
  uint32_t started=0,duration=0,last=0,lastKey=0;
  bool first=true,notice=false;
};
}}
