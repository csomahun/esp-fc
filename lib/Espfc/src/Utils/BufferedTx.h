#pragma once
#include <cstdint>
#include <cstddef>
namespace Espfc { namespace Utils {
// Single producer/consumer task. No I/O from enqueue and no implicit flush.
template<size_t Capacity> class BufferedTx {
public:
  size_t size()const{return _used;}
  size_t free()const{return Capacity-_used;}
  uint32_t dropped=0;
  void reset(){_head=_tail=_used=0;dropped=0;}
  size_t write(uint8_t byte){if(_used==Capacity){++dropped;return 0;}_data[_head]=byte;_head=(_head+1)%Capacity;++_used;return 1;}
  template<class Port> void pump(Port& port,int room){
    if(room<=0||!_used)return;
    size_t n=_used;if(n>64)n=64;if(n>size_t(room))n=room;if(n>Capacity-_tail)n=Capacity-_tail;
    size_t sent=port.write(_data+_tail,n);if(sent>n)sent=n;
    _tail=(_tail+sent)%Capacity;_used-=sent;
  }
private:uint8_t _data[Capacity]={};size_t _head=0,_tail=0,_used=0;
};
}}
