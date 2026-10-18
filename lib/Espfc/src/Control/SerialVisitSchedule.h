#pragma once
#include <cstddef>
namespace Espfc {
// FLOW has a bounded priority visit; ordinary ports retain one round-robin slot.
struct SerialVisitSchedule {
  template<class Poll>static void flow(bool active,int port,size_t count,Poll poll){if(active&&port>=0&&size_t(port)<count)poll(size_t(port));}
  template<class Service>static void ordinary(bool active,int flowPort,size_t current,Service service){if(!active||int(current)!=flowPort)service();}
  static size_t next(size_t current,size_t count){return current+1<count?current+1:0;}
};
}
