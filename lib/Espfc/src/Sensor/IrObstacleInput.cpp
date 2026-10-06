#include "Sensor/IrObstacleInput.h"
#if defined(ESP32S3) && !defined(UNIT_TEST)
#include <soc/gpio_struct.h>
#endif
namespace Espfc { namespace Sensor {
void IrObstacleInput::begin(const ModelConfig& config) {
#if defined(ESP32S3) && !defined(UNIT_TEST)
  // Called after Model::load(), before any IR GPIO access.
  _state.begin(irPinConflict(config),true);
  if(!_state.active) return;
  pinMode(Diagnostic::IrObstacle::PIN,INPUT);
  attachInterruptArg(Diagnostic::IrObstacle::PIN,onEdge,this,CHANGE);
  _attached=true;
#else
  _state.begin(irPinConflict(config),false);
#endif
}
#if defined(ESP32S3) && !defined(UNIT_TEST)
void IRAM_ATTR IrObstacleInput::onEdge(void* arg) {
  auto* self=static_cast<IrObstacleInput*>(arg);
  const uint32_t now=micros();
  const bool high=(GPIO.in&(1u<<Diagnostic::IrObstacle::PIN))!=0;
  portENTER_CRITICAL_ISR(&self->_mux);
  const unsigned next=(self->_head+1)&(CAPACITY-1);
  if(next==self->_tail) ++self->_dropped;
  else {
    self->_edges[self->_head].us=now;
    self->_edges[self->_head].high=high;
    self->_head=next;
  }
  portEXIT_CRITICAL_ISR(&self->_mux);
}
#endif
void IrObstacleInput::update() {
#if defined(ESP32S3) && !defined(UNIT_TEST)
  const uint32_t started=micros();
  // Enable/polarity/filter changes are handled in the owning serial task.
  // Pin reservations are frozen at boot; no live pin remapping.
  const bool wanted=_state.config.enable && !std::strcmp(_state.conflict,"NONE");
  if(wanted!=_attached) {
    if(_attached) detachInterrupt(Diagnostic::IrObstacle::PIN);
    portENTER_CRITICAL(&_mux); _head=_tail=0; _dropped=0; portEXIT_CRITICAL(&_mux);
    _state.reset(); _state.active=wanted;
    if(wanted) {
      pinMode(Diagnostic::IrObstacle::PIN,INPUT);
      attachInterruptArg(Diagnostic::IrObstacle::PIN,onEdge,this,CHANGE);
    }
    _attached=wanted;
  }
  if(_state.resetRequested) {
    portENTER_CRITICAL(&_mux); _head=_tail=0; _dropped=0; portEXIT_CRITICAL(&_mux);
    _state.reset(); _state.resetRequested=false;
  }
  if(!_attached) return;
  // Bounded per-visit work, no catch-up loop. All ring access under the same
  // mux; never decode, format or transmit while holding it.
  for(unsigned i=0;i<16;++i) {
    Edge edge; bool have=false; uint32_t lost=0;
    portENTER_CRITICAL(&_mux);
    lost=_dropped; _dropped=0;
    if(lost) _tail=_head; // discard potentially broken edge pairs
    else if(_tail!=_head) { edge=_edges[_tail]; _tail=(_tail+1)&(CAPACITY-1); have=true; }
    portEXIT_CRITICAL(&_mux);
    if(lost) _state.loseEdges(lost);
    if(!have) break;
    _state.edge(edge.us,edge.high);
  }
  // Capture time BEFORE checking empty, so an edge arriving immediately after
  // unlock cannot be hidden by finalizing a gap at a later time.
  const uint32_t now=micros();
  portENTER_CRITICAL(&_mux); const bool empty=_head==_tail && !_dropped; portEXIT_CRITICAL(&_mux);
  _state.tick(now,empty);
  const uint32_t elapsed=micros()-started;
  if(elapsed>_state.updateMaxUs) _state.updateMaxUs=elapsed;
#endif
}
}}
