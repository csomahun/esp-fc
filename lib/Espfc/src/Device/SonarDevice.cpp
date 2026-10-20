#if defined(ESP32S3)
#include "SonarDevice.h"
namespace Espfc { namespace Device {
void IRAM_ATTR SonarDevice::interrupt(void* arg)
{
  auto* self=static_cast<SonarDevice*>(arg);
  const bool high=digitalRead(HC_SR04_ECHO_PIN);
  const uint32_t now=micros();
  portENTER_CRITICAL_ISR(&self->_mux);
  self->_pulse.edge(high,now);
  portEXIT_CRITICAL_ISR(&self->_mux);
}
}}
#endif
