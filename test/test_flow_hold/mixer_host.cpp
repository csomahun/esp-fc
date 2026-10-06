// Compile the unchanged production mixer. ArduinoFake lacks a Windows size_t
// String constructor; adapt only its startup log argument in this host TU.
#ifdef ESPFC_FLOW_HOLD_HOST_MIXER
#include "Model.h"
#include <unity.h>
namespace Espfc {
template<> Logger& Logger::log<size_t>(const size_t& value)
{ return log(static_cast<unsigned long>(value)); }
}
#include "Output/Mixer.cpp"

// Tests exercise calculation/writeOutput with drivers disconnected, never init.
void motorInitEscDevice(void *) { TEST_FAIL_MESSAGE("Unexpected motor initialization"); }
#endif
