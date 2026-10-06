#include "Model.h"
namespace Espfc {
template<> Logger& Logger::log<size_t>(const size_t& value)
{ return log(static_cast<unsigned long>(value)); }
}
#include "Output/Mixer.cpp"
void motorInitEscDevice(void*) {}
