#pragma once
#include <cstdint>
namespace Espfc { namespace Diagnostic {
// Capture payload; values now come from the shared production interval integral.
struct FlowYawDiagnostics {
 struct Sample {float rate=0,delta=0,guardRate=0;bool valid=false;uint32_t tail=0;};
};
}}
