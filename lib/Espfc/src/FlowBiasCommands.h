#pragma once
#include "ModelConfig.h"
#include "FlowBiasValidation.h"
namespace Espfc {
// Shared by the CLI dispatcher and native command tests; no storage writes.
template<class ModelT, class StreamT>
void flowBiasCommand(ModelT& model, Diagnostic::FlowBiasValidation& validation, StreamT& s, const char* command, const char* extra) {
  const bool armed=model.isActive(MODE_ARMED)||model.isSwitchActive(MODE_ARMED);
  if(extra){s.println(F("Usage: flow_bias_store OR flow_bias_clear"));return;}
  auto& saved=model.config.flowSavedBias;const auto& m=model.motion;
  if(!strcmp(command,"flow_bias_clear")) {
    if(!saved.clear(armed)){s.println(F("Disarmed and ARM off required"));return;}
    s.println(F("Saved FLOW bias clear STAGED; run save to persist. Runtime bias unchanged; after save/reboot normal auto-zero policy applies."));
  } else {
    if(!saved.stage(m.biasX,m.biasY,m.biasCalibrated,m.calibration==Diagnostic::MotionEstimator::COLLECTING,validation.passedFor(m),armed)) {
      s.println(F("Store refused: disarmed/ARM off, valid idle calibration, finite bias within +/-100 counts and completed current-bias flow_bias_validate PASS required"));return;
    }
    s.println(F("FLOW bias STAGED in config; NOT COMMITTED. Run save to persist; reboot is separate."));
  }
}
}
