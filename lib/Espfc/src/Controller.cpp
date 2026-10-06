#include "Controller.h"
#include "Math/Utils.h"

namespace Espfc {

Controller::Controller(Model& model): _model(model) {}

int Controller::begin()
{
  _rates.begin(_model.config.input);
  _speedFilter.begin(FilterConfig(FILTER_BIQUAD, 10), _model.state.loopTimer.rate);
  return 1;
}

int FAST_CODE_ATTR Controller::update()
{
  _model.controlTiming.enter(micros());
  if(_model.sensorHealth.monitoring && !_model.sensorSafety(micros())) {
    for(unsigned i=0;i<3;++i) {
      _model.state.output[i]=0;
      _model.state.innerPid[i].iTerm=0;
      _model.state.outerPid[i].iTerm=0;
    }
    _pidClockPrimed=false;
    _model.controlTimingMailbox.publish(_model.controlTiming);
    return 0;
  }
  if(_model.sensorHealth.monitoring) {
    const uint32_t seq=_model.sensorHealth.filteredGyroSequence.load();
    if(seq==_gyroSequence){_model.controlTimingMailbox.publish(_model.controlTiming);return 0;} // hold prior command briefly, never integrate a duplicate
    _gyroSequence=seq;
  }
  if(_model.sensorHealth.monitoring) {
    const uint32_t sampleUs=_model.sensorHealth.filteredGyroUs.load();
    const uint32_t elapsed=sampleUs-_pidSampleUs;
    const float dt=_pidClockPrimed && elapsed>0 && elapsed<25000u
      ? elapsed*1e-6f : _model.state.loopTimer.intervalf;
    _pidSampleUs=sampleUs; _pidClockPrimed=true;
    for(unsigned i=0;i<3;++i) {
      _model.state.innerPid[i].setElapsed(dt);
      _model.state.outerPid[i].setElapsed(dt);
    }
  }
  _model.controlTiming.updatePid(micros(), _model.state.innerPid[0].dt);
  uint32_t startTime = 0;
  if(_model.config.debugMode == DEBUG_PIDLOOP)
  {
    startTime = micros();
    _model.state.debug[0] = startTime - _model.state.loopTimer.last;
  }

  {
    Stats::Measure(_model.state.stats, COUNTER_OUTER_PID);
    resetIterm();
    if(_model.config.mixerType == FC_MIXER_GIMBAL)
    {
      outerLoopRobot();
    }
    else
    {
      outerLoop();
    }
  }

  {
    Stats::Measure(_model.state.stats, COUNTER_INNER_PID);
    if(_model.config.mixerType == FC_MIXER_GIMBAL)
    {
      innerLoopRobot();
    }
    else
    {
      innerLoop();
    }
  }

  if(_model.config.debugMode == DEBUG_PIDLOOP)
  {
    _model.state.debug[2] = micros() - startTime;
  }

  _model.controlTimingMailbox.publish(_model.controlTiming);
  return 1;
}

void Controller::outerLoopRobot()
{
  updateFlowHold(); // Unsupported mode: clears previous control offsets.
  const float speedScale = 2.f;
  const float gyroScale = 0.1f;
  const float speed = _speedFilter.update(_model.state.output[AXIS_PITCH] * speedScale + _model.state.gyro[AXIS_PITCH] * gyroScale);
  float angle = 0;

  if(true || _model.isActive(MODE_ANGLE))
  {
    angle = _model.state.input[AXIS_PITCH] * radians(_model.config.angleLimit);
  }
  else
  {
    angle = _model.state.outerPid[AXIS_PITCH].update(_model.state.input[AXIS_PITCH], speed) * radians(_model.config.angleRateLimit);
  }
  _model.state.desiredAngle.set(AXIS_PITCH, angle);
  _model.state.desiredRate[AXIS_YAW] = _model.state.input[AXIS_YAW] * radians(_model.config.angleRateLimit);

  if(_model.config.debugMode == DEBUG_ANGLERATE)
  {
    _model.state.debug[0] = speed * 1000;
    _model.state.debug[1] = lrintf(degrees(angle) * 10);
  }
}

void Controller::innerLoopRobot()
{
  //VectorFloat v(0.f, 0.f, 1.f);
  //v.rotate(_model.state.angleQ);
  //const float angle = acos(v.z);
  const float angle = std::max(abs(_model.state.angle[AXIS_PITCH]), abs(_model.state.angle[AXIS_ROLL]));

  const bool stabilize = angle < radians(_model.config.angleLimit);
  if(stabilize)
  {
    _model.state.output[AXIS_PITCH] = _model.state.innerPid[AXIS_PITCH].update(_model.state.desiredAngle[AXIS_PITCH], _model.state.angle[AXIS_PITCH]);
    _model.state.output[AXIS_YAW]   = _model.state.innerPid[AXIS_YAW].update(_model.state.desiredRate[AXIS_YAW], _model.state.gyro[AXIS_YAW]);
  }
  else
  {
    resetIterm();
    _model.state.output[AXIS_PITCH] = 0.f;
    _model.state.output[AXIS_YAW] = 0.f;
  }

  if(_model.config.debugMode == DEBUG_ANGLERATE)
  {
    _model.state.debug[2] = lrintf(degrees(_model.state.angle[AXIS_PITCH]) * 10);
    _model.state.debug[3] = lrintf(_model.state.output[AXIS_PITCH] * 1000);
  }
}

void FAST_CODE_ATTR Controller::outerLoop()
{
  const FlowHoldOffsets flowOffset = updateFlowHold();
  Blackbox::FlowRollDiag rollDiag;
  const auto& telemetry=_model.flowHoldControlTelemetry;
  const bool angleActive=_model.isActive(MODE_ANGLE);
  const bool velocityMode=telemetry.controlMode==1;
  const bool rollActive=angleActive&&velocityMode&&telemetry.enabled&&telemetry.active;
  rollDiag.timestampUs=micros();rollDiag.measured=Math::toDeg(_model.state.angle.x);
  rollDiag.rejection=telemetry.velocity.rejection;rollDiag.cacheAgeMs=telemetry.cachedVelocityAgeMs;
  rollDiag.lateral=velocityMode&&telemetry.velocityValidForControl?telemetry.cachedLateral:0.f;
  rollDiag.flags=int(telemetry.enabled)|(int(velocityMode)<<1)|(int(telemetry.velocity.valid)<<2)|
    (int(telemetry.cachedVelocityValid&&telemetry.velocityValidForControl)<<3)|(int(rollActive)<<4)|
    (int(angleActive)<<5)|(int(_model.isSwitchActive(MODE_AIRMODE))<<6)|(int(rollActive&&telemetry.correctionHeld)<<7);
  if(_model.isActive(MODE_ANGLE))
  {
    _model.state.desiredAngle = VectorFloat(
      _model.state.input[AXIS_ROLL] * radians(_model.config.angleLimit),
      _model.state.input[AXIS_PITCH] * radians(_model.config.angleLimit),
      _model.state.angle[AXIS_YAW]
    );
    rollDiag.base=Math::toDeg(_model.state.desiredAngle.x);
    rollDiag.correction=flowOffset.roll;
    if(flowOffset.roll != 0.f) _model.state.desiredAngle.x += radians(flowOffset.roll);
    rollDiag.final=Math::toDeg(_model.state.desiredAngle.x);
    if(flowOffset.pitch != 0.f) _model.state.desiredAngle.y += radians(flowOffset.pitch);
    _model.state.desiredRate[AXIS_ROLL]  = _model.state.outerPid[AXIS_ROLL].update(_model.state.desiredAngle[AXIS_ROLL], _model.state.angle[AXIS_ROLL]);
    _model.state.desiredRate[AXIS_PITCH] = _model.state.outerPid[AXIS_PITCH].update(_model.state.desiredAngle[AXIS_PITCH], _model.state.angle[AXIS_PITCH]);
    // disable fterm in angle mode
    _model.state.innerPid[AXIS_ROLL].fScale = 0.f;
    _model.state.innerPid[AXIS_PITCH].fScale = 0.f;
  }
  else
  {
    _model.state.desiredRate[AXIS_ROLL] = calculateSetpointRate(AXIS_ROLL, _model.state.input[AXIS_ROLL]);
    _model.state.desiredRate[AXIS_PITCH] = calculateSetpointRate(AXIS_PITCH, _model.state.input[AXIS_PITCH]);
  }
  _model.state.desiredRate[AXIS_YAW] = calculateSetpointRate(AXIS_YAW, _model.state.input[AXIS_YAW]);
  _model.state.desiredRate[AXIS_THRUST] = _model.state.input[AXIS_THRUST];
  rollDiag.desiredRate=Math::toDeg(_model.state.desiredRate[AXIS_ROLL]);
  rollDiag.gyroRate=Math::toDeg(_model.state.gyro.x);
  _model.flowRollDiag=rollDiag;
  _model.flowRollDiagMailbox.publish(rollDiag);

  if(_model.config.debugMode == DEBUG_ANGLERATE)
  {
    for(size_t i = 0; i < 3; ++i)
    {
      _model.state.debug[i] = lrintf(degrees(_model.state.desiredRate[i]));
    }
  }
}

void FAST_CODE_ATTR Controller::innerLoop()
{
  const float tpaFactor = getTpaFactor();
  for(size_t i = 0; i <= AXIS_YAW; ++i)
  {
    _model.state.output[i] = _model.state.innerPid[i].update(_model.state.desiredRate[i], _model.state.gyro[i]) * tpaFactor;
    //_model.state.debug[i] = lrintf(_model.state.innerPid[i].fTerm * 1000);
  }
  _model.state.output[AXIS_THRUST] = _model.state.desiredRate[AXIS_THRUST];

  if(_model.config.debugMode == DEBUG_ITERM_RELAX)
  {
    _model.state.debug[0] = lrintf(Math::toDeg(_model.state.innerPid[0].itermRelaxBase));
    _model.state.debug[1] = lrintf(_model.state.innerPid[0].itermRelaxFactor * 100.0f);
    _model.state.debug[2] = lrintf(Math::toDeg(_model.state.innerPid[0].iTermError));
    _model.state.debug[3] = lrintf(_model.state.innerPid[0].iTerm * 1000.0f);
  }
}

FlowHoldOffsets Controller::updateFlowHold()
{
  _model.flowHoldInputMailbox.read(_flowHoldInput);
  FlowHoldGates g;
  g.armed = _model.isActive(MODE_ARMED);
  // FLOW follows the AIRMODE switch, not the mixer-only throttle latch.
  g.airmode = _model.isSwitchActive(MODE_AIRMODE);
  g.angleMode = _model.isActive(MODE_ANGLE) && _model.config.mixerType != FC_MIXER_GIMBAL;
  g.receiver = _model.state.inputChannelsValid && !_model.state.inputRxLoss && !_model.state.inputRxFailSafe && _model.state.failsafe.phase == FC_FAILSAFE_IDLE;
  g.throttle = !_model.isThrottleLow();
  g.attitude = std::isfinite(_model.state.angle.x) && std::isfinite(_model.state.angle.y) && std::isfinite(_model.state.angle.z);
  g.pilotRoll = _model.state.input[AXIS_ROLL];
  g.baseRollDeg = g.pilotRoll * _model.config.angleLimit;
  g.pilotPitch = _model.state.input[AXIS_PITCH];
  g.basePitchDeg = g.pilotPitch * _model.config.angleLimit;
  const FlowHoldOffsets offset = _flowHold.update(_flowHoldInput, g, micros());
  _model.flowHoldControlTelemetry=_flowHold.telemetry;
  _model.flowHoldTelemetryMailbox.publish(_flowHold.telemetry);
  return offset;
}

float Controller::getTpaFactor() const
{
  if(_model.config.tpaScale == 0) return 1.f;
  float t = Math::clamp(_model.state.inputUs[AXIS_THRUST], (float)_model.config.tpaBreakpoint, 2000.f);
  return Math::map(t, (float)_model.config.tpaBreakpoint, 2000.f, 1.f, 1.f - ((float)_model.config.tpaScale * 0.01f));
}

void Controller::resetIterm()
{
  if(!_model.isActive(MODE_ARMED)   // when not armed
    || (!_model.isAirModeActive() && _model.config.lowThrottleZeroIterm && _model.isThrottleLow()) // on low throttle (not in air mode)
  )
  {
    for(size_t i = 0; i < AXES; i++)
    {
      _model.state.innerPid[i].iTerm = 0;
      _model.state.outerPid[i].iTerm = 0;
    }
  }
}

float Controller::calculateSetpointRate(int axis, float input)
{
  if(axis == AXIS_YAW) input *= -1.f;
  return _rates.getSetpoint(axis, input);
}

}
