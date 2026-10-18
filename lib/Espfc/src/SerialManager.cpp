#include "Control/HoverHeight.h"
#include "SerialManager.h"
#include "Device/SerialDeviceAdapter.h"
#include "Debug_Espfc.h"

#ifdef ESPFC_SERIAL_0
  static Espfc::Device::SerialDeviceAdapter<ESPFC_SERIAL_0_DEV_T> _uart0(ESPFC_SERIAL_0_DEV);
#endif

#ifdef ESPFC_SERIAL_1
  static Espfc::Device::SerialDeviceAdapter<ESPFC_SERIAL_1_DEV_T> _uart1(ESPFC_SERIAL_1_DEV);
#endif

#ifdef ESPFC_SERIAL_2
  static Espfc::Device::SerialDeviceAdapter<ESPFC_SERIAL_2_DEV_T> _uart2(ESPFC_SERIAL_2_DEV);
#endif

#ifdef ESPFC_SERIAL_USB
  static Espfc::Device::SerialDeviceAdapter<ESPFC_SERIAL_USB_DEV_T> _usb(ESPFC_SERIAL_USB_DEV);
#endif

namespace Espfc {

SerialManager::SerialManager(Model& model): _model(model), _msp(model), _cli(model),
#ifdef ESPFC_SERIAL_SOFT_0_WIFI
_wireless(model),
#endif
_telemetry(model), _current(0), _flow(model.state.flow), _ir(model.ir) {}

int SerialManager::begin()
{
  _ir.begin(_model.config);
  _flow.begin(micros());
  _model.motion.beginStartupCalibration(micros(), _model.config.flowAutoZeroOnBoot != 0, &_model.config.flowSavedBias);
  for(int i = 0; i < SERIAL_UART_COUNT; i++)
  {
    Device::SerialDevice * port = getSerialPortById((SerialPort)i);
    if(!port)
    {
      //D("uart-no-port", i, (bool)port);
      continue;
    }

    const SerialPortConfig& spc = _model.config.serial[i];
    if(!spc.functionMask)
    {
      //D("uart-no-func", i, spc.id, spc.functionMask, spc.baud);
      continue;
    }

    SerialDeviceConfig sdc;
    sdc.baud = spc.baud;

#ifdef ESPFC_SERIAL_USB
    const bool hasUsbPort = true;
    const bool isUsbPort = i == SERIAL_USB;
#else
    const bool hasUsbPort = false;
    const bool isUsbPort = false;
#endif

#ifdef ESPFC_SERIAL_REMAP_PINS
    if(!isUsbPort)
    {
      const size_t pin_idx = 2 * (hasUsbPort ? i - 1 : i);
      sdc.tx_pin = _model.config.pin[pin_idx + PIN_SERIAL_0_TX];
      sdc.rx_pin = _model.config.pin[pin_idx + PIN_SERIAL_0_RX];
      if(sdc.tx_pin == -1 && sdc.rx_pin == -1)
      {
        //D("uart-no-pins", i, spc.id, spc.functionMask, spc.baud);
        continue;
      }
    }
#else
  (void)(isUsbPort && hasUsbPort);
#endif

    const bool flowRequested = spc.functionMask & SERIAL_FUNCTION_FLOW_UART;
    const bool flowOnly = spc.functionMask == SERIAL_FUNCTION_FLOW_UART;
    if(flowRequested && !flowOnly)
      _model.logger.info().log(F("FLOW REJECT shared UART")).logln(i);
    if(flowOnly)
    {
      // Never claim USB, the debug UART, an RX-less port, or a second flow port.
      if(isUsbPort || i == ESPFC_SERIAL_DEBUG_PORT || sdc.rx_pin < 0 || _model.state.flow.active)
      {
        _model.logger.info().log(F("FLOW REJECT UART/pins")).logln(i);
        continue;
      }
      sdc.tx_pin = -1;
      if(!sdc.baud) sdc.baud = SERIAL_SPEED_115200;
    }

    if(spc.functionMask & SERIAL_FUNCTION_RX_SERIAL)
    {
      switch(_model.config.input.serialRxProvider)
      {
        case SERIALRX_SBUS:
          sdc.baud = 100000ul;
          sdc.parity = SDC_SERIAL_PARITY_EVEN;
          sdc.stop_bits = SDC_SERIAL_STOP_BITS_2;
          sdc.inverted = true;
          break;
        case SERIALRX_IBUS:
          sdc.baud = 115200ul;
          break;
        case SERIALRX_CRSF:
          sdc.baud = 420000ul;
          break;
        default:
          break;
      }
    }
    else if(spc.functionMask & SERIAL_FUNCTION_BLACKBOX)
    {
      //sdc.baud = spc.blackboxBaud;
      if(sdc.baud == 230400 || sdc.baud == 460800)
      {
        sdc.stop_bits = SDC_SERIAL_STOP_BITS_2;
      }
    }
    else if(spc.functionMask & SERIAL_FUNCTION_TELEMETRY_IBUS)
    {
      sdc.baud = 115200;
      _ibus.begin(port);
    }

    /*if(spc.functionMask & SERIAL_FUNCTION_TELEMETRY_FRSKY)
    {
      sdc.baud = 420000ul;
    }*/

    if(!sdc.baud)
    {
      //D("uart-no-baud", i, spc.id, spc.functionMask, spc.baud);
      continue;
    }

    //if(true || !isUsbPort) {
      //D("uart-flush", i, spc.id, spc.functionMask, spc.baud);
      //port->flush();
      //delay(10);
    //}

    //D("uart-begin", i, spc.id, spc.functionMask, spc.baud, sdc.tx_pin, sdc.rx_pin);
    port->begin(sdc);

    _model.state.serial[i].stream = port;
    if(flowOnly)
    {
      _model.state.flow.active = true;
      _model.state.flow.serialIndex = i;
    }
    if(i == ESPFC_SERIAL_DEBUG_PORT)
    {
      initDebugStream(port);
    }

    _model.logger.info().log(F("UART")).log(i).log(spc.id).log(spc.functionMask).log(sdc.baud).log(i == ESPFC_SERIAL_DEBUG_PORT).log(sdc.tx_pin).logln(sdc.rx_pin);
  }

#ifdef ESPFC_SERIAL_SOFT_0_WIFI
  _wireless.begin();
#endif

  return 1;
}

int FAST_CODE_ATTR SerialManager::update()
{
  Stats::Measure measure(_model.state.stats, COUNTER_SERIAL);
  _ir.update();
  const auto& fh=_model.flowHoldConfig;
  _model.motion.configureVelocity(fh.velocity,fh.revision,fh.swapXY,fh.invertX,fh.invertY,fh.yaw);
  uint32_t motionNow = micros();
  _model.heightEstimator.config=fh.heightSettings;
  _model.heightEstimator.context(_model.isActive(MODE_ARMED),motionNow);
  _model.motion.useProducerGyroHistory();
  _model.motion.usePublicationDiagnostics(_model.imuPipeline);
  Diagnostic::ImuSample motionImu;
  const bool imuMailboxRead=_model.motionImuMailbox.read(motionImu);
  motionNow=micros(); // assess freshness after the concurrent mailbox copy
  _model.motion.gyroCoverage.serialVisit(motionNow,imuMailboxRead);
  if(imuMailboxRead) {
    _model.motion.predict(motionImu, motionNow);
    _cli.observeGyroAngle(motionImu,micros());
    _model.heightEstimator.imu(motionImu,micros());
    _cli.observeHeightImu(motionImu,micros());
  }
  _model.motion.consumeGyro(_model.flowGyroQueue,micros());
  _cli.tickGyroAngle(micros());
  Diagnostic::HeightPressureSample pressure;
  if(_model.heightPressureMailbox.read(pressure)&&_model.heightEstimator.pressure(pressure,micros()))_cli.observeHeightPressure(pressure,micros());
  motionNow=micros();
  _model.heightEstimator.tick(motionNow);
  _model.motion.heightSourcePolicy=_model.config.hover.heightSource;
  _model.motion.height=selectHoverHeight(_model.config.hover,_model.hoverInput.tof,_model.heightEstimator.flowHeight(motionNow),motionNow);
  _model.motion.tick(motionNow);
  if(_model.state.flow.active)_flow.tick(micros());
  SerialVisitSchedule::flow(_model.state.flow.active,_model.state.flow.serialIndex,SERIAL_UART_COUNT,[this](size_t port){serviceFlow(port);});
  _cli.observeFlowDiagnostics(micros());
  motionNow=micros();
  _model.motion.serviceStartupCalibration(motionNow, _model.isActive(MODE_ARMED) || _model.isSwitchActive(MODE_ARMED));
  // Runtime configuration and sensor diagnostics belong to this task; the
  // controller receives one coherent snapshot and rejects a stale heartbeat.
  FlowHoldInput hold;
  _model.motion.gyroCoverage.sensorReadMaxGapUs=_model.hoverReadTiming.maxDt;
  hold.gyroCoverage=_model.motion.gyroCoverage;
  hold.config = _model.flowHoldConfig;
  hold.diagnostics.validFrames=_model.state.flow.validFrames;
  hold.diagnostics.invalidFrames=_model.state.flow.invalidFrames;
  hold.diagnostics.rateHz=_model.state.flow.rateHz;
  hold.diagnostics.samples=_model.motion.zeroCount;
  hold.diagnostics.stdX=_model.motion.stddevX;hold.diagnostics.stdY=_model.motion.stddevY;
  hold.diagnostics.calibrationState=_model.motion.calibration;
  hold.diagnostics.calibrationPhase=_model.motion.startupCalibrationPhase();
  hold.diagnostics.calibrationReason=_model.motion.calibrationReason;
  hold.diagnostics.autoZero=_model.motion.autoCalibrationEnabled();
  hold.diagnostics.heightOverride=hold.config.velocity.heightOverride;
  hold.diagnostics.scaleX=hold.config.velocity.scaleX;hold.diagnostics.scaleY=hold.config.velocity.scaleY;
  hold.velocity=_model.motion.controlVelocity;
  hold.height=_model.heightEstimator.state;
  const auto chosenHeight=_model.motion.selectedHeight(motionNow);
  hold.tofDiag.capture(_model.hoverInput,chosenHeight,hold.config.velocity,hold.velocity,motionNow,_tofFrameHeightReason,&_model.config.hover);
  if(hold.velocity.heightGateUs==motionNow&&hold.velocity.heightGateReason!=HeightReject::NONE)
    _heightFailure.capture(hold.tofDiag,hold.velocity);
  hold.heightFailure=_heightFailure;
  hold.yaw=_model.motion.imu.euler.z;
  hold.tofHeightSelected=_model.config.hover.heightSource==1 || chosenHeight.source==4;
  hold.tofHeightValid=chosenHeight.valid&&_model.hoverInput.tof.fresh(motionNow);
  hold.tofHeight=chosenHeight.meters;hold.tofTimestampUs=_model.hoverInput.tof.controlTimestampUs();
  hold.publishedUs = motionNow;
  hold.flowUs = _model.state.flow.sample.timestampUs;
  hold.sequence = _model.state.flow.validFrames;
  hold.rawX = _model.state.flow.sample.rawX;
  hold.biasX = _model.motion.biasX;
  hold.rawY = _model.state.flow.sample.rawY;
  hold.biasY = _model.motion.biasY;
  hold.flowValid = _model.state.flow.active && _model.state.flow.sample.valid;
  hold.calibrated = _model.motion.biasCalibrated && _model.motion.calibration != Diagnostic::MotionEstimator::COLLECTING;
  hold.imuValid = _model.motion.imuValid;
  hold.imuUs = _model.motion.imu.timestampUs;
  _model.flowHoldInputMailbox.publish(hold);
  _model.flowHoldTelemetryMailbox.read(_model.flowHoldTelemetry);
  // Timestamp after mailbox read: the other core may have published a newer
  // controller snapshot since motionNow was taken at the start of this visit.
  _cli.updateFlowCapture(micros());
  _cli.updateMotionCalibration();

  SerialVisitSchedule::ordinary(_model.state.flow.active,_model.state.flow.serialIndex,_current,[this]{serviceOrdinaryPort();});
  next();return 1;
}

void SerialManager::serviceFlow(size_t port)
{
  auto* stream=_model.state.serial[port].stream;
  _model.imuPipeline.event(ImuPipelineDiagnostics::FLOW_POLL,micros());
    if(stream) _flow.update(*stream, micros(), [this](const Device::FlowSample& sample, uint32_t sequence, bool timingReliable) {
      const uint32_t publishObservedUs=micros();
      _model.motion.serviceStartupCalibration(micros(), _model.isActive(MODE_ARMED) || _model.isSwitchActive(MODE_ARMED));
      auto height = selectHoverHeight(_model.config.hover,_model.hoverInput.tof,_model.heightEstimator.flowHeight(sample.timestampUs),sample.timestampUs);
      _model.motion.consumeGyro(_model.flowGyroQueue,sample.timestampUs);
      _model.motion.onFlow(sample, sequence, height, sample.timestampUs, timingReliable,publishObservedUs);
      _tofFrameHeightReason=TofHeightDiagnostics::selectionReason(_model.hoverInput,_model.motion.selectedHeight(sample.timestampUs),_model.flowHoldConfig.velocity,sample.timestampUs,&_model.config.hover);
      if(_model.motion.controlVelocity.heightGateReason!=HeightReject::NONE){
        _heightFrameScratch.capture(_model.hoverInput,_model.motion.selectedHeight(sample.timestampUs),_model.flowHoldConfig.velocity,_model.motion.controlVelocity,sample.timestampUs,_tofFrameHeightReason,&_model.config.hover);
        _heightFailure.capture(_heightFrameScratch,_model.motion.controlVelocity);
      }
      _cli.onFlowDiagnosticFrame(sample.timestampUs, timingReliable);
    });
}

int SerialManager::serviceOrdinaryPort()
{
  SerialPortState& ss=_model.state.serial[_current];
  const SerialPortConfig& sc=_model.config.serial[_current];
  Device::SerialDevice* stream=ss.stream;
  bool serialRx = sc.functionMask & SERIAL_FUNCTION_RX_SERIAL;
  if(stream && _cli.serviceFlowCapture(*stream, ss.cliCmd.index != 0))
  {
    return 1;
  }
  if(stream && _cli.serviceIrStream(*stream, _current, ss.cliCmd.index != 0))
  {
    return 1;
  }
  if(stream && _cli.serviceMotionStream(*stream, _current, ss.cliCmd.index != 0))
  {
    return 1;
  }
  if(stream && !serialRx)
  {
    size_t len = stream->available();
    if(len > 0)
    {
      uint8_t buff[64] = {0};
      len = std::min(len, (size_t)sizeof(buff));
      stream->readMany(buff, len);
      char * c = (char*)&buff[0];
      while(len--)
      {
        if(sc.functionMask & SERIAL_FUNCTION_MSP)
        {
          bool consumed = _msp.process(*c, ss.mspRequest, ss.mspResponse, *stream);
          if(!consumed)
          {
            _cli.process(*c, ss.cliCmd, *stream);
          }
        }
        c++;
      }
    }
    if(!stream->available())
    {
      _msp.postCommand();
    }
  }

  if(sc.functionMask & SERIAL_FUNCTION_TELEMETRY_FRSKY && _model.state.telemetryTimer.check())
  {
    _telemetry.process(*stream);
  }

  if(sc.functionMask & SERIAL_FUNCTION_TELEMETRY_IBUS)
  {
    _ibus.update();
  }

#ifdef ESPFC_SERIAL_SOFT_0_WIFI
  if(_current == SERIAL_SOFT_0)
  {
    _wireless.update();
  }
#endif


  return 1;
}

Device::SerialDevice * SerialManager::getSerialPortById(SerialPort portId)
{
  switch(portId)
  {
#ifdef ESPFC_SERIAL_0
    case SERIAL_UART_0: return &_uart0;
#endif
#ifdef ESPFC_SERIAL_1
    case SERIAL_UART_1: return &_uart1;
#endif
#ifdef ESPFC_SERIAL_2
    case SERIAL_UART_2: return &_uart2;
#endif
#ifdef ESPFC_SERIAL_USB
    case SERIAL_USB: return &_usb;
#endif
    default: return nullptr;
  }
}

}
