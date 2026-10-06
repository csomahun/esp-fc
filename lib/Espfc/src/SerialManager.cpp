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
  _model.motion.beginStartupCalibration(micros());
  _flow.begin(micros());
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

void SerialManager::processPendingFlow(uint32_t now) {
  if(!_havePendingFlow)return;
  if(!_model.motion.gyroWindow.brackets(_pendingFlow.timestampUs)&&uint32_t(now-_pendingFlow.timestampUs)<10000)return;
  auto height=_model.heightEstimator.flowHeight(now);
  _model.motion.onFlow(_pendingFlow,_pendingSequence,height,now,_pendingReliable);
  _cli.onFlowDiagnosticFrame(now,_pendingReliable);_havePendingFlow=false;
}

int FAST_CODE_ATTR SerialManager::update()
{
  Stats::Measure measure(_model.state.stats, COUNTER_SERIAL);
  _ir.update();
  const auto& fh=_model.flowHoldConfig;
  _model.motion.configureVelocity(fh.velocity,fh.revision,fh.swapXY,fh.invertX,fh.invertY,_model.isSwitchActive(MODE_AIRMODE),_model.isActive(MODE_ARMED),fh.heightFallback);
  _model.motion.zeroMaxStddev=fh.zeroMaxStddev;
  _model.motion.yawMaxRateDps=fh.yawMaxRateDps;
  _model.motion.externalGyro=true;
  Diagnostic::FlowGyroPoint gyroPoint;
  while(_model.flowGyroQueue.pop(gyroPoint))_model.motion.gyroWindow.add(gyroPoint);
  uint32_t motionNow = micros();
  _model.heightEstimator.config=fh.heightSettings;
  _cli.recordHeightContext(motionNow);
  _model.heightEstimator.context(_model.isActive(MODE_ARMED),motionNow);
  Diagnostic::ImuSample motionImu;
  if(_model.motionImuMailbox.read(motionImu)) {
    _model.motion.predict(motionImu, motionNow);
    const uint32_t heightNow=micros();
    _cli.recordHeightImu(motionImu,heightNow);
    _model.heightEstimator.imu(motionImu,heightNow);
    _cli.observeHeightImu(motionImu,micros());
  }
  Diagnostic::HeightPressureSample pressure;
  if(_model.heightPressureMailbox.read(pressure)) {
    const uint32_t heightNow=micros();
    _cli.recordHeightPressure(pressure,heightNow);
    if(_model.heightEstimator.pressure(pressure,heightNow)) {
      _cli.verifyHeightReplay(heightNow);
      _cli.observeHeightPressure(pressure,micros());
    }
  }
  motionNow=micros();
  _cli.recordHeightTick(motionNow);
  _model.heightEstimator.tick(motionNow);
  _model.motion.height=_model.heightEstimator.flowHeight(motionNow);
  processPendingFlow(motionNow);
  _model.motion.tick(motionNow);
  _model.motion.serviceStartupCalibration(motionNow, _model.isActive(MODE_ARMED));
  // Runtime configuration and sensor diagnostics belong to this task; the
  // controller receives one coherent snapshot and rejects a stale heartbeat.
  FlowHoldInput hold;
  hold.config = _model.flowHoldConfig;
  hold.velocity=_model.motion.controlVelocity;
  hold.height=_model.heightEstimator.state;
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
  _cli.serviceHeightReplay(micros());
  _cli.updateFlowCapture(micros());
  _cli.updateMotionCalibration();

  //D("serial", _current);
  SerialPortState& ss = _model.state.serial[_current];
  const SerialPortConfig& sc = _model.config.serial[_current];
  Device::SerialDevice * stream = ss.stream;

  if(_model.state.flow.active) _flow.tick(micros());
  _cli.observeFlowDiagnostics(micros());
  if(_model.state.flow.active && _model.state.flow.serialIndex == static_cast<int>(_current))
  {
    if(stream) _flow.update(*stream, micros(), [this](const Device::FlowSample& sample, uint32_t sequence, bool timingReliable) {
      if(_havePendingFlow){ // A second frame before coverage is a real missing interval.
        _model.motion.onFlow(_pendingFlow,_pendingSequence,_model.heightEstimator.flowHeight(micros()),micros(),false);
      }
      _pendingFlow=sample;_pendingSequence=sequence;_pendingReliable=timingReliable;_havePendingFlow=true;
      processPendingFlow(micros());
    });
    next();
    return 1;
  }

  bool serialRx = sc.functionMask & SERIAL_FUNCTION_RX_SERIAL;
  if(stream && _cli.serviceFlowCapture(*stream, ss.cliCmd.index != 0))
  {
    next();
    return 1;
  }
  if(stream && _cli.serviceIrStream(*stream, _current, ss.cliCmd.index != 0))
  {
    next();
    return 1;
  }
  if(stream && _cli.serviceMotionStream(*stream, _current, ss.cliCmd.index != 0))
  {
    next();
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

  next();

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
