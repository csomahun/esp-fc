#pragma once

#include "Model.h"
#include "Device/SerialDevice.h"
#include "Output/OutputIBUS.hpp"
#ifdef ESPFC_SERIAL_SOFT_0_WIFI
#include "Wireless.h"
#endif
#include "Msp/MspProcessor.h"
#include "Cli.h"
#include "Sensor/IrObstacleInput.h"
#include "Telemetry.h"
#include "Control/SerialVisitSchedule.h"

namespace Espfc {

class SerialManager
{
  public:
    SerialManager(Model& model);

    int begin();
    int update();

    static Device::SerialDevice * getSerialPortById(SerialPort portId);

  private:
    void serviceFlow(size_t port);
    int serviceOrdinaryPort();
    void next()
    {
      _current=SerialVisitSchedule::next(_current,SERIAL_UART_COUNT);
    }

    Model& _model;
    Msp::MspProcessor _msp;
    Cli _cli;
#ifdef ESPFC_SERIAL_SOFT_0_WIFI
    Wireless _wireless;
#endif
    Telemetry _telemetry;
    size_t _current;
    Output::OutputIBUS _ibus;
    Device::FlowUart _flow;
    FlowHeightContext _heightFailure;
    TofHeightDiagnostics _heightFrameScratch;
    HeightReject _tofFrameHeightReason=HeightReject::FRAME_UNAVAILABLE;
    Sensor::IrObstacleInput _ir;
};

}
