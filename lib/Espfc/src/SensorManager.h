#pragma once

#include "Model.h"
#include "Fusion.h"
#include "MotionImuPublisher.h"
#include "Device/SonarDevice.h"
#include "Sensor/GyroSensor.h"
#include "Sensor/AccelSensor.h"
#include "Sensor/MagSensor.h"
#include "Sensor/BaroSensor.h"
#include "Sensor/VoltageSensor.h"

namespace Espfc {

class SensorManager
{
  public:
    SensorManager(Model& model);

    int begin();
    int read();
    int preLoop();
    int postLoop();
    int fusion();
    // main task
    int update();
    // sub task
    int updateDelayed();

  private:
    void captureMotionAccel();
    bool readMotionAccel();
    MotionImuPublisher _imuPublisher;
    bool updateTof();
    Device::SonarDevice _tof;
    Diagnostic::ImuSample _tofLastImu;
    bool _tofImuRetained=false;
    bool publishMotionImu(const Diagnostic::ImuSample& sample);
    uint32_t _motionAccelSequence = 0;
    GyroPublicationDiagnostics _gyroPublication;
    Model& _model;
    Sensor::GyroSensor _gyro;
    Sensor::AccelSensor _accel;
    Sensor::MagSensor _mag;
    Sensor::BaroSensor _baro;
    Sensor::VoltageSensor _voltage;
    Fusion _fusion;
    bool _fusionUpdate;
};

}
