#include "Blackbox/FlowVelocityPiDebug.h"
#include "FlowTranslationCalibration.h"
#include "FlowQuality.h"
#include "FlowBiasValidation.h"
#include "FlowBiasCommands.h"
#include "Control/HoverDiagnostics.h"
#ifndef _ESPFC_CLI_H_
#define _ESPFC_CLI_H_

#include <Arduino.h>
#include <algorithm>
#include <cstdio>
#include <platform.h>

#include "Model.h"
#include "MotionStream.h"
#include "FlowHoldCapture.h"
#include "FlowRotationCapture.h"
#include "GyroAngleTest.h"
#include "FlowRotationConsensus.h"
#include "HeightCapture.h"
#include "HeightDiagnostics.h"
#include "Utils/BufferedTx.h"
#if defined(ESP32) && !defined(UNIT_TEST)
#include <driver/uart.h>
#endif
#include "Hardware.h"
#include "Logger.h"
#include "Device/GyroDevice.h"
#include "Hal/Pgm.h"

#ifdef USE_FLASHFS
#include "Device/FlashDevice.h"
#endif

#if defined(ESPFC_WIFI_ALT)
#include <ESP8266WiFi.h>
#elif defined(ESPFC_WIFI)
#include <WiFi.h>
#endif

#ifdef ESPFC_FREE_RTOS
#include <freertos/task.h>
#endif

namespace Espfc {

class Cli
{
  public:
    enum ParamType {
      PARAM_NONE,   // unused
      PARAM_BOOL,   // boolean
      PARAM_BYTE,   // 8 bit int
      PARAM_BYTE_U, // 8 bit uint
      PARAM_SHORT,  // 16 bit int
      PARAM_INT,    // 32 bit int
      PARAM_FLOAT,  // 32 bit float
      PARAM_INPUT_CHANNEL,  // input channel config
      PARAM_OUTPUT_CHANNEL,  // output channel config
      PARAM_SCALER,  // scaler config
      PARAM_MODE,    // scaler config
      PARAM_MIXER,   // mixer config
      PARAM_SERIAL,  // mixer config
      PARAM_STRING,  // string
    };

    class Param
    {
      public:
        Param(): Param(NULL, PARAM_NONE, NULL, NULL) {}
        Param(const Param& p): Param(p.name, p.type, p.addr, p.choices) {}

        Param(const char * n, ParamType t, char * a, const char ** c, size_t l = 16): name(n), type(t), addr(a), choices(c), maxLen(l) {}

        Param(const char * n, bool    * a): Param(n, PARAM_BOOL,   reinterpret_cast<char*>(a), NULL) {}
        Param(const char * n, int8_t  * a): Param(n, PARAM_BYTE,   reinterpret_cast<char*>(a), NULL) {}
        Param(const char * n, uint8_t * a): Param(n, PARAM_BYTE_U, reinterpret_cast<char*>(a), NULL) {}
        Param(const char * n, int16_t * a): Param(n, PARAM_SHORT,  reinterpret_cast<char*>(a), NULL) {}
        Param(const char * n, int32_t * a): Param(n, PARAM_INT,    reinterpret_cast<char*>(a), NULL) {}
        Param(const char * n, float   * a): Param(n, PARAM_FLOAT,  reinterpret_cast<char*>(a), NULL) {}

        Param(const char * n, int8_t * a, const char ** c): Param(n, PARAM_BYTE, reinterpret_cast<char*>(a), c) {}
        Param(const char * n, InputChannelConfig * a):  Param(n, PARAM_INPUT_CHANNEL,  reinterpret_cast<char*>(a), NULL) {}
        Param(const char * n, OutputChannelConfig * a): Param(n, PARAM_OUTPUT_CHANNEL, reinterpret_cast<char*>(a), NULL) {}
        Param(const char * n, ScalerConfig * a):        Param(n, PARAM_SCALER, reinterpret_cast<char*>(a), NULL) {}
        Param(const char * n, ActuatorCondition * a):   Param(n, PARAM_MODE,   reinterpret_cast<char*>(a), NULL) {}
        Param(const char * n, MixerEntry * a):          Param(n, PARAM_MIXER,  reinterpret_cast<char*>(a), NULL) {}
        Param(const char * n, SerialPortConfig * a):    Param(n, PARAM_SERIAL, reinterpret_cast<char*>(a), NULL) {}

        void print(Stream& stream) const
        {
          if(!addr)
          {
            stream.print(F("UNSET"));
            return;
          }
          switch(type)
          {
            case PARAM_NONE:
              stream.print(F("NONE"));
              break;
            case PARAM_BOOL:
              stream.print(*addr != 0);
              break;
            case PARAM_BYTE:
              print(stream, *reinterpret_cast<int8_t*>(addr));
              break;
            case PARAM_BYTE_U:
              print(stream, *reinterpret_cast<uint8_t*>(addr));
              break;
            case PARAM_SHORT:
              print(stream, *reinterpret_cast<int16_t*>(addr));
              break;
            case PARAM_INT:
              print(stream, *reinterpret_cast<int32_t*>(addr));
              break;
            case PARAM_FLOAT:
              stream.print(*reinterpret_cast<float*>(addr), 9);
              break;
            case PARAM_STRING:
              stream.print(addr);
              break;
            case PARAM_INPUT_CHANNEL:
              print(stream, *reinterpret_cast<InputChannelConfig*>(addr));
              break;
            case PARAM_OUTPUT_CHANNEL:
              print(stream, *reinterpret_cast<OutputChannelConfig*>(addr));
              break;
            case PARAM_SCALER:
              print(stream, *reinterpret_cast<ScalerConfig*>(addr));
              break;
            case PARAM_MODE:
              print(stream, *reinterpret_cast<ActuatorCondition*>(addr));
              break;
            case PARAM_MIXER:
              print(stream, *reinterpret_cast<MixerEntry*>(addr));
              break;
            case PARAM_SERIAL:
              print(stream, *reinterpret_cast<SerialPortConfig*>(addr));
              break;
          }
        }

        void print(Stream& stream, const OutputChannelConfig& och) const
        {
          stream.print(och.servo ? 'S' : 'M');
          stream.print(' ');
          stream.print(och.reverse ? 'R' : 'N');
          stream.print(' ');
          stream.print(och.min);
          stream.print(' ');
          stream.print(och.neutral);
          stream.print(' ');
          stream.print(och.max);
        }

        void print(Stream& stream, const InputChannelConfig& ich) const
        {
          stream.print(ich.map);
          stream.print(' ');
          stream.print(ich.min);
          stream.print(' ');
          stream.print(ich.neutral);
          stream.print(' ');
          stream.print(ich.max);
          stream.print(' ');
          stream.print(ich.fsMode == 0 ? 'A' : (ich.fsMode == 1 ? 'H' : (ich.fsMode == 2 ? 'S' : '?')));
          stream.print(' ');
          stream.print(ich.fsValue);
        }

        void print(Stream& stream, const ScalerConfig& sc) const
        {
          stream.print(sc.dimension);
          stream.print(' ');
          stream.print(sc.channel);
          stream.print(' ');
          stream.print(sc.minScale);
          stream.print(' ');
          stream.print(sc.maxScale);
        }

        void print(Stream& stream, const ActuatorCondition& ac) const
        {
          stream.print(ac.id);
          stream.print(' ');
          stream.print(ac.ch);
          stream.print(' ');
          stream.print(ac.min);
          stream.print(' ');
          stream.print(ac.max);
          stream.print(' ');
          stream.print(ac.logicMode);
          stream.print(' ');
          stream.print(ac.linkId);
        }

        void print(Stream& stream, const MixerEntry& me) const
        {
          stream.print(me.src);
          stream.print(' ');
          stream.print(me.dst);
          stream.print(' ');
          stream.print(me.rate);
        }

        void print(Stream& stream, const SerialPortConfig& sc) const
        {
          stream.print(sc.functionMask);
          stream.print(' ');
          stream.print(sc.baud);
          stream.print(' ');
          stream.print(sc.blackboxBaud);
        }

        void print(Stream& stream, int32_t v) const
        {
          if(choices)
          {
            for(int32_t i = 0; choices[i]; i++)
            {
              if(i == v)
              {
                stream.print(FPSTR(choices[i]));
                return;
              }
            }
          }
          stream.print(v);
        }

        void update(const char ** args) const
        {
          const char * v = args[2];
          if(!addr) return;
          switch(type)
          {
            case PARAM_BOOL:
              if(!v) return;
              if(*v == '0') *addr = 0;
              if(*v == '1') *addr = 1;
              break;
            case PARAM_BYTE:
              if(!v) return;
              write((int8_t)parse(v));
              break;
            case PARAM_BYTE_U:
              if(!v) return;
              write((uint8_t)parse(v));
              break;
            case PARAM_SHORT:
              if(!v) return;
              write((int16_t)parse(v));
              break;
            case PARAM_INT:
              if(!v) return;
              write((int32_t)parse(v));
              break;
            case PARAM_FLOAT:
              if(!v) return;
              write(String(v).toFloat());
              break;
            case PARAM_STRING:
              write(String(v ? v : ""));
              break;
            case PARAM_OUTPUT_CHANNEL:
              if(!v) return;
              write(*reinterpret_cast<OutputChannelConfig*>(addr), args);
              break;
            case PARAM_INPUT_CHANNEL:
              if(!v) return;
              write(*reinterpret_cast<InputChannelConfig*>(addr), args);
              break;
            case PARAM_SCALER:
              if(!v) return;
              write(*reinterpret_cast<ScalerConfig*>(addr), args);
              break;
            case PARAM_MODE:
              if(!v) return;
              write(*reinterpret_cast<ActuatorCondition*>(addr), args);
              break;
            case PARAM_MIXER:
              if(!v) return;
              write(*reinterpret_cast<MixerEntry*>(addr), args);
              break;
            case PARAM_SERIAL:
              if(!v) return;
              write(*reinterpret_cast<SerialPortConfig*>(addr), args);
              break;
            case PARAM_NONE:
              break;
          }
        }

        void write(OutputChannelConfig& och, const char ** args) const
        {
          if(args[2]) och.servo = *args[2] == 'S';
          if(args[3]) och.reverse = *args[3] == 'R';
          if(args[4]) och.min = String(args[4]).toInt();
          if(args[5]) och.neutral = String(args[5]).toInt();
          if(args[6]) och.max = String(args[6]).toInt();
        }

        void write(InputChannelConfig& ich, const char ** args) const
        {
          if(args[2]) ich.map = String(args[2]).toInt();
          if(args[3]) ich.min = String(args[3]).toInt();
          if(args[4]) ich.neutral = String(args[4]).toInt();
          if(args[5]) ich.max = String(args[5]).toInt();
          if(args[6]) ich.fsMode = *args[6] == 'A' ? 0 : (*args[6] == 'H' ? 1 : (*args[6] == 'S' ? 2 : 0));
          if(args[7]) ich.fsValue = String(args[7]).toInt();
        }

        void write(ScalerConfig& sc, const char ** args) const
        {
          if(args[2]) sc.dimension = (ScalerDimension)String(args[2]).toInt();
          if(args[3]) sc.channel = String(args[3]).toInt();
          if(args[4]) sc.minScale = String(args[4]).toInt();
          if(args[5]) sc.maxScale = String(args[5]).toInt();
        }

        void write(ActuatorCondition& ac, const char ** args) const
        {
          if(args[2]) ac.id = String(args[2]).toInt();
          if(args[3]) ac.ch = String(args[3]).toInt();
          if(args[4]) ac.min = String(args[4]).toInt();
          if(args[5]) ac.max = String(args[5]).toInt();
          if(args[6]) ac.logicMode = String(args[6]).toInt();
          if(args[7]) ac.linkId = String(args[7]).toInt();
        }

        void write(MixerEntry& ac, const char ** args) const
        {
          if(args[2]) ac.src = constrain(String(args[2]).toInt(), 0, MIXER_SOURCE_MAX - 1);
          if(args[3]) ac.dst = constrain(String(args[3]).toInt(), 0, (int)(OUTPUT_CHANNELS - 1));
          if(args[4]) ac.rate = constrain(String(args[4]).toInt(), -1000, 1000);
        }

        void write(SerialPortConfig& sc, const char ** args) const
        {
          if(args[2]) sc.functionMask = String(args[2]).toInt();
          if(args[3]) sc.baud = String(args[3]).toInt();
          if(args[4]) sc.blackboxBaud = String(args[4]).toInt();
        }

        template<typename T>
        void write(const T v) const
        {
          *reinterpret_cast<T*>(addr) = v;
        }

        void write(const String& v) const
        {
          *addr = 0;
          strncat(addr, v.c_str(), maxLen);
        }

        int32_t parse(const char * v) const
        {
          if(choices)
          {
            for(int32_t i = 0; choices[i]; i++)
            {
              if(strcasecmp_P(v, choices[i]) == 0) return i;
            }
          }
          String tmp = v;
          return tmp.toInt();
        }

        const char * name;
        ParamType type;
        char * addr;
        const char ** choices;
        size_t maxLen;
    };

    Cli(Model& model): _model(model), _ignore(false), _active(false)
    {
      _params = initialize(_model.config);
    }

    const Param * initialize(ModelConfig& c)
    {
      const char ** busDevChoices            = Device::BusDevice::getNames();
      const char ** gyroDevChoices           = Device::GyroDevice::getNames();
      const char ** accelDevChoices          = Device::AccelDevice::getNames();
      const char ** baroDevChoices           = Device::BaroDevice::getNames();
      const char ** magDevChoices            = Device::MagDevice::getNames();

      const char ** fusionModeChoices        = FusionConfig::getModeNames();
      static const char* gyroDlpfChoices[]   = { PSTR("256Hz"), PSTR("188Hz"), PSTR("98Hz"), PSTR("42Hz"), PSTR("20Hz"), PSTR("10Hz"), PSTR("5Hz"), PSTR("EXPERIMENTAL"), NULL };
      static const char* debugModeChoices[]  = {  PSTR("NONE"), PSTR("CYCLETIME"), PSTR("BATTERY"), PSTR("GYRO_FILTERED"), PSTR("ACCELEROMETER"), PSTR("PIDLOOP"), PSTR("GYRO_SCALED"), PSTR("RC_INTERPOLATION"),
                                                  PSTR("ANGLERATE"), PSTR("ESC_SENSOR"), PSTR("SCHEDULER"), PSTR("STACK"), PSTR("ESC_SENSOR_RPM"), PSTR("ESC_SENSOR_TMP"), PSTR("ALTITUDE"), PSTR("FFT"), 
                                                  PSTR("FFT_TIME"), PSTR("FFT_FREQ"), PSTR("RX_FRSKY_SPI"), PSTR("RX_SFHSS_SPI"), PSTR("GYRO_RAW"), PSTR("DUAL_GYRO_RAW"), PSTR("DUAL_GYRO_DIFF"), 
                                                  PSTR("MAX7456_SIGNAL"), PSTR("MAX7456_SPICLOCK"), PSTR("SBUS"), PSTR("FPORT"), PSTR("RANGEFINDER"), PSTR("RANGEFINDER_QUALITY"), PSTR("LIDAR_TF"), 
                                                  PSTR("ADC_INTERNAL"), PSTR("RUNAWAY_TAKEOFF"), PSTR("SDIO"), PSTR("CURRENT_SENSOR"), PSTR("USB"), PSTR("SMARTAUDIO"), PSTR("RTH"), PSTR("ITERM_RELAX"), 
                                                  PSTR("ACRO_TRAINER"), PSTR("RC_SMOOTHING"), PSTR("RX_SIGNAL_LOSS"), PSTR("RC_SMOOTHING_RATE"), PSTR("ANTI_GRAVITY"), PSTR("DYN_LPF"), PSTR("RX_SPEKTRUM_SPI"), 
                                                  PSTR("DSHOT_RPM_TELEMETRY"), PSTR("RPM_FILTER"), PSTR("D_MIN"), PSTR("AC_CORRECTION"), PSTR("AC_ERROR"), PSTR("DUAL_GYRO_SCALED"), PSTR("DSHOT_RPM_ERRORS"), 
                                                  PSTR("CRSF_LINK_STATISTICS_UPLINK"), PSTR("CRSF_LINK_STATISTICS_PWR"), PSTR("CRSF_LINK_STATISTICS_DOWN"), PSTR("BARO"), PSTR("GPS_RESCUE_THROTTLE_PID"), 
                                                  PSTR("DYN_IDLE"), PSTR("FF_LIMIT"), PSTR("FF_INTERPOLATED"), PSTR("BLACKBOX_OUTPUT"), PSTR("GYRO_SAMPLE"), PSTR("RX_TIMING"), PSTR("FLOW_PITCH"), PSTR("FLOW_LATERAL"), PSTR("FLOW_PI"), PSTR("FLOW_HEIGHT"), PSTR("FLOW_ROTATION"), PSTR("HEIGHT_ESTIMATOR"), PSTR("MOTOR_ALLOCATION"), PSTR("FLOW_HOLD"), PSTR("MOTOR_OUTPUT"), PSTR("TOF_ALT_HOLD"), PSTR("FLOW_ESTIMATOR"), PSTR("FLOW_CALIBRATION"), PSTR("YAW_TRIM"), PSTR("FLOW_VELOCITY_PI"), PSTR("TOF_HEIGHT_DIAG"), PSTR("FLOW_GYRO_COVERAGE_DIAG"), PSTR("FLOW_ACTIVE_GATE_DIAG"), PSTR("FLOW_ACTIVE_HEIGHT_DIAG"), PSTR("FLOW_POSITION"), NULL };
      static const char* filterTypeChoices[] = { PSTR("PT1"), PSTR("BIQUAD"), PSTR("PT2"), PSTR("PT3"), PSTR("NOTCH"), PSTR("NOTCH_DF1"), PSTR("BPF"), PSTR("FO"), PSTR("FIR2"), PSTR("MEDIAN3"), PSTR("NONE"), NULL };
      static const char* alignChoices[]      = { PSTR("DEFAULT"), PSTR("CW0"), PSTR("CW90"), PSTR("CW180"), PSTR("CW270"), PSTR("CW0_FLIP"), PSTR("CW90_FLIP"), PSTR("CW180_FLIP"), PSTR("CW270_FLIP"), PSTR("CUSTOM"), NULL };
      static const char* mixerTypeChoices[]  = { PSTR("NONE"), PSTR("TRI"), PSTR("QUADP"), PSTR("QUADX"), PSTR("BI"),
                                                 PSTR("GIMBAL"), PSTR("Y6"), PSTR("HEX6"), PSTR("FWING"), PSTR("Y4"),
                                                 PSTR("HEX6X"), PSTR("OCTOX8"), PSTR("OCTOFLATP"), PSTR("OCTOFLATX"), PSTR("AIRPLANE"),
                                                 PSTR("HELI120"), PSTR("HELI90"), PSTR("VTAIL4"), PSTR("HEX6H"), PSTR("PPMSERVO"),
                                                 PSTR("DUALCOPTER"), PSTR("SINGLECOPTER"), PSTR("ATAIL4"), PSTR("CUSTOM"), PSTR("CUSTOMAIRPLANE"),
                                                 PSTR("CUSTOMTRI"), PSTR("QUADX1234"), NULL };
      static const char* interpolChoices[]   = { PSTR("NONE"), PSTR("DEFAULT"), PSTR("AUTO"), PSTR("MANUAL"), NULL };
      static const char* protocolChoices[]   = { PSTR("PWM"), PSTR("ONESHOT125"), PSTR("ONESHOT42"), PSTR("MULTISHOT"), PSTR("BRUSHED"),
                                                 PSTR("DSHOT150"), PSTR("DSHOT300"), PSTR("DSHOT600"), PSTR("PROSHOT1000"), PSTR("DISABLED"), NULL };
      static const char* inputRateTypeChoices[] = { PSTR("BETAFLIGHT"), PSTR("RACEFLIGHT"), PSTR("KISS"), PSTR("ACTUAL"), PSTR("QUICK"), NULL };
      static const char* throtleLimitTypeChoices[] = { PSTR("NONE"), PSTR("SCALE"), PSTR("CLIP"), NULL };
      static const char* inputFilterChoices[] = { PSTR("INTERPOLATION"), PSTR("FILTER"), NULL };
      static const char* inputItermRelaxChoices[] = { PSTR("OFF"), PSTR("RP"), PSTR("RPY"), PSTR("RP_INC"), PSTR("RPY_INC"), NULL };

      static const char* voltageSourceChoices[] = { PSTR("NONE"), PSTR("ADC"), NULL };
      static const char* currentSourceChoices[] = { PSTR("NONE"), PSTR("ADC"), NULL };
      static const char* blackboxModeChoices[] = { PSTR("NORMAL"), PSTR("TEST"), PSTR("ALWAYS"), NULL };

      size_t i = 0;
      static const Param params[] = {

        Param(PSTR("features"), &c.featureMask),
        Param(PSTR("debug_mode"), &c.debugMode, debugModeChoices),
        Param(PSTR("debug_axis"), &c.debugAxis),

        Param(PSTR("gyro_bus"), &c.gyroBus, busDevChoices),
        Param(PSTR("gyro_dev"), &c.gyroDev, gyroDevChoices),
        Param(PSTR("gyro_dlpf"), &c.gyroDlpf, gyroDlpfChoices),
        Param(PSTR("gyro_align"), &c.gyroAlign, alignChoices),
        Param(PSTR("gyro_lpf_type"), &c.gyroFilter.type, filterTypeChoices),
        Param(PSTR("gyro_lpf_freq"), &c.gyroFilter.freq),
        Param(PSTR("gyro_lpf2_type"), &c.gyroFilter2.type, filterTypeChoices),
        Param(PSTR("gyro_lpf2_freq"), &c.gyroFilter2.freq),
        Param(PSTR("gyro_lpf3_type"), &c.gyroFilter3.type, filterTypeChoices),
        Param(PSTR("gyro_lpf3_freq"), &c.gyroFilter3.freq),
        Param(PSTR("gyro_notch1_freq"), &c.gyroNotch1Filter.freq),
        Param(PSTR("gyro_notch1_cutoff"), &c.gyroNotch1Filter.cutoff),
        Param(PSTR("gyro_notch2_freq"), &c.gyroNotch2Filter.freq),
        Param(PSTR("gyro_notch2_cutoff"), &c.gyroNotch2Filter.cutoff),
        Param(PSTR("gyro_dyn_lpf_min"), &c.gyroDynLpfFilter.cutoff),
        Param(PSTR("gyro_dyn_lpf_max"), &c.gyroDynLpfFilter.freq),
        Param(PSTR("gyro_dyn_notch_q"), &c.dynamicFilter.q),
        Param(PSTR("gyro_dyn_notch_count"), &c.dynamicFilter.width),
        Param(PSTR("gyro_dyn_notch_min"), &c.dynamicFilter.min_freq),
        Param(PSTR("gyro_dyn_notch_max"), &c.dynamicFilter.max_freq),
        Param(PSTR("gyro_rpm_harmonics"), &c.rpmFilterHarmonics),
        Param(PSTR("gyro_rpm_q"), &c.rpmFilterQ),
        Param(PSTR("gyro_rpm_min_freq"), &c.rpmFilterMinFreq),
        Param(PSTR("gyro_rpm_fade"), &c.rpmFilterFade),
        Param(PSTR("gyro_rpm_weight_1"), &c.rpmFilterWeights[0]),
        Param(PSTR("gyro_rpm_weight_2"), &c.rpmFilterWeights[1]),
        Param(PSTR("gyro_rpm_weight_3"), &c.rpmFilterWeights[2]),
        Param(PSTR("gyro_rpm_tlm_lpf_freq"), &c.rpmFilterFreqLpf),
        Param(PSTR("gyro_offset_x"), &c.gyroBias[0]),
        Param(PSTR("gyro_offset_y"), &c.gyroBias[1]),
        Param(PSTR("gyro_offset_z"), &c.gyroBias[2]),

        Param(PSTR("accel_bus"), &c.accelBus, busDevChoices),
        Param(PSTR("accel_dev"), &c.accelDev, accelDevChoices),
        Param(PSTR("accel_align"), &c.accelAlign, alignChoices),
        Param(PSTR("accel_lpf_type"), &c.accelFilter.type, filterTypeChoices),
        Param(PSTR("accel_lpf_freq"), &c.accelFilter.freq),
        Param(PSTR("accel_offset_x"), &c.accelBias[0]),
        Param(PSTR("accel_offset_y"), &c.accelBias[1]),
        Param(PSTR("accel_offset_z"), &c.accelBias[2]),

        Param(PSTR("mag_bus"), &c.magBus, busDevChoices),
        Param(PSTR("mag_dev"), &c.magDev, magDevChoices),
        Param(PSTR("mag_align"), &c.magAlign, alignChoices),
        Param(PSTR("mag_filter_type"), &c.magFilter.type, filterTypeChoices),
        Param(PSTR("mag_filter_lpf"), &c.magFilter.freq),
        Param(PSTR("mag_offset_x"), &c.magCalibrationOffset[0]),
        Param(PSTR("mag_offset_y"), &c.magCalibrationOffset[1]),
        Param(PSTR("mag_offset_z"), &c.magCalibrationOffset[2]),
        Param(PSTR("mag_scale_x"), &c.magCalibrationScale[0]),
        Param(PSTR("mag_scale_y"), &c.magCalibrationScale[1]),
        Param(PSTR("mag_scale_z"), &c.magCalibrationScale[2]),

        Param(PSTR("baro_bus"), &c.baroBus, busDevChoices),
        Param(PSTR("baro_dev"), &c.baroDev, baroDevChoices),
        Param(PSTR("baro_lpf_type"), &c.baroFilter.type, filterTypeChoices),
        Param(PSTR("baro_lpf_freq"), &c.baroFilter.freq),
        // Physical velocity calibration/settings use the v3 EEPROM block.
        Param(PSTR("height_baro_lpf_hz"), &_model.flowHoldConfig.heightSettings.baroLpf),
        Param(PSTR("height_accel_lpf_hz"), &_model.flowHoldConfig.heightSettings.accelLpf),
        Param(PSTR("height_fusion_pos_gain"), &_model.flowHoldConfig.heightSettings.posGain),
        Param(PSTR("height_fusion_vel_gain"), &_model.flowHoldConfig.heightSettings.velGain),
        Param(PSTR("height_baro_outlier_m"), &_model.flowHoldConfig.heightSettings.outlier),
        Param(PSTR("height_baro_noise_threshold_m"), &_model.flowHoldConfig.heightSettings.noiseThreshold),
        Param(PSTR("height_camera_ground_offset_m"), &_model.flowHoldConfig.heightSettings.cameraOffset),
        Param(PSTR("flow_hold_activate_height_m"), &_model.flowHoldConfig.heightSettings.activate),
        Param(PSTR("flow_hold_deactivate_height_m"), &_model.flowHoldConfig.heightSettings.deactivate),
        Param(PSTR("flow_hold_activate_delay_ms"), &_model.flowHoldConfig.heightSettings.activateMs),
        Param(PSTR("height_baro_timeout_ms"), &_model.flowHoldConfig.heightSettings.lossMs),
        Param(PSTR("flow_pos_hold_enable"), &_model.flowHoldConfig.position.enable),
        Param(PSTR("flow_pos_kp_x"), &_model.flowHoldConfig.position.kpX),
        Param(PSTR("flow_pos_kp_y"), &_model.flowHoldConfig.position.kpY),
        Param(PSTR("flow_pos_max_speed_mps"), &_model.flowHoldConfig.position.maxSpeed),
        Param(PSTR("flow_pos_aux_channel"), &_model.flowHoldConfig.position.auxChannel),
        Param(PSTR("flow_pos_aux_threshold"), &_model.flowHoldConfig.position.auxThreshold),
        Param(PSTR("flow_rot_x_yaw"), &_model.flowHoldConfig.yaw.x),
        Param(PSTR("flow_rot_y_yaw"), &_model.flowHoldConfig.yaw.y),
        Param(PSTR("flow_scale_x"), &_model.flowHoldConfig.velocity.scaleX),
        Param(PSTR("flow_scale_y"), &_model.flowHoldConfig.velocity.scaleY),
        Param(PSTR("flow_min_height"), &_model.flowHoldConfig.velocity.minHeight),
        Param(PSTR("flow_vel_correction_gain"), &_model.motion.config.correctionGain),
        Param(PSTR("flow_height_override_m"), &_model.flowHoldConfig.velocity.heightOverride),
        Param(PSTR("flow_stream_hz"), &_model.motion.config.streamHz),
        Param(PSTR("ir_enable"), &_model.ir.config.enable),
        Param(PSTR("ir_obstacle_is_long"), &_model.ir.config.obstacleIsLong),
        Param(PSTR("ir_block_count"), &_model.ir.config.blockCount),
        Param(PSTR("ir_clear_count"), &_model.ir.config.clearCount),
        Param(PSTR("ir_timeout_ms"), &_model.ir.config.timeoutMs),
        Param(PSTR("flow_hold_control_mode"), &_model.flowHoldConfig.velocity.mode),
        Param(PSTR("flow_rot_comp_enable"), &_model.flowHoldConfig.velocity.rotEnable),
        Param(PSTR("flow_vel_kp_x"), &_model.flowHoldConfig.velocity.kpX),
        Param(PSTR("flow_vel_ki_x"), &_model.flowHoldConfig.velocity.kiX),
        Param(PSTR("flow_vel_kp_y"), &_model.flowHoldConfig.velocity.kpY),
        Param(PSTR("flow_vel_ki_y"), &_model.flowHoldConfig.velocity.kiY),
        Param(PSTR("flow_vel_i_limit_x"), &_model.flowHoldConfig.velocity.iLimitX),
        Param(PSTR("flow_vel_i_limit_y"), &_model.flowHoldConfig.velocity.iLimitY),
        Param(PSTR("flow_vel_max_roll_deg"), &_model.flowHoldConfig.velocity.maxRoll),
        Param(PSTR("flow_vel_max_pitch_deg"), &_model.flowHoldConfig.velocity.maxPitch),
        Param(PSTR("flow_rot_x_roll"), &_model.flowHoldConfig.velocity.rotXRoll),
        Param(PSTR("flow_rot_x_pitch"), &_model.flowHoldConfig.velocity.rotXPitch),
        Param(PSTR("flow_rot_y_roll"), &_model.flowHoldConfig.velocity.rotYRoll),
        Param(PSTR("flow_rot_y_pitch"), &_model.flowHoldConfig.velocity.rotYPitch),
        Param(PSTR("flow_max_height"), &_model.flowHoldConfig.velocity.maxHeight),
        Param(PSTR("flow_vel_lpf_hz"), &_model.flowHoldConfig.velocity.lpfHz),
        Param(PSTR("flow_vel_max_mps"), &_model.flowHoldConfig.velocity.maxSpeed),
        Param(PSTR("flow_hold_enable"), &_model.flowHoldConfig.enable),
        Param(PSTR("flow_hold_kp_x"), &_model.flowHoldConfig.kp),
        Param(PSTR("flow_hold_deadband_x"), &_model.flowHoldConfig.deadband),
        Param(PSTR("flow_hold_lpf_hz"), &_model.flowHoldConfig.lpfHz),
        Param(PSTR("flow_hold_lpf_hz_x"), &_model.flowHoldConfig.lpfHz),
        Param(PSTR("flow_hold_lpf_hz_y"), &_model.flowHoldConfig.lpfHzY),
        Param(PSTR("flow_hold_kp_y"), &_model.flowHoldConfig.kpY),
        Param(PSTR("flow_hold_deadband_y"), &_model.flowHoldConfig.deadbandY),
        Param(PSTR("flow_hold_max_pitch_deg"), &_model.flowHoldConfig.maxPitch),
        Param(PSTR("flow_hold_swap_xy"), &_model.flowHoldConfig.swapXY),
        Param(PSTR("flow_hold_invert_x"), &_model.flowHoldConfig.invertX),
        Param(PSTR("flow_hold_invert_y"), &_model.flowHoldConfig.invertY),
        Param(PSTR("flow_hold_max_roll_deg"), &_model.flowHoldConfig.maxRoll),
        Param(PSTR("flow_hold_stick_deadband"), &_model.flowHoldConfig.stickDeadband),
        Param(PSTR("flow_hold_sample_timeout_ms"), &_model.flowHoldConfig.timeoutMs),

        Param(PSTR("board_align_roll"), &c.boardAlignment[0]),
        Param(PSTR("board_align_pitch"), &c.boardAlignment[1]),
        Param(PSTR("board_align_yaw"), &c.boardAlignment[2]),

        Param(PSTR("vbat_source"), &c.vbatSource, voltageSourceChoices),
        Param(PSTR("vbat_scale"), &c.vbatScale),
        Param(PSTR("vbat_mul"), &c.vbatResMult),
        Param(PSTR("vbat_div"), &c.vbatResDiv),
        Param(PSTR("vbat_cell_warn"), &c.vbatCellWarning),

        Param(PSTR("ibat_source"), &c.ibatSource, currentSourceChoices),
        Param(PSTR("ibat_scale"), &c.ibatScale),
        Param(PSTR("ibat_offset"), &c.ibatOffset),

        Param(PSTR("fusion_mode"), &c.fusion.mode, fusionModeChoices),
        Param(PSTR("fusion_gain_p"), &c.fusion.gain),
        Param(PSTR("fusion_gain_i"), &c.fusion.gainI),

        Param(PSTR("input_rate_type"), &c.input.rateType, inputRateTypeChoices),

        Param(PSTR("input_roll_rate"), &c.input.rate[0]),
        Param(PSTR("input_roll_srate"), &c.input.superRate[0]),
        Param(PSTR("input_roll_expo"), &c.input.expo[0]),
        Param(PSTR("input_roll_limit"), &c.input.rateLimit[0]),

        Param(PSTR("input_pitch_rate"), &c.input.rate[1]),
        Param(PSTR("input_pitch_srate"), &c.input.superRate[1]),
        Param(PSTR("input_pitch_expo"), &c.input.expo[1]),
        Param(PSTR("input_pitch_limit"), &c.input.rateLimit[1]),

        Param(PSTR("input_yaw_rate"), &c.input.rate[2]),
        Param(PSTR("input_yaw_srate"), &c.input.superRate[2]),
        Param(PSTR("input_yaw_expo"), &c.input.expo[2]),
        Param(PSTR("input_yaw_limit"), &c.input.rateLimit[2]),

        Param(PSTR("input_deadband"), &c.input.deadband),
        Param(PSTR("input_yaw_deadband"), &c.inputYawDeadband),

        Param(PSTR("input_min"), &c.input.minRc),
        Param(PSTR("input_mid"), &c.input.midRc),
        Param(PSTR("input_max"), &c.input.maxRc),

        Param(PSTR("input_interpolation"), &c.input.interpolationMode, interpolChoices),
        Param(PSTR("input_interpolation_interval"), &c.input.interpolationInterval),

        Param(PSTR("input_filter_type"), &c.input.filterType, inputFilterChoices),
        Param(PSTR("input_lpf_type"), &c.input.filter.type, filterTypeChoices),
        Param(PSTR("input_lpf_freq"), &c.input.filter.freq),
        Param(PSTR("input_lpf_factor"), &c.input.filterAutoFactor),
        Param(PSTR("input_ff_lpf_type"), &c.input.filterDerivative.type, filterTypeChoices),
        Param(PSTR("input_ff_lpf_freq"), &c.input.filterDerivative.freq),

        Param(PSTR("input_rssi_channel"), &c.input.rssiChannel),

        Param(PSTR("input_0"), &c.input.channel[0]),
        Param(PSTR("input_1"), &c.input.channel[1]),
        Param(PSTR("input_2"), &c.input.channel[2]),
        Param(PSTR("input_3"), &c.input.channel[3]),
        Param(PSTR("input_4"), &c.input.channel[4]),
        Param(PSTR("input_5"), &c.input.channel[5]),
        Param(PSTR("input_6"), &c.input.channel[6]),
        Param(PSTR("input_7"), &c.input.channel[7]),
        Param(PSTR("input_8"), &c.input.channel[8]),
        Param(PSTR("input_9"), &c.input.channel[9]),
        Param(PSTR("input_10"), &c.input.channel[10]),
        Param(PSTR("input_11"), &c.input.channel[11]),
        Param(PSTR("input_12"), &c.input.channel[12]),
        Param(PSTR("input_13"), &c.input.channel[13]),
        Param(PSTR("input_14"), &c.input.channel[14]),
        Param(PSTR("input_15"), &c.input.channel[15]),

        Param(PSTR("failsafe_delay"), &c.failsafe.delay),
        Param(PSTR("failsafe_kill_switch"), &c.failsafe.killSwitch),

#ifdef ESPFC_SERIAL_0
        Param(PSTR("serial_0"), &c.serial[SERIAL_UART_0]),
#endif
#ifdef ESPFC_SERIAL_1
        Param(PSTR("serial_1"), &c.serial[SERIAL_UART_1]),
#endif
#ifdef ESPFC_SERIAL_2
        Param(PSTR("serial_2"), &c.serial[SERIAL_UART_2]),
#endif
#ifdef ESPFC_SERIAL_SOFT_0
        Param(PSTR("serial_soft_0"), &c.serial[SERIAL_SOFT_0]),
#endif

        Param(PSTR("scaler_0"), &c.scaler[0]),
        Param(PSTR("scaler_1"), &c.scaler[1]),
        Param(PSTR("scaler_2"), &c.scaler[2]),

        Param(PSTR("mode_0"), &c.conditions[0]),
        Param(PSTR("mode_1"), &c.conditions[1]),
        Param(PSTR("mode_2"), &c.conditions[2]),
        Param(PSTR("mode_3"), &c.conditions[3]),
        Param(PSTR("mode_4"), &c.conditions[4]),
        Param(PSTR("mode_5"), &c.conditions[5]),
        Param(PSTR("mode_6"), &c.conditions[6]),
        Param(PSTR("mode_7"), &c.conditions[7]),

        Param(PSTR("pid_sync"), &c.loopSync),

        Param(PSTR("pid_roll_p"), &c.pid[FC_PID_ROLL].P),
        Param(PSTR("pid_roll_i"), &c.pid[FC_PID_ROLL].I),
        Param(PSTR("pid_roll_d"), &c.pid[FC_PID_ROLL].D),
        Param(PSTR("pid_roll_f"), &c.pid[FC_PID_ROLL].F),

        Param(PSTR("pid_pitch_p"), &c.pid[FC_PID_PITCH].P),
        Param(PSTR("pid_pitch_i"), &c.pid[FC_PID_PITCH].I),
        Param(PSTR("pid_pitch_d"), &c.pid[FC_PID_PITCH].D),
        Param(PSTR("pid_pitch_f"), &c.pid[FC_PID_PITCH].F),

        Param(PSTR("pid_yaw_p"), &c.pid[FC_PID_YAW].P),
        Param(PSTR("pid_yaw_i"), &c.pid[FC_PID_YAW].I),
        Param(PSTR("pid_yaw_d"), &c.pid[FC_PID_YAW].D),
        Param(PSTR("pid_yaw_f"), &c.pid[FC_PID_YAW].F),

        Param(PSTR("pid_level_p"), &c.pid[FC_PID_LEVEL].P),
        Param(PSTR("pid_level_i"), &c.pid[FC_PID_LEVEL].I),
        Param(PSTR("pid_level_d"), &c.pid[FC_PID_LEVEL].D),

        Param(PSTR("pid_level_angle_limit"), &c.angleLimit),
        Param(PSTR("pid_level_rate_limit"), &c.angleRateLimit),
        Param(PSTR("pid_level_lpf_type"), &c.levelPtermFilter.type, filterTypeChoices),
        Param(PSTR("pid_level_lpf_freq"), &c.levelPtermFilter.freq),

        Param(PSTR("pid_yaw_lpf_type"), &c.yawFilter.type, filterTypeChoices),
        Param(PSTR("pid_yaw_lpf_freq"), &c.yawFilter.freq),

        Param(PSTR("pid_dterm_lpf_type"), &c.dtermFilter.type, filterTypeChoices),
        Param(PSTR("pid_dterm_lpf_freq"), &c.dtermFilter.freq),
        Param(PSTR("pid_dterm_lpf2_type"), &c.dtermFilter2.type, filterTypeChoices),
        Param(PSTR("pid_dterm_lpf2_freq"), &c.dtermFilter2.freq),
        Param(PSTR("pid_dterm_notch_freq"), &c.dtermNotchFilter.freq),
        Param(PSTR("pid_dterm_notch_cutoff"), &c.dtermNotchFilter.cutoff),
        Param(PSTR("pid_dterm_dyn_lpf_min"), &c.dtermDynLpfFilter.cutoff),
        Param(PSTR("pid_dterm_dyn_lpf_max"), &c.dtermDynLpfFilter.freq),

        Param(PSTR("pid_dterm_weight"), &c.dtermSetpointWeight),
        Param(PSTR("pid_iterm_limit"), &c.itermLimit),
        Param(PSTR("pid_iterm_zero"), &c.lowThrottleZeroIterm),
        Param(PSTR("pid_iterm_relax"), &c.itermRelax, inputItermRelaxChoices),
        Param(PSTR("pid_iterm_relax_cutoff"), &c.itermRelaxCutoff),
        Param(PSTR("pid_tpa_scale"), &c.tpaScale),
        Param(PSTR("pid_tpa_breakpoint"), &c.tpaBreakpoint),

        Param(PSTR("mixer_attitude_priority"), &c.mixerAttitudePriority),
        Param(PSTR("tof_enable"), &c.hover.tofEnable),
Param(PSTR("alt_hold_enable"), &c.hover.altEnable),
Param(PSTR("flow_height_source"), &c.hover.heightSource),
Param(PSTR("tof_min_height_m"), &c.hover.minHeight),
Param(PSTR("tof_max_height_m"), &c.hover.maxHeight),
Param(PSTR("tof_max_tilt_deg"), &c.hover.maxTilt),
Param(PSTR("tof_lpf_hz"), &c.hover.lpf),
Param(PSTR("tof_velocity_lpf_hz"), &c.hover.velocityLpf),
Param(PSTR("alt_hold_kp_height"), &c.hover.kpHeight),
Param(PSTR("alt_hold_kp_velocity"), &c.hover.kpVelocity),
Param(PSTR("alt_hold_ki_velocity"), &c.hover.kiVelocity),
Param(PSTR("alt_hold_max_vertical_speed_mps"), &c.hover.maxSpeed),
Param(PSTR("alt_hold_max_throttle_correction"), &c.hover.maxCorrection),
Param(PSTR("alt_hold_stick_deadband"), &c.hover.stickDeadband),
Param(PSTR("alt_hold_min_activation_height_m"), &c.hover.minActivationHeight),
Param(PSTR("alt_hold_recapture_ms"), &c.hover.recaptureMs),
        Param(PSTR("flow_auto_zero_on_boot"), &c.flowAutoZeroOnBoot),
        Param(PSTR("mixer_sync"), &c.mixerSync),
        Param(PSTR("mixer_type"), &c.mixerType, mixerTypeChoices),
        Param(PSTR("yaw_static_trim"), &c.yawStaticTrim),
        Param(PSTR("mixer_yaw_reverse"), &c.yawReverse),
        Param(PSTR("mixer_throttle_limit_type"), &c.output.throttleLimitType, throtleLimitTypeChoices),
        Param(PSTR("mixer_throttle_limit_percent"), &c.output.throttleLimitPercent),
        Param(PSTR("mixer_output_limit"), &c.output.motorLimit),

        Param(PSTR("output_motor_protocol"), &c.output.protocol, protocolChoices),
        Param(PSTR("output_motor_async"), &c.output.async),
        Param(PSTR("output_motor_rate"), &c.output.rate),
#ifdef ESPFC_DSHOT_TELEMETRY
        Param(PSTR("output_motor_poles"), &c.output.motorPoles),
#endif
        Param(PSTR("output_servo_rate"), &c.output.servoRate),

        Param(PSTR("output_min_command"), &c.output.minCommand),
        Param(PSTR("output_min_throttle"), &c.output.minThrottle),
        Param(PSTR("output_max_throttle"), &c.output.maxThrottle),
        Param(PSTR("output_dshot_idle"), &c.output.dshotIdle),
#ifdef ESPFC_DSHOT_TELEMETRY
        Param(PSTR("output_dshot_telemetry"), &c.output.dshotTelemetry),
#endif
        Param(PSTR("output_0"), &c.output.channel[0]),
        Param(PSTR("output_1"), &c.output.channel[1]),
        Param(PSTR("output_2"), &c.output.channel[2]),
        Param(PSTR("output_3"), &c.output.channel[3]),
#if ESPFC_OUTPUT_COUNT > 4
        Param(PSTR("output_4"), &c.output.channel[4]),
#endif
#if ESPFC_OUTPUT_COUNT > 5
        Param(PSTR("output_5"), &c.output.channel[5]),
#endif
#if ESPFC_OUTPUT_COUNT > 6
        Param(PSTR("output_6"), &c.output.channel[6]),
#endif
#if ESPFC_OUTPUT_COUNT > 7
        Param(PSTR("output_7"), &c.output.channel[7]),
#endif
#ifdef ESPFC_INPUT
        Param(PSTR("pin_input_rx"), &c.pin[PIN_INPUT_RX]),
#endif
        Param(PSTR("pin_output_0"), &c.pin[PIN_OUTPUT_0]),
        Param(PSTR("pin_output_1"), &c.pin[PIN_OUTPUT_1]),
        Param(PSTR("pin_output_2"), &c.pin[PIN_OUTPUT_2]),
        Param(PSTR("pin_output_3"), &c.pin[PIN_OUTPUT_3]),
#if ESPFC_OUTPUT_COUNT > 4
        Param(PSTR("pin_output_4"), &c.pin[PIN_OUTPUT_4]),
#endif
#if ESPFC_OUTPUT_COUNT > 5
        Param(PSTR("pin_output_5"), &c.pin[PIN_OUTPUT_5]),
#endif
#if ESPFC_OUTPUT_COUNT > 6
        Param(PSTR("pin_output_6"), &c.pin[PIN_OUTPUT_6]),
#endif
#if ESPFC_OUTPUT_COUNT > 7
        Param(PSTR("pin_output_7"), &c.pin[PIN_OUTPUT_7]),
#endif
        Param(PSTR("pin_buzzer"), &c.pin[PIN_BUZZER]),
#if defined(ESPFC_SERIAL_0) && defined(ESPFC_SERIAL_REMAP_PINS)
        Param(PSTR("pin_serial_0_tx"), &c.pin[PIN_SERIAL_0_TX]),
        Param(PSTR("pin_serial_0_rx"), &c.pin[PIN_SERIAL_0_RX]),
#endif
#if defined(ESPFC_SERIAL_1) && defined(ESPFC_SERIAL_REMAP_PINS)
        Param(PSTR("pin_serial_1_tx"), &c.pin[PIN_SERIAL_1_TX]),
        Param(PSTR("pin_serial_1_rx"), &c.pin[PIN_SERIAL_1_RX]),
#endif
#if defined(ESPFC_SERIAL_2) && defined(ESPFC_SERIAL_REMAP_PINS)
        Param(PSTR("pin_serial_2_tx"), &c.pin[PIN_SERIAL_2_TX]),
        Param(PSTR("pin_serial_2_rx"), &c.pin[PIN_SERIAL_2_RX]),
#endif
#ifdef ESPFC_I2C_0
        Param(PSTR("pin_i2c_scl"), &c.pin[PIN_I2C_0_SCL]),
        Param(PSTR("pin_i2c_sda"), &c.pin[PIN_I2C_0_SDA]),
#endif
#ifdef ESPFC_ADC_0
        Param(PSTR("pin_input_adc_0"), &c.pin[PIN_INPUT_ADC_0]),
#endif
#ifdef ESPFC_ADC_1
        Param(PSTR("pin_input_adc_1"), &c.pin[PIN_INPUT_ADC_1]),
#endif
#ifdef ESPFC_SPI_0
        Param(PSTR("pin_spi_0_sck"), &c.pin[PIN_SPI_0_SCK]),
        Param(PSTR("pin_spi_0_mosi"), &c.pin[PIN_SPI_0_MOSI]),
        Param(PSTR("pin_spi_0_miso"), &c.pin[PIN_SPI_0_MISO]),
        Param(PSTR("pin_spi_cs_0"), &c.pin[PIN_SPI_CS0]),
        Param(PSTR("pin_spi_cs_1"), &c.pin[PIN_SPI_CS1]),
        Param(PSTR("pin_spi_cs_2"), &c.pin[PIN_SPI_CS2]),
#endif
        Param(PSTR("pin_buzzer_invert"), &c.buzzer.inverted),

#ifdef ESPFC_I2C_0
        Param(PSTR("i2c_speed"), &c.i2cSpeed),
#endif
        Param(PSTR("rescue_config_delay"), &c.rescueConfigDelay),

        //Param(PSTR("telemetry"), &c.telemetry),
        Param(PSTR("telemetry_interval"), &c.telemetryInterval),

        Param(PSTR("blackbox_dev"), &c.blackboxDev),
        Param(PSTR("blackbox_mode"), &c.blackboxMode, blackboxModeChoices),
        Param(PSTR("blackbox_rate"), &c.blackboxPdenom),
        Param(PSTR("blackbox_mask"), &c.blackboxFieldsDisabledMask),

        Param(PSTR("model_name"), PARAM_STRING, &c.modelName[0], NULL, MODEL_NAME_LEN),

#ifdef ESPFC_SERIAL_SOFT_0_WIFI
        Param(PSTR("wifi_ssid"), PARAM_STRING, &c.wireless.ssid[0], NULL, WirelessConfig::MAX_LEN),
        Param(PSTR("wifi_pass"), PARAM_STRING, &c.wireless.pass[0], NULL, WirelessConfig::MAX_LEN),
        Param(PSTR("wifi_tcp_port"), &c.wireless.port),
#endif

        Param(PSTR("mix_outputs"), &c.customMixerCount),
        Param(PSTR("mix_0"), &c.customMixes[i++]),
        Param(PSTR("mix_1"), &c.customMixes[i++]),
        Param(PSTR("mix_2"), &c.customMixes[i++]),
        Param(PSTR("mix_3"), &c.customMixes[i++]),
        Param(PSTR("mix_4"), &c.customMixes[i++]),
        Param(PSTR("mix_5"), &c.customMixes[i++]),
        Param(PSTR("mix_6"), &c.customMixes[i++]),
        Param(PSTR("mix_7"), &c.customMixes[i++]),
        Param(PSTR("mix_8"), &c.customMixes[i++]),
        Param(PSTR("mix_9"), &c.customMixes[i++]),
        Param(PSTR("mix_10"), &c.customMixes[i++]),
        Param(PSTR("mix_11"), &c.customMixes[i++]),
        Param(PSTR("mix_12"), &c.customMixes[i++]),
        Param(PSTR("mix_13"), &c.customMixes[i++]),
        Param(PSTR("mix_14"), &c.customMixes[i++]),
        Param(PSTR("mix_15"), &c.customMixes[i++]),
        Param(PSTR("mix_16"), &c.customMixes[i++]),
        Param(PSTR("mix_17"), &c.customMixes[i++]),
        Param(PSTR("mix_18"), &c.customMixes[i++]),
        Param(PSTR("mix_19"), &c.customMixes[i++]),
        Param(PSTR("mix_20"), &c.customMixes[i++]),
        Param(PSTR("mix_21"), &c.customMixes[i++]),
        Param(PSTR("mix_22"), &c.customMixes[i++]),
        Param(PSTR("mix_23"), &c.customMixes[i++]),
        Param(PSTR("mix_24"), &c.customMixes[i++]),
        Param(PSTR("mix_25"), &c.customMixes[i++]),
        Param(PSTR("mix_26"), &c.customMixes[i++]),
        Param(PSTR("mix_27"), &c.customMixes[i++]),
        Param(PSTR("mix_28"), &c.customMixes[i++]),
        Param(PSTR("mix_29"), &c.customMixes[i++]),
        Param(PSTR("mix_30"), &c.customMixes[i++]),
        Param(PSTR("mix_31"), &c.customMixes[i++]),
        Param(PSTR("mix_32"), &c.customMixes[i++]),
        Param(PSTR("mix_33"), &c.customMixes[i++]),
        Param(PSTR("mix_34"), &c.customMixes[i++]),
        Param(PSTR("mix_35"), &c.customMixes[i++]),
        Param(PSTR("mix_36"), &c.customMixes[i++]),
        Param(PSTR("mix_37"), &c.customMixes[i++]),
        Param(PSTR("mix_38"), &c.customMixes[i++]),
        Param(PSTR("mix_39"), &c.customMixes[i++]),
        Param(PSTR("mix_40"), &c.customMixes[i++]),
        Param(PSTR("mix_41"), &c.customMixes[i++]),
        Param(PSTR("mix_42"), &c.customMixes[i++]),
        Param(PSTR("mix_43"), &c.customMixes[i++]),
        Param(PSTR("mix_44"), &c.customMixes[i++]),
        Param(PSTR("mix_45"), &c.customMixes[i++]),
        Param(PSTR("mix_46"), &c.customMixes[i++]),
        Param(PSTR("mix_47"), &c.customMixes[i++]),
        Param(PSTR("mix_48"), &c.customMixes[i++]),
        Param(PSTR("mix_49"), &c.customMixes[i++]),
        Param(PSTR("mix_50"), &c.customMixes[i++]),
        Param(PSTR("mix_51"), &c.customMixes[i++]),
        Param(PSTR("mix_52"), &c.customMixes[i++]),
        Param(PSTR("mix_53"), &c.customMixes[i++]),
        Param(PSTR("mix_54"), &c.customMixes[i++]),
        Param(PSTR("mix_55"), &c.customMixes[i++]),
        Param(PSTR("mix_56"), &c.customMixes[i++]),
        Param(PSTR("mix_57"), &c.customMixes[i++]),
        Param(PSTR("mix_58"), &c.customMixes[i++]),
        Param(PSTR("mix_59"), &c.customMixes[i++]),
        Param(PSTR("mix_60"), &c.customMixes[i++]),
        Param(PSTR("mix_61"), &c.customMixes[i++]),
        Param(PSTR("mix_62"), &c.customMixes[i++]),
        Param(PSTR("mix_63"), &c.customMixes[i++]),

        Param() // terminate
      };
      return params;
    }

    void observeFlowDiagnostics(uint32_t now)
    { if(_rotCapture.segmented&&_rotCapture.state==Diagnostic::FlowRotationCapture::CAPTURING){
      const auto& m=_model.motion;
      Diagnostic::FlowRotationSettle::Imu settleImu;
      settleImu.valid=m.imuValid&&m.imu.valid;settleImu.timestamp=m.imu.timestampUs;
      settleImu.gyroNorm=sqrtf(m.imu.gyro.x*m.imu.gyro.x+m.imu.gyro.y*m.imu.gyro.y+m.imu.gyro.z*m.imu.gyro.z);
      settleImu.accelMagnitude=sqrtf(m.imu.accel.x*m.imu.accel.x+m.imu.accel.y*m.imu.accel.y+m.imu.accel.z*m.imu.accel.z);
      settleImu.roll=m.imu.euler.x;settleImu.pitch=m.imu.euler.y;settleImu.yaw=m.imu.euler.z;
      _rotCapture.service(now,_model.isActive(MODE_ARMED)||_model.isSwitchActive(MODE_ARMED),
        m.biasCalibrated&&m.calibration!=Diagnostic::MotionEstimator::COLLECTING,m.calibrationAttempts,
        _model.flowHoldConfig.revision,m.biasX,m.biasY,settleImu);
      }
      _motionStream.observe(now, _model.state.flow);_flowQuality.tick(now,_model.isActive(MODE_ARMED));_flowBiasValidation.tick(now,_model.isActive(MODE_ARMED)||_model.isSwitchActive(MODE_ARMED)); }

    void onFlowDiagnosticFrame(uint32_t now, bool timingReliable)
    { _motionStream.onFrame(now, _model.state.flow, _model.motion, timingReliable);
      const auto& observed=_model.motion.controlVelocity;
      Diagnostic::FlowYawDiagnostics::Sample yaw;
      const auto& integral=_model.motion.gyroCoverage.integral;
      yaw.valid=integral.valid&&integral.yawValid;
      yaw.delta=yaw.valid?integral.yaw:0;
      yaw.rate=yaw.valid&&observed.gyroDt>0?yaw.delta/observed.gyroDt:0;
      yaw.guardRate=_model.motion.imu.gyro.z;yaw.tail=integral.tail;
      _rotCapture.observe(observed,now,_model.isActive(MODE_ARMED),&yaw);
      const auto& v=_model.motion.controlVelocity;const auto& t=_model.flowHoldTelemetry;const auto& h=_model.hoverInput.tof;
      const bool candidate=_model.isActive(MODE_ARMED)&&uint32_t(now-t.timestampUs)<50000&&t.inside&&t.pitchInside&&h.fresh(now)&&h.velocityValid&&fabsf(h.velocity)<.05f&&fabsf(v.gyroRoll)<.05f&&fabsf(v.gyroPitch)<.05f&&fabsf(_model.motion.imu.gyro.z)<.05f&&fabsf(v.lateral)<.05f&&fabsf(v.longitudinal)<.05f;
      _flowQuality.observe(v,timingReliable,candidate);
      _flowBiasValidation.observe(now,_model.motion,timingReliable,_model.isActive(MODE_ARMED)||_model.isSwitchActive(MODE_ARMED)); }

    void updateMotionCalibration()
    {
      if((_rotCapture.busy() || (_heightCapture.busy() || _heightDiagnostics.busy()) || _captureTx.size()) || _flowCapture.busy()) return; // No unsolicited output during capture/dump.
      if(_motionStream.pending()) return; // Keep completion text between CSV rows.
      auto& m = _model.motion;
      if(!_motionCalibrationStream || m.calibration == Diagnostic::MotionEstimator::COLLECTING) return;
      Stream * stream = _motionCalibrationStream;
      _motionCalibrationStream = nullptr;
      if(!_active) return; // Never inject CLI text after leaving CLI mode.
      auto& s = *stream;
      if(m.calibration == Diagnostic::MotionEstimator::COMPLETE)
      {
        s.println(F("FLOW ZERO CALIBRATION COMPLETE:"));
        s.print(F("samples=")); s.println(m.zeroCount);
        s.print(F("bias_x=")); s.println(m.biasX, 4);
        s.print(F("bias_y=")); s.println(m.biasY, 4);
        s.print(F("stddev_x=")); s.println(m.stddevX, 4);
        s.print(F("stddev_y=")); s.println(m.stddevY, 4);
        s.println(F("Spread passed: per-axis stddev <=100 raw counts. Ground stationary assumption applies."));
      }
      else if(m.calibration == Diagnostic::MotionEstimator::FAILED)
      {
        s.println(F("FLOW ZERO CALIBRATION FAILED:"));
        s.print(F("reason=")); s.println(m.calibrationReason);
        s.print(F("samples=")); s.println(m.zeroCount);
      }
    }

    void printMotionDebug(Stream& s)
    {
      const uint32_t now = micros();
      _model.motion.tick(now);
      const auto& m = _model.motion;
      const auto& f = _model.state.flow;
      const auto value = [&s](const __FlashStringHelper * name, double v) {
        s.print(name); s.print('='); s.println(v, 5);
      };
      const auto optional = [&s, &value](const __FlashStringHelper * name, double v, bool valid) {
        if(valid) value(name, v);
        else { s.print(name); s.println(F("=NA")); }
      };
      s.println(F("FLOW ESTIMATOR DEBUG: diagnostic only; runtime settings"));
      s.println(F("model=provisional displacement/frame; rotation uncompensated"));
      value(F("active"), f.active);
      value(F("imu_valid"), m.imuValid);
      optional(F("imu_age_ms"), uint32_t(now - m.imu.timestampUs) / 1000u, m.imu.valid);
      value(F("roll_deg"), degrees(m.imu.euler.x));
      value(F("pitch_deg"), degrees(m.imu.euler.y));
      value(F("yaw_deg"), degrees(m.imu.euler.z));
      value(F("body_x_mps2"), m.imu.accel.x); value(F("body_y_mps2"), m.imu.accel.y); value(F("body_z_mps2"), m.imu.accel.z);
      value(F("world_x_mps2"), m.accelWorld.x); value(F("world_y_mps2"), m.accelWorld.y); value(F("world_z_mps2"), m.accelWorld.z);
      value(F("linear_x_mps2"), m.linearAccelWorld.x); value(F("linear_y_mps2"), m.linearAccelWorld.y); value(F("linear_z_mps2"), m.linearAccelWorld.z);
      value(F("gyro_x_radps"), m.imu.gyro.x); value(F("gyro_y_radps"), m.imu.gyro.y); value(F("gyro_z_radps"), m.imu.gyro.z);
      value(F("raw_x"), f.sample.rawX); value(F("raw_y"), f.sample.rawY);
      value(F("repeat_x"), f.sample.repeatX); value(F("repeat_y"), f.sample.repeatY);
      value(F("field6"), f.sample.field6); value(F("field11"), f.sample.field11); value(F("field12"), f.sample.field12);
      value(F("rate_hz"), f.rateHz);
      optional(F("flow_measurement_age_ms"), uint32_t(now - f.sample.timestampUs) / 1000u, f.validFrames != 0);
      value(F("flow_measurement_valid"), m.measurementValid && f.active && f.sample.valid);
      value(F("flow_bias_calibrated"), m.biasCalibrated);
      value(F("calibration_status"), m.calibration); value(F("calibration_samples"), m.zeroCount);
      value(F("bias_x"), m.biasX); value(F("bias_y"), m.biasY);
      value(F("stddev_x"), m.stddevX); value(F("stddev_y"), m.stddevY);
      optional(F("corrected_x"), m.correctedX, m.biasCalibrated);
      optional(F("corrected_y"), m.correctedY, m.biasCalibrated);
      value(F("baro_relative_m"), m.height.meters);
      value(F("height_m"), m.selectedHeight(now).meters); value(F("height_valid"), m.heightValid);
      s.print(F("height_source=")); s.println(m.heightSource());
      value(F("height_override_active"), m.heightOverrideActive());
      value(F("height_override_m"), m.config.heightOverride);
      value(F("flow_velocity_valid"), m.velocityValid);
      optional(F("vx_flow_mps"), m.vxFlow, m.velocityValid); optional(F("vy_flow_mps"), m.vyFlow, m.velocityValid);
      s.print(F("scale_x=")); s.println(m.config.scaleX, 9);
      s.print(F("scale_y=")); s.println(m.config.scaleY, 9);
      value(F("min_height_m"), m.config.minHeight); value(F("frame_dt_s"), m.frameDt);
      value(F("flow_frame_timing_valid"), m.frameTimingValid);
      value(F("vx_imu_mps"), m.vxImu); value(F("vy_imu_mps"), m.vyImu);
      value(F("vx_est_mps"), m.vxEst); value(F("vy_est_mps"), m.vyEst);
      value(F("correction_gain"), m.config.correctionGain);
      optional(F("last_flow_correction_age_ms"), uint32_t(now - m.lastCorrectionUs) / 1000u, m.hasCorrection);
      value(F("predictions"), m.predictions); value(F("corrections"), m.corrections); value(F("consumed_frames"), m.consumedFrames);
      value(F("flow_rotation_compensation_enabled"), m.rotationCompensationEnabled);
      value(F("flow_rot_comp_x"), m.rotCompX); value(F("flow_rot_comp_y"), m.rotCompY);
    }

    // Called only for the selected output port, after sensors/flow scheduling.
    // Return true while transmitting a row; defer CLI RX for row integrity,
    // without waiting or affecting visits to other ports (including flow RX).
    void observeHeightPressure(const Diagnostic::HeightPressureSample& p,uint32_t now) {_heightDiagnostics.pressure(p,_model.heightEstimator,now,_model.isActive(MODE_ARMED));}
    void observeGyroAngle(const Diagnostic::ImuSample& p,uint32_t now) {
      _gyroAngleTest.observe(p,now,_model.isActive(MODE_ARMED)||_model.isSwitchActive(MODE_ARMED),_model.state.gyroCalibrationState==CALIBRATION_IDLE);
    }
    void tickGyroAngle(uint32_t now) {
      _gyroAngleTest.tick(now,_model.isActive(MODE_ARMED)||_model.isSwitchActive(MODE_ARMED),_model.state.gyroCalibrationState==CALIBRATION_IDLE);
    }
    void observeHeightImu(const Diagnostic::ImuSample& p,uint32_t now) {_heightDiagnostics.imu(p,_model.heightEstimator,now,_model.isActive(MODE_ARMED));}
    void updateFlowCapture(uint32_t nowUs)
    {
      if(!_active&&_heightDiagnostics.busy()){_heightDiagnostics.cancel();_heightDiagnosticsPort=nullptr;}
      _heightDiagnostics.tick(nowUs,_model.isActive(MODE_ARMED));
      if(!_active && (_heightCapture.busy() || _heightDiagnostics.busy())){_heightCapture.cancel();_heightCapturePort=nullptr;}
      _heightCapture.tick(nowUs,_model.isActive(MODE_ARMED),_model.heightEstimator.state);
      if(!_active && (_rotCapture.busy() || (_heightCapture.busy() || _heightDiagnostics.busy()) || _captureTx.size())) {_rotCapture.cancel();_rotCapturePort=nullptr;}
      _rotCapture.tick(nowUs,_model.isActive(MODE_ARMED)||(_rotCapture.segmented&&_model.isSwitchActive(MODE_ARMED)));
      if(_rotCapture.state==Diagnostic::FlowRotationCapture::CANCELLED||_rotCapture.state==Diagnostic::FlowRotationCapture::ABORTED_ARMED)_rotConsensus.cancelHoldout();
      if(!_active && _flowCapture.busy()) { _flowCapture.cancel(); _flowCapturePort=nullptr; }
      _flowCapture.tick(millis(), nowUs, _model.isActive(MODE_ARMED), _model.flowHoldTelemetry, _model.flowHoldConfig.timeoutMs);
    }

    bool serviceFlowCapture(Device::SerialDevice& port, bool commandPartial)
    {
      if(_flowStatusTx.size() && (!_active || _model.isActive(MODE_ARMED))) { _flowStatusTx.reset();_flowStatusPort=nullptr; }
      if(_flowStatusPort==&port && _flowStatusTx.size()) { _flowStatusTx.pump(port,port.availableForWrite());return true; }
      if(_captureTx.size() && (_model.isActive(MODE_ARMED)||!_active||(!_rotCapturePort&&!_heightCapturePort&&!_heightDiagnosticsPort)))_captureTx.reset();
      if(_heightDiagnosticsPort==&port) {
        if(_captureTx.size()){_captureTx.pump(port,port.availableForWrite());return true;}
        if(_heightDiagnostics.phase==Diagnostic::HeightDiagnostics::DUMPING&&!_model.isActive(MODE_ARMED)&&!commandPartial&&!port.available()) {
          char row[1600];if(_heightDiagnostics.row(row,sizeof(row))){for(const char* c=row;*c;++c)_captureTx.write(uint8_t(*c));_captureTx.pump(port,port.availableForWrite());return true;}
        }
      }
      if(_heightCapturePort==&port) {
        if(_captureTx.size()){_captureTx.pump(port,port.availableForWrite());return true;}
        if(_heightCapture.state==Diagnostic::HeightCapture::DUMPING&&!_model.isActive(MODE_ARMED)&&!commandPartial&&!port.available()) {
          char row[1600];if(_heightCapture.row(row,sizeof(row))){for(const char* c=row;*c;++c)_captureTx.write(uint8_t(*c));_captureTx.pump(port,port.availableForWrite());return true;}
        }
      }
      if(_rotCapturePort==&port && _captureTx.size()) {_captureTx.pump(port,port.availableForWrite());return true;}
      if(_rotCapturePort==&port && _rotationSummaryPending && !_captureTx.size() && !_model.isActive(MODE_ARMED) && !commandPartial && !port.available()) {
        if(_rotationWasHoldout)_rotConsensus.holdoutReport(_cliScratch,sizeof(_cliScratch));else _rotConsensus.format(_cliScratch,sizeof(_cliScratch));
        for(const char* c=_cliScratch;*c;++c)_captureTx.write(uint8_t(*c));
        _rotationSummaryPending=false;_captureTx.pump(port,port.availableForWrite());return true;
      }
      if(_rotCapturePort==&port && _rotCapture.state==Diagnostic::FlowRotationCapture::DUMPING && !_model.isActive(MODE_ARMED) && !commandPartial && !port.available()) {
        if(_captureTx.size()) {_captureTx.pump(port,port.availableForWrite());return true;}
        auto& row=_cliScratch;
        if(_rotCapture.row(row,sizeof(row))) {
          for(const char* c=row;*c;++c)_captureTx.write(uint8_t(*c));
          if(_rotCapture.state==Diagnostic::FlowRotationCapture::COMPLETE&&!_rotCapture.translation){
            _rotationWasHoldout=_rotConsensus.holdoutActive();
            if(_rotationWasHoldout)_rotConsensus.finishHoldout(_rotCapture);
            else _rotConsensus.record(_rotCapture);
            _rotationSummaryPending=true;
          }
          _captureTx.pump(port,port.availableForWrite());return true;
        }
      }
      if(_flowCapturePort != &port || _flowCapture.state()!=Diagnostic::FlowHoldCapture::DUMPING) return false;
      if(_model.isActive(MODE_ARMED)) return false; // tick also aborts/discards on arm.
      if(commandPartial || port.available()) return false; // Status/cancel stay usable between rows.
      char row[768];
      if(!_flowCapture.nextRow(row,sizeof(row))) return false;
      // Deliberately use the same transport as one-shot CLI debug, USB included.
      // One bounded row per scheduler visit, only AFTER all sampling has ended.
      // USB may wait for its host here; it cannot stretch capture sample timing.
      port.print(row);
      if(!_flowCapture.busy()) _flowCapturePort=nullptr;
      return true;
    }

    bool serviceIrStream(Device::SerialDevice& port, int portIndex, bool commandPartial)
    {
      if(!_active) { _irStream.stop(); _irStreamPort=nullptr; }
      if(_irStreamPort != &port) return false;
      _irStream.tick(micros());
      if(!_irStream.busy()) return false;
      // Finish a partial row before accepting a command, but do not begin a
      // new row while the user is typing. Backpressure never stalls sampling.
      if(!_irStream.pending() && !commandPartial && !port.available())
        _irStream.schedule(micros(),millis(),_model.ir);
      const bool pending=_irStream.pending();
#if defined(ESP32) && !defined(UNIT_TEST)
      size_t room=0;
      if(uart_get_tx_buffer_free_size(static_cast<uart_port_t>(portIndex-SERIAL_UART_0),&room)==ESP_OK)
        _irStream.pump(port,room>64?int(room-64):0);
#else
      (void)portIndex;
      _irStream.pump(port,port.availableForWrite());
#endif
      return pending;
    }

    bool serviceMotionStream(Device::SerialDevice& port, int portIndex, bool commandPartial)
    {
      if((_rotCapture.busy() || (_heightCapture.busy() || _heightDiagnostics.busy()) || _captureTx.size()) || _flowCapture.busy()) return false;
      if(!_active) { _motionStream.stop(); _motionStreamPort = nullptr; }
      if(_motionStreamPort != &port) return false;
      _motionStream.tick(micros()); // Also expire during backpressure/partial CLI input.
      if(!_motionStream.enabled() && !_motionStream.pending()) return false;
      if(!_motionStream.pending() && !commandPartial && !port.available())
        _motionStream.schedule(micros(), millis(), _model.motion, _model.state.flow, &_model.flowHoldTelemetry);
      const bool pending = _motionStream.pending();
#if defined(ESP32) && !defined(UNIT_TEST)
      // Arduino availableForWrite falls back to FIFO room when the TX ring is
      // full. Query the real ring instead and reserve space for item headers.
      size_t room = 0;
      if(uart_get_tx_buffer_free_size(static_cast<uart_port_t>(portIndex - SERIAL_UART_0), &room) == ESP_OK)
        _motionStream.pump(port, room > 64 ? int(room - 64) : 0);
#else
      (void)portIndex;
      _motionStream.pump(port);
#endif
      return pending;
    }

    bool motionStreamPortAllowed(Stream& port) const
    {
      for(int i = 0; i < SERIAL_UART_COUNT; ++i)
      {
#ifdef ESPFC_SERIAL_SOFT_0
        if(i == SERIAL_SOFT_0) continue; // WiFi reports synthetic TX capacity.
#endif
#ifdef ESPFC_SERIAL_USB
        if(i == SERIAL_USB) continue; // Native USB write may wait on connection.
#endif
        if(_model.state.serial[i].stream == &port && _model.config.serial[i].functionMask == SERIAL_FUNCTION_MSP)
          return true;
      }
      return false;
    }

    bool process(const char c, CliCmd& cmd, Stream& stream)
    {
      // configurator handshake
      if(!_active && c == '#')
      {
        //FIXME: detect disconnection
        _active = true;
        stream.println();
        stream.println(F("Entering CLI Mode, type 'exit' to return, or 'help'"));
        stream.print(F("# "));
        printVersion(stream);
        stream.println();
        _model.setArmingDisabled(ARMING_DISABLED_CLI, true);
        cmd = CliCmd();
        return true;
      }
      if(_active && c == 4) // CTRL-D
      {
        _irStream.stop(); _irStreamPort=nullptr;
        _flowCapture.cancel(); _flowCapturePort=nullptr;
        _motionStream.stop(); _motionStreamPort = nullptr;
        stream.println();
        stream.println(F(" #leaving CLI mode, unsaved changes lost"));
        _active = false;
        cmd = CliCmd();
        return true;
      }

      bool endl = c == '\n' || c == '\r';
      if(cmd.index && endl)
      {
        parse(cmd);
        execute(cmd, stream);
        cmd = CliCmd();
        return true;
      }

      if(c == '#') _ignore = true;
      else if(endl) _ignore = false;

      // don't put characters into buffer in specific conditions
      if(_ignore || endl || cmd.index >= CLI_BUFF_SIZE - 1) return false;

      if(c == '\b') // handle backspace
      {
        cmd.buff[--cmd.index] = '\0';
      }
      else
      {
        cmd.buff[cmd.index] = c;
        cmd.buff[++cmd.index] = '\0';
      }
      return false;
    }

    void parse(CliCmd& cmd)
    {
      const char * DELIM = " \t";
      char * pch = strtok(cmd.buff, DELIM);
      size_t count = 0;
      while(pch)
      {
        cmd.args[count++] = pch;
        pch = strtok(NULL, DELIM);
      }
    }

    void execute(CliCmd& cmd, Stream& s)
    {
      if(cmd.args[0]) s.print(F("# "));
      for(size_t i = 0; i < CLI_ARGS_SIZE; ++i)
      {
        if(!cmd.args[i]) break;
        s.print(cmd.args[i]);
        s.print(' ');
      }
      s.println();

      if(!cmd.args[0]) return;

      if(strcmp_P(cmd.args[0], PSTR("help")) == 0)
      {
        static const char * helps[] = {
          PSTR("available commands:"),
          PSTR(" flow_velocity_pi_status / flow_pi_status (disarmed; FLOW_PI=2 uses rad/s, not m/s)"),
          PSTR(" yaw_trim_status (read-only disarmed mixer snapshot; trim uses normalized units)"),
          PSTR(" help"), PSTR(" dump"), PSTR(" get param"), PSTR(" set param value ..."), PSTR(" cal [gyro]"),
          PSTR(" defaults"), PSTR(" save"), PSTR(" reboot"), PSTR(" scaler"), PSTR(" mixer"),
          PSTR(" stats"), PSTR(" status"), PSTR(" devinfo"), PSTR(" version"), PSTR(" build_info"), PSTR(" logs"),
          PSTR(" baro_debug (one diagnostic snapshot)"),
          PSTR(" flow_debug (one diagnostic snapshot)"),
          PSTR(" flow_reset (reset diagnostic accumulation only)"),
          PSTR(" flow_calibrate_zero (100 stationary samples, runtime bias)"),
          PSTR(" flow_bias_validate [1..10 seconds] (read-only bias check; no argument reads result)"),
          PSTR(" flow_calibration_status (startup/manual calibration validity, statistics and result)"),
          PSTR(" flow_zero_reset (clear runtime bias)"),
          PSTR(" flow_bias_store; flow_bias_clear (stage saved bias; save required)"),
          PSTR(" flow_estimator_reset (reset diagnostic velocities)"),
          PSTR(" flow_estimator_debug (one motion snapshot)"),
          PSTR(" ir_debug; ir_status; ir_reset; ir_stream <seconds:1..3600>|status|off (hardware UART)"),
          PSTR(" height_status; height_calibration_status; height_counters; height_compare; height_estimator_reset; height_reset_all"),
          PSTR(" height_baro_characterize <5..30>; height_accel_characterize <5..30>; height_observer_capture <1..10>; height_soak <1..60>; height_diagnostic_status; height_diagnostic_cancel"),
          PSTR(" height_analyze <relative_m>; height_step_analyze <low_m> <high_m>"),
          PSTR(" height_debug; flow_height_debug; height_calibrate_ground; height_capture <1..10>; height_capture_status; height_capture_cancel"),
          PSTR(" gyro_angle_test start|status|stop"),
          PSTR(" flow_translation_capture <1..10>; flow_translation_capture_status; flow_translation_capture_cancel; flow_translation_analyze X|Y <signed_m>; flow_velocity_preview"),
          PSTR(" flow_rot_history [reset]; flow_rot_consensus [recommend]; flow_rot_consensus_validate 10 OR 14 SEGMENTED"),
          PSTR(" flow_axis_trace; flow_quality_capture <1..10>; flow_quality_status; flow_position_reset; flow_axis_calibrate [RIGHT|LEFT|FORWARD|BACKWARD <positive_m>|reset]"),
          PSTR(" flow_position_status; flow_velocity_debug; flow_velocity_status; flow_log_status; motor_output_status; flow_rot_capture <1..10>; flow_rot_capture_status; flow_rot_capture_cancel"),
          PSTR(" flow_active_gate_status (disarmed); flow_gyro_coverage_status (disarmed); tof_height_diag_status (disarmed); tof_status; alt_hold_status; hover_timing_status (disarmed); FLOW height source: AUTO=0 TOF=1 BARO_IMU=2 OVERRIDE=3"),
          PSTR(" flow_hold_status (disarmed verbose snapshot); flow_hold_debug; flow_hold_stream <seconds:1..3600> (two-axis hold; disarmed preview only)"),
          PSTR(" flow_hold_capture <seconds:1..10>; flow_hold_capture_status; flow_hold_capture_cancel (disarmed, USB/UART)"),
          PSTR(" flow_estimator_stream on|off|status|<seconds:1..3600> (hardware UART CLI only)"),
          PSTR(" flow_packet_stream <seconds:1..3600> (packet rows and full-window summary)"),
          PSTR(" flow_height_override_m: persisted by save; flow_stream_hz: runtime only; use set/get"),
          PSTR(" flow_scale_x/y, flow_min_height: persisted by save; flow_vel_correction_gain: runtime only"),
          //PSTR(" load"), PSTR(" eeprom"),
          //PSTR(" fsinfo"), PSTR(" fsformat"), PSTR(" log"),
          NULL
        };
        for(const char ** ptr = helps; *ptr; ptr++)
        {
          s.println(FPSTR(*ptr));
        }
      }
      else if(strcmp_P(cmd.args[0],PSTR("motor_output_status"))==0) {
        s.println(F("MOTOR_OUTPUT debug: 0..3=outputUs_after_stop_override 4..7=driver_write_argument; zero=no_motor_write. No electrical pulse measurement."));
#if defined(ESP32S3) && !defined(UNIT_TEST)
        if(_model.state.escMotor) for(unsigned i=0;i<4;++i) {
          auto& row=_cliScratch;_model.state.escMotor->describeConfiguration(i,row,sizeof(row));s.print(row);
        }
#else
        s.println(F("Driver configuration readout available on ESP32-S3."));
#endif
      }
      else if(strcmp_P(cmd.args[0],PSTR("flow_log_status"))==0) {
        Blackbox::FlowLogStatus log;_model.flowLogStatus.read(log);
        s.print(F("ready="));s.print(int(log.ready));s.print(F(" flow_logging_enabled="));s.print(int(log.ready&&log.mode&&log.debugFieldsEnabled));
        s.print(F(" rate_hz="));s.print(log.rateHz);s.print(F(" backend="));s.print(log.device==3?F("HARDWARE_UART_EXTERNAL_RECORDER"):log.device==1?F("INTERNAL_FLASH_SYNCHRONOUS"):F("DISABLED"));
        s.print(F(" active_flow_debug_mode="));s.print(log.mode);s.print(F(" configured_debug_mode="));s.print(_model.config.debugMode);
        s.print(F(" dropped_bytes="));s.print(log.droppedBytes);s.print(F(" queued_bytes="));s.println(log.queuedBytes);
        s.print(F("debug_fields_enabled="));s.println(int(log.debugFieldsEnabled));
        s.println(Blackbox::FlowLog::mapping(log.mode));
        s.println(F("Standard Blackbox: time, RC/throttle, desired rates, gyro, PID P/I/D/F, motors. Configure/save/reboot before logging."));
      }
      else if(!strcmp(cmd.args[0],"flow_position_status")) {
        const auto& t=_model.flowHoldTelemetry;const auto& p=t.position;const auto& c=t.positionSettings;auto& b=_cliScratch;
        std::snprintf(b,sizeof(b),"FLOWPOSITION enable=%ld aux_channel=%ld aux_threshold=%ld aux_raw=%u channel_present=%d requested=%d active=%d anchored=%d position_valid=%d activations=%lu losses=%lu reason=%s downstream_reason=%s snapshot_age_us=%lu\n",long(c.enable),long(c.auxChannel),long(c.auxThreshold),unsigned(p.auxRaw),int(p.channelPresent),int(p.requested),int(p.active),int(p.anchored),int(p.valid),(unsigned long)p.activations,(unsigned long)p.losses,FlowPositionState::name(p.reason),t.reason,(unsigned long)(micros()-t.timestampUs));s.print(b);
        std::snprintf(b,sizeof(b),"yaw_reference_rad=%.9g current_yaw_rad=%.9g relative_yaw_rad=%.9g position_x_m=%.9g position_y_m=%.9g target_position_x_m=0 target_position_y_m=0 error_x_m=%.9g error_y_m=%.9g local_velocity_x_mps=%.9g local_velocity_y_mps=%.9g local_target_x_mps=%.9g local_target_y_mps=%.9g requested_body_right_mps=%.9g requested_body_forward_mps=%.9g PI_target_right_mps=%.9g PI_target_forward_mps=%.9g measured_right_mps=%.9g measured_forward_mps=%.9g kp_x=%.9g kp_y=%.9g max_speed_mps=%.9g accepted_sequence=%lu accepted_age_us=%lu lost_timeout_us=250000 frame=local_X_forward_Y_right\n",double(p.yawReference),double(p.yaw),double(p.yaw-p.yawReference),double(p.x),double(p.y),double(-p.x),double(-p.y),double(p.localX),double(p.localY),double(p.targetX),double(p.targetY),double(p.bodyRight),double(p.bodyForward),double(t.targetRightVelocity),double(t.targetForwardVelocity),double(t.velocity.lateral),double(t.velocity.longitudinal),double(c.kpX),double(c.kpY),double(c.maxSpeed),(unsigned long)p.sequence,(unsigned long)(p.activations?uint32_t(micros()-p.lastGoodUs):UINT32_MAX));s.print(b);
      }
      else if(strcmp_P(cmd.args[0], PSTR("flow_velocity_debug"))==0 || strcmp_P(cmd.args[0], PSTR("flow_velocity_status"))==0) {
        auto& row=_cliScratch;_model.motion.controlVelocity.format(row,sizeof(row));s.print(row);
        s.print(F("snapshot_age_ms="));s.println(uint32_t(micros()-_model.motion.controlVelocity.timestampUs)/1000u);
        const auto& t=_model.flowHoldTelemetry;
        std::snprintf(row,sizeof(row),"mode=%s target_lateral=%.7g target_longitudinal=%.7g P_lateral_deg=%.7g I_lateral_deg=%.7g P_longitudinal_deg=%.7g I_longitudinal_deg=%.7g roll_correction_deg=%.7g pitch_correction_deg=%.7g roll_active=%d pitch_active=%d preview_P_roll_deg=%.7g preview_P_pitch_deg=%.7g\n",t.controlMode==2?"FLOW_PI":t.controlMode==1?"VELOCITY_PI":"DIRECT",double(t.targetRightVelocity),double(t.targetForwardVelocity),double(t.velocityPX),double(t.velocityIX),double(t.velocityPY),double(t.velocityIY),double(t.correction),double(t.pitchCorrection),int(t.active),int(t.pitchActive),double(t.previewRoll),double(t.previewPitch));s.print(row);
      }
      else if(!strcmp(cmd.args[0],"height_baro_characterize")||!strcmp(cmd.args[0],"height_accel_characterize")||!strcmp(cmd.args[0],"height_observer_capture")||!strcmp(cmd.args[0],"height_soak")) {
        uint32_t seconds=0;if(!Diagnostic::MotionStream::parseDuration(cmd.args[1],seconds)){s.println(F("Whole seconds required"));return;}
        using HD=Diagnostic::HeightDiagnostics;const auto mode=!strcmp(cmd.args[0],"height_baro_characterize")?HD::BARO:!strcmp(cmd.args[0],"height_accel_characterize")?HD::ACCEL:!strcmp(cmd.args[0],"height_soak")?HD::SOAK:HD::OBSERVER;
        if(!_active||_heightDiagnostics.busy()||_heightCapture.busy()||_rotCapture.busy()||_flowCapture.busy()||_captureTx.size()||_motionStream.busy()||_irStream.busy()){s.println(F("Capture/stream busy"));return;}
        if(!_heightDiagnostics.start(mode,seconds,micros(),_model.isActive(MODE_ARMED),_model.heightEstimator)){s.println(F("Disarmed only; characterize 5..30 s, observer 1..10 s, soak 1..60 s"));return;}
        _heightDiagnosticsPort=&s;_heightCapturePort=_rotCapturePort=nullptr;_captureTx.reset();s.println(F("HEIGHT diagnostics recording silently; output after completion; no tuning applied"));
      }
      else if(!strcmp(cmd.args[0],"height_diagnostic_cancel")){if(_heightDiagnosticsPort){_heightDiagnostics.cancel();_heightDiagnosticsPort=nullptr;_captureTx.reset();}s.println(F("Height diagnostic cancelled"));}
      else if(!strcmp(cmd.args[0],"height_diagnostic_status")){s.print(F("phase="));s.print(int(_heightDiagnostics.phase));s.print(F(" samples="));s.print(_heightDiagnostics.count);s.print(F(" dropped="));s.println(_heightDiagnostics.dropped);}
      else if(!strcmp(cmd.args[0],"height_status")||!strcmp(cmd.args[0],"height_compare")||!strcmp(cmd.args[0],"height_calibration_status")||!strcmp(cmd.args[0],"height_counters")) {
        const auto& e=_model.heightEstimator;const auto& h=e.state;const auto& c=e.counters;auto& row=_cliScratch;
        if(!strcmp(cmd.args[0],"height_calibration_status")) {
          const auto& g=e.ground.status;
          std::snprintf(row,sizeof(row),"state=%s baseline_valid=%d elapsed_time_s=%.7g samples=%lu pressure_mean=%.9g pressure_stddev=%.9g pressure_MAD=%.9g naive_standard_error=%.9g block_standard_error=%.9g current_0.5s_window_mean=%.9g previous_0.5s_window_mean=%.9g half_second_difference=%.9g current_1s_window_mean=%.9g previous_1s_window_mean=%.9g one_second_difference=%.9g first_second_half_difference=%.9g imu_stationary=%d gyro_stationary=%d accel_stationary=%d candidate_baseline_pressure=%.9g enough_samples=%d pressure_noise_ok=%d window_drift_ok=%d imu_stationary_ok=%d rejection_reason=%s last_rejection=%s\n",h.baseline?"ACCEPTED":g.reason,int(h.baseline),g.elapsedUs*1e-6,(unsigned long)g.samples,double(g.mean),double(g.sd),double(g.mad),double(g.naiveSE),double(g.blockSE),double(g.halfCurrent),double(g.halfPrevious),double(g.halfCurrent-g.halfPrevious),double(g.secondCurrent),double(g.secondPrevious),double(g.secondCurrent-g.secondPrevious),double(g.halvesDifference),int(h.stationary),int(h.gyroStationary),int(h.accelStationary),double(g.candidate),int(g.enough),int(g.noiseOK),int(g.driftOK),int(g.imuOK),g.reason,g.lastRejection);
        } else if(!strcmp(cmd.args[0],"height_counters")) {
          std::snprintf(row,sizeof(row),"baseline_acquired_count=%lu estimator_initialized_count=%lu fused_to_baro_fallback_count=%lu baro_fallback_to_fused_count=%lu height_invalid_count=%lu observer_recovery_count=%lu observer_divergence_count=%lu baro_outlier_count=%lu height_observer_math_error_count=%lu velocity_observer_math_error_count=%lu\n",(unsigned long)c.baselineAcquired,(unsigned long)c.initialized,(unsigned long)c.toFallback,(unsigned long)c.toFused,(unsigned long)c.invalid,(unsigned long)c.recovery,(unsigned long)c.divergence,(unsigned long)h.outliers,(unsigned long)c.heightMath,(unsigned long)c.velocityMath);
        } else if(!strcmp(cmd.args[0],"height_compare")) {
          std::snprintf(row,sizeof(row),"filtered_baro_relative_height=%.9g fused_relative_height=%.9g difference=%.9g baro_vertical_velocity=%.9g fused_vertical_velocity=%.9g baro_camera_height=%.9g fused_camera_height=%.9g fusion_valid=%d no_source_switch=1\n",double(h.filtered),double(h.height),double(h.height-h.filtered),double(h.baroVelocity),double(h.velocity),double(h.filtered+e.config.cameraOffset),double(h.height+e.config.cameraOffset),int(h.fusionValid));
        } else {
          std::snprintf(row,sizeof(row),"baseline=%s baro=%s age_ms=%lu accel=%s fusion=%s source=%s reason=%s\nrelative_height=%.7gm camera_height=%.7gm vertical_velocity=%.7gm/s\nbaro_filtered=%.7gm innovation=%.7gm accel_bias=%.7gm/s2 accel_after_bias=%.7gm/s2 stationary=%d\nairborne=%d flow_height_used=%.7gm\n",h.baseline?"VALID":"INVALID",h.baroValid?"VALID":"INVALID",(unsigned long)(uint32_t(micros()-h.baroUs)/1000),h.imuValid?"VALID":"INVALID",h.fusionValid?"VALID":"INVALID",h.source==2?"FUSED_BARO_IMU":h.source==3?"FILTERED_BARO_FALLBACK":"INVALID",h.reason,double(h.height),double(h.height+e.config.cameraOffset),double(h.velocity),double(h.filtered),double(h.filtered-h.height),double(h.accelBias),double(h.accelAfter),int(h.stationaryConfirmed),int(_model.flowHoldTelemetry.airborne),double(_model.motion.controlVelocity.height));
        }s.print(row);
      }
      else if(!strcmp(cmd.args[0],"height_estimator_reset")||!strcmp(cmd.args[0],"height_reset_all")) {
        if(_heightDiagnostics.busy()||_heightCapture.busy()||_rotCapture.busy()||_flowCapture.busy()){s.println(F("Capture busy"));return;}
        const bool armed=_model.isActive(MODE_ARMED);
        const bool ok=!strcmp(cmd.args[0],"height_reset_all")?_model.heightEstimator.calibrate(armed):_model.heightEstimator.reset(armed);
        s.println(ok?F("Height runtime reset; estimator_reset preserves baseline, reset_all clears it; nothing saved"):F("Rejected: armed"));
      }
      else if(!strcmp(cmd.args[0],"height_analyze")||!strcmp(cmd.args[0],"height_step_analyze")) {
        float a=0,b=0;auto& row=_cliScratch;if(!Diagnostic::parseMotionNumber(cmd.args[1],a)){s.println(F("Finite actual height required"));return;}
        if(!strcmp(cmd.args[0],"height_analyze")) {_heightCapture.analyze(a,row,sizeof(row));s.print(row);}
        else {if(!Diagnostic::parseMotionNumber(cmd.args[2],b)){s.println(F("Finite low high heights required"));return;}_heightCapture.stepAnalyze(a,b,false,row,sizeof(row));s.print(row);_heightCapture.stepAnalyze(a,b,true,row,sizeof(row));s.print(row);}
      }
      else if(!strcmp(cmd.args[0],"height_calibrate_ground")) {
        if((_heightCapture.busy() || _heightDiagnostics.busy())||_rotCapture.busy()||_flowCapture.busy()){s.println(F("Capture busy"));return;}
        s.println(_model.heightEstimator.calibrate(_model.isActive(MODE_ARMED))?F("Ground calibration collecting: remain stationary for 4-5 s; use height_calibration_status."):F("Ground calibration rejected: armed"));
      }
      else if(!strcmp(cmd.args[0],"height_debug")||!strcmp(cmd.args[0],"flow_height_debug")) {
        const auto& h=_model.heightEstimator.state;const auto& t=_model.flowHoldTelemetry;
        auto& row=_cliScratch;
        std::snprintf(row,sizeof(row),"HEIGHT timestamp_us=%lu raw_pressure_pa=%.8g temperature_c=%.6g baro_raw_relative_height_m=%.7g baro_median_height_m=%.7g baro_filtered_height_m=%.7g baro_noise_mean_m=%.7g baro_noise_std_m=%.7g baro_innovation_m=%.7g innovation_rms_m=%.7g baro_trust=%.7g baro_valid=%d baro_outlier_count=%lu baro_age_ms=%lu accel_body_x=%.7g accel_body_y=%.7g accel_body_z=%.7g vertical_accel_raw_mps2=%.7g vertical_accel_filtered_mps2=%.7g vertical_accel_bias_mps2=%.7g estimated_height_m=%.7g estimated_vertical_velocity_mps=%.7g height_estimator_valid=%d height_source=%s reason=%s ground_baseline_valid=%d ground_pressure=%.8g ground_baseline_altitude_m=0 samples=%lu mean_pressure=%.8g pressure_stddev=%.7g result=%s airborne_gate_active=%d airborne_gate_reason=%s flow_height_used_m=%.7g flow_hold_active=%d\n",
          (unsigned long)h.timestampUs,double(h.pressure),double(h.temperature),double(h.raw),double(h.median),double(h.filtered),double(h.noiseMean),double(h.noiseStd),double(h.innovation),double(h.innovationRms),double(h.trust),int(h.baroValid),(unsigned long)h.outliers,(unsigned long)(uint32_t(micros()-h.baroUs)/1000),double(h.bodyX),double(h.bodyY),double(h.bodyZ),double(h.accelRaw),double(h.accelFiltered),double(h.accelBias),double(h.height),double(h.velocity),int(h.valid),h.source==2?"FUSED_BARO_IMU":h.source==3?"FILTERED_BARO_FALLBACK":"INVALID",h.reason,int(h.baseline),double(h.groundPressure),(unsigned long)h.groundSamples,double(h.groundMean),double(h.groundStd),h.groundResult,int(t.airborne),t.airborneReason,double(_model.motion.selectedHeight(micros()).meters),int(t.active||t.pitchActive));s.print(row);
        const auto& e=_model.heightEstimator;const auto& tr=e.trace;const auto& fv=_model.motion.controlVelocity;
        std::snprintf(row,sizeof(row),"HEIGHTOBSERVER ground_calibration_state=%s vertical_accel_before_bias_mps2=%.9g vertical_accel_after_bias_mps2=%.9g predicted_height=%.9g predicted_velocity=%.9g innovation=%.9g position_correction=%.9g velocity_correction=%.9g fusion_valid=%d event=%s height_observer_math_error_count=%lu velocity_observer_math_error_count=%lu\nFLOWHEIGHT relative_height_estimate_m=%.9g height_camera_ground_offset_m=%.9g calculated_camera_height_m=%.9g selected_height_source=%s FLOW_height_used_m=%.9g height_age_ms=%lu height_valid=%d airborne_gate_state=%d VELOCITY_PI_height_gate_state=%d equation=camera_height=relative_height+ground_offset\n",e.ground.status.reason,double(h.accelRaw),double(h.accelAfter),double(tr.predictedH),double(tr.predictedV),double(tr.innovation),double(tr.correctionH),double(tr.correctionV),int(h.fusionValid),tr.event,(unsigned long)e.counters.heightMath,(unsigned long)e.counters.velocityMath,double(h.height),double(e.config.cameraOffset),double(h.height+e.config.cameraOffset),fv.heightSource==1?"OVERRIDE":fv.heightSource==2?"FUSED_BARO_IMU":fv.heightSource==3?"FILTERED_BARO_FALLBACK":fv.heightSource==4?"TOF":"INVALID",double(fv.height),(unsigned long)(uint32_t(micros()-h.baroUs)/1000),int(fv.heightValid),int(t.airborne),int(t.airborne&&fv.heightValid));s.print(row);
        s.print(F("flow_height_source="));s.println(_model.motion.heightOverrideActive()?"OVERRIDE":(h.source==2?"FUSED_BARO_IMU":h.source==3?"FILTERED_BARO_FALLBACK":"INVALID"));
      }
      else if(!strcmp(cmd.args[0],"height_capture")||!strcmp(cmd.args[0],"flow_height_capture")) {
        uint32_t seconds=0;
        if(!Diagnostic::MotionStream::parseDuration(cmd.args[1],seconds)||seconds>10){s.println(F("Usage: height_capture <1..10>"));return;}
        if(!_active||_model.isActive(MODE_ARMED)||(_heightCapture.busy() || _heightDiagnostics.busy())||_rotCapture.busy()||_flowCapture.busy()||_captureTx.size()||_motionStream.busy()||_irStream.busy()){s.println(F("Height capture needs disarmed exclusive CLI"));return;}
        if(_heightCapture.start(micros(),seconds,false)){_heightDiagnosticsPort=nullptr;_rotCapturePort=nullptr;_heightCapturePort=&s;_captureTx.reset();s.println(F("HEIGHT capture: 10 Hz, silent until complete"));}
      }
      else if(!strcmp(cmd.args[0],"height_capture_cancel")){_heightCapture.cancel();_heightCapturePort=nullptr;_captureTx.reset();s.println(F("Height capture cancelled"));}
      else if(!strcmp(cmd.args[0],"height_capture_status")){s.print(F("state="));s.print(int(_heightCapture.state));s.print(F(" samples="));s.print(_heightCapture.count);s.print(F(" dropped="));s.println(_heightCapture.dropped);}
      else if(!strcmp(cmd.args[0],"flow_axis_calibrate")) {
        if(_model.isActive(MODE_ARMED)){s.println(F("Disarmed diagnostic only"));return;}
        if(cmd.args[1]&&!strcmp(cmd.args[1],"reset"))_axisCalibration.reset();
        else if(cmd.args[1]){float distance=0;if(!Diagnostic::parseMotionNumber(cmd.args[2],distance)){s.println(F("flow_axis_calibrate RIGHT|LEFT|FORWARD|BACKWARD <positive_m>, or reset, or no arguments for report"));return;}
          s.println(_axisCalibration.add(_rotCapture,cmd.args[1],distance));}
        auto& row=_cliScratch;const auto& c=_model.flowHoldConfig;
        _axisCalibration.format(row,sizeof(row),c.swapXY,c.invertX,c.invertY);s.print(row);
      }
      else if(!strcmp(cmd.args[0],"flow_translation_analyze")) {
        if(_model.isActive(MODE_ARMED)){s.println(F("Disarmed diagnostic only"));return;}
        if(!cmd.args[1]||!cmd.args[2]||strlen(cmd.args[1])!=1) {s.println(F("Usage: flow_translation_analyze X|Y <signed_actual_distance_m>"));return;}
        char* end=nullptr;float actual=strtof(cmd.args[2],&end);
        if(end==cmd.args[2]||*end) {s.println(F("Invalid distance"));return;}
        float old=0,measured=0,proposed=0;
        const char* result=_rotCapture.analyze(cmd.args[1][0],actual,old,measured,proposed);
        const auto a=_rotCapture.translationFit();auto& row=_cliScratch;
        std::snprintf(row,sizeof(row),"old_scale=%.9g actual_distance_m=%.9g measured_distance_m=%.9g scale_ratio=%.9g proposed_scale=%.9g number_of_valid_samples=%u valid_time_s=%.9g quality=%s\n",double(old),double(actual),double(measured),double(measured?actual/measured:0),double(proposed),a.valid,a.validTime,result);s.print(row);
        if(!strcmp(result,"PROPOSAL_ONLY_not_applied")){
          std::snprintf(row,sizeof(row),"average_height_m=%.7g summed_translation_x=%.7g summed_translation_y=%.7g height_weighted_x=%.7g height_weighted_y=%.7g\n# Suggested only NOT APPLIED\nset flow_scale_%c %.9g\n",a.height,a.counts[0],a.counts[1],a.weighted[0],a.weighted[1],cmd.args[1][0]=='X'?'x':'y',double(proposed));s.print(row);
        }
      }
      else if(!strcmp(cmd.args[0],"flow_bias_validate")) {
        if(_model.isActive(MODE_ARMED)||_model.isSwitchActive(MODE_ARMED)){s.println(F("Disarmed diagnostic only"));return;}
        if(cmd.args[1]) {uint32_t seconds=0;
          if(!Diagnostic::MotionStream::parseDuration(cmd.args[1],seconds)||!_flowBiasValidation.begin(micros(),seconds,_model.motion,false)) {
            s.println(F("Usage: flow_bias_validate <1..10>; no argument reads result; capture must not already run"));return;
          }
          s.println(F("Bias validation started; remain stationary; after duration run flow_bias_validate for result. NOT APPLIED"));
        } else {_flowBiasValidation.tick(micros(),false);_flowBiasValidation.format(_cliScratch,sizeof(_cliScratch));s.print(_cliScratch);}
      }
      else if(!strcmp(cmd.args[0],"flow_quality_capture")||!strcmp(cmd.args[0],"flow_quality_status")||!strcmp(cmd.args[0],"flow_position_reset")) {
        if(_model.isActive(MODE_ARMED)){s.println(F("Disarmed diagnostic only"));return;}
        if(!strcmp(cmd.args[0],"flow_quality_capture")) {uint32_t seconds=0;
          if(!Diagnostic::MotionStream::parseDuration(cmd.args[1],seconds)||!_flowQuality.begin(micros(),seconds,false)){s.println(F("Usage: flow_quality_capture <1..10>, no capture already running"));return;}
          s.println(F("Silent quality capture started; use flow_quality_status after duration; NOT APPLIED"));
        } else if(!strcmp(cmd.args[0],"flow_position_reset")){_flowQuality.resetPosition();s.println(F("Relative body-axis displacement reset; diagnostic only"));}
        else {auto& row=_cliScratch;_flowQuality.format(row,sizeof(row),micros(),_model.state.flow,_model.motion);s.print(row);}
      }
      else if(!strcmp(cmd.args[0],"gyro_angle_test")) {
        const uint32_t now=micros();
        const bool armed=_model.isActive(MODE_ARMED)||_model.isSwitchActive(MODE_ARMED);
        const bool calibrated=_model.state.gyroCalibrationState==CALIBRATION_IDLE;
        if(!cmd.args[1]||cmd.args[2]){s.println(F("Usage: gyro_angle_test start|status|stop"));return;}
        if(!strcmp(cmd.args[1],"start")) {
          if(!_gyroAngleTest.start(now,armed,calibrated)){s.println(F("Start refused: active, armed/ARM request, or gyro calibration active"));return;}
          s.println(F("GYROANGLE started"));return;
        } else if(!strcmp(cmd.args[1],"stop"))_gyroAngleTest.stop(now,armed,calibrated);
        else if(!strcmp(cmd.args[1],"status"))_gyroAngleTest.tick(now,armed,calibrated);
        else {s.println(F("Usage: gyro_angle_test start|status|stop"));return;}
        _gyroAngleTest.format(_cliScratch,sizeof(_cliScratch),now);s.print(_cliScratch);
      }
      else if(!strcmp(cmd.args[0],"flow_time_trace")) {
        if(_model.isActive(MODE_ARMED)){s.println(F("Disarmed diagnostic only"));return;}
        const auto& trace=_model.motion.timeTrace;
        std::snprintf(_cliScratch,sizeof(_cliScratch),"FLOWTIME retained=%u total=%lu overwritten=%lu clock=micros gyro_timestamp=GYRO_COPY_TIME publish_observed=CALLBACK_ENTRY_NOT_WIRE_RX\n",trace.count,(unsigned long)trace.total,(unsigned long)(trace.total-trace.count));s.print(_cliScratch);
        for(unsigned i=0;i<trace.count;++i){trace.format(i,_cliScratch,sizeof(_cliScratch));s.print(_cliScratch);}
      }
      else if(!strcmp(cmd.args[0],"flow_axis_trace")||!strcmp(cmd.args[0],"flow_velocity_preview")) {
        if(_model.isActive(MODE_ARMED)){s.println(F("Disarmed diagnostic only"));return;}
        const auto& t=_model.flowHoldTelemetry;auto& row=_cliScratch;
        Blackbox::FlowAxisTrace::format(row,sizeof(row),t,micros());s.print(row);
        if(!strcmp(cmd.args[0],"flow_velocity_preview")) {
          const bool fresh=uint32_t(micros()-t.timestampUs)<50000;
          std::snprintf(row,sizeof(row),"FLOWPREVIEW reason=%s snapshot_fresh=%d preview=ISOLATED_PI_NO_CONTROL_EFFECT target_velocity_right=0 target_velocity_forward=0 p_right=%.7g i_right=%.7g p_forward=%.7g i_forward=%.7g roll_correction_deg=%.7g pitch_correction_deg=%.7g roll_active=%d pitch_active=%d\n",
            t.benchReason,int(fresh),double(t.benchX.p),double(t.benchX.i),double(t.benchY.p),double(t.benchY.i),double(fresh?t.benchX.output:0),double(fresh?t.benchY.output:0),int(fresh&&t.benchX.active),int(fresh&&t.benchY.active));s.print(row);
        }
      }
      else if(!strcmp(cmd.args[0],"flow_rot_history")||!strcmp(cmd.args[0],"flow_rot_consensus")) {
        if(_model.isActive(MODE_ARMED)||_rotCapture.busy()||_captureTx.size()){s.println(F("Disarmed idle diagnostic only"));return;}
        if(!strcmp(cmd.args[0],"flow_rot_history")&&cmd.args[1]&&!strcmp(cmd.args[1],"reset")){_rotConsensus.reset();s.println(F("Rotation history reset; NOT APPLIED"));return;}
        _rotConsensus.sync(_model.flowHoldConfig.revision,_model.motion.biasX,_model.motion.biasY,_model.motion.biasCalibrated&&_model.motion.calibration!=Diagnostic::MotionEstimator::COLLECTING,_model.motion.calibrationAttempts);
        if(!strcmp(cmd.args[0],"flow_rot_history")) {
          for(unsigned i=0;i<_rotConsensus.count();++i){const auto& e=_rotConsensus.entry(i);
            Diagnostic::FlowRotationCapture::fitReport(_cliScratch,sizeof(_cliScratch),e.fit,e.id,e.revision,e.biasX,e.biasY,e.biasEpoch,e.segmented,e.stored);s.print(_cliScratch);
          }
        }
        _rotConsensus.format(_cliScratch,sizeof(_cliScratch),!strcmp(cmd.args[0],"flow_rot_consensus")&&cmd.args[1]&&!strcmp(cmd.args[1],"recommend"));s.print(_cliScratch);
        _rotConsensus.holdoutReport(_cliScratch,sizeof(_cliScratch));s.print(_cliScratch);
      }
      else if(strcmp_P(cmd.args[0],PSTR("flow_rot_capture"))==0 || strcmp_P(cmd.args[0],PSTR("flow_translation_capture"))==0 || !strcmp(cmd.args[0],"flow_rot_consensus_validate")) {
        uint32_t seconds=0;
        const bool segmented=cmd.args[2]&&!strcmp(cmd.args[2],"SEGMENTED");
        if((cmd.args[2]&&!segmented)||!Diagnostic::MotionStream::parseDuration(cmd.args[1],seconds)||
           (segmented?(seconds!=14||!strcmp(cmd.args[0],"flow_translation_capture")):seconds>10)) {
          s.println(F("Usage: flow_rot_capture <1..10> OR flow_rot_capture 14 SEGMENTED"));return;}
        if(!_active||_model.isActive(MODE_ARMED)||(_rotCapture.busy() || (_heightCapture.busy() || _heightDiagnostics.busy()) || _captureTx.size())||_flowCapture.busy()||_motionStream.busy()||_irStream.busy()) {s.println(F("Rotation capture needs disarmed CLI and no other capture/stream."));return;}
        const bool rotation=strcmp(cmd.args[0],"flow_translation_capture")!=0;
        const bool holdout=!strcmp(cmd.args[0],"flow_rot_consensus_validate");
        if(rotation){const auto& m=_model.motion;
          const char* reason=Diagnostic::FlowRotationCapture::prerequisite(m.biasCalibrated,m.calibration==Diagnostic::MotionEstimator::COLLECTING,m.imuValid,uint32_t(micros()-m.imu.timestampUs),_model.isSwitchActive(MODE_ARMED));
          if(!strcmp(reason,"none")&&(!_model.state.flow.active||!m.measurementValid||uint32_t(micros()-m.lastFlowUs)>=120000))reason="flow_unavailable_or_stale";
          if(strcmp(reason,"none")){s.print(F("FLOW ROTATION CAPTURE REFUSED reason="));s.println(reason);return;}
          if(!_rotConsensus.sync(_model.flowHoldConfig.revision,m.biasX,m.biasY,true,m.calibrationAttempts)){s.println(F("FLOW ROTATION CAPTURE REFUSED reason=context_changed_reset_history"));return;}
        }
        if(holdout&&!segmented&&seconds!=10){s.println(F("Hold-out requires 10 seconds: Roll 1-4 s, Pitch 5-8 s"));return;}
        const uint32_t captureStart=micros();
        if(holdout){const char* reason=_rotConsensus.beginHoldout(captureStart);if(strcmp(reason,"none")){s.print(F("FLOW ROTATION CAPTURE REFUSED reason="));s.println(reason);return;}}
        s.println(F("FLOW capture: silent frame-aligned sampling, then dump; no settings applied/saved."));
        if(rotation&&!segmented)s.println(F("For Roll/Pitch calibration use independent Roll then Pitch segments. For YAW DIAGNOSTICS keep level and rotate Yaw only; ignore Roll/Pitch fit rejection. Only eligible Roll/Pitch fits enter consensus."));
        if(segmented)s.println(F("SEGMENTED FLOW ROTATION CAPTURE\n0-1s STILL\n1-4s ROLL ONLY\n4-7s TRANSFER / REPOSITION - IGNORED\n7-8s SETTLE - IGNORED\n8-11s PITCH ONLY\n11-14s STILL\nROLL first, reposition, then PITCH. Minimize sensor translation DURING fit windows. Transfer motion ignored."));
        if(rotation ? !strcmp(_rotCapture.startRotation(captureStart,seconds,false,_model.motion.biasCalibrated,_model.motion.calibration==Diagnostic::MotionEstimator::COLLECTING,_model.motion.imuValid,uint32_t(micros()-_model.motion.imu.timestampUs),segmented),"none") : _rotCapture.start(captureStart,seconds,false)) {
          _rotationSummaryPending=false;_rotCapture.biasEpoch=_model.motion.calibrationAttempts;
          const auto& fc=_model.flowHoldConfig;_rotCapture.calibrationMode(fc.velocity,fc.revision,fc.swapXY,fc.invertX,fc.invertY);
          _rotCapture.yawSettings=fc.yaw;
          _captureTx.reset();_heightDiagnosticsPort=nullptr;_heightCapturePort=nullptr;_rotCapturePort=&s;
          if(!strcmp(cmd.args[0],"flow_translation_capture")) {
            const auto& c=_model.flowHoldConfig;
            _rotCapture.translationMode(c.velocity,c.revision,c.swapXY,c.invertX,c.invertY);
            char header[192];std::snprintf(header,sizeof(header),"FLOWTRANS swap_xy=%d invert_x=%d invert_y=%d capacity=256 duration_s=%lu rate=each_FLOW_frame height_source:0=INVALID,1=OVERRIDE,2=FUSED_BARO_IMU,3=FILTERED_BARO_FALLBACK,4=TOF\n",int(c.swapXY),int(c.invertX),int(c.invertY),(unsigned long)seconds);s.print(header);
          }
        } else { _rotConsensus.cancelHoldout(); s.println(F("FLOW capture refused: prerequisites changed")); }
      }
      else if(strcmp_P(cmd.args[0],PSTR("flow_rot_capture_cancel"))==0 || strcmp_P(cmd.args[0],PSTR("flow_translation_capture_cancel"))==0) {_rotCapture.cancel();_rotConsensus.cancelHoldout();_rotCapturePort=nullptr;s.println(F("Rotation capture cancelled."));}
      else if(strcmp_P(cmd.args[0],PSTR("flow_rot_capture_status"))==0 || strcmp_P(cmd.args[0],PSTR("flow_translation_capture_status"))==0) {
        s.print(F("state="));s.print(int(_rotCapture.state));s.print(F(" samples="));s.print(_rotCapture.count);s.print(F(" dropped="));s.print(_rotCapture.dropped);s.print(F(" configuration_changed="));s.print(int(_rotCapture.configurationChanged));s.print(F(" reason="));s.println(_rotCapture.abortReason);
      }
      else if(strcmp_P(cmd.args[0], PSTR("ir_status")) == 0 || strcmp_P(cmd.args[0], PSTR("ir_debug")) == 0)
      {
        const auto& ir=_model.ir;
        auto& row=_cliScratch; ir.status(row,sizeof(row),micros()); s.print(row);
        if(strcmp_P(cmd.args[0],PSTR("ir_debug"))==0) {
          s.print(F("obstacle_is_long=")); s.println(int(ir.config.obstacleIsLong));
          s.print(F("block_count=")); s.println(ir.config.blockCount);
          s.print(F("clear_count=")); s.println(ir.config.clearCount);
          s.print(F("timeout_ms=")); s.println(ir.config.timeoutMs);
          s.print(F("long_mask=0x")); s.println(ir.raw.longMask,HEX);
          for(unsigned i=0;i<4;++i) {
            std::snprintf(row,sizeof(row),"slot%u_us=%u state=%s hit=%u clear=%u\n",i+1,unsigned(ir.raw.width[i]),
              !ir.valid?"UNKNOWN":((ir.filteredMask&(1u<<i))?"BLOCKED":"CLEAR"),unsigned(ir.hit[i]),unsigned(ir.clear[i]));
            s.print(row);
          }
        }
      }
      else if(strcmp_P(cmd.args[0], PSTR("ir_reset")) == 0)
      {
        _model.ir.reset(); _model.ir.resetRequested=true;
        s.println(F("IR raw frame, counters and filters reset; settings/pin admission retained."));
      }
      else if(strcmp_P(cmd.args[0], PSTR("ir_stream")) == 0)
      {
        const char* action=cmd.args[1]; uint32_t seconds=0;
        if(action && !std::strcmp(action,"off")) { _irStream.stop(); _irStreamPort=nullptr; }
        else if(action && !std::strcmp(action,"status")) {}
        else if(Diagnostic::MotionStream::parseDuration(action,seconds)) {
          if(!_active || !motionStreamPortAllowed(s))
          { s.println(F("IR stream requires hardware UART MSP CLI; use ir_debug/ir_status on native USB.")); return; }
          if((_rotCapture.busy() || (_heightCapture.busy() || _heightDiagnostics.busy()) || _captureTx.size()) || _flowCapture.busy() || _motionStream.busy() || (_irStream.busy() && _irStreamPort!=&s))
          { s.println(F("Capture/stream busy; stop it first.")); return; }
          _irStream.start(micros(),seconds); _irStreamPort=&s;
          s.println(F("IR CSV: ms,sequence,code,filtered_mask,w1,w2,w3,w4,valid"));
        } else { s.println(F("Usage: ir_stream <whole seconds 1..3600>|status|off")); return; }
        s.print(F("enabled=")); s.print(int(_irStream.enabled));
        s.print(F(" remaining_ms=")); s.println(_irStream.remaining(micros()));
      }
      else if(strcmp_P(cmd.args[0], PSTR("flow_packet_stream")) == 0)
      {
        if((_rotCapture.busy() || (_heightCapture.busy() || _heightDiagnostics.busy()) || _captureTx.size()) || _flowCapture.busy() || _irStream.busy()) { s.println(F("Capture/IR stream busy.")); return; }
        uint32_t duration = 0;
        if(!Diagnostic::MotionStream::parseDuration(cmd.args[1], duration))
        { s.println(F("Usage: flow_packet_stream <whole seconds 1..3600>")); return; }
        if(!_active || !motionStreamPortAllowed(s) || (_motionStream.busy() && _motionStreamPort != &s))
        { s.println(F("Stream requires an exclusive hardware UART MSP CLI (USB-UART bridge supported).")); return; }
        _motionStreamPort = &s;
        _motionStream.startPacket(micros(), duration, _model.state.flow, _model.motion);
        s.print(F("FLOW packet stream ON, duration=")); s.print(duration);
        s.print(F(" s, rate=")); s.print(_model.motion.config.streamHz);
        s.print(F(" Hz, packet_window_id=")); s.println(_motionStream.packetWindow.id);
      }
      else if(strcmp_P(cmd.args[0], PSTR("flow_hold_capture")) == 0)
      {
        uint32_t seconds;
        if(!Diagnostic::MotionStream::parseDuration(cmd.args[1],seconds) || seconds>10)
        { s.println(F("Usage: flow_hold_capture <whole seconds 1..10>")); return; }
        if(!_active || _model.isActive(MODE_ARMED))
        { s.println(F("FLOW capture requires DISARMED CLI.")); return; }
        if((_rotCapture.busy() || (_heightCapture.busy() || _heightDiagnostics.busy()) || _captureTx.size()) || _flowCapture.busy() || _motionStream.busy() || _irStream.busy())
        { s.println(F("Capture/stream busy; wait or cancel/stop it first.")); return; }
        // Acknowledge before starting the sample clock (USB output can wait).
        s.println(F("FLOW capture starting at 10 Hz; silent sampling, then dump. Keep DISARMED."));
        if(_flowCapture.start(millis(),seconds,_model.isActive(MODE_ARMED))) _flowCapturePort=&s;
      }
      else if(strcmp_P(cmd.args[0], PSTR("flow_hold_capture_status")) == 0)
      {
        auto& row=_cliScratch; _flowCapture.status(row,sizeof(row),millis()); s.println(row);
      }
      else if(strcmp_P(cmd.args[0], PSTR("flow_hold_capture_cancel")) == 0)
      {
        _flowCapture.cancel(); _flowCapturePort=nullptr;
        s.println(F("FLOW capture CANCELLED; stored samples discarded."));
      }
      else if(strcmp_P(cmd.args[0],PSTR("hover_timing_status"))==0) {
        if(_model.isActive(MODE_ARMED)){s.println(F("Timing printing requires disarmed state"));return;}
        auto& row=_cliScratch;HoverTiming control;_model.hoverControlTimingMailbox.read(control);
        const auto printTiming=[&](const char* name,const HoverTiming& t){
          std::snprintf(row,sizeof(row),"%s events=%lu dt_us=%lu min_us=%lu max_us=%lu average_us=%.3f average_hz=%.3f\n",name,
            (unsigned long)t.count,(unsigned long)t.lastDt,(unsigned long)(t.count>1?t.minDt:0),(unsigned long)t.maxDt,t.average(),t.average()>0?1e6/t.average():0.);s.print(row);
        };
        printTiming("gyro_read_attempt",_model.hoverReadTiming);printTiming("successful_gyro_read",_model.hoverGyroTiming);printTiming("controller_execution",control);
        s.print(F("i2c_errors="));s.println((uint32_t)_model.state.i2cErrorCount);
      }
      else if(strcmp_P(cmd.args[0],PSTR("tof_status"))==0 || strcmp_P(cmd.args[0],PSTR("alt_hold_status"))==0) {
        if(_model.isActive(MODE_ARMED)){s.println(F("Hover status printing requires disarmed state"));return;}
        auto& row=_cliScratch;
        if(!strcmp(cmd.args[0],"tof_status")) {
          std::snprintf(row,sizeof(row),"sda=%d scl=%d configured_i2c_khz=%d i2c_errors=%lu\n",int(_model.config.pin[PIN_I2C_0_SDA]),int(_model.config.pin[PIN_I2C_0_SCL]),int(_model.config.i2cSpeed),(unsigned long)_model.state.i2cErrorCount);
          s.print(row);formatTof(row,sizeof(row),_model.hoverInput,micros());
        }
        else {AltState a;_model.altMailbox.read(a);formatAlt(row,sizeof(row),a,micros());}
        s.print(row);
      }
      else if(strcmp_P(cmd.args[0], PSTR("flow_hold_status")) == 0)
      {
        // One controller-owned mailbox snapshot; never run a filter or controller here.
        if(_model.isActive(MODE_ARMED)) { s.println(F("flow_hold_status requires disarmed state")); return; }
        if(!_active || _captureTx.size() || _rotCapture.busy() || _heightCapture.busy() || _heightDiagnostics.busy() || _flowCapture.busy() || _motionStream.busy() || _irStream.busy()) { s.println(F("Capture/stream busy")); return; }
        _flowStatusTx.reset();_flowStatusPort=&s;
        const auto enqueue=[this](const char* row) { for(const char* c=row;*c;++c) _flowStatusTx.write(uint8_t(*c)); };
        const auto& t=_model.flowHoldTelemetry;
        auto& row=_cliScratch;t.format(row,sizeof(row),micros());enqueue(row);
        Blackbox::FlowAxisTrace::format(row,sizeof(row),t,micros());enqueue(row);
        formatTof(row,sizeof(row),_model.hoverInput,micros());enqueue(row);
        _flowQuality.timingFormat(row,sizeof(row));enqueue(row);
        Blackbox::FlowHoldDebug d;d.capture(t,t.actualAngle,t.appliedRoll,t.appliedPitch);
        std::snprintf(row,sizeof(row),
          "FLOW_HOLD_LAYOUT=2 eligibility=%u status=%u limits_reasons=%u new_frame=%d valid_frames=%lu invalid_frames=%lu rate_hz=%.6g\n"
          "calibration_valid=%d auto_zero_this_boot=%d calibration_state=%d calibration_phase=%s calibration_reason=%s calibration_samples=%lu stddev_x=%.6g stddev_y=%.6g\n"
          "actual_angle=%d applied_roll_deg=%.6g applied_pitch_deg=%.6g measured_roll_deg=%.6g measured_pitch_deg=%.6g heading_deg=%.6g roll_rate_setpoint_dps=%.6g pitch_rate_setpoint_dps=%.6g\n"
          "flow_scale_x=%.6g flow_scale_y=%.6g height_override_m=%.6g velocity_target_lateral_mps=0 velocity_target_longitudinal_mps=0 velocity_error_lateral_mps=%.6g velocity_error_longitudinal_mps=%.6g quality=UNAVAILABLE\n",
          unsigned(uint16_t(d.fields[5])),unsigned(uint16_t(d.fields[6])),unsigned(uint16_t(d.fields[7])),int(t.newFrame),
          (unsigned long)t.diagnostics.validFrames,(unsigned long)t.diagnostics.invalidFrames,double(t.diagnostics.rateHz),
          int(t.calibrated),int(t.diagnostics.autoZero),t.diagnostics.calibrationState,t.diagnostics.calibrationPhase,t.diagnostics.calibrationReason,
          (unsigned long)t.diagnostics.samples,double(t.diagnostics.stdX),double(t.diagnostics.stdY),
          int(t.actualAngle),double(t.appliedRoll),double(t.appliedPitch),double(t.measuredRoll),double(t.measuredPitch),double(t.heading),double(t.rateRoll),double(t.ratePitch),
          double(t.diagnostics.scaleX),double(t.diagnostics.scaleY),double(t.diagnostics.heightOverride),double(t.errorX),double(t.errorY));enqueue(row);
      }
      else if(strcmp_P(cmd.args[0], PSTR("flow_hold_debug")) == 0)
      {
        auto& row=_cliScratch;
        _model.flowHoldTelemetry.format(row, sizeof(row), micros());
        s.print(row);
      }
      else if(strcmp_P(cmd.args[0], PSTR("flow_hold_stream")) == 0)
      {
        if((_rotCapture.busy() || (_heightCapture.busy() || _heightDiagnostics.busy()) || _captureTx.size()) || _flowCapture.busy() || _irStream.busy()) { s.println(F("Capture/IR stream busy.")); return; }
        uint32_t duration;
        if(!Diagnostic::MotionStream::parseDuration(cmd.args[1], duration))
        { s.println(F("Usage: flow_hold_stream <whole seconds 1..3600>")); return; }
        if(!_active || !motionStreamPortAllowed(s) || (_motionStream.busy() && _motionStreamPort != &s))
        { s.println(F("Stream requires the active hardware UART CLI port.")); return; }
        _motionStreamPort = &s;
        _motionStream.startHold(micros(), duration);
        s.println(F("FLOW hold stream ON (stopping telemetry does not disable flow hold)"));
      }
      else if(strcmp_P(cmd.args[0], PSTR("flow_estimator_stream")) == 0)
      {
        const char * action = cmd.args[1];
        uint32_t duration = 0;
        const bool timed = Diagnostic::MotionStream::parseDuration(action, duration);
        if(action && (strcmp(action, "on") == 0 || timed))
        {
          if((_rotCapture.busy() || (_heightCapture.busy() || _heightDiagnostics.busy()) || _captureTx.size()) || _flowCapture.busy() || _irStream.busy()) { s.println(F("Capture/IR stream busy.")); return; }
          if(!_active || !motionStreamPortAllowed(s) || (_motionStream.busy() && _motionStreamPort != &s))
          { s.println(F("Stream requires an exclusive hardware UART MSP CLI (USB-UART bridge supported).")); return; }
          _motionStreamPort = &s;
          if(timed) _motionStream.startTimed(micros(), duration);
          else _motionStream.start(micros());
        }
        else if(action && strcmp(action, "off") == 0)
        { _motionStream.stop(); _motionStreamPort = nullptr; }
        else if(action && strcmp(action, "status") != 0)
        { s.println(F("Usage: flow_estimator_stream on|off|status|<whole seconds 1..3600>")); return; }
        s.print(F("FLOW estimator stream "));
        s.print(_motionStream.enabled() ? F("ON") : F("OFF"));
        s.print(F(", rate=")); s.print(_model.motion.config.streamHz); s.println(F(" Hz"));
        char status[128];
        _motionStream.status(status, sizeof(status), micros(), _model.motion.config.streamHz);
        s.println(status);
      }
      else if(strcmp_P(cmd.args[0], PSTR("flow_calibrate_zero")) == 0)
      {
        if(!_model.motion.startCalibration(micros(), _model.isActive(MODE_ARMED) || _model.isSwitchActive(MODE_ARMED))) {
          s.println(F("FLOW calibration refused: ARM active/requested."));return;
        }
        _motionCalibrationStream = &s;
        s.println(F("FLOW ZERO CALIBRATION STARTED: remain stationary over texture; 100 contiguous samples + 50 independent validation samples, 12 s attempt timeout."));
      }
      else if(!strcmp(cmd.args[0],"flow_active_gate_status")) {
        if(_model.isActive(MODE_ARMED)||_model.isSwitchActive(MODE_ARMED)){s.println(F("Disarmed and ARM off required"));return;}
        _model.flowHoldTelemetry.activeGate.print(s,_cliScratch,sizeof(_cliScratch),micros());
        _model.flowHoldTelemetry.activeHeight.print(s,_cliScratch,sizeof(_cliScratch),micros());
        s.println(F("Latest live serial height snapshot (may be newer than latched failure):"));
        _model.flowHoldTelemetry.tofDiag.print(s,_cliScratch,sizeof(_cliScratch),micros());
      }
      else if(!strcmp(cmd.args[0],"flow_gyro_coverage_status")) {
        if(_model.isActive(MODE_ARMED)||_model.isSwitchActive(MODE_ARMED)){s.println(F("Disarmed and ARM off required"));return;}
        _model.flowHoldTelemetry.gyroCoverage.print(s,_cliScratch,sizeof(_cliScratch),micros());
        _model.imuPipeline.print(s,_cliScratch,sizeof(_cliScratch),micros());
        std::snprintf(_cliScratch,sizeof(_cliScratch),"attitude_yaw_reason=%s velocity_retained_timing=%d\n",flowAttitudeReasonName(_model.motion.controlVelocity.attitudeReason),int(_model.motion.controlVelocity.retainedTiming));s.print(_cliScratch);
        const auto& f=_model.state.flow;
        std::snprintf(_cliScratch,sizeof(_cliScratch),"flow_parser_unreliable=%lu backlog_frames=%lu error_boundary_frames=%lu delayed_assembly_frames=%lu last_unreliable_us=%lu last_unreliable_flags=%u\n",(unsigned long)f.unreliableFrames,(unsigned long)f.bufferedBatchFrames,(unsigned long)f.errorBoundaryFrames,(unsigned long)f.delayedAssemblyFrames,(unsigned long)f.lastUnreliableUs,unsigned(f.lastUnreliableFlags));s.print(_cliScratch);
      }
      else if(!strcmp(cmd.args[0],"sonar_debug")) {
        HoverInput in;
        if(!_model.hoverMailbox.read(in)){s.println(F("Height snapshot busy; retry"));return;}
        const auto& h=in.tof;const uint32_t now=micros();
        std::snprintf(_cliScratch,sizeof(_cliScratch),
          "SONAR enabled=%d initialized=%d pin_conflict=%d trig=10 echo=39 raw_m=%.5g filtered_vertical_m=%.5g vertical_m=%.5g raw_valid=%d control_valid=%d retained=%d age_ms=%lu echo_us=%lu timeouts=%lu rejected=%lu roll_rad=%.5g pitch_rad=%.5g tilt_valid=%d snapshot_age_us=%lu error=%u rejection=%u period_us=50000 timeout_us=25000\n",
          int(in.config.tofEnable),int(h.initialized),int(h.sonarPinConflict),double(h.distance),double(h.filtered),double(h.vertical),int(h.valid),int(h.fresh(now)),int(h.retained),
          (unsigned long)(h.lastValidKnown?uint32_t(now-h.lastValidUs)/1000:UINT32_MAX),(unsigned long)h.sonarEchoUs,(unsigned long)h.timeoutCount,(unsigned long)h.invalidCount,
          double(h.sonarRoll),double(h.sonarPitch),int(h.sonarImuValid&&std::isfinite(h.sonarRoll)&&std::isfinite(h.sonarPitch)&&std::fabs(h.sonarRoll)<=std::min(in.config.maxTilt,25.f)*.01745329252f&&std::fabs(h.sonarPitch)<=std::min(in.config.maxTilt,25.f)*.01745329252f),(unsigned long)(now-in.publishedUs),unsigned(h.error),unsigned(h.reject));s.print(_cliScratch);
      }
      else if(!strcmp(cmd.args[0],"tof_height_diag_status")) {
        if(_model.isActive(MODE_ARMED)||_model.isSwitchActive(MODE_ARMED)){s.println(F("Disarmed and ARM off required"));return;}
        _model.flowHoldTelemetry.tofDiag.print(s,_cliScratch,sizeof(_cliScratch),micros());
      }
      else if(!strcmp(cmd.args[0],"flow_velocity_pi_status")||!strcmp(cmd.args[0],"flow_pi_status")) {
        if(_model.isActive(MODE_ARMED)||_model.isSwitchActive(MODE_ARMED)){s.println(F("Disarmed and ARM off required"));return;}
        Blackbox::FlowVelocityPiDebug::status(s,_cliScratch,sizeof(_cliScratch),_model.flowHoldTelemetry,_model.config.hover,micros());
      }
      else if(!strcmp(cmd.args[0],"yaw_trim_status")) {
        if(_model.isActive(MODE_ARMED)||_model.isSwitchActive(MODE_ARMED)){s.println(F("Disarmed and ARM off required"));return;}
        Output::YawTrimStatus t;
        if(!_model.yawTrimMailbox.read(t)||!(t.flags&Output::YawTrimStatus::SAMPLED)){s.println(F("Yaw mixer snapshot unavailable; retry"));return;}
        std::snprintf(_cliScratch,sizeof(_cliScratch),
          "configured_trim=%.7g snapshot_trim=%.7g pid_yaw_output=%.7g requested_yaw_before_limits=%.7g yaw_i_term=%.7g yaw_rate_setpoint_rad_s=%.7g measured_yaw_rate_rad_s=%.7g snapshot_age_us=%lu flags=%u motor_outputs=%d,%d,%d,%d\n",
          double(_model.config.yawStaticTrim),double(t.configured),double(t.pid),double(t.requested),double(t.i),double(t.setpoint),double(t.gyro),(unsigned long)(micros()-t.timestampUs),unsigned(t.flags),t.motors[0],t.motors[1],t.motors[2],t.motors[3]);s.print(_cliScratch);
        if(t.flags&Output::YawTrimStatus::APPLIED_KNOWN){s.print(F("applied_yaw_after_allocation="));s.println(t.applied,7);}
        else s.println(F("applied_yaw_after_allocation=UNKNOWN (non-quad/servo geometry)"));
        s.println(F("units=normalized_PID_mixer applied=quad_command_projection_before_PWM_rounding_not_physical_torque; debug_YAW_TRIM=units*1000"));
      }
      else if(!strcmp(cmd.args[0],"flow_bias_store")||!strcmp(cmd.args[0],"flow_bias_clear")) {
        flowBiasCommand(_model,_flowBiasValidation,s,cmd.args[0],cmd.args[1]);
      }
      else if(strcmp_P(cmd.args[0], PSTR("flow_calibration_status")) == 0)
      {
        const auto& m = _model.motion;
        const auto& saved=_model.config.flowSavedBias;
        s.print(F("saved_bias_valid="));s.println(int(saved.valid()));
        s.print(F("saved_bias_x="));s.println(saved.flow_saved_bias_x,6);
        s.print(F("saved_bias_y="));s.println(saved.flow_saved_bias_y,6);
        s.print(F("bias_source="));s.println(m.biasSource());
        s.println(F("saved_bias_scope=CONFIG_RAM save_required_for_staged_changes=1"));
        s.print(F("auto_calibration_enabled_this_boot="));s.println(int(m.autoCalibrationEnabled()));
        s.print(F("flow_auto_zero_on_boot="));s.println(_model.config.flowAutoZeroOnBoot);
        s.print(F("calibration_elapsed_ms="));s.println(m.calibrationElapsedUs(micros())/1000);
        s.print(F("flow_rate_hz="));s.println(_model.state.flow.rateHz);
        s.print(F("uart_invalid_frames="));s.println(_model.state.flow.invalidFrames);
        s.print(F("samples_target="));s.println(Diagnostic::MotionEstimator::ZERO_SAMPLES);
        s.print(F("flow_sample_valid="));s.println(int(_model.state.flow.sample.valid));
        s.print(F("roll_active="));s.println(int(_model.flowHoldTelemetry.active));
        s.print(F("pitch_active="));s.println(int(_model.flowHoldTelemetry.pitchActive));
        s.print(F("startup_calibration_done="));s.println(int(m.startupCalibrationComplete()));
        s.print(F("retry_pending="));s.println(int(m.calibrationRetryPending()));
        s.print(F("failure_reason="));s.println(m.calibration==Diagnostic::MotionEstimator::FAILED?m.calibrationReason:"none");
        s.print(F("calibration_valid=")); s.println(int(m.biasCalibrated));
        s.print(F("calibration_in_progress=")); s.println(int(m.calibration == Diagnostic::MotionEstimator::COLLECTING));
        s.print(F("bias_x=")); s.println(m.biasX,6);
        s.print(F("bias_y=")); s.println(m.biasY,6);
        s.print(F("stddev_x=")); s.println(m.stddevX,6);
        s.print(F("stddev_y=")); s.println(m.stddevY,6);
        s.print(F("validation_raw_mean_x="));s.println(m.validation.mean[0],6);
        s.print(F("validation_raw_mean_y="));s.println(m.validation.mean[1],6);
        s.print(F("validation_corrected_mean_x="));s.println(m.validation.mean[0]-m.candidateBias(0),6);
        s.print(F("validation_corrected_mean_y="));s.println(m.validation.mean[1]-m.candidateBias(1),6);
        s.print(F("validation_stddev_x="));s.println(m.validation.sigma(0),6);
        s.print(F("validation_stddev_y="));s.println(m.validation.sigma(1),6);
        s.print(F("validation_samples="));s.println(m.validation.count);
        s.print(F("candidate_window_resets="));s.println(m.zeroWindowResets);
        s.print(F("last_window_failure="));s.println(m.lastCalibrationFailure);
        s.print(F("gyro_rejection_count="));s.println(m.gyroRejectionCount);
        s.print(F("timing_rejection_count="));s.println(m.timingRejectionCount);
        s.print(F("attitude_rejection_count="));s.println(m.attitudeRejectionCount);
        s.print(F("variance_reset_count="));s.println(m.varianceResetCount);
        s.print(F("mean_stability_reset_count="));s.println(m.meanStabilityResetCount);
        s.print(F("validation_reset_count="));s.println(m.validationResetCount);
        s.print(F("calibration_attempt_timeout_ms="));s.println(m.ZERO_TIMEOUT_US/1000);

        s.print(F("samples_collected=")); s.println(m.zeroCount);
        s.print(F("samples_rejected=")); s.println(m.zeroRejected);
        s.print(F("startup_phase=")); s.println(m.startupCalibrationPhase());
        s.print(F("reason=")); s.println(m.calibrationReason);
        s.print(F("last_result=")); s.println(m.lastCalibrationResult);
      }
      else if(strcmp_P(cmd.args[0], PSTR("flow_zero_reset")) == 0)
      {
        if(_model.isActive(MODE_ARMED)||_model.isSwitchActive(MODE_ARMED)){s.println(F("Disarmed and ARM off required"));return;}
        _model.motion.resetBias();
        _motionCalibrationStream = nullptr;
        s.println(F("FLOW zero bias cleared."));
      }
      else if(strcmp_P(cmd.args[0], PSTR("flow_estimator_reset")) == 0)
      {
        _model.motion.resetEstimator();
        s.println(F("FLOW estimator reset; zero bias preserved."));
      }
      else if(strcmp_P(cmd.args[0], PSTR("flow_estimator_debug")) == 0)
      {
        printMotionDebug(s);
      }
      else if(strcmp_P(cmd.args[0], PSTR("flow_reset")) == 0)
      {
        _motionStream.resetDiagnostics(micros(), _model.state.flow, _model.motion);
        s.print(F("FLOW accumulation reset, window_id=")); s.print(_model.state.flow.accumulation.windowId);
        s.print(F(", packet_window_id=")); s.print(_motionStream.packetWindow.id);
        s.println(F(", samples=0, delta_sum_raw_x=0, delta_sum_raw_y=0, delta_sum_corrected_x=0, delta_sum_corrected_y=0."));
      }
      else if(strcmp_P(cmd.args[0], PSTR("flow_debug")) == 0)
      {
        const Device::FlowState flow = _model.state.flow;
        const auto& sample = flow.sample;
        const uint32_t snapshotUs = micros();
        const uint32_t age = snapshotUs - sample.timestampUs;
        s.println(F("FLOW DEBUG:"));
        s.print(F("active=")); s.println(flow.active);
        s.print(F("serial_index=")); s.println(flow.serialIndex);
        s.print(F("rate_hz=")); s.println(flow.rateHz);
        s.print(F("valid_frames=")); s.println(flow.validFrames);
        s.print(F("invalid_frames=")); s.println(flow.invalidFrames);
        s.print(F("header_errors=")); s.println(flow.headerErrors);
        s.print(F("footer_errors=")); s.println(flow.footerErrors);
        s.print(F("timeout_errors=")); s.println(flow.timeoutErrors);
        s.print(F("mismatch_frames=")); s.println(flow.mismatchFrames);
        s.print(F("raw_x=")); s.println(sample.rawX);
        s.print(F("raw_y=")); s.println(sample.rawY);
        s.print(F("repeat_x=")); s.println(sample.repeatX);
        s.print(F("repeat_y=")); s.println(sample.repeatY);
        s.print(F("field6=")); s.println(sample.field6);
        s.print(F("field11=")); s.println(sample.field11);
        s.print(F("field12=")); s.println(sample.field12);
        s.print(F("age_ms="));
        if(flow.validFrames) s.println(age / 1000u); else s.println(F("NA"));
        s.print(F("sample_valid=")); s.println(flow.active && sample.valid && age < 250000u);
        s.print(F("packet="));
        for(size_t i = 0; i < sizeof(sample.packet); ++i)
        {
          if(i) s.print(' ');
          if(sample.packet[i] < 16) s.print('0');
          s.print(sample.packet[i], HEX);
        }
        s.println();
        const auto& a = flow.accumulation;
        s.println(F("ACCUMULATED:"));
        s.print(F("window_id=")); s.println(a.windowId);
        s.print(F("samples=")); s.println(a.accumulatedSamples);
        s.print(F("window_ms=")); s.println(a.windowMs(snapshotUs));
        // Arduino Print has no portable int64 overload. Format sums exactly,
        // without narrowing to 32 bits or converting them to floating point.
        const auto printSum = [&s](int64_t value) {
          char text[24];
          std::snprintf(text, sizeof(text), "%lld", static_cast<long long>(value));
          s.println(text);
        };
        s.print(F("sum_raw_x=")); printSum(a.sumRawX);
        s.print(F("sum_raw_y=")); printSum(a.sumRawY);
        s.print(F("delta_sum_raw_x=")); printSum(a.sumRawX);
        s.print(F("delta_sum_raw_y=")); printSum(a.sumRawY);
        s.print(F("delta_sum_corrected_x="));
        if(_model.motion.biasCalibrated) s.println(_model.motion.correctedSumX(a), 6); else s.println(F("NA"));
        s.print(F("delta_sum_corrected_y="));
        if(_model.motion.biasCalibrated) s.println(_model.motion.correctedSumY(a), 6); else s.println(F("NA"));
        s.print(F("sum_corrected_x="));
        if(_model.motion.biasCalibrated) s.println(_model.motion.correctedSumX(a), 6); else s.println(F("NA"));
        s.print(F("sum_corrected_y="));
        if(_model.motion.biasCalibrated) s.println(_model.motion.correctedSumY(a), 6); else s.println(F("NA"));
        s.print(F("sum_repeat_x=")); printSum(a.sumRepeatX);
        s.print(F("sum_repeat_y=")); printSum(a.sumRepeatY);
        s.print(F("avg_raw_x=")); s.println(a.average(a.sumRawX), 3);
        s.print(F("avg_raw_y=")); s.println(a.average(a.sumRawY), 3);
        s.print(F("avg_repeat_x=")); s.println(a.average(a.sumRepeatX), 3);
        s.print(F("avg_repeat_y=")); s.println(a.average(a.sumRepeatY), 3);
        s.print(F("avg_field6=")); s.println(a.average(a.sumField6), 3);
        s.print(F("min_field6=")); s.println(a.accumulatedSamples ? a.minField6 : 0);
        s.print(F("max_field6=")); s.println(a.maxField6);
        s.print(F("avg_field12=")); s.println(a.average(a.sumField12), 3);
        s.print(F("min_field12=")); s.println(a.accumulatedSamples ? a.minField12 : 0);
        s.print(F("max_field12=")); s.println(a.maxField12);
        s.print(F("accumulated_mismatch_frames=")); s.println(a.accumulatedMismatchFrames);
        s.print(F("field6_eq_field12=")); s.println(a.equalFields);
        s.print(F("field6_ne_field12=")); s.println(a.unequalFields);
      }
      else if(strcmp_P(cmd.args[0], PSTR("baro_debug")) == 0)
      {
        // Explicit CLI request only: no prints or extra sensor reads in the loop.
        const float pressure = _model.state.baroPressureRaw;
        const float filtered = _model.state.baroPressure;
        const float temperature = _model.state.baroTemperatureRaw;
        const float bias = _model.state.baroAltitudeBias;
        const float absolute = _model.state.baroAltitudeRaw;
        const float relative = _model.state.baroAltitude;
        const int remaining = _model.state.baroAltitudeBiasSamples;
        s.print(F("baro_debug ms=")); s.print(millis());
        s.print(F(" active=")); s.print(_model.baroActive());
        s.print(F(" pressure_pa=")); s.print(pressure, 3);
        s.print(F(" filtered_pa=")); s.print(filtered, 3);
        s.print(F(" temperature_c=")); s.print(temperature, 3);
        if(_model.state.baroDev && _model.state.baroDev->getType() == BARO_BMP085)
        {
          const auto * bmp = static_cast<const Device::BaroBMP085 *>(_model.state.baroDev);
          s.print(F(" up=")); s.print(bmp->getRawPressure());
          s.print(F(" ut=")); s.print(bmp->getRawTemperature());
          s.print(F(" b5=")); s.print(bmp->getFineTemperature());
        }
        s.print(F(" sea_level_pa=101325 reference_equiv_pa="));
        // Diagnostic inverse only. The real baseline is bias_m, not pressure.
        s.print(101325.f * std::pow(1.f - bias / 44330.f, 1.f / 0.1903f), 3);
        s.print(F(" bias_m=")); s.print(bias, 4);
        s.print(F(" bias_samples=")); s.print(remaining);
        s.print(F(" absolute_m=")); s.print(absolute, 4);
        s.print(F(" relative_m=")); s.print(relative, 4);
        s.print(F(" msp_cm=")); s.println(static_cast<int32_t>(lrintf(relative * 100.f)));
      }
      else if(strcmp_P(cmd.args[0], PSTR("version")) == 0 || !strcmp(cmd.args[0],"build_info"))
      {
        printVersion(s);
        s.println();
        if(!strcmp(cmd.args[0],"build_info"))s.println(F("compiled=" __DATE__ " " __TIME__));
      }
#if defined(ESPFC_WIFI) || defined(ESPFC_WIFI_ALT)
      else if(strcmp_P(cmd.args[0], PSTR("wifi")) == 0)
      {
        s.print(F("ST IP4: tcp://"));
        s.print(WiFi.localIP());
        s.print(F(":"));
        s.println(_model.config.wireless.port);
        s.print(F("ST MAC: "));
        s.println(WiFi.macAddress());
        s.print(F("AP IP4: tcp://"));
        s.print(WiFi.softAPIP());
        s.print(F(":"));
        s.println(_model.config.wireless.port);
        s.print(F("AP MAC: "));
        s.println(WiFi.softAPmacAddress());
        s.print(F("STATUS: "));
        s.println(WiFi.status());
        s.print(F("  MODE: "));
        s.println(WiFi.getMode());
        s.print(F("CHANNEL: "));
        s.println(WiFi.channel());
        //WiFi.printDiag(s);
      }
#endif
#if defined(ESPFC_FREE_RTOS)
      else if(strcmp_P(cmd.args[0], PSTR("tasks")) == 0)
      {
        printVersion(s);
        s.println();
        if(!strcmp(cmd.args[0],"build_info"))s.println(F("compiled=" __DATE__ " " __TIME__));

        size_t numTasks = uxTaskGetNumberOfTasks();

        s.print(F("num tasks: "));
        s.print(numTasks);
        s.println();
      }
#endif
      else if(strcmp_P(cmd.args[0], PSTR("devinfo")) == 0)
      {
        printVersion(s);
        s.println();
        if(!strcmp(cmd.args[0],"build_info"))s.println(F("compiled=" __DATE__ " " __TIME__));

        s.print(F("config size: "));
        s.println(sizeof(ModelConfig));

        s.print(F("  free heap: "));
        s.println(targetFreeHeap());

        s.print(F("   cpu freq: "));
        s.print(targetCpuFreq());
        s.println(F(" MHz"));
      }
      else if(strcmp_P(cmd.args[0], PSTR("get")) == 0)
      {
        bool found = false;
        for(size_t i = 0; _params[i].name; ++i)
        {
          String ts = FPSTR(_params[i].name);
          if(!cmd.args[1] || ts.indexOf(cmd.args[1]) >= 0)
          {
            print(_params[i], s);
            found = true;
          }
        }
        if(!found)
        {
          s.print(F("param not found: "));
          s.print(cmd.args[1]);
        }
        s.println();
      }
      else if(strcmp_P(cmd.args[0], PSTR("set")) == 0)
      {
        if(!cmd.args[1])
        {
          s.println(F("param required"));
          s.println();
          return;
        }
        bool found = false;
        for(size_t i = 0; _params[i].name; ++i)
        {
          if(strcmp_P(cmd.args[1], _params[i].name) == 0)
          {
            if(strncmp(cmd.args[1],"tof_",4)==0 || strncmp(cmd.args[1],"alt_hold_",9)==0 || !strcmp(cmd.args[1],"flow_height_source")) {
              float value;
              if(_model.isActive(MODE_ARMED)){s.println(F("Hover settings require disarmed state"));return;}
              if(cmd.args[2]&&!strcmp(cmd.args[1],"flow_height_source")&&!strcmp(cmd.args[2],"AUTO"))value=0;
              else if(cmd.args[2]&&!strcmp(cmd.args[1],"flow_height_source")&&!strcmp(cmd.args[2],"TOF"))value=1;
              else if(cmd.args[2]&&!strcmp(cmd.args[1],"flow_height_source")&&!strcmp(cmd.args[2],"BARO_IMU"))value=2;
              else if(cmd.args[2]&&!strcmp(cmd.args[1],"flow_height_source")&&!strcmp(cmd.args[2],"OVERRIDE"))value=3;
              else if(!Diagnostic::parseMotionNumber(cmd.args[2],value)){s.println(F("Invalid hover number"));return;}
              if(!_model.config.hover.set(cmd.args[1],value)){s.println(F("Invalid hover range"));return;}
              ++_model.flowHoldConfig.revision;
              s.println(F("Hover configuration updated; tof_enable initialization requires save/reboot."));
            }
            else if(strncmp(cmd.args[1], "ir_", 3) == 0)
            {
              if(!_model.ir.config.set(cmd.args[1],cmd.args[2]))
              { s.println(F("Invalid IR integer/range; see docs/IR-OBSTACLE.md.")); return; }
              _model.ir.reset(); _model.ir.resetRequested=true;
            }
            else if(strncmp(cmd.args[1],"flow_pos_",9)==0 || strncmp(cmd.args[1],"height_",7)==0 || strncmp(cmd.args[1], "flow_hold_", 10) == 0 || (strncmp(cmd.args[1],"flow_vel_",9)==0 && strcmp(cmd.args[1],"flow_vel_correction_gain")!=0) || strncmp(cmd.args[1],"flow_rot_",9)==0 || strcmp(cmd.args[1],"flow_scale_x")==0 || strcmp(cmd.args[1],"flow_scale_y")==0 || strcmp(cmd.args[1],"flow_min_height")==0 || strcmp(cmd.args[1],"flow_max_height")==0 || strcmp(cmd.args[1],"flow_height_override_m")==0)
            {
              float value;
              if(cmd.args[2] && !strcmp(cmd.args[1],"flow_hold_control_mode") && !strcmp(cmd.args[2],"DIRECT")) value=0;
              else if(cmd.args[2] && !strcmp(cmd.args[1],"flow_hold_control_mode") && !strcmp(cmd.args[2],"VELOCITY_PI")) value=1;
              else if(cmd.args[2] && !strcmp(cmd.args[1],"flow_hold_control_mode") && !strcmp(cmd.args[2],"FLOW_PI")) value=2;
              else if(!Diagnostic::parseMotionNumber(cmd.args[2],value)) {s.println(F("Invalid FLOW number."));return;}
              if(!_model.flowHoldConfig.set(cmd.args[1], value))
              { s.println(F("Invalid FLOW value/range; see docs/FLOW-VELOCITY-HOLD.md.")); return; }
            }
            else if(strcmp(cmd.args[1], "yaw_static_trim") == 0) {
              float value;
              if(!Diagnostic::parseMotionNumber(cmd.args[2],value)||!Output::YawTrim::set(_model.config.yawStaticTrim,value,_model.isActive(MODE_ARMED)||_model.isSwitchActive(MODE_ARMED))) {
                s.println(F("yaw_static_trim: disarmed/ARM off required; finite normalized value -0.10..0.10 (Blackbox -100..100); save required"));return;
              }
              s.println(F("Yaw trim staged in config; save required. Normalized units: -0.040 equals Blackbox -40."));
            }
            else if(strcmp(cmd.args[1], "flow_auto_zero_on_boot") == 0)
            {
              if(_model.isActive(MODE_ARMED)||_model.isSwitchActive(MODE_ARMED)){s.println(F("Disarmed and ARM off required"));return;}
              if(!cmd.args[2] || (strcmp(cmd.args[2],"0") && strcmp(cmd.args[2],"1")))
              { s.println(F("Use 0 or 1; boot policy takes effect after reboot.")); return; }
              _model.config.flowAutoZeroOnBoot=cmd.args[2][0]-'0';
            }
            else if(strcmp(cmd.args[1], "flow_stream_hz") == 0)
            {
              float value;
              if(!Diagnostic::parseMotionNumber(cmd.args[2], value) ||
                 !_model.motion.config.setStreamHz(value))
              { s.println(F("Invalid stream rate: use an integer 1..20.")); return; }
            }
            else _params[i].update(cmd.args);
            if(strncmp(cmd.args[1], "flow_", 5) == 0 && strncmp(cmd.args[1], "flow_hold_", 10) != 0 && strcmp(cmd.args[1], "flow_stream_hz") != 0 && strcmp(cmd.args[1],"flow_auto_zero_on_boot") != 0)
              _model.motion.velocityValid = false;
            print(_params[i], s);
            found = true;
            break;
          }
        }
        if(!found)
        {
          s.print(F("param not found: "));
          s.println(cmd.args[1]);
        }
      }
      else if(strcmp_P(cmd.args[0], PSTR("dump")) == 0)
      {
        //s.print(F("# "));
        //printVersion(s);
        //s.println();
        s.println(F("defaults"));
        for(size_t i = 0; _params[i].name; ++i)
        {
          print(_params[i], s);
        }
        s.println(F("save"));
      }
      else if(strcmp_P(cmd.args[0], PSTR("cal")) == 0)
      {
        if(!cmd.args[1])
        {
          s.print(F(" gyro offset: "));
          s.print(_model.config.gyroBias[0]); s.print(' ');
          s.print(_model.config.gyroBias[1]); s.print(' ');
          s.print(_model.config.gyroBias[2]); s.print(F(" ["));
          s.print(Math::toDeg(_model.state.gyroBias[0])); s.print(' ');
          s.print(Math::toDeg(_model.state.gyroBias[1])); s.print(' ');
          s.print(Math::toDeg(_model.state.gyroBias[2])); s.println(F("]"));

          s.print(F("accel offset: "));
          s.print(_model.config.accelBias[0]); s.print(' ');
          s.print(_model.config.accelBias[1]); s.print(' ');
          s.print(_model.config.accelBias[2]); s.print(F(" ["));
          s.print(_model.state.accelBias[0]); s.print(' ');
          s.print(_model.state.accelBias[1]); s.print(' ');
          s.print(_model.state.accelBias[2]); s.println(F("]"));

          s.print(F("  mag offset: "));
          s.print(_model.config.magCalibrationOffset[0]); s.print(' ');
          s.print(_model.config.magCalibrationOffset[1]); s.print(' ');
          s.print(_model.config.magCalibrationOffset[2]); s.print(F(" ["));
          s.print(_model.state.magCalibrationOffset[0]); s.print(' ');
          s.print(_model.state.magCalibrationOffset[1]); s.print(' ');
          s.print(_model.state.magCalibrationOffset[2]); s.println(F("]"));

          s.print(F("   mag scale: "));
          s.print(_model.config.magCalibrationScale[0]); s.print(' ');
          s.print(_model.config.magCalibrationScale[1]); s.print(' ');
          s.print(_model.config.magCalibrationScale[2]); s.print(F(" ["));
          s.print(_model.state.magCalibrationScale[0]); s.print(' ');
          s.print(_model.state.magCalibrationScale[1]); s.print(' ');
          s.print(_model.state.magCalibrationScale[2]); s.println(F("]"));
        }
        else if(strcmp_P(cmd.args[1], PSTR("gyro")) == 0)
        {
          if(!_model.isActive(MODE_ARMED)) _model.calibrateGyro();
          s.println(F("OK"));
        }
        else if(strcmp_P(cmd.args[1], PSTR("mag")) == 0)
        {
          if(!_model.isActive(MODE_ARMED)) _model.calibrateMag();
          s.println(F("OK"));
        }
        else if(strcmp_P(cmd.args[1], PSTR("reset_accel")) == 0 || strcmp_P(cmd.args[1], PSTR("reset_all")) == 0)
        {
          _model.state.accelBias = VectorFloat();
          s.println(F("OK"));
        }
        else if(strcmp_P(cmd.args[1], PSTR("reset_gyro")) == 0 || strcmp_P(cmd.args[1], PSTR("reset_all")) == 0)
        {
          _model.state.gyroBias = VectorFloat();
          s.println(F("OK"));
        }
        else if(strcmp_P(cmd.args[1], PSTR("reset_mag")) == 0 || strcmp_P(cmd.args[1], PSTR("reset_all")) == 0)
        {
          _model.state.magCalibrationOffset = VectorFloat();
          _model.state.magCalibrationScale = VectorFloat(1.f, 1.f, 1.f);
          s.println(F("OK"));
        }
      }
      else if(strcmp_P(cmd.args[0], PSTR("preset")) == 0)
      {
        if(!cmd.args[1])
        {
          s.println(F("Available presets: scaler, modes, micrus, brobot"));
        }
        else if(strcmp_P(cmd.args[1], PSTR("scaler")) == 0)
        {
          _model.config.scaler[0].dimension = (ScalerDimension)(ACT_INNER_P | ACT_AXIS_PITCH | ACT_AXIS_ROLL);
          _model.config.scaler[0].channel = 5;
          _model.config.scaler[0].minScale = 25; //%
          _model.config.scaler[0].maxScale = 400;

          _model.config.scaler[1].dimension = (ScalerDimension)(ACT_INNER_I | ACT_AXIS_PITCH | ACT_AXIS_ROLL);
          _model.config.scaler[1].channel = 6;
          _model.config.scaler[1].minScale = 25; //%
          _model.config.scaler[1].maxScale = 400;

          _model.config.scaler[2].dimension = (ScalerDimension)(ACT_INNER_D | ACT_AXIS_PITCH | ACT_AXIS_ROLL);
          _model.config.scaler[2].channel = 7;
          _model.config.scaler[2].minScale = 25; //%
          _model.config.scaler[2].maxScale = 400;

          s.println(F("OK"));
        }
        else if(strcmp_P(cmd.args[1], PSTR("modes")) == 0)
        {
          _model.config.conditions[0].id = MODE_ARMED;
          _model.config.conditions[0].ch = AXIS_AUX_1 + 0;
          _model.config.conditions[0].min = 1700;
          _model.config.conditions[0].max = 2100;

          _model.config.conditions[1].id = MODE_ANGLE;
          _model.config.conditions[1].ch = AXIS_AUX_1 + 0; // aux1
          _model.config.conditions[1].min = 1900;
          _model.config.conditions[1].max = 2100;

          _model.config.conditions[2].id = MODE_AIRMODE;
          _model.config.conditions[2].ch = 0; // aux1
          _model.config.conditions[2].min = (1700 - 900) / 25;
          _model.config.conditions[2].max = (2100 - 900) / 25;

          s.println(F("OK"));
        }
        else if(strcmp_P(cmd.args[1], PSTR("micrus")) == 0)
        {
          s.println(F("OK"));
        }
        else if(strcmp_P(cmd.args[1], PSTR("brobot")) == 0)
        {
          s.println(F("OK"));
        }
        else
        {
          s.println(F("NOT OK"));
        }
      }
      else if(strcmp_P(cmd.args[0], PSTR("load")) == 0)
      {
        _model.load();
        s.println(F("OK"));
      }
      else if(strcmp_P(cmd.args[0], PSTR("save")) == 0)
      {
        ESPFC_SAVE_TRACE("CLI enter / before model save");
        _model.save();
        ESPFC_SAVE_TRACE("CLI after model save / before reply");
        s.println(F("# Saved, type reboot to apply changes"));
        s.println();
      }
      else if(strcmp_P(cmd.args[0], PSTR("eeprom")) == 0)
      {
        /*
        int start = 0;
        if(cmd.args[1])
        {
          start = std::max(String(cmd.args[1]).toInt(), 0L);
        }

        for(int i = start; i < start + 32; ++i)
        {
          uint8_t v = EEPROM.read(i);
          if(v <= 0xf) s.print('0');
          s.print(v, HEX);
          s.print(' ');
        }
        s.println();

        for(int i = start; i < start + 32; ++i)
        {
          s.print((int8_t)EEPROM.read(i));
          s.print(' ');
        }
        s.println();
        */
      }
      else if(strcmp_P(cmd.args[0], PSTR("scaler")) == 0)
      {
        for(size_t i = 0; i < SCALER_COUNT; i++)
        {
          uint32_t mode = _model.config.scaler[i].dimension;
          if(!mode) continue;
          short c = _model.config.scaler[i].channel;
          float v = _model.state.input[c];
          float min = _model.config.scaler[i].minScale * 0.01f;
          float max = _model.config.scaler[i].maxScale * 0.01f;
          float scale = Math::map3(v, -1.f, 0.f, 1.f, min, min < 0 ? 0.f : 1.f, max);
          s.print(F("scaler: "));
          s.print(i);
          s.print(' ');
          s.print(mode);
          s.print(' ');
          s.print(min);
          s.print(' ');
          s.print(max);
          s.print(' ');
          s.print(v);
          s.print(' ');
          s.println(scale);
        }
      }
      else if(strcmp_P(cmd.args[0], PSTR("mixer")) == 0)
      {
        const MixerConfig& mixer = _model.state.currentMixer;
        s.print(F("set mix_outputs "));
        s.println(mixer.count);
        Param p;
        for(size_t i = 0; i < MIXER_RULE_MAX; i++)
        {
          s.print(F("set mix_"));
          s.print(i);
          s.print(' ');
          p.print(s, mixer.mixes[i]);
          s.println();
          if(mixer.mixes[i].src == MIXER_SOURCE_NULL) break;
        }
      }
      else if(strcmp_P(cmd.args[0], PSTR("status")) == 0)
      {
        printVersion(s);
        s.println();
        if(!strcmp(cmd.args[0],"build_info"))s.println(F("compiled=" __DATE__ " " __TIME__));
        s.println(F("STATUS: "));
        printStats(s);
        s.println();

        Device::GyroDevice * gyro = _model.state.gyroDev;
        Device::BaroDevice * baro = _model.state.baroDev;
        Device::MagDevice  * mag  = _model.state.magDev;
        s.print(F("     devices: "));
        if(gyro)
        {
          s.print(FPSTR(Device::GyroDevice::getName(gyro->getType())));
          s.print('/');
          s.print(FPSTR(Device::BusDevice::getName(gyro->getBus()->getType())));
        }
        else
        {
          s.print(F("NO_GYRO"));
        }

        Device::AccelDevice * accel = _model.state.accelDev;
        if(accel)
        {
          s.print(F(", "));
          s.print(FPSTR(Device::AccelDevice::getName(accel->getAccelType())));
          s.print(F(" ACCEL/"));
          s.print(FPSTR(Device::BusDevice::getName(accel->getBus()->getType())));
        }
        else s.print(F(", NO_ACCEL"));

        if(baro)
        {
          s.print(F(", "));
          s.print(FPSTR(Device::BaroDevice::getName(baro->getType())));
          s.print('/');
          s.print(FPSTR(Device::BusDevice::getName(baro->getBus()->getType())));
        }
        else
        {
          s.print(F(", NO_BARO"));
        }

        if(mag)
        {
          s.print(F(", "));
          s.print(FPSTR(Device::MagDevice::getName(mag->getType())));
          if(mag->getType() == MAG_LSM303DLHC) s.print(F(" MAG"));
          s.print('/');
          s.print(FPSTR(Device::BusDevice::getName(mag->getBus()->getType())));
        }
        else
        {
          s.print(F(", NO_MAG"));
        }
        s.println();

        s.print(F("       input: "));
        s.print(_model.state.inputFrameRate);
        s.print(F(" Hz, "));
        s.print(_model.state.inputAutoFreq);
        s.print(F(" Hz, "));
        s.println(_model.state.inputAutoFactor);

        static const char* armingDisableNames[] = {
          PSTR("NO_GYRO"), PSTR("FAILSAFE"), PSTR("RX_FAILSAFE"), PSTR("BAD_RX_RECOVERY"),
          PSTR("BOXFAILSAFE"), PSTR("RUNAWAY_TAKEOFF"), PSTR("CRASH_DETECTED"), PSTR("THROTTLE"),
          PSTR("ANGLE"), PSTR("BOOT_GRACE_TIME"), PSTR("NOPREARM"), PSTR("LOAD"),
          PSTR("CALIBRATING"), PSTR("CLI"), PSTR("CMS_MENU"), PSTR("BST"),
          PSTR("MSP"), PSTR("PARALYZE"), PSTR("GPS"), PSTR("RESC"),
          PSTR("RPMFILTER"), PSTR("REBOOT_REQUIRED"), PSTR("DSHOT_BITBANG"), PSTR("ACC_CALIBRATION"),
          PSTR("MOTOR_PROTOCOL"), PSTR("ARM_SWITCH")
        };
        const size_t armingDisableNamesLength = sizeof(armingDisableNames) / sizeof(armingDisableNames[0]);

        s.print(F("arming flags:"));
        for(size_t i = 0; i < armingDisableNamesLength; i++)
        {
          if(_model.state.armingDisabledFlags & (1 << i)) {
            s.print(' ');
            s.print(armingDisableNames[i]);
          }
        }
        s.println();
        s.print(F(" rescue mode: "));
        s.print(_model.state.rescueConfigMode);
        s.println();

        s.print(F("      uptime: "));
        s.print(millis() * 0.001, 1);
        s.println();
      }
      else if(strcmp_P(cmd.args[0], PSTR("stats")) == 0)
      {
        printVersion(s);
        s.println();
        if(!strcmp(cmd.args[0],"build_info"))s.println(F("compiled=" __DATE__ " " __TIME__));
        printStats(s);
        s.println();
        for(int i = 0; i < COUNTER_COUNT; ++i)
        {
          StatCounter c = (StatCounter)i;
          int time = lrintf(_model.state.stats.getTime(c));
          float load = _model.state.stats.getLoad(c);
          int freq = lrintf(_model.state.stats.getFreq(c));
          int real = lrintf(_model.state.stats.getReal(c));
          if(freq == 0) continue;

          s.print(FPSTR(_model.state.stats.getName(c)));
          s.print(": ");
          if(time < 100) s.print(' ');
          if(time < 10) s.print(' ');
          s.print(time);
          s.print("us,  ");

          if(real < 100) s.print(' ');
          if(real < 10) s.print(' ');
          s.print(real);
          s.print("us/i,  ");

          if(load < 10) s.print(' ');
          s.print(load, 1);
          s.print("%,  ");

          if(freq < 1000) s.print(' ');
          if(freq < 100) s.print(' ');
          if(freq < 10) s.print(' ');
          s.print(freq);
          s.print(" Hz");
          s.println();
        }
        s.print(F("  TOTAL: "));
        s.print((int)(_model.state.stats.getCpuTime()));
        s.print(F("us, "));
        s.print(_model.state.stats.getCpuLoad(), 1);
        s.print(F("%"));
        s.println();
      }
      else if(strcmp_P(cmd.args[0], PSTR("reboot")) == 0 || strcmp_P(cmd.args[0], PSTR("exit")) == 0)
      {
        _active = false;
        Hardware::restart(_model);
      }
      else if(strcmp_P(cmd.args[0], PSTR("defaults")) == 0)
      {
        _model.reset();
      }
      else if(strcmp_P(cmd.args[0], PSTR("motors")) == 0)
      {
        s.print(PSTR("count: "));
        s.println(getMotorCount());
        for (size_t i = 0; i < 8; i++)
        {
          s.print(i);
          s.print(PSTR(": "));
          if (i >= OUTPUT_CHANNELS || _model.config.pin[i + PIN_OUTPUT_0] == -1)
          {
            s.print(-1);
            s.print(' ');
            s.println(0);
          } else {
            s.print(_model.config.pin[i + PIN_OUTPUT_0]);
            s.print(' ');
            s.println(_model.state.outputUs[i]);
          }
        }
      }
      else if(strcmp_P(cmd.args[0], PSTR("logs")) == 0)
      {
        s.print(_model.logger.c_str());
        s.print(PSTR("total: "));
        s.println(_model.logger.length());
      }
#ifdef USE_FLASHFS
      else if(strcmp_P(cmd.args[0], PSTR("flash")) == 0)
      {
        if(!cmd.args[1])
        {
          size_t total = flashfsGetSize();
          size_t used = flashfsGetOffset();
          s.printf("total: %d\r\n", total);
          s.printf(" used: %d\r\n", used);
          s.printf(" free: %d\r\n", total - used);
        }
        else if(strcmp_P(cmd.args[1], PSTR("partitions")) == 0)
        {
          Device::FlashDevice::partitions(s);
        }
        else if(strcmp_P(cmd.args[1], PSTR("journal")) == 0)
        {
          const FlashfsRuntime* flashfs = flashfsGetRuntime();
          FlashfsJournalItem journal[16];
          flashfsJournalLoad(journal, 0, 16);
          for(size_t i = 0; i < 16; i++)
          {
            const auto& it = journal[i];
            const auto& itr = flashfs->journal[i];
            s.printf("%02d: %08X : %08X / %08X : %08X\r\n",i , it.logBegin, it.logEnd, itr.logBegin, itr.logEnd);
          }
          s.printf("current: %d\r\n", flashfs->journalIdx);
        }
        else if(strcmp_P(cmd.args[1], PSTR("erase")) == 0)
        {
          flashfsEraseCompletely();
        }
        else if(strcmp_P(cmd.args[1], PSTR("test")) == 0)
        {
          const char * data = "flashfs-test";
          flashfsWrite((const uint8_t*)data, strlen(data), true);
          flashfsFlushAsync(true);
          flashfsClose();
        }
        else if(strcmp_P(cmd.args[1], PSTR("print")) == 0)
        {
          size_t addr = 0;
          if(cmd.args[2])
          {
            addr = String(cmd.args[2]).toInt();
          }
          size_t size = 0;
          if(cmd.args[3])
          {
            size = String(cmd.args[3]).toInt();
          }
          size = Math::clamp(size, 8u, 128 * 1024u);
          size_t chunk_size = 256;

          uint8_t* data = new uint8_t[chunk_size];
          while(size)
          {
            size_t len = std::min(size, chunk_size);
            flashfsReadAbs(addr, data, len);
            s.write(data, len);

            if(size > chunk_size)
            {
              size -= chunk_size;
              addr += chunk_size;
            }
            else break;
          }
          s.println();
          delete[] data;
        }
        else
        {
          s.println(F("wrong param!"));
        }
      }
#endif
      else
      {
        s.print(F("unknown command: "));
        s.println(cmd.args[0]);
      }
      s.println();
    }

  private:
    void print(const Param& param, Stream& s)
    {
      s.print(F("set "));
      s.print(FPSTR(param.name));
      s.print(' ');
      param.print(s);
      s.println();
    }

    void printVersion(Stream& s)
    {
      s.print(boardIdentifier);
      s.print(' ');
      s.print(targetName);
      s.print(' ');
      s.print(targetVersion);
      s.print(' ');
      s.print(shortGitRevision);
      s.print(' ');
      s.print(buildDate);
      s.print(' ');
      s.print(buildTime);
      s.print(' ');
      s.print(API_VERSION_MAJOR);
      s.print('.');
      s.print(API_VERSION_MINOR);
      s.print(' ');
      s.print(__VERSION__);
      s.print(' ');
      s.print(__cplusplus);
    }

    void printStats(Stream& s)
    {
      s.print(F("    cpu freq: "));
      s.print(targetCpuFreq());
      s.println(F(" MHz"));

      s.print(F("  gyro clock: "));
      s.print(_model.state.gyroClock);
      s.println(F(" Hz"));

      s.print(F("   gyro rate: "));
      s.print(_model.state.gyroTimer.rate);
      s.println(F(" Hz"));

      s.print(F("   loop rate: "));
      s.print(_model.state.loopTimer.rate);
      s.println(F(" Hz"));

      s.print(F("  mixer rate: "));
      s.print(_model.state.mixerTimer.rate);
      s.println(F(" Hz"));

      s.print(F("  accel rate: "));
      s.print(_model.state.accelTimer.rate);
      s.println(F(" Hz"));

      s.print(F("   baro rate: "));
      s.print(_model.state.baroRate);
      s.println(F(" Hz"));

      s.print(F("    mag rate: "));
      s.print(_model.state.magTimer.rate);
      s.println(F(" Hz"));
      s.print(F("   flow rate: "));
      s.print(_model.state.flow.rateHz);
      s.println(F(" Hz"));
    }

    Model& _model;
    Stream * _motionCalibrationStream = nullptr;
    Stream * _motionStreamPort = nullptr;
    Diagnostic::MotionStream _motionStream;
    Diagnostic::HeightDiagnostics _heightDiagnostics;
    Stream* _heightDiagnosticsPort=nullptr;
    Diagnostic::HeightCapture _heightCapture;
    Stream* _heightCapturePort=nullptr;
    Diagnostic::FlowRotationCapture _rotCapture;
    Diagnostic::FlowRotationConsensus _rotConsensus;
    bool _rotationSummaryPending=false,_rotationWasHoldout=false;
    Diagnostic::FlowQuality _flowQuality;
    Diagnostic::FlowBiasValidation _flowBiasValidation;
    Diagnostic::FlowTranslationCalibration _axisCalibration;
    // Shared only by synchronous CLI command execution on the serial task.
    // Never place this scratch array in execute(): every command, including save,
    // would otherwise reserve its maximum branch frame before reaching NVS.
    Diagnostic::GyroAngleTest _gyroAngleTest;
    char _cliScratch[4096] = {};
    Utils::BufferedTx<8192> _flowStatusTx;
    Stream* _flowStatusPort=nullptr;
    Utils::BufferedTx<1600> _captureTx;
    Stream* _rotCapturePort=nullptr;
    Diagnostic::IrStream _irStream;
    Stream* _irStreamPort=nullptr;
    Diagnostic::FlowHoldCapture _flowCapture;
    Stream * _flowCapturePort = nullptr;
    const Param * _params;
    bool _ignore;
    bool _active;
};

}

#endif
