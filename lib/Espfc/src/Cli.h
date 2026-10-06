#ifdef ESPFC_BUILD_ID_AVAILABLE
#include "ESPFCBuildIdentity.h"
#endif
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
#include "HeightCapture.h"
#include "HeightDiagnostics.h"
#include "HeightNativeReplay.h"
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
                                                  PSTR("DYN_IDLE"), PSTR("FF_LIMIT"), PSTR("FF_INTERPOLATED"), PSTR("BLACKBOX_OUTPUT"), PSTR("GYRO_SAMPLE"), PSTR("RX_TIMING"), PSTR("FLOW_PITCH"), PSTR("FLOW_LATERAL"), PSTR("FLOW_PI"), PSTR("FLOW_HEIGHT"), PSTR("FLOW_ROTATION"), PSTR("HEIGHT_ESTIMATOR"), PSTR("I2C_HEALTH"), PSTR("FLOW_TIMING"), PSTR("PITCH_AUTHORITY"), PSTR("FLOW_ROLL"), PSTR("CONTROL_TIMING"), NULL };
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
        Param(PSTR("flow_scale_x"), &_model.flowHoldConfig.velocity.scaleX),
        Param(PSTR("flow_scale_y"), &_model.flowHoldConfig.velocity.scaleY),
        Param(PSTR("flow_vel_yaw_max_dps"), &_model.flowHoldConfig.yawMaxRateDps),
        Param(PSTR("flow_zero_max_stddev"), &_model.flowHoldConfig.zeroMaxStddev),
        Param(PSTR("flow_height_fallback_m"), &_model.flowHoldConfig.heightFallback),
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

        Param(PSTR("mixer_sync"), &c.mixerSync),
        Param(PSTR("mixer_type"), &c.mixerType, mixerTypeChoices),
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
    { _motionStream.observe(now, _model.state.flow); }

    void onFlowDiagnosticFrame(uint32_t now, bool timingReliable)
    { _motionStream.onFrame(now, _model.state.flow, _model.motion, timingReliable);
      _rotCapture.observe(_model.motion.controlVelocity,now,_model.isActive(MODE_ARMED)); }

    void updateMotionCalibration()
    {
      if(_heightNativeReplay.busy()) return;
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
    void recordHeightContext(uint32_t now) {_heightNativeReplay.context(now,_model.isActive(MODE_ARMED),_model.heightEstimator);}
    void recordHeightImu(const Diagnostic::ImuSample& p,uint32_t now) {_heightNativeReplay.imu(p,now);}
    void recordHeightPressure(const Diagnostic::HeightPressureSample& p,uint32_t now) {_heightNativeReplay.pressure(p,now);}
    void recordHeightTick(uint32_t now) {_heightNativeReplay.tick(now);}
    void verifyHeightReplay(uint32_t now) {_heightNativeReplay.verify(now,_model.heightEstimator);}
    void serviceHeightReplay(uint32_t now) {
      if(!_active)_heightNativeReplay.stop();
      _heightNativeReplay.serviceTime(now,_model.isActive(MODE_ARMED),_model.heightEstimator);
      if(_heightNativePort)_heightNativeReplay.pump(*_heightNativePort);
      if(!_heightNativeReplay.busy())_heightNativePort=nullptr;
    }
    void observeHeightPressure(const Diagnostic::HeightPressureSample& p,uint32_t now) {_heightDiagnostics.pressure(p,_model.heightEstimator,now,_model.isActive(MODE_ARMED));}
    void observeHeightImu(const Diagnostic::ImuSample& p,uint32_t now) {_heightDiagnostics.imu(p,_model.heightEstimator,now,_model.isActive(MODE_ARMED));}
    void updateFlowCapture(uint32_t nowUs)
    {
      if(!_active&&_heightDiagnostics.busy()){_heightDiagnostics.cancel();_heightDiagnosticsPort=nullptr;}
      _heightDiagnostics.tick(nowUs,_model.isActive(MODE_ARMED),&_model.heightEstimator);
      if(!_active && (_heightCapture.busy() || _heightDiagnostics.busy())){_heightCapture.cancel();_heightCapturePort=nullptr;}
      _heightCapture.tick(nowUs,_model.isActive(MODE_ARMED),_model.heightEstimator.state);
      if(!_active && (_rotCapture.busy() || (_heightCapture.busy() || _heightDiagnostics.busy()) || _captureTx.size())) {_rotCapture.cancel();_rotCapturePort=nullptr;}
      _rotCapture.tick(nowUs,_model.isActive(MODE_ARMED));
      if(!_active && _flowCapture.busy()) { _flowCapture.cancel(); _flowCapturePort=nullptr; }
      _flowCapture.tick(millis(), nowUs, _model.isActive(MODE_ARMED), _model.flowHoldTelemetry, _model.flowHoldConfig.timeoutMs);
    }

    bool serviceFlowCapture(Device::SerialDevice& port, bool commandPartial)
    {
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
      if(_rotCapturePort==&port && _rotCapture.state==Diagnostic::FlowRotationCapture::DUMPING && !_model.isActive(MODE_ARMED) && !commandPartial && !port.available()) {
        if(_captureTx.size()) {_captureTx.pump(port,port.availableForWrite());return true;}
        char row[1600];
        if(_rotCapture.row(row,sizeof(row))) {for(const char* c=row;*c;++c)_captureTx.write(uint8_t(*c));_captureTx.pump(port,port.availableForWrite());return true;}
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
      // Keep ASCII and configuration mutations out of the binary transaction.
      // CTRL-C cancels with a binary footer; no CLI echo while draining.
      if(_heightNativeReplay.busy()) {if(c==3)_heightNativeReplay.stop();return true;}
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
          PSTR("available commands:"), PSTR(" i2c_health"),
          PSTR(" help"), PSTR(" dump"), PSTR(" get param"), PSTR(" set param value ..."), PSTR(" cal [gyro]"),
          PSTR(" defaults"), PSTR(" save"), PSTR(" reboot"), PSTR(" scaler"), PSTR(" mixer"),
          PSTR(" build_info; control_timing_status; flow_roll_debug; flow_control_status; flow_timing_status; pitch_authority"),
          PSTR(" stats"), PSTR(" status"), PSTR(" devinfo"), PSTR(" version"), PSTR(" logs"),
          PSTR(" baro_debug (one diagnostic snapshot)"),
          PSTR(" flow_debug (one diagnostic snapshot)"),
          PSTR(" flow_reset (reset diagnostic accumulation only)"),
          PSTR(" flow_calibrate_zero (100 stationary samples, runtime bias)"),
          PSTR(" flow_calibration_status (startup/manual calibration validity, statistics and result)"),
          PSTR(" flow_zero_reset (clear runtime bias)"),
          PSTR(" flow_estimator_reset (reset diagnostic velocities)"),
          PSTR(" flow_estimator_debug (one motion snapshot)"),
          PSTR(" ir_debug; ir_status; ir_reset; ir_stream <seconds:1..3600>|status|off (hardware UART)"),
          PSTR(" height_flow_filter_tau <seconds>; height_stationary_damping_tau <seconds>; height_stationary_position_tau <seconds>"),
          PSTR(" height_status; height_calibration_status; height_counters; height_compare; height_estimator_reset; height_reset_all"),
          PSTR(" height_baro_characterize <5..30>; height_accel_characterize <5..30>; height_observer_capture <1..10>; height_soak <1..60>; height_diagnostic_status; height_diagnostic_cancel"),
          PSTR(" height_analyze <relative_m>; height_step_analyze <low_m> <high_m>"),
          PSTR(" height_native_capture <1..60> (binary host recorder; CTRL-C cancels)"),
          PSTR(" height_debug; flow_height_debug; height_calibrate_ground; height_capture <1..10>; height_capture_status; height_capture_cancel"),
          PSTR(" flow_translation_capture <1..10>; flow_translation_capture_status; flow_translation_capture_cancel; flow_translation_analyze X|Y <signed_m>; flow_velocity_preview"),
          PSTR(" flow_velocity_debug; flow_velocity_status; flow_log_status; flow_rot_capture <1..10>; flow_rot_capture_status; flow_rot_capture_cancel"),
          PSTR(" flow_hold_debug; flow_hold_stream <seconds:1..3600> (two-axis hold; disarmed preview only)"),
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
      else if(strcmp_P(cmd.args[0], PSTR("flow_velocity_debug"))==0 || strcmp_P(cmd.args[0], PSTR("flow_velocity_status"))==0) {
        char row[2000];_model.motion.controlVelocity.format(row,sizeof(row));s.print(row);
        const auto preview=_model.motion.selectedControlHeight(micros(),true);
        std::snprintf(row,sizeof(row),"armed_height_preview_valid=%d armed_height_preview_source=%u armed_height_preview_m=%.7g preview_only=1\n",int(preview.valid),unsigned(preview.source),double(preview.meters));s.print(row);
        s.print(F("snapshot_age_ms="));s.println(uint32_t(micros()-_model.motion.controlVelocity.timestampUs)/1000u);
        const auto& t=_model.flowHoldTelemetry;
        std::snprintf(row,sizeof(row),"new_velocity_sample_valid=%d cached_velocity_valid=%d cached_velocity_age_ms=%lu velocity_valid_for_control=%d correction_held_from_last_valid_sample=%d cached_velocity_lateral=%.7g cached_velocity_longitudinal=%.7g\n",int(t.newVelocitySampleValid),int(t.cachedVelocityValid),(unsigned long)t.cachedVelocityAgeMs,int(t.velocityValidForControl),int(t.correctionHeld),double(t.cachedLateral),double(t.cachedLongitudinal));s.print(row);
        std::snprintf(row,sizeof(row),"mode=%s target_lateral=0 target_longitudinal=0 P_lateral_deg=%.7g I_lateral_deg=%.7g P_longitudinal_deg=%.7g I_longitudinal_deg=%.7g roll_correction_deg=%.7g pitch_correction_deg=%.7g roll_active=%d pitch_active=%d preview_P_roll_deg=%.7g preview_P_pitch_deg=%.7g\n",t.controlMode?"VELOCITY_PI":"DIRECT",double(t.velocityPX),double(t.velocityIX),double(t.velocityPY),double(t.velocityIY),double(t.correction),double(t.pitchCorrection),int(t.active),int(t.pitchActive),double(t.previewRoll),double(t.previewPitch));s.print(row);
      }
      else if(!strcmp(cmd.args[0],"control_timing_status")) {
        Diagnostic::ControlTiming d;
        if(!_model.controlTimingMailbox.read(d)){s.println(F("CONTROL_TIMING snapshot busy; retry"));return;}
        char row[600];
        std::snprintf(row,sizeof(row),"timestamp_us=%lu snapshot_age_us=%lu gyro_fresh_this_cycle=%d gyro_reused_this_cycle=%d pid_executed_this_cycle=%d\n",(unsigned long)d.timestamp,(unsigned long)(micros()-d.timestamp),int(d.fresh),int(d.reused),int(d.pidExecuted));s.print(row);
        std::snprintf(row,sizeof(row),"total_control_cycles=%llu total_fresh_gyro_samples=%llu total_cycles_without_fresh_gyro=%llu maximum_consecutive_cycles_without_fresh_gyro=%lu total_pid_updates=%llu total_pid_updates_without_fresh_gyro=%llu\n",(unsigned long long)d.cycles,(unsigned long long)d.freshSamples,(unsigned long long)d.withoutFresh,(unsigned long)d.maxConsecutive,(unsigned long long)d.pidUpdates,(unsigned long long)d.pidReused);s.print(row);
        const Diagnostic::TimingInterval* intervals[]={&d.loop,&d.gyro,&d.pid,&d.motor};
        const char* names[]={"loop","fresh_gyro","pid","motor_update"};
        for(unsigned i=0;i<4;++i){const auto& v=*intervals[i];
          std::snprintf(row,sizeof(row),"%s_dt_us=%lu min_us=%lu max_us=%lu average_us=%.3f intervals=%llu last_event_us=%lu\n",names[i],(unsigned long)v.dt,(unsigned long)(v.count?v.minimum:0),(unsigned long)v.maximum,v.average(),(unsigned long long)v.count,(unsigned long)v.last);s.print(row);}
        std::snprintf(row,sizeof(row),"pid_dt_source=GYRO_SAMPLE_ELAPSED_NOMINAL_FIRST_OR_INVALID last_executed_pid_internal_dt_us=%.3f motor_update_kind=SOFTWARE_APPLY_NOT_ELECTRICAL_PULSE\n",double(d.configuredPidDt)*1000000.0);s.print(row);
      }
      else if(!strcmp(cmd.args[0],"flow_roll_debug")) {
        Blackbox::FlowRollDiag d;
        if(!_model.flowRollDiagMailbox.read(d)){s.println(F("FLOW_ROLL snapshot unavailable"));return;}
        char row[1100];
        std::snprintf(row,sizeof(row),"timestamp_us=%lu lateral_velocity_mps=%.7g flow_roll_correction_deg=%.7g base_desired_roll_deg=%.7g final_desired_roll_deg=%.7g measured_roll_deg=%.7g desired_roll_rate_dps=%.7g gyro_roll_rate_dps=%.7g velocity_valid=%d cached_velocity_valid=%d cached_velocity_age_ms=%lu correction_active=%d correction_held=%d rejection_reason=%s angle_active=%d airmode_selected=%d flow_hold_enable=%d control_mode=%s\n",(unsigned long)d.timestampUs,double(d.lateral),double(d.correction),double(d.base),double(d.final),double(d.measured),double(d.desiredRate),double(d.gyroRate),int(bool(d.flags&4)),int(bool(d.flags&8)),(unsigned long)d.cacheAgeMs,int(bool(d.flags&16)),int(bool(d.flags&128)),flowRejectName(d.rejection),int(bool(d.flags&32)),int(bool(d.flags&64)),int(bool(d.flags&1)),d.flags&2?"VELOCITY_PI":"DIRECT");s.print(row);
      }
      else if(!strcmp(cmd.args[0],"flow_control_status")) {
        s.print(F("angle_active="));s.println(int(_model.isActive(MODE_ANGLE)));
        s.print(F("airmode_selected="));s.println(int(_model.isSwitchActive(MODE_AIRMODE)));
        s.print(F("mode_requirement="));s.println(_model.isActive(MODE_ANGLE)?F("ANGLE_OK"):F("ANGLE_REQUIRED: AIRMODE alone does not enable FLOW HOLD"));
        s.print(F("pitch_inactive_reason="));s.println(_model.flowHoldTelemetry.pitchReason);
        s.print(F("level_p="));s.println(_model.config.pid[FC_PID_LEVEL].P);
        s.print(F("level_gain_per_s="));s.println(_model.state.outerPid[AXIS_PITCH].Kp);
        s.print(F("pitch_rate_for_10deg_error_dps="));s.println(_model.state.outerPid[AXIS_PITCH].Kp*10.f);
      }
      else if(!strcmp(cmd.args[0],"build_info")) {
        printVersion(s);s.println();s.print(F("compiled=" __DATE__ " " __TIME__));s.println();
        s.print(F("config_schema="));s.println(CONFIG_STORAGE_VERSION);
        s.println(F("feature_build=flow-reliability-interval-v1"));
#ifdef ESPFC_BUILD_ID_AVAILABLE
        s.println(F("git=" ESPFC_BUILD_GIT));s.println(F("source_id=" ESPFC_BUILD_SOURCE_ID));
#endif
      }
      else if(!strcmp(cmd.args[0],"flow_timing_status")) {
        const auto& m=_model.motion;const auto& v=m.lastRejectedVelocity;char row[1200];
        s.print(F("current_rejection="));s.println(flowRejectName(m.controlVelocity.rejection));
        s.print(F("yaw_rate_dps="));s.println(Math::toDeg(m.imu.gyro.z));
        s.print(F("flow_vel_yaw_max_dps="));s.println(m.yawMaxRateDps);
        s.print(F("attitude_guard="));s.println(flowRejectName(m.attitudeRejection()));
        std::snprintf(row,sizeof(row),"velocity_frames_received=%lu velocity_frames_accepted=%lu velocity_frames_rejected=%lu gyro_queue_dropped=%lu\nlast_rejection_reason=%s flow_dt_s=%.7g gyro_dt_s=%.7g interval_mismatch_s=%.7g flow_timestamp_us=%lu gyro_window_start_us=%lu gyro_window_end_us=%lu gyro_age_us=%lu flow_age_ms=%lu\n",(unsigned long)m.velocityFramesReceived,(unsigned long)m.velocityFramesAccepted,(unsigned long)m.velocityFramesRejected,(unsigned long)_model.flowGyroQueue.dropped.load(),flowRejectName(v.rejection),double(v.dt),double(v.gyroDt),double(v.gyroDt-v.dt),(unsigned long)v.timestampUs,(unsigned long)v.gyroWindowStart,(unsigned long)v.gyroWindowEnd,(unsigned long)v.gyroAgeUs,(unsigned long)v.flowAgeMs);s.print(row);
        for(unsigned i=1;i<unsigned(FlowReject::COUNT);++i){s.print(flowRejectName(FlowReject(i)));s.print('=');s.println((unsigned long)m.velocityRejections[i]);}
      }
      else if(!strcmp(cmd.args[0],"pitch_authority")) {
        const auto& a=_model.mixerAuthority;const auto& t=_model.flowHoldTelemetry;char row[1400];
        std::snprintf(row,sizeof(row),"pilot_pitch_deg=%.7g flow_pitch_deg=%.7g desired_pitch_deg=%.7g measured_pitch_deg=%.7g angle_error_deg=%.7g desired_rate_deg_s=%.7g gyro_pitch_deg_s=%.7g rate_error_deg_s=%.7g pitch_P=%.7g pitch_I=%.7g pitch_D=%.7g pitch_pid_output=%.7g mixer_pitch_requested=%.7g mixer_pitch_applied=%.7g mixer_roll=%.7g mixer_yaw=%.7g collective_requested=%.7g collective_applied=%.7g shift=%.7g scale=%.7g high_saturation=%d low_saturation=%d M1=%d M2=%d M3=%d M4=%d\n",double(t.basePitch),double(t.pitchCorrection),double(Math::toDeg(_model.state.desiredAngle.y)),double(Math::toDeg(_model.state.angle.y)),double(Math::toDeg(_model.state.desiredAngle.y-_model.state.angle.y)),double(Math::toDeg(_model.state.desiredRate[AXIS_PITCH])),double(Math::toDeg(_model.state.gyro.y)),double(Math::toDeg(_model.state.desiredRate[AXIS_PITCH]-_model.state.gyro.y)),double(_model.state.innerPid[AXIS_PITCH].pTerm),double(_model.state.innerPid[AXIS_PITCH].iTerm),double(_model.state.innerPid[AXIS_PITCH].dTerm),double(_model.state.output[AXIS_PITCH]),double(a.requestedPitch),double(a.appliedPitch),double(a.requestedRoll),double(a.requestedYaw),double(a.requestedThrust),double(a.appliedThrust),double(a.shift),double(a.scale),int(a.high),int(a.low),int(_model.state.outputUs[0]),int(_model.state.outputUs[1]),int(_model.state.outputUs[2]),int(_model.state.outputUs[3]));s.print(row);
      }
      else if(!strcmp(cmd.args[0],"i2c_health")) {
        const uint32_t now=micros();const auto& h=_model.sensorHealth;const auto* b=h.bus;
        auto value=[&s](const char* name,uint32_t v){s.print(name);s.print('=');s.println(static_cast<unsigned long>(v));};
        value("bus_healthy",b&&b->healthy.load());
        auto address=[&](const char* name,const Device::BusAwareDevice* d){if(d){s.print(name);s.print(F("_bus_address="));s.println(unsigned(d->getAddress()));}};
        address("gyro",_model.state.gyroDev);address("accel",_model.state.accelDev);address("mag",_model.state.magDev);address("baro",_model.state.baroDev);
        auto sensor=[&](const char* name,const SensorFreshness& f,uint32_t timeout){
          s.print(name);s.print(F("_age_us="));if(!f.samples.load())s.println(F("N/A"));else s.println(static_cast<unsigned long>(f.age(now)));
          s.print(name);s.print(F("_age_ms="));if(!f.samples.load())s.println(F("N/A"));else s.println(static_cast<unsigned long>(f.age(now)/1000));
          s.print(name);s.print(F("_last_success_us="));s.println(static_cast<unsigned long>(f.lastUs.load()));
          s.print(name);s.print(F("_fresh="));s.println(int(f.fresh(now,timeout)));
          s.print(name);s.print(F("_failures_consecutive="));s.println(static_cast<unsigned long>(f.consecutive.load()));
          s.print(name);s.print(F("_failures_total="));s.println(static_cast<unsigned long>(f.failures.load()));
          s.print(name);s.print(F("_last_sample_failure_us="));s.println((unsigned long)f.lastFailureUs.load());
          s.print(name);s.print(F("_not_ready="));s.println(static_cast<unsigned long>(f.notReady.load()));
        };
        sensor("gyro",h.gyro,SensorHealth::GYRO_US);sensor("accel",h.accel,SensorHealth::ACCEL_US);sensor("baro",h.baro,SensorHealth::BARO_US);sensor("mag",h.mag,SensorHealth::MAG_US);
        value("total_i2c_failures",b?b->failures.load():0);value("recovery_attempts",b?b->attempts.load():0);value("recovery_successes",b?b->recovered.load():0);value("recovery_failures",b?b->recoveryFailed.load():0);
        if(b)for(const auto& d:b->devices){if(d.address==255)continue;s.print(F("device_address="));s.println((unsigned long)d.address.load());value("last_success_us",d.lastSuccessUs);value("last_failure_us",d.lastFailureUs);value("consecutive_failures",d.consecutive);value("total_failures",d.failures);value("last_failure_type",d.lastError);value("last_failure_register",d.lastRegister);value("last_failure_operation_1read_2write",d.lastOperation);value("last_failure_stage_1pointer_2request_3drain",d.lastStage);value("last_failure_duration_us",d.lastDurationUs);value("transaction_timeouts",d.timeouts);}
        value("last_error",b?b->lastError.load():0);value("last_error_address",b?b->lastAddress.load():0);value("last_error_register",b?b->lastRegister.load():0);
        value("gyro_stale_failsafe",h.gyroFailsafe.load());value("accel_stale_failsafe",h.accelFailsafe.load());value("gyro_stale_trips",h.gyroTrips.load());value("accel_stale_trips",h.accelTrips.load());
        s.println(F("error: 0=NONE 1=TX_BUFFER 2=ADDRESS_NACK 3=DATA_NACK 4=BUS_BUSY 5=CLOCK_TIMEOUT 6=SHORT_READ 7=IDENTITY_MISMATCH"));
        for(uint32_t i=h.eventCount>16?h.eventCount-16:0;i<h.eventCount;++i){const auto& e=h.events[i%16];s.print(SensorHealth::eventName(e.type));s.print(F(" timestamp_us="));s.print(static_cast<unsigned long>(e.us));s.print(e.type==3?F(" attempt="):(e.type==4||e.type==5)?F(" error="):F(" age_us="));s.println(static_cast<unsigned long>(e.value));}
      }
      else if(!strcmp(cmd.args[0],"height_native_capture")) {
        uint32_t seconds=0;
        if(!Diagnostic::MotionStream::parseDuration(cmd.args[1],seconds)||seconds>60){s.println(F("Usage: height_native_capture <1..60>; dedicated binary host recorder required"));return;}
        if(!_active||_heightDiagnostics.busy()||_heightCapture.busy()||_rotCapture.busy()||_flowCapture.busy()||_captureTx.size()||_motionStream.busy()||_irStream.busy()){s.println(F("Capture/stream busy"));return;}
        if(!_heightNativeReplay.start(seconds,micros(),_model.isActive(MODE_ARMED),_model.heightEstimator)){s.println(F("Native capture requires disarmed valid height and baseline"));return;}
        _heightNativePort=&s;s.println(F("HEIGHT NATIVE binary follows; CTRL-C cancels; no other CLI commands until footer"));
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
      else if(!strcmp(cmd.args[0],"height_flow_filter_tau")||!strcmp(cmd.args[0],"height_stationary_damping_tau")||!strcmp(cmd.args[0],"height_stationary_position_tau")) {
        if(_heightDiagnostics.busy()||_heightCapture.busy()||_rotCapture.busy()||_flowCapture.busy()){s.println(F("Capture busy"));return;}
        auto& e=_model.heightEstimator;float value=0;const bool position=!strcmp(cmd.args[0],"height_stationary_position_tau");
        if(_model.isActive(MODE_ARMED)||!Diagnostic::parseMotionNumber(cmd.args[1],value)||value<(position?.5f:.05f)||value>(position?10.f:2.f)){s.println(F("Disarmed only; tau seconds: 0.05..2, position 0.5..10"));return;}
        if(!strcmp(cmd.args[0],"height_flow_filter_tau"))e.flowFilterTau=value;else if(position)e.stationaryPositionTau=value;else e.stationaryVelocityTau=value;
        s.println(F("Runtime diagnostic tau updated; not saved; real-capture validation pending"));
      }
      else if(!strcmp(cmd.args[0],"height_status")||!strcmp(cmd.args[0],"height_compare")||!strcmp(cmd.args[0],"height_calibration_status")||!strcmp(cmd.args[0],"height_counters")) {
        const auto& e=_model.heightEstimator;const auto& h=e.state;const auto& c=e.counters;char row[2400];
        if(!strcmp(cmd.args[0],"height_calibration_status")) {
          const auto& g=e.ground.status;
          g.format(row,sizeof(row),h.baseline,h.stationary,h.gyroStationary,h.accelStationary);
        } else if(!strcmp(cmd.args[0],"height_counters")) {
          std::snprintf(row,sizeof(row),"baseline_acquired_count=%lu estimator_initialized_count=%lu fused_to_baro_fallback_count=%lu baro_fallback_to_fused_count=%lu height_invalid_count=%lu observer_recovery_count=%lu observer_divergence_count=%lu baro_outlier_count=%lu height_observer_math_error_count=%lu velocity_observer_math_error_count=%lu\n",(unsigned long)c.baselineAcquired,(unsigned long)c.initialized,(unsigned long)c.toFallback,(unsigned long)c.toFused,(unsigned long)c.invalid,(unsigned long)c.recovery,(unsigned long)c.divergence,(unsigned long)h.outliers,(unsigned long)c.heightMath,(unsigned long)c.velocityMath);
        } else if(!strcmp(cmd.args[0],"height_compare")) {
          std::snprintf(row,sizeof(row),"filtered_baro_relative_height=%.9g fused_relative_height=%.9g difference=%.9g baro_vertical_velocity=%.9g fused_vertical_velocity=%.9g baro_camera_height=%.9g fused_camera_height=%.9g fusion_valid=%d no_source_switch=1\n",double(h.filtered),double(h.height),double(h.height-h.filtered),double(h.baroVelocity),double(h.velocity),double(h.filtered+e.config.cameraOffset),double(h.height+e.config.cameraOffset),int(h.fusionValid));
        } else {
          std::snprintf(row,sizeof(row),"baseline=%s baro=%s age_ms=%lu accel=%s fusion=%s source=%s reason=%s\nrelative_height=%.7gm camera_height=%.7gm vertical_velocity=%.7gm/s\nbaro_filtered=%.7gm innovation=%.7gm accel_bias=%.7gm/s2 accel_after_bias=%.7gm/s2 stationary=%d\nairborne=%d flow_height_used=%.7gm\n",h.baseline?"VALID":"INVALID",h.baroValid?"VALID":"INVALID",(unsigned long)(uint32_t(micros()-h.baroUs)/1000),h.imuValid?"VALID":"INVALID",h.fusionValid?"VALID":"INVALID",h.source==2?"FUSED_BARO_IMU":h.source==3?"FILTERED_BARO_FALLBACK":"INVALID",h.reason,double(h.height),double(h.height+e.config.cameraOffset),double(h.velocity),double(h.filtered),double(h.filtered-h.height),double(h.accelBias),double(h.accelAfter),int(h.stationaryConfirmed),int(_model.flowHoldTelemetry.airborne),double(_model.motion.controlVelocity.height));
        }s.print(row);
        e.formatGroundStatus(row,sizeof(row));s.print(row);
        std::snprintf(row,sizeof(row),"raw_fused_height=%.9g flow_median_height=%.9g flow_filtered_relative_height=%.9g flow_camera_height=%.9g ground_confirmed=%d flow_filter_tau_s=%.4g stationary_velocity_tau_s=%.4g stationary_position_tau_s=%.4g\n",double(h.height),double(h.flowMedian),double(h.flowFiltered),double(h.flowFiltered+e.config.cameraOffset),int(h.groundConfirmed),double(e.flowFilterTau),double(e.stationaryVelocityTau),double(e.stationaryPositionTau));s.print(row);
      }
      else if(!strcmp(cmd.args[0],"height_estimator_reset")||!strcmp(cmd.args[0],"height_reset_all")) {
        if(_heightDiagnostics.busy()||_heightCapture.busy()||_rotCapture.busy()||_flowCapture.busy()){s.println(F("Capture busy"));return;}
        const bool armed=_model.isActive(MODE_ARMED);
        const bool ok=!strcmp(cmd.args[0],"height_reset_all")?_model.heightEstimator.calibrate(armed):_model.heightEstimator.reset(armed);
        s.println(ok?F("Height runtime reset; estimator_reset preserves baseline, reset_all clears it; nothing saved"):F("Rejected: armed"));
      }
      else if(!strcmp(cmd.args[0],"height_analyze")||!strcmp(cmd.args[0],"height_step_analyze")) {
        float a=0,b=0;char row[1600];if(!Diagnostic::parseMotionNumber(cmd.args[1],a)){s.println(F("Finite actual height required"));return;}
        if(!strcmp(cmd.args[0],"height_analyze")) {_heightCapture.analyze(a,row,sizeof(row));s.print(row);}
        else {if(!Diagnostic::parseMotionNumber(cmd.args[2],b)){s.println(F("Finite low high heights required"));return;}_heightCapture.stepAnalyze(a,b,false,row,sizeof(row));s.print(row);_heightCapture.stepAnalyze(a,b,true,row,sizeof(row));s.print(row);}
      }
      else if(!strcmp(cmd.args[0],"height_calibrate_ground")) {
        if((_heightCapture.busy() || _heightDiagnostics.busy())||_rotCapture.busy()||_flowCapture.busy()){s.println(F("Capture busy"));return;}
        s.println(_model.heightEstimator.calibrate(_model.isActive(MODE_ARMED))?F("Ground calibration collecting: remain stationary for >=4 s; sliding window, 20 s retry; use height_calibration_status."):F("Ground calibration rejected: armed"));
      }
      else if(!strcmp(cmd.args[0],"height_debug")||!strcmp(cmd.args[0],"flow_height_debug")) {
        const auto& h=_model.heightEstimator.state;const auto& t=_model.flowHoldTelemetry;
        char row[2000];
        std::snprintf(row,sizeof(row),"HEIGHT timestamp_us=%lu raw_pressure_pa=%.8g temperature_c=%.6g baro_raw_relative_height_m=%.7g baro_median_height_m=%.7g baro_filtered_height_m=%.7g baro_noise_mean_m=%.7g baro_noise_std_m=%.7g baro_innovation_m=%.7g innovation_rms_m=%.7g baro_trust=%.7g baro_valid=%d baro_outlier_count=%lu baro_age_ms=%lu accel_body_x=%.7g accel_body_y=%.7g accel_body_z=%.7g vertical_accel_raw_mps2=%.7g vertical_accel_filtered_mps2=%.7g vertical_accel_bias_mps2=%.7g estimated_height_m=%.7g estimated_vertical_velocity_mps=%.7g height_estimator_valid=%d height_source=%s reason=%s ground_baseline_valid=%d ground_pressure=%.8g ground_baseline_altitude_m=0 samples=%lu mean_pressure=%.8g pressure_stddev=%.7g result=%s airborne_gate_active=%d airborne_gate_reason=%s flow_height_used_m=%.7g flow_hold_active=%d\n",
          (unsigned long)h.timestampUs,double(h.pressure),double(h.temperature),double(h.raw),double(h.median),double(h.filtered),double(h.noiseMean),double(h.noiseStd),double(h.innovation),double(h.innovationRms),double(h.trust),int(h.baroValid),(unsigned long)h.outliers,(unsigned long)(uint32_t(micros()-h.baroUs)/1000),double(h.bodyX),double(h.bodyY),double(h.bodyZ),double(h.accelRaw),double(h.accelFiltered),double(h.accelBias),double(h.height),double(h.velocity),int(h.valid),h.source==2?"FUSED_BARO_IMU":h.source==3?"FILTERED_BARO_FALLBACK":"INVALID",h.reason,int(h.baseline),double(h.groundPressure),(unsigned long)h.groundSamples,double(h.groundMean),double(h.groundStd),h.groundResult,int(t.airborne),t.airborneReason,double(_model.motion.selectedHeight(micros()).meters),int(t.active||t.pitchActive));s.print(row);
        const auto& e=_model.heightEstimator;const auto& tr=e.trace;const auto& fv=_model.motion.controlVelocity;
        e.formatGroundStatus(row,sizeof(row));s.print(row);
        std::snprintf(row,sizeof(row),"HEIGHTOBSERVER ground_calibration_state=%s vertical_accel_before_bias_mps2=%.9g vertical_accel_after_bias_mps2=%.9g predicted_height=%.9g predicted_velocity=%.9g innovation=%.9g position_correction=%.9g velocity_correction=%.9g fusion_valid=%d event=%s height_observer_math_error_count=%lu velocity_observer_math_error_count=%lu\nFLOWHEIGHT relative_height_estimate_m=%.9g height_camera_ground_offset_m=%.9g calculated_camera_height_m=%.9g selected_height_source=%s FLOW_height_used_m=%.9g height_age_ms=%lu height_valid=%d airborne_gate_state=%d VELOCITY_PI_height_gate_state=%d equation=FLOW_camera_height=FLOW_filtered_relative_height+ground_offset\n",e.ground.status.reason,double(h.accelRaw),double(h.accelAfter),double(tr.predictedH),double(tr.predictedV),double(tr.innovation),double(tr.correctionH),double(tr.correctionV),int(h.fusionValid),tr.event,(unsigned long)e.counters.heightMath,(unsigned long)e.counters.velocityMath,double(h.height),double(e.config.cameraOffset),double(h.flowFiltered+e.config.cameraOffset),fv.heightSourceName(),double(fv.height),(unsigned long)(uint32_t(micros()-h.baroUs)/1000),int(fv.heightValid),int(t.airborne),int(t.activationAllowed&&fv.heightValid));s.print(row);
        s.print(F("flow_height_source="));s.println(fv.heightSourceName());
      }
      else if(!strcmp(cmd.args[0],"height_capture")||!strcmp(cmd.args[0],"flow_height_capture")) {
        uint32_t seconds=0;
        if(!Diagnostic::MotionStream::parseDuration(cmd.args[1],seconds)||seconds>10){s.println(F("Usage: height_capture <1..10>"));return;}
        if(!_active||_model.isActive(MODE_ARMED)||(_heightCapture.busy() || _heightDiagnostics.busy())||_rotCapture.busy()||_flowCapture.busy()||_captureTx.size()||_motionStream.busy()||_irStream.busy()){s.println(F("Height capture needs disarmed exclusive CLI"));return;}
        if(_heightCapture.start(micros(),seconds,false)){_heightDiagnosticsPort=nullptr;_rotCapturePort=nullptr;_heightCapturePort=&s;_captureTx.reset();s.println(F("HEIGHT capture: 10 Hz, silent until complete"));}
      }
      else if(!strcmp(cmd.args[0],"height_capture_cancel")){_heightCapture.cancel();_heightCapturePort=nullptr;_captureTx.reset();s.println(F("Height capture cancelled"));}
      else if(!strcmp(cmd.args[0],"height_capture_status")){s.print(F("state="));s.print(int(_heightCapture.state));s.print(F(" samples="));s.print(_heightCapture.count);s.print(F(" dropped="));s.println(_heightCapture.dropped);}
      else if(!strcmp(cmd.args[0],"flow_translation_analyze")) {
        if(!cmd.args[1]||!cmd.args[2]||strlen(cmd.args[1])!=1) {s.println(F("Usage: flow_translation_analyze X|Y <signed_actual_distance_m>"));return;}
        char* end=nullptr;float actual=strtof(cmd.args[2],&end);
        if(end==cmd.args[2]||*end) {s.println(F("Invalid distance"));return;}
        float old=0,measured=0,proposed=0;
        const char* result=_rotCapture.analyze(cmd.args[1][0],actual,old,measured,proposed);
        const auto a=_rotCapture.summary();char row[512];
        std::snprintf(row,sizeof(row),"old_scale=%.9g actual_distance_m=%.9g measured_distance_m=%.9g scale_ratio=%.9g proposed_scale=%.9g number_of_valid_samples=%u valid_time_s=%.9g quality=%s\n",double(old),double(actual),double(measured),double(measured?actual/measured:0),double(proposed),a.valid,a.validTime,result);s.print(row);
      }
      else if(!strcmp(cmd.args[0],"flow_velocity_preview")) {
        const auto& t=_model.flowHoldTelemetry;const auto& v=t.velocity;const auto& c=_model.flowHoldConfig.velocity;
        const bool fresh=uint32_t(micros()-t.timestampUs)<50000 && uint32_t(micros()-v.timestampUs)<uint32_t(_model.flowHoldConfig.timeoutMs)*1000;
        const bool matching=v.revision==_model.flowHoldConfig.revision;
        const bool ok=!_model.isActive(MODE_ARMED)&&fresh&&matching&&t.previewValid&&t.controlMode==1;
        const bool x=ok&&t.inside,y=ok&&t.pitchInside;
        char row[1200];std::snprintf(row,sizeof(row),"FLOWPREVIEW measured_lateral_velocity=%.7g measured_longitudinal_velocity=%.7g target_lateral_velocity=0 target_longitudinal_velocity=0 lateral_error=%.7g longitudinal_error=%.7g P_lateral_deg=%.7g I_lateral_deg=0 P_longitudinal_deg=%.7g I_longitudinal_deg=0 final_roll_correction_deg=%.7g final_pitch_correction_deg=%.7g roll_output_limited=%d pitch_output_limited=%d roll_axis_active=%d pitch_axis_active=%d reason=%s roll_reason=%s pitch_reason=%s preview=P_ONLY_no_control_effect\n",
          double(v.lateral),double(v.longitudinal),double(-v.lateral),double(-v.longitudinal),double(x?-c.kpX*v.lateral:0),double(y?-c.kpY*v.longitudinal:0),double(x?t.previewRoll:0),double(y?t.previewPitch:0),int(x&&fabsf(c.kpX*v.lateral)>c.maxRoll),int(y&&fabsf(c.kpY*v.longitudinal)>c.maxPitch),int(x&&c.kpX>0),int(y&&c.kpY>0),ok?"none":(_model.isActive(MODE_ARMED)?"armed_no_preview":(!matching?"configuration_changed":(t.controlMode!=1?"select_VELOCITY_PI":(!fresh?"stale":t.previewReason)))),t.inside?"centered":"pilot_override",t.pitchInside?"centered":"pilot_override");s.print(row);
      }
      else if(strcmp_P(cmd.args[0],PSTR("flow_rot_capture"))==0 || strcmp_P(cmd.args[0],PSTR("flow_translation_capture"))==0) {
        uint32_t seconds=0;
        if(!Diagnostic::MotionStream::parseDuration(cmd.args[1],seconds)||seconds>10) {s.println(F("Usage: flow_rot_capture <1..10 seconds>"));return;}
        if(!_active||_model.isActive(MODE_ARMED)||(_rotCapture.busy() || (_heightCapture.busy() || _heightDiagnostics.busy()) || _captureTx.size())||_flowCapture.busy()||_motionStream.busy()||_irStream.busy()) {s.println(F("Rotation capture needs disarmed CLI and no other capture/stream."));return;}
        s.println(F("FLOW capture: silent frame-aligned sampling, then dump; no settings applied/saved."));
        if(_rotCapture.start(micros(),seconds,false)) {
          _captureTx.reset();_heightDiagnosticsPort=nullptr;_heightCapturePort=nullptr;_rotCapturePort=&s;
          if(!strcmp(cmd.args[0],"flow_translation_capture")) {
            const auto& c=_model.flowHoldConfig;
            _rotCapture.translationMode(c.velocity,c.revision,c.swapXY,c.invertX,c.invertY);
            char header[192];std::snprintf(header,sizeof(header),"FLOWTRANS swap_xy=%d invert_x=%d invert_y=%d capacity=256 duration_s=%lu rate=each_FLOW_frame height_source:0=INVALID,1=OVERRIDE,2=FUSED_BARO_IMU,3=FILTERED_BARO_FALLBACK\n",int(c.swapXY),int(c.invertX),int(c.invertY),(unsigned long)seconds);s.print(header);
          }
        }
      }
      else if(strcmp_P(cmd.args[0],PSTR("flow_rot_capture_cancel"))==0 || strcmp_P(cmd.args[0],PSTR("flow_translation_capture_cancel"))==0) {_rotCapture.cancel();_rotCapturePort=nullptr;s.println(F("Rotation capture cancelled."));}
      else if(strcmp_P(cmd.args[0],PSTR("flow_rot_capture_status"))==0 || strcmp_P(cmd.args[0],PSTR("flow_translation_capture_status"))==0) {
        s.print(F("state="));s.print(int(_rotCapture.state));s.print(F(" samples="));s.print(_rotCapture.count);s.print(F(" dropped="));s.print(_rotCapture.dropped);s.print(F(" configuration_changed="));s.println(int(_rotCapture.configurationChanged));
      }
      else if(strcmp_P(cmd.args[0], PSTR("ir_status")) == 0 || strcmp_P(cmd.args[0], PSTR("ir_debug")) == 0)
      {
        const auto& ir=_model.ir;
        char row[512]; ir.status(row,sizeof(row),micros()); s.print(row);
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
        char row[160]; _flowCapture.status(row,sizeof(row),millis()); s.println(row);
      }
      else if(strcmp_P(cmd.args[0], PSTR("flow_hold_capture_cancel")) == 0)
      {
        _flowCapture.cancel(); _flowCapturePort=nullptr;
        s.println(F("FLOW capture CANCELLED; stored samples discarded."));
      }
      else if(strcmp_P(cmd.args[0], PSTR("flow_hold_debug")) == 0)
      {
        char row[2048];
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
        _model.motion.startCalibration(micros());
        _motionCalibrationStream = &s;
        s.println(F("FLOW ZERO CALIBRATION STARTED: remain stationary over texture; 100 samples, 8 s timeout."));
      }
      else if((strcmp_P(cmd.args[0], PSTR("flow_calibration_status")) == 0 || !strcmp(cmd.args[0],"flow_calibration_quality")))
      {
        const auto& m = _model.motion;
        s.print(F("quality="));s.println(m.calibrationQuality());
        s.print(F("stationary_assumption="));s.println(F("USER_MUST_KEEP_STATIONARY"));
        s.print(F("spread_reject_threshold_0disabled="));s.println(m.zeroMaxStddev);
        s.print(F("min_x="));s.println(m.zeroMinX);s.print(F("max_x="));s.println(m.zeroMaxX);s.print(F("min_y="));s.println(m.zeroMinY);s.print(F("max_y="));s.println(m.zeroMaxY);
        s.print(F("duration_ms="));s.println((unsigned long)(m.zeroDurationUs/1000));
        s.print(F("startup_calibration_done="));s.println(int(m.startupCalibrationComplete()));
        s.print(F("retry_pending="));s.println(int(m.calibrationRetryPending()));
        s.print(F("failure_reason="));s.println(m.calibration==Diagnostic::MotionEstimator::FAILED?m.calibrationReason:"none");
        s.print(F("calibration_valid=")); s.println(int(m.biasCalibrated));
        s.print(F("calibration_in_progress=")); s.println(int(m.calibration == Diagnostic::MotionEstimator::COLLECTING));
        s.print(F("bias_x=")); s.println(m.biasX,6);
        s.print(F("bias_y=")); s.println(m.biasY,6);
        s.print(F("stddev_x=")); s.println(m.stddevX,6);
        s.print(F("stddev_y=")); s.println(m.stddevY,6);
        s.print(F("samples_collected=")); s.println(m.zeroCount);
        s.print(F("samples_rejected=")); s.println(m.zeroRejected);
        s.print(F("startup_phase=")); s.println(m.startupCalibrationPhase());
        s.print(F("reason=")); s.println(m.calibrationReason);
        s.print(F("last_result=")); s.println(m.lastCalibrationResult);
      }
      else if(strcmp_P(cmd.args[0], PSTR("flow_zero_reset")) == 0)
      {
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
      else if(strcmp_P(cmd.args[0], PSTR("version")) == 0)
      {
        printVersion(s);
        s.println();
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
            if(strncmp(cmd.args[1], "ir_", 3) == 0)
            {
              if(!_model.ir.config.set(cmd.args[1],cmd.args[2]))
              { s.println(F("Invalid IR integer/range; see docs/IR-OBSTACLE.md.")); return; }
              _model.ir.reset(); _model.ir.resetRequested=true;
            }
            else if(strncmp(cmd.args[1],"height_",7)==0 || strncmp(cmd.args[1], "flow_hold_", 10) == 0 || (strncmp(cmd.args[1],"flow_vel_",9)==0 && strcmp(cmd.args[1],"flow_vel_correction_gain")!=0) || strncmp(cmd.args[1],"flow_rot_",9)==0 || strcmp(cmd.args[1],"flow_scale_x")==0 || strcmp(cmd.args[1],"flow_scale_y")==0 || strcmp(cmd.args[1],"flow_min_height")==0 || strcmp(cmd.args[1],"flow_max_height")==0 || strcmp(cmd.args[1],"flow_height_override_m")==0 || strcmp(cmd.args[1],"flow_height_fallback_m")==0 || strcmp(cmd.args[1],"flow_zero_max_stddev")==0)
            {
              float value;
              if(cmd.args[2] && !strcmp(cmd.args[1],"flow_hold_control_mode") && !strcmp(cmd.args[2],"DIRECT")) value=0;
              else if(cmd.args[2] && !strcmp(cmd.args[1],"flow_hold_control_mode") && !strcmp(cmd.args[2],"VELOCITY_PI")) value=1;
              else if(!Diagnostic::parseMotionNumber(cmd.args[2],value)) {s.println(F("Invalid FLOW number."));return;}
              if(!_model.flowHoldConfig.set(cmd.args[1], value))
              { s.println(F("Invalid FLOW value/range; see docs/FLOW-VELOCITY-HOLD.md.")); return; }
            }
            else if(strcmp(cmd.args[1], "flow_stream_hz") == 0)
            {
              float value;
              if(!Diagnostic::parseMotionNumber(cmd.args[2], value) ||
                 !_model.motion.config.setStreamHz(value))
              { s.println(F("Invalid stream rate: use an integer 1..20.")); return; }
            }
            else _params[i].update(cmd.args);
            if(strncmp(cmd.args[1], "flow_", 5) == 0 && strncmp(cmd.args[1], "flow_hold_", 10) != 0 && strcmp(cmd.args[1], "flow_stream_hz") != 0)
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
        _model.save();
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
    Diagnostic::HeightNativeReplay _heightNativeReplay;
    Stream* _heightNativePort=nullptr;
    Diagnostic::HeightDiagnostics _heightDiagnostics;
    Stream* _heightDiagnosticsPort=nullptr;
    Diagnostic::HeightCapture _heightCapture;
    Stream* _heightCapturePort=nullptr;
    Diagnostic::FlowRotationCapture _rotCapture;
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
