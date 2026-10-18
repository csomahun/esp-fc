#ifndef _ESPFC_STORAGE_H_
#define _ESPFC_STORAGE_H_

namespace Espfc {

enum StorageResult
{
  STORAGE_NONE,
  STORAGE_LOAD_SUCCESS,
  STORAGE_SAVE_SUCCESS,
  STORAGE_ERR_BAD_MAGIC,
  STORAGE_ERR_BAD_VERSION,
  STORAGE_ERR_BAD_SIZE,
};

}

#include "ModelConfig.h"
#include "SaveTrace.h"
#include <cstddef>
#include <type_traits>
#ifndef UNIT_TEST
#include "EEPROM.h"
#endif

namespace Espfc {

// Same byte format/backend as before, shared with memory-backed host tests.
template<class Backend> class ConfigStorage
{
  public:
    static constexpr uint8_t EEPROM_MAGIC = 0xA5;
    static constexpr uint8_t EEPROM_VERSION = 0x10;
    static constexpr size_t EEPROM_SIZE = 2048;
    static constexpr size_t LEGACY_SIZE = offsetof(ModelConfig, flowHold);
    static constexpr size_t V2_SIZE = offsetof(ModelConfig, flowVelocity);
    static constexpr size_t V3_SIZE = offsetof(ModelConfig, heightSettings);
    static constexpr size_t V4_SIZE = offsetof(ModelConfig, inputYawDeadband);
    static constexpr size_t V8_SIZE = offsetof(ModelConfig, mixerAttitudePriority);
    static constexpr size_t V10_SIZE = offsetof(ModelConfig, hover);
    static constexpr size_t V15_SIZE = offsetof(ModelConfig, flowPosition);
    static constexpr size_t V14_SIZE = offsetof(ModelConfig, flowYaw);
    static constexpr size_t V13_SIZE = offsetof(ModelConfig, yawStaticTrim);
    static constexpr size_t V12_SIZE = offsetof(ModelConfig, flowSavedBias);
    static constexpr size_t V11_SIZE = V10_SIZE + offsetof(HoverSettings, minActivationHeight);
    static constexpr size_t V9_SIZE = offsetof(ModelConfig, flowAutoZeroOnBoot);
    explicit ConfigStorage(Backend& eeprom): EEPROM(eeprom) {}
    int begin()
    {
      EEPROM.begin(EEPROM_SIZE);
      static_assert(sizeof(ModelConfig)+4 <= EEPROM_SIZE, "ModelConfig plus header too big");
      static_assert(std::is_trivially_copyable<ModelConfig>::value, "Raw config must be trivially copyable");
      static_assert(std::is_standard_layout<ModelConfig>::value, "EEPROM requires fixed layout");
      static_assert(alignof(ModelConfig)==alignof(FlowHoldSettings), "Review legacy tail padding");
      static_assert(V2_SIZE==LEGACY_SIZE+sizeof(FlowHoldSettings) && V3_SIZE==V2_SIZE+sizeof(FlowVelocitySettings) && V4_SIZE==V3_SIZE+sizeof(HeightSettings) && V8_SIZE==V4_SIZE+4 && V9_SIZE==V8_SIZE+4 && V10_SIZE==V9_SIZE+4 && V12_SIZE==V10_SIZE+sizeof(HoverSettings) && V13_SIZE==V12_SIZE+sizeof(FlowSavedBias) && V14_SIZE==V13_SIZE+sizeof(float) && V15_SIZE==V14_SIZE+sizeof(FlowYawSettings) && sizeof(ModelConfig)==V15_SIZE+sizeof(FlowPositionSettings), "Append-only layout required");
      return 1;
    }

    StorageResult load(ModelConfig& config)
    {
      //return STORAGE_ERR_BAD_MAGIC;

      int addr = 0;
      uint8_t magic = EEPROM.read(addr++);
      if(EEPROM_MAGIC != magic)
      {
        return STORAGE_ERR_BAD_MAGIC;
      }

      uint8_t version = EEPROM.read(addr++);
      if(version < 1 || version > EEPROM_VERSION)
      {
        return STORAGE_ERR_BAD_VERSION;
      }

      uint16_t size = 0;
      size = EEPROM.read(addr++);
      size |= EEPROM.read(addr++) << 8;
      const size_t expected = version==1 ? LEGACY_SIZE : version==2 ? V2_SIZE : version==3 ? V3_SIZE : version==16 ? sizeof(ModelConfig) : version==15 ? V15_SIZE : version==14 ? V14_SIZE : version==13 ? V13_SIZE : version==12 ? V12_SIZE : version==11 ? V11_SIZE : version==10 ? V10_SIZE : version==9 ? V9_SIZE : version==8 ? V8_SIZE : V4_SIZE + (version-4)*4;
      if(size != expected)
      {
        return STORAGE_ERR_BAD_SIZE;
      }

      // Accept only the exact old layout for this target. Preserve its entire
      // prefix; initialize just the new settings. Unknown sizes remain rejected.
      config.flowPosition=FlowPositionSettings();
      config.flowYaw=FlowYawSettings();
      config.yawStaticTrim=0.f;
      config.flowSavedBias=FlowSavedBias();
      config.hover=HoverSettings();
      config.flowHold = FlowHoldSettings();
      config.flowVelocity=FlowVelocitySettings();
      config.heightSettings=HeightSettings();
      uint8_t * begin = reinterpret_cast<uint8_t*>(&config);
      uint8_t * end = begin + (version >= 4 && version < 8 ? V4_SIZE : size);
      for(uint8_t * it = begin; it < end; ++it)
      {
        *it = EEPROM.read(addr++);
      }
      // Old versions applied the generic deadband to yaw too. Preserve that behavior.
      if(version < 8) config.inputYawDeadband = config.input.deadband > 0 ? config.input.deadband : 0;
      // Never interpret an unvalidated EEPROM byte as a C++ bool.
      const uint8_t priority = reinterpret_cast<uint8_t*>(&config)[V8_SIZE];
      config.mixerAttitudePriority = version < 9 || priority > 1 ? true : priority != 0;
      if(version < 10 || (config.flowAutoZeroOnBoot != 0 && config.flowAutoZeroOnBoot != 1)) config.flowAutoZeroOnBoot=1;
      if(!config.flowHold.valid()) config.flowHold = FlowHoldSettings();
      if(!config.flowPosition.valid())config.flowPosition=FlowPositionSettings();
      if(!config.flowYaw.valid()){config.flowYaw=FlowYawSettings();config.flowHold.enable=0;}
      if(!config.flowVelocity.valid()) {config.flowVelocity=FlowVelocitySettings();config.flowHold.enable=0;}
      if(!config.heightSettings.valid()) {config.heightSettings=HeightSettings();config.flowHold.enable=0;}
      if(!config.hover.valid())config.hover=HoverSettings();
      if(!Output::YawTrim::valid(config.yawStaticTrim))config.yawStaticTrim=0.f;
      if(!config.flowSavedBias.valid())config.flowSavedBias=FlowSavedBias();
      return STORAGE_LOAD_SUCCESS;
    }

    StorageResult write(const ModelConfig& config)
    {
      ESPFC_SAVE_TRACE("before serialization / EEPROM writes");
      int addr = 0;
      uint16_t size = sizeof(ModelConfig);
      EEPROM.write(addr++, EEPROM_MAGIC);
      EEPROM.write(addr++, EEPROM_VERSION);
      EEPROM.write(addr++, size & 0xFF);
      EEPROM.write(addr++, size >> 8);
      const uint8_t * begin = reinterpret_cast<const uint8_t*>(&config);
      const uint8_t * end = begin + sizeof(ModelConfig);
      for(const uint8_t * it = begin; it < end; ++it)
      {
        EEPROM.write(addr++, *it);
      }
      ESPFC_SAVE_TRACE("after EEPROM writes / before commit");
      EEPROM.commit();
      ESPFC_SAVE_TRACE("after commit");
      return STORAGE_SAVE_SUCCESS;
    }

  private:
    Backend& EEPROM;
};

#ifndef UNIT_TEST
class Storage
{
  public:
    int begin() { return ConfigStorage<EEPROMClass>(EEPROM).begin(); }
    StorageResult load(ModelConfig& config) { return ConfigStorage<EEPROMClass>(EEPROM).load(config); }
    StorageResult write(const ModelConfig& config) { return ConfigStorage<EEPROMClass>(EEPROM).write(config); }
  private:
#if defined(NO_GLOBAL_INSTANCES) || defined(NO_GLOBAL_EEPROM)
    EEPROMClass EEPROM;
#endif
};
#endif

}
#endif
