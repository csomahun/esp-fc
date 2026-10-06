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
#include <cstddef>
#include <type_traits>
#ifndef UNIT_TEST
#include "EEPROM.h"
#endif

namespace Espfc {

static constexpr uint8_t CONFIG_STORAGE_VERSION=7;

// Same byte format/backend as before, shared with memory-backed host tests.
template<class Backend> class ConfigStorage
{
  public:
    static constexpr uint8_t EEPROM_MAGIC = 0xA5;
    static constexpr uint8_t EEPROM_VERSION = CONFIG_STORAGE_VERSION;
    static constexpr size_t EEPROM_SIZE = 2048;
    static constexpr size_t LEGACY_SIZE = offsetof(ModelConfig, flowHold);
    static constexpr size_t V2_SIZE = offsetof(ModelConfig, flowVelocity);
    static constexpr size_t V3_SIZE = offsetof(ModelConfig, heightSettings);
    static constexpr size_t V4_SIZE = offsetof(ModelConfig, flowHeightFallback);
    static constexpr size_t V5_SIZE = offsetof(ModelConfig, flowZeroMaxStddev);
    static constexpr size_t V6_SIZE = offsetof(ModelConfig, flowYawMaxRateDps);
    explicit ConfigStorage(Backend& eeprom): EEPROM(eeprom) {}
    int begin()
    {
      EEPROM.begin(EEPROM_SIZE);
      static_assert(sizeof(ModelConfig)+4 <= EEPROM_SIZE, "ModelConfig plus header too big");
      static_assert(std::is_standard_layout<ModelConfig>::value, "EEPROM requires fixed layout");
      static_assert(alignof(ModelConfig)==alignof(FlowHoldSettings), "Review legacy tail padding");
      static_assert(V2_SIZE==LEGACY_SIZE+sizeof(FlowHoldSettings) && V3_SIZE==V2_SIZE+sizeof(FlowVelocitySettings) && V4_SIZE==V3_SIZE+sizeof(HeightSettings) && V5_SIZE==V4_SIZE+sizeof(float) && V6_SIZE==V5_SIZE+sizeof(float) && sizeof(ModelConfig)==V6_SIZE+sizeof(float), "Append-only layout required");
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
      if(EEPROM_VERSION != version && version != 0x01 && version != 0x02 && version != 0x03 && version != 0x04 && version != 0x05 && version != 0x06)
      {
        return STORAGE_ERR_BAD_VERSION;
      }

      uint16_t size = 0;
      size = EEPROM.read(addr++);
      size |= EEPROM.read(addr++) << 8;
      const bool legacy = version == 0x01;
      if(size != (legacy ? LEGACY_SIZE : version==2 ? V2_SIZE : version==3 ? V3_SIZE : version==4 ? V4_SIZE : version==5 ? V5_SIZE : version==6 ? V6_SIZE : sizeof(ModelConfig)))
      {
        return STORAGE_ERR_BAD_SIZE;
      }

      // Accept only the exact old layout for this target. Preserve its entire
      // prefix; initialize just the new settings. Unknown sizes remain rejected.
      config.flowHold = FlowHoldSettings();
      config.flowVelocity=FlowVelocitySettings();
      config.heightSettings=HeightSettings();
      config.flowHeightFallback=.30f;
      config.flowZeroMaxStddev=0;
      config.flowYawMaxRateDps=28.64789f;
      uint8_t * begin = reinterpret_cast<uint8_t*>(&config);
      uint8_t * end = begin + size;
      for(uint8_t * it = begin; it < end; ++it)
      {
        *it = EEPROM.read(addr++);
      }
      if(!config.flowHold.valid()) config.flowHold = FlowHoldSettings();
      if(!config.flowVelocity.valid()) {config.flowVelocity=FlowVelocitySettings();config.flowHold.enable=0;}
      if(!config.heightSettings.valid()) {config.heightSettings=HeightSettings();config.flowHold.enable=0;}
      if(!std::isfinite(config.flowHeightFallback)||config.flowHeightFallback<.05f||config.flowHeightFallback>1.f)config.flowHeightFallback=.30f;
      if(!std::isfinite(config.flowZeroMaxStddev)||config.flowZeroMaxStddev<0||config.flowZeroMaxStddev>32768)config.flowZeroMaxStddev=0;
      if(!std::isfinite(config.flowYawMaxRateDps)||config.flowYawMaxRateDps<1||config.flowYawMaxRateDps>360)config.flowYawMaxRateDps=28.64789f;
      return STORAGE_LOAD_SUCCESS;
    }

    StorageResult write(const ModelConfig& config)
    {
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
      EEPROM.commit();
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
