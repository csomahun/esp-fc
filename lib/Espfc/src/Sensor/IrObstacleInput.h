#pragma once
#include "ModelConfig.h"
#include "IrObstacle.h"
namespace Espfc { namespace Sensor {
// Same order and conditional availability as PinFunction. Every configured
// assignment is reserved, even if its associated peripheral is disabled.
inline const char* irPinName(size_t index) {
  static const char* const names[]={
#ifdef ESPFC_INPUT
    "INPUT_RX",
#endif
    "OUTPUT_0","OUTPUT_1","OUTPUT_2","OUTPUT_3",
#if ESPFC_OUTPUT_COUNT > 4
    "OUTPUT_4",
#endif
#if ESPFC_OUTPUT_COUNT > 5
    "OUTPUT_5",
#endif
#if ESPFC_OUTPUT_COUNT > 6
    "OUTPUT_6",
#endif
#if ESPFC_OUTPUT_COUNT > 7
    "OUTPUT_7",
#endif
    "BUZZER",
#ifdef ESPFC_SERIAL_0
    "SERIAL_0_TX","SERIAL_0_RX",
#endif
#ifdef ESPFC_SERIAL_1
    "SERIAL_1_TX","SERIAL_1_RX",
#endif
#ifdef ESPFC_SERIAL_2
    "SERIAL_2_TX","SERIAL_2_RX",
#endif
#ifdef ESPFC_I2C_0
    "I2C_0_SCL","I2C_0_SDA",
#endif
#ifdef ESPFC_ADC_0
    "INPUT_ADC_0",
#endif
#ifdef ESPFC_ADC_1
    "INPUT_ADC_1",
#endif
#ifdef ESPFC_SPI_0
    "SPI_0_SCK","SPI_0_MOSI","SPI_0_MISO","SPI_CS0","SPI_CS1","SPI_CS2",
#endif
  };
  static_assert(sizeof(names)/sizeof(names[0])==PIN_COUNT,"Update IR resource names for new pins");
  return index<PIN_COUNT?names[index]:"NONE";
}
inline const char* irPinConflict(const ModelConfig& config) {
  for(size_t i=0;i<PIN_COUNT;++i) if(config.pin[i]==Diagnostic::IrObstacle::PIN) return irPinName(i);
#ifdef ESPFC_DEBUG_PIN
  if(ESPFC_DEBUG_PIN==Diagnostic::IrObstacle::PIN) return "ESPFC_DEBUG_PIN";
#endif
  return "NONE";
}
class IrObstacleInput {
public:
  explicit IrObstacleInput(Diagnostic::IrObstacle& state): _state(state) {}
  void begin(const ModelConfig& config);
  void update();
private:
  Diagnostic::IrObstacle& _state;
#if defined(ESP32S3) && !defined(UNIT_TEST)
  struct Edge { uint32_t us; bool high; };
  static constexpr unsigned CAPACITY=128;
  Edge _edges[CAPACITY];
  unsigned _head=0,_tail=0;
  uint32_t _dropped=0;
  portMUX_TYPE _mux=portMUX_INITIALIZER_UNLOCKED;
  bool _attached=false;
  static void IRAM_ATTR onEdge(void* arg);
#endif
};
}}
