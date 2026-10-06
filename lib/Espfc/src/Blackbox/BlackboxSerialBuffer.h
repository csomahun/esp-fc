#pragma once
#include "Target/Target.h"
#include "Device/SerialDevice.h"
#include "Utils/BufferedTx.h"
#if defined(ESP32) && !defined(UNIT_TEST)
#include <driver/uart.h>
#endif
namespace Espfc { namespace Blackbox {
class BlackboxSerialBuffer:public Device::SerialDevice {
public:
  static constexpr size_t SIZE=4096;
  void wrap(Device::SerialDevice* port,int uart=-1){_dev=port;_uart=uart;_queue.reset();}
  void begin(const SerialDeviceConfig&) override {}
  size_t write(uint8_t byte) override {return _queue.write(byte);}
  size_t write(const uint8_t* data,size_t count) override {size_t n=0;for(size_t i=0;i<count;++i)n+=write(data[i]);return n;}
  void flush() override {
    if(!_dev)return;
#if defined(ESP32) && !defined(UNIT_TEST)
    size_t room=0;
    if(_uart>=0&&uart_get_tx_buffer_free_size(static_cast<uart_port_t>(_uart),&room)==ESP_OK)
      _queue.pump(*_dev,room>64?int(room-64):0);
#else
    _queue.pump(*_dev,_dev->availableForWrite());
#endif
  }
  int availableForWrite() override{return _queue.free();}
  bool isTxFifoEmpty() override {
    if(_queue.size()||!_dev)return false;
#if defined(ESP32) && !defined(UNIT_TEST)
    return _uart>=0 && uart_wait_tx_done(static_cast<uart_port_t>(_uart),0)==ESP_OK;
#else
    return _dev->isTxFifoEmpty();
#endif
  }
  int available()override{return _dev?_dev->available():0;}
  int read()override{return _dev?_dev->read():-1;}
  int peek()override{return _dev?_dev->peek():-1;}
  size_t readMany(uint8_t* data,size_t count)override{return _dev?_dev->readMany(data,count):0;}
  bool isSoft()const override{return false;}
  operator bool()const override{return _dev&&bool(*_dev);}
  uint32_t dropped()const{return _queue.dropped;}
  size_t queued()const{return _queue.size();}
private: Device::SerialDevice* _dev=nullptr;int _uart=-1;Utils::BufferedTx<SIZE> _queue;
};
}}
