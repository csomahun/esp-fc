#pragma once
// Opt-in ROM UART markers: no CLI buffers, dynamic allocation or callbacks.
// Add -DESPFC_SAVE_TRACE_ENABLED for a hardware diagnosis build.
#if defined(ESPFC_SAVE_TRACE_ENABLED) && defined(ESP32) && !defined(UNIT_TEST)
#include <rom/ets_sys.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#define ESPFC_SAVE_TRACE(stage) ets_printf("SAVE: %s stack_watermark=%u\n", stage, unsigned(uxTaskGetStackHighWaterMark(nullptr)))
#else
#define ESPFC_SAVE_TRACE(stage) ((void)0)
#endif
