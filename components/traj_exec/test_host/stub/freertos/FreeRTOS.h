/* Stub FreeRTOS cho test PC (CONFIG_FREERTOS_HZ = 100 giong sdkconfig) */
#pragma once
#include <stdint.h>
typedef int BaseType_t;
typedef uint32_t TickType_t;
#define pdPASS 1
#define pdMS_TO_TICKS(ms) ((TickType_t)((ms) / 10))
