/* Stub FreeRTOS chi de chay test traj_exec tren may tinh */
#pragma once
#include <stdint.h>
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) ((void)(m))
#define portEXIT_CRITICAL(m) ((void)(m))
typedef uint32_t TickType_t;
typedef int BaseType_t;
#define pdPASS 1
#define portTICK_PERIOD_MS 10 /* FREERTOS_HZ = 100 nhu firmware */
#define pdMS_TO_TICKS(ms) ((TickType_t)((ms) / portTICK_PERIOD_MS))
