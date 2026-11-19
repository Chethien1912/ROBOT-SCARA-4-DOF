#pragma once
#include "FreeRTOS.h"
typedef void *TaskHandle_t;
typedef void (*TaskFunction_t)(void *);
/* Mo phong (sim_host.c): dong ho ao, task chay dong bo */
void vTaskDelay(TickType_t ticks);
void taskYIELD(void);
BaseType_t xTaskCreate(TaskFunction_t fn, const char *name, uint32_t stack,
                       void *arg, int prio, TaskHandle_t *out);
void vTaskDelete(TaskHandle_t h);
