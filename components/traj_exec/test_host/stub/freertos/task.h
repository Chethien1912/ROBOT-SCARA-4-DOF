/* Stub task.h cho test PC: xTaskCreate chay ham ngay (dong bo) */
#pragma once
#include "FreeRTOS.h"
typedef void *TaskHandle_t;
void vTaskDelay(TickType_t ticks);
BaseType_t xTaskCreate(void (*fn)(void *), const char *name, uint32_t stack,
                       void *arg, unsigned prio, TaskHandle_t *handle);
void vTaskDelete(TaskHandle_t h);
