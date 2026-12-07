/* PC tests: a mutex that is never contended (single thread, log_stubs.c). */
#pragma once
#include "freertos/FreeRTOS.h"
typedef struct pc_mutex *SemaphoreHandle_t;
#define portMAX_DELAY ((TickType_t)0xffffffffu)
SemaphoreHandle_t xSemaphoreCreateMutex(void);
BaseType_t xSemaphoreTake(SemaphoreHandle_t m, TickType_t wait);
BaseType_t xSemaphoreGive(SemaphoreHandle_t m);
