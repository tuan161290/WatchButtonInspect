#pragma once

#include "freertos/FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct freertos_task *TaskHandle_t;
typedef void (*TaskFunction_t)(void *);

BaseType_t xTaskCreatePinnedToCore(TaskFunction_t fn, const char *name, uint32_t stack_bytes, void *arg,
                                   UBaseType_t prio, TaskHandle_t *out, BaseType_t core);
static inline BaseType_t xTaskCreate(TaskFunction_t fn, const char *name, uint32_t stack_bytes, void *arg,
                                     UBaseType_t prio, TaskHandle_t *out)
{
    return xTaskCreatePinnedToCore(fn, name, stack_bytes, arg, prio, out, tskNO_AFFINITY);
}

/** Only vTaskDelete(NULL) (the calling task ends) is supported. */
void vTaskDelete(TaskHandle_t task);
void vTaskDelay(TickType_t ticks);
void vTaskDelayUntil(TickType_t *prev_wake, TickType_t period);
#define xTaskDelayUntil(p, t) (vTaskDelayUntil((p), (t)), pdTRUE)
TickType_t xTaskGetTickCount(void);
#define xTaskGetTickCountFromISR xTaskGetTickCount
void taskYIELD(void);

TaskHandle_t xTaskGetCurrentTaskHandle(void);
TaskHandle_t xTaskGetHandle(const char *name);
const char *pcTaskGetName(TaskHandle_t task);
UBaseType_t uxTaskPriorityGet(TaskHandle_t task);
/** The ESP core the task was created for (0 or 1), tskNO_AFFINITY for none. */
BaseType_t xTaskGetCoreID(TaskHandle_t task);
/** Unknown on Linux: 0. */
UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t task);

/** Idle time of an ESP "core" in us, from /proc/stat (10 ms steps): core 1 = the EtherCAT CPU,
 *  core 0 = the mean of the other CPUs. For the console 'bench'. */
configRUN_TIME_COUNTER_TYPE ulTaskGetIdleRunTimeCounterForCore(BaseType_t core);

/* Direct-to-task notification as a counting semaphore (the only use in the firmware). */
BaseType_t xTaskNotifyGive(TaskHandle_t task);
#define vTaskNotifyGiveFromISR(t, w) ((void)xTaskNotifyGive(t), (void)(w))
uint32_t ulTaskNotifyTake(BaseType_t clear_on_exit, TickType_t ticks);

#ifdef __cplusplus
}
#endif
