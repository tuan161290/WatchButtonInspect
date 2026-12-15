/* HMI simulator: one thread, so a task has no priority to change (machine_lock.h). */
#pragma once
#include "freertos/FreeRTOS.h"
typedef void *TaskHandle_t;
typedef enum { eRunning = 0, eReady, eBlocked, eSuspended, eDeleted, eInvalid } eTaskState;
typedef struct {
    UBaseType_t uxCurrentPriority;
    UBaseType_t uxBasePriority;
} TaskStatus_t;
static inline void vTaskGetInfo(TaskHandle_t t, TaskStatus_t *s, BaseType_t stack, eTaskState state)
{
    (void)t;
    (void)stack;
    (void)state;
    s->uxCurrentPriority = s->uxBasePriority = 1;
}
static inline void vTaskPrioritySet(TaskHandle_t t, UBaseType_t prio)
{
    (void)t;
    (void)prio;
}
