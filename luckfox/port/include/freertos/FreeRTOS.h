/*
 * FreeRTOS API on POSIX threads (Luckfox Lume port): the subset the shared firmware code uses.
 * Implemented in luckfox/port/freertos_posix.c.
 *
 *   tasks      -> pthreads; "core 1" (the ESP RT core) -> CPU LUME_RT_CPU, "core 0" -> the other CPUs;
 *                 a priority >= CONFIG_SOEM_WORKER_TASK_PRIO -> SCHED_FIFO, below -> SCHED_OTHER
 *   queues     -> ring buffer + mutex + two condition variables (CLOCK_MONOTONIC)
 *   semaphores -> queues of zero-size items; mutexes -> pthread mutexes with priority inheritance
 *   ticks      -> milliseconds (configTICK_RATE_HZ 1000, as CONFIG_FREERTOS_HZ on the boards)
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_attr.h"
#include "sdkconfig.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef uint32_t TickType_t;
typedef int BaseType_t;
typedef unsigned int UBaseType_t;
typedef uint32_t StackType_t;
typedef uint64_t configRUN_TIME_COUNTER_TYPE;

#define pdTRUE  1
#define pdFALSE 0
#define pdPASS  pdTRUE
#define pdFAIL  pdFALSE
#define errQUEUE_EMPTY 0
#define errQUEUE_FULL  0

#define configTICK_RATE_HZ 1000
#define portTICK_PERIOD_MS ((TickType_t)(1000 / configTICK_RATE_HZ))
#define pdMS_TO_TICKS(ms)  ((TickType_t)(((uint64_t)(ms) * configTICK_RATE_HZ) / 1000))
#define pdTICKS_TO_MS(t)   ((uint32_t)(((uint64_t)(t) * 1000) / configTICK_RATE_HZ))
#define portMAX_DELAY      ((TickType_t)0xffffffffu)
#define tskNO_AFFINITY     ((BaseType_t)0x7fffffff)
#define configMAX_PRIORITIES 25
#define portNUM_PROCESSORS 2

#define configASSERT(x)                                                                                  \
    do {                                                                                                 \
        if (!(x)) {                                                                                      \
            freertos_posix_assert_failed(__FILE__, __LINE__, #x);                                        \
        }                                                                                                \
    } while (0)
void freertos_posix_assert_failed(const char *file, int line, const char *expr) __attribute__((noreturn));

/* ISR variants exist only as names here: Linux user space has no interrupts. */
#define portYIELD_FROM_ISR(x) ((void)(x))
#define portENTER_CRITICAL(m) ((void)(m), freertos_posix_critical_enter())
#define portEXIT_CRITICAL(m)  ((void)(m), freertos_posix_critical_exit())
#define taskENTER_CRITICAL(m) ((void)(m), freertos_posix_critical_enter())
#define taskEXIT_CRITICAL(m)  ((void)(m), freertos_posix_critical_exit())
#define portMUX_INITIALIZER_UNLOCKED 0
typedef int portMUX_TYPE;
void freertos_posix_critical_enter(void);
void freertos_posix_critical_exit(void);

#ifdef __cplusplus
}
#endif
