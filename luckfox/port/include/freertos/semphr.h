#pragma once

#include "freertos/queue.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef QueueHandle_t SemaphoreHandle_t;

/** Mutex: a pthread mutex with priority inheritance (the EtherCAT task shares the bus lock). */
SemaphoreHandle_t xSemaphoreCreateMutex(void);
SemaphoreHandle_t xSemaphoreCreateRecursiveMutex(void);
/* On Linux the memory still comes from the heap; the buffer is only a name. */
typedef struct {
    int unused;
} StaticSemaphore_t;
static inline SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t *buf) { (void)buf; return xSemaphoreCreateMutex(); }
SemaphoreHandle_t xSemaphoreCreateBinary(void);
SemaphoreHandle_t xSemaphoreCreateCounting(UBaseType_t max, UBaseType_t initial);
void vSemaphoreDelete(SemaphoreHandle_t s);
BaseType_t xSemaphoreTake(SemaphoreHandle_t s, TickType_t ticks);
BaseType_t xSemaphoreGive(SemaphoreHandle_t s);
#define xSemaphoreTakeRecursive xSemaphoreTake
#define xSemaphoreGiveRecursive xSemaphoreGive
#define xSemaphoreGiveFromISR(s, w) ((void)(w), xSemaphoreGive(s))
#define xSemaphoreTakeFromISR(s, w) ((void)(w), xSemaphoreTake((s), 0))
UBaseType_t uxSemaphoreGetCount(SemaphoreHandle_t s);

#ifdef __cplusplus
}
#endif
