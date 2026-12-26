/*
 * The machine locks on Linux: same API as firmware/components/machine/include/machine_lock.h (this folder is
 * first in the include path). There, the holder rises to a fixed priority because a FreeRTOS mutex keeps a
 * lent priority until the task holds no mutex at all. A pthread mutex with priority inheritance
 * (freertos_posix.c) takes the lent priority back when that mutex is given, so a plain take/give does it.
 */
#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define MACHINE_LOCK_CEIL 6 /* checked by inspect.c and panel.c at build time */

static inline void machine_lock_take(SemaphoreHandle_t mx, UBaseType_t *own)
{
    (void)own;
    xSemaphoreTake(mx, portMAX_DELAY);
}

static inline void machine_lock_give(SemaphoreHandle_t mx, UBaseType_t own)
{
    (void)own;
    xSemaphoreGive(mx);
}
