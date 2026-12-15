/*
 * The locks the screen shares with the machine tasks: a mutex whose holder runs at a fixed priority
 * (2026-12-14).
 *
 * The LVGL task (priority 4) holds esp_lvgl_port's lock, a FreeRTOS mutex, through a whole refresh: about
 * 200 ms when Home is built or laid out again (the menu button). A FreeRTOS mutex lends the priority of a
 * waiting task to its holder, and takes it back only when the holder holds no mutex at all. So when the
 * inspection task (6) waited a few microseconds for one of these locks while the LVGL task held it, the
 * LVGL task stayed at 6 to the end of the refresh: the panel task (5) did not run for 200 to 290 ms, the
 * IO board's watchdog (CONFIG_PANEL_IOB_WDT_MS, 200 ms) switched every output off, and in a cycle FIX
 * opened and the brake of Z closed (measured 2026-12-14).
 *
 * A semaphore that lends nothing is no cure: a low task holding it (chartlink, 2) is then preempted by the
 * LVGL task, and the inspection task waits for the whole refresh. So these stay mutexes, and the task that
 * takes one first rises to MACHINE_LOCK_CEIL, the priority of the highest task that takes it (the
 * immediate priority ceiling). No waiter is above the holder, so none lends it anything, and the holder
 * is back at its own priority as soon as it gives the lock.
 *
 * Used by the locks of inspect.c, result.c, machine_alarm.c and machine_params.c. Rules: no task above
 * MACHINE_LOCK_CEIL takes them (an esp_timer callback runs at 22: none may); not recursive; never from an
 * interrupt.
 */
#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#if configUSE_TRACE_FACILITY != 1
#error "machine_lock.h reads the task's own priority with vTaskGetInfo(): CONFIG_FREERTOS_USE_TRACE_FACILITY"
#endif

#define MACHINE_LOCK_CEIL 6 /* the inspection task (inspect.c TASK_PRIO), the highest task that takes them */

/* Take mx (a FreeRTOS mutex) at MACHINE_LOCK_CEIL. *own keeps the holder's own priority until
 * machine_lock_give(): one per lock, written only by the task that holds it. */
static inline void machine_lock_take(SemaphoreHandle_t mx, UBaseType_t *own)
{
    TaskStatus_t me;
    vTaskGetInfo(NULL, &me, pdFALSE, eRunning); /* uxBasePriority: without what a mutex lends */
    if (me.uxBasePriority < MACHINE_LOCK_CEIL) {
        vTaskPrioritySet(NULL, MACHINE_LOCK_CEIL);
    }
    xSemaphoreTake(mx, portMAX_DELAY);
    *own = me.uxBasePriority;
}

/* Give mx back and return to own, the priority machine_lock_take() kept. */
static inline void machine_lock_give(SemaphoreHandle_t mx, UBaseType_t own)
{
    xSemaphoreGive(mx);
    if (own < MACHINE_LOCK_CEIL) {
        vTaskPrioritySet(NULL, own);
    }
}
