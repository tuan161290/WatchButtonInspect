/*
 * PC test of the run log (log_test = seq_test.c built with SEQ_LOG, plus inspect_log.c): stand-ins
 * for the FreeRTOS mutex, the axis layer's texts and localtime_r.
 */

#include <stdlib.h>
#include <time.h>
#include "ecat_axis.h"
#include "freertos/semphr.h"

struct pc_mutex {
    int taken;
};

SemaphoreHandle_t xSemaphoreCreateMutex(void)
{
    return calloc(1, sizeof(struct pc_mutex));
}

BaseType_t xSemaphoreTake(SemaphoreHandle_t m, TickType_t wait)
{
    (void)wait;
    m->taken++;
    return pdTRUE;
}

BaseType_t xSemaphoreGive(SemaphoreHandle_t m)
{
    m->taken--;
    return pdTRUE;
}

struct tm *localtime_r(const time_t *t, struct tm *out)
{
    return localtime_s(out, t) == 0 ? out : NULL;
}

const char *ecat_move_end_text(uint8_t end)
{
    static const char *const t[] = {"none", "running", "reached", "reached (target-reached bit never dropped)",
                                    "halted", "failed"};
    return end < 6 ? t[end] : "?";
}

const char *ecat_axis_error_text(uint8_t err)
{
    return err ? "an error" : "No error";
}

const char *ecat_cia_state_text(uint8_t state)
{
    return state == ECAT_CIA_OP_ENABLED ? "Operation enabled" : "not enabled";
}

const char *ecat_axis_job_text(uint8_t job)
{
    return job == ECAT_JOB_MOVING ? "Moving" : job == ECAT_JOB_STOPPING ? "Stopping" : "Idle";
}
