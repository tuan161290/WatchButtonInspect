/*
 * PC test of the CiA402 axis layer (components/ecat/ecat_axis.c): runs ecat_axis_selftest(), the
 * checks against a simulated drive that the board runs with 'selftest' only while the bus is not
 * in OP. The stubs below stand in for FreeRTOS and the drive catalogue (test/pc_stubs).
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ecat_axis.h"
#include "ecat_drive.h"
#include "freertos/queue.h"
#include "freertos/task.h"

/* ---- Stubs ---- */

struct pc_queue {
    UBaseType_t len, size, head, n;
    unsigned char *buf;
};

QueueHandle_t xQueueCreate(UBaseType_t len, UBaseType_t item_size)
{
    QueueHandle_t q = calloc(1, sizeof(*q));
    q->len = len;
    q->size = item_size;
    q->buf = calloc(len, item_size);
    return q;
}

BaseType_t xQueueSend(QueueHandle_t q, const void *item, TickType_t wait)
{
    (void)wait;
    if (q->n == q->len) {
        return pdFALSE;
    }
    memcpy(q->buf + ((q->head + q->n) % q->len) * q->size, item, q->size);
    q->n++;
    return pdTRUE;
}

BaseType_t xQueueReceive(QueueHandle_t q, void *item, TickType_t wait)
{
    (void)wait;
    if (q->n == 0) {
        return pdFALSE;
    }
    memcpy(item, q->buf + q->head * q->size, q->size);
    q->head = (q->head + 1) % q->len;
    q->n--;
    return pdTRUE;
}

BaseType_t xQueueReset(QueueHandle_t q)
{
    q->head = 0;
    q->n = 0;
    return pdTRUE;
}

void vTaskDelay(TickType_t ticks)
{
    (void)ticks;
}

size_t strlcpy(char *dst, const char *src, size_t size)
{
    const size_t n = strlen(src);
    if (size) {
        const size_t k = n < size - 1 ? n : size - 1;
        memcpy(dst, src, k);
        dst[k] = '\0';
    }
    return n;
}

const ecat_drive_info_t *ecat_drive_info(uint16_t slave)
{
    (void)slave;
    return NULL;
}

uint32_t ecat_drive_units_per_rev(const ecat_drive_info_t *d)
{
    (void)d;
    return 0;
}

bool ecat_drive_layout_ok(const ecx_contextt *ctx, uint16_t slave)
{
    (void)ctx;
    (void)slave;
    return false;
}

int main(void)
{
    ecat_axes_init(1000);
    const int failed = ecat_axis_selftest();
    printf("\naxis_test: %d check(s) failed\n", failed);
    return failed ? 1 : 0;
}
