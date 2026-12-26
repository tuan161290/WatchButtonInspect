/*
 * FreeRTOS subset on POSIX threads for the Luckfox Lume (see include/freertos/FreeRTOS.h).
 *
 * Scheduling: a task created with a priority of CONFIG_SOEM_WORKER_TASK_PRIO or more becomes a
 * SCHED_FIFO thread (the EtherCAT cycle at CONFIG_SOEM_RT_TASK_PRIO gets LUME_RT_FIFO_PRIO, the
 * others less), the rest SCHED_OTHER. If the process may not use SCHED_FIFO (not root), the task
 * still runs, as SCHED_OTHER, with a warning. Pinning: ESP core 1 -> CPU LUME_RT_CPU, core 0 ->
 * every other CPU, so nothing but the cycle (and the kernel) shares the RT CPU.
 */

#define _GNU_SOURCE
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lume_port.h"

static const char *TAG = "rtos";

/* ---- time ---- */

static uint64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u;
}

/* Absolute CLOCK_MONOTONIC deadline `ticks` ms from now. */
static struct timespec deadline_after(TickType_t ticks)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    uint64_t ns = (uint64_t)ts.tv_nsec + (uint64_t)pdTICKS_TO_MS(ticks) * 1000000u;
    ts.tv_sec += (time_t)(ns / 1000000000u);
    ts.tv_nsec = (long)(ns % 1000000000u);
    return ts;
}

static void cond_init_monotonic(pthread_cond_t *c)
{
    pthread_condattr_t a;
    pthread_condattr_init(&a);
    pthread_condattr_setclock(&a, CLOCK_MONOTONIC);
    pthread_cond_init(c, &a);
    pthread_condattr_destroy(&a);
}

/* Wait on `c` until woken or the deadline; false on timeout. `ticks` 0 never waits. */
static bool cond_wait_ticks(pthread_cond_t *c, pthread_mutex_t *m, TickType_t ticks, const struct timespec *dl)
{
    if (ticks == 0) {
        return false;
    }
    if (ticks == portMAX_DELAY) {
        pthread_cond_wait(c, m);
        return true;
    }
    return pthread_cond_timedwait(c, m, dl) != ETIMEDOUT;
}

TickType_t xTaskGetTickCount(void)
{
    return (TickType_t)now_ms();
}

void vTaskDelay(TickType_t ticks)
{
    if (ticks == 0) {
        sched_yield();
        return;
    }
    struct timespec ts = {.tv_sec = pdTICKS_TO_MS(ticks) / 1000, .tv_nsec = (long)(pdTICKS_TO_MS(ticks) % 1000) * 1000000L};
    while (clock_nanosleep(CLOCK_MONOTONIC, 0, &ts, &ts) == EINTR) {
    }
}

/* Wakes at the start of the tick *prev_wake + period (not a rounded time from now), so the period keeps no
 * jitter of its own. */
void vTaskDelayUntil(TickType_t *prev_wake, TickType_t period)
{
    *prev_wake += period;
    const uint64_t now = now_ms();
    const int32_t left = (int32_t)(*prev_wake - (TickType_t)now);
    if (left <= 0) {
        return;
    }
    const uint64_t at = now + (uint64_t)left;
    const struct timespec ts = {.tv_sec = (time_t)(at / 1000), .tv_nsec = (long)(at % 1000) * 1000000L};
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR) {
    }
}

void taskYIELD(void)
{
    sched_yield();
}

/* ---- critical sections: one process-wide recursive lock ----
 * The real-time tasks (load cell, inspection, panel, cycle) take it as well as the screen's: with priority
 * inheritance, so a normal thread holding it is not kept off the CPU while one of them waits. */

static pthread_mutex_t s_critical;

void lume_mutex_init(pthread_mutex_t *m, bool recursive)
{
    pthread_mutexattr_t a;
    pthread_mutexattr_init(&a);
    pthread_mutexattr_settype(&a, recursive ? PTHREAD_MUTEX_RECURSIVE : PTHREAD_MUTEX_NORMAL);
    pthread_mutexattr_setprotocol(&a, PTHREAD_PRIO_INHERIT);
    if (pthread_mutex_init(m, &a) != 0) {
        pthread_mutexattr_setprotocol(&a, PTHREAD_PRIO_NONE);
        pthread_mutex_init(m, &a);
    }
    pthread_mutexattr_destroy(&a);
}

__attribute__((constructor)) static void critical_init(void)
{
    lume_mutex_init(&s_critical, true);
}

void freertos_posix_critical_enter(void)
{
    pthread_mutex_lock(&s_critical);
}

void freertos_posix_critical_exit(void)
{
    pthread_mutex_unlock(&s_critical);
}

void freertos_posix_assert_failed(const char *file, int line, const char *expr)
{
    fprintf(stderr, "assert failed: %s:%d: %s\n", file, line, expr);
    fflush(stderr);
    abort();
}

/* ---- tasks ---- */

struct freertos_task {
    pthread_t thread;
    char name[24];
    UBaseType_t prio;
    BaseType_t core;
    TaskFunction_t fn;
    void *arg;
    /* notification count (ulTaskNotifyTake) */
    pthread_mutex_t nlock;
    pthread_cond_t ncond;
    uint32_t notify;
    struct freertos_task *next;
};

static pthread_mutex_t s_tasks_lock = PTHREAD_MUTEX_INITIALIZER;
static struct freertos_task *s_tasks;
static __thread struct freertos_task *s_self;

/* The thread that called main() (app_main on the ESP) gets a record on first use. */
static struct freertos_task *self(void)
{
    if (s_self == NULL) {
        struct freertos_task *t = calloc(1, sizeof(*t));
        if (t == NULL) {
            abort();
        }
        t->thread = pthread_self();
        pthread_getname_np(t->thread, t->name, sizeof(t->name));
        t->prio = 1;
        t->core = tskNO_AFFINITY;
        pthread_mutex_init(&t->nlock, NULL);
        cond_init_monotonic(&t->ncond);
        pthread_mutex_lock(&s_tasks_lock);
        t->next = s_tasks;
        s_tasks = t;
        pthread_mutex_unlock(&s_tasks_lock);
        s_self = t;
    }
    return s_self;
}

static int fifo_prio(UBaseType_t prio)
{
    /* RT task prio -> LUME_RT_FIFO_PRIO; each ESP step below it one FIFO step lower. */
    int p = LUME_RT_FIFO_PRIO - (int)(CONFIG_SOEM_RT_TASK_PRIO - (int)prio);
    if (p < 1) {
        p = 1;
    }
    if (p > 98) {
        p = 98;
    }
    return p;
}

void lume_keep_off_rt_cpu(void)
{
    const int ncpu = (int)sysconf(_SC_NPROCESSORS_ONLN), rt_cpu = lume_rt_cpu();
    if (ncpu <= 1 || rt_cpu >= ncpu) {
        return;
    }
    cpu_set_t set;
    CPU_ZERO(&set);
    for (int c = 0; c < ncpu; c++) {
        if (c != rt_cpu) {
            CPU_SET(c, &set);
        }
    }
    (void)pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
}

static void apply_sched(struct freertos_task *t)
{
    const int ncpu = (int)sysconf(_SC_NPROCESSORS_ONLN);
    const int rt_cpu = lume_rt_cpu();
    if (t->core != tskNO_AFFINITY && ncpu > 1 && rt_cpu < ncpu) {
        cpu_set_t set;
        CPU_ZERO(&set);
        if (t->core == CONFIG_SOEM_RT_CORE) {
            CPU_SET(rt_cpu, &set);
        } else {
            for (int c = 0; c < ncpu; c++) {
                if (c != rt_cpu) {
                    CPU_SET(c, &set);
                }
            }
        }
        int err = pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
        if (err != 0) {
            ESP_LOGW(TAG, "%s: CPU affinity not set (%s)", t->name, strerror(err));
        }
    }
    if (t->prio >= CONFIG_SOEM_WORKER_TASK_PRIO) {
        struct sched_param sp = {.sched_priority = fifo_prio(t->prio)};
        int err = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
        if (err != 0) {
            ESP_LOGW(TAG, "%s: SCHED_FIFO %d refused (%s): runs as a normal thread", t->name, sp.sched_priority,
                     strerror(err));
        }
    }
}

static void *trampoline(void *p)
{
    struct freertos_task *t = p;
    s_self = t;
    pthread_setname_np(pthread_self(), t->name);
    apply_sched(t);
    t->fn(t->arg);
    /* A FreeRTOS task must not return; treat it as vTaskDelete(NULL). */
    vTaskDelete(NULL);
    return NULL;
}

BaseType_t xTaskCreatePinnedToCore(TaskFunction_t fn, const char *name, uint32_t stack_bytes, void *arg,
                                   UBaseType_t prio, TaskHandle_t *out, BaseType_t core)
{
    struct freertos_task *t = calloc(1, sizeof(*t));
    if (t == NULL) {
        return pdFAIL;
    }
    snprintf(t->name, sizeof(t->name), "%.15s", name ? name : "task"); /* pthread names: 15 chars */
    t->prio = prio;
    t->core = core;
    t->fn = fn;
    t->arg = arg;
    pthread_mutex_init(&t->nlock, NULL);
    cond_init_monotonic(&t->ncond);

    pthread_attr_t attr;
    pthread_attr_init(&attr);
    /* ESP stack sizes are bytes for code built with newlib and no 64-bit stack frames; glibc on
     * ARM needs more. 4x, at least 64 KB: the stacks are locked in RAM (mlockall in main). */
    size_t stack = (size_t)stack_bytes * 4;
    if (stack < 64 * 1024) {
        stack = 64 * 1024;
    }
    pthread_attr_setstacksize(&attr, stack);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    pthread_mutex_lock(&s_tasks_lock);
    t->next = s_tasks;
    s_tasks = t;
    int err = pthread_create(&t->thread, &attr, trampoline, t);
    pthread_mutex_unlock(&s_tasks_lock);
    pthread_attr_destroy(&attr);
    if (err != 0) {
        ESP_LOGE(TAG, "task %s not created: %s", t->name, strerror(err));
        return pdFAIL;
    }
    if (out) {
        *out = t;
    }
    return pdPASS;
}

void vTaskDelete(TaskHandle_t task)
{
    if (task != NULL && task != s_self) {
        ESP_LOGE(TAG, "vTaskDelete of another task (%s) is not supported", task->name);
        return;
    }
    struct freertos_task *t = self();
    pthread_mutex_lock(&s_tasks_lock);
    for (struct freertos_task **pp = &s_tasks; *pp; pp = &(*pp)->next) {
        if (*pp == t) {
            *pp = t->next;
            break;
        }
    }
    pthread_mutex_unlock(&s_tasks_lock);
    /* The record is kept: a handle may still be held by someone (xTaskNotifyGive). */
    pthread_exit(NULL);
}

TaskHandle_t xTaskGetCurrentTaskHandle(void)
{
    return self();
}

TaskHandle_t xTaskGetHandle(const char *name)
{
    TaskHandle_t found = NULL;
    pthread_mutex_lock(&s_tasks_lock);
    for (struct freertos_task *t = s_tasks; t; t = t->next) {
        if (strncmp(t->name, name, 15) == 0) {
            found = t;
            break;
        }
    }
    pthread_mutex_unlock(&s_tasks_lock);
    return found;
}

const char *pcTaskGetName(TaskHandle_t task)
{
    return (task ? task : self())->name;
}

UBaseType_t uxTaskPriorityGet(TaskHandle_t task)
{
    return (task ? task : self())->prio;
}

BaseType_t xTaskGetCoreID(TaskHandle_t task)
{
    return (task ? task : self())->core;
}

UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t task)
{
    (void)task;
    return 0;
}

BaseType_t xTaskNotifyGive(TaskHandle_t task)
{
    pthread_mutex_lock(&task->nlock);
    task->notify++;
    pthread_cond_signal(&task->ncond);
    pthread_mutex_unlock(&task->nlock);
    return pdPASS;
}

uint32_t ulTaskNotifyTake(BaseType_t clear_on_exit, TickType_t ticks)
{
    struct freertos_task *t = self();
    const struct timespec dl = deadline_after(ticks);
    pthread_mutex_lock(&t->nlock);
    while (t->notify == 0) {
        if (!cond_wait_ticks(&t->ncond, &t->nlock, ticks, &dl)) {
            break;
        }
    }
    const uint32_t v = t->notify;
    if (v) {
        t->notify = clear_on_exit ? 0 : v - 1;
    }
    pthread_mutex_unlock(&t->nlock);
    return v;
}

configRUN_TIME_COUNTER_TYPE ulTaskGetIdleRunTimeCounterForCore(BaseType_t core)
{
    FILE *f = fopen("/proc/stat", "r");
    if (f == NULL) {
        return 0;
    }
    const long hz = sysconf(_SC_CLK_TCK) > 0 ? sysconf(_SC_CLK_TCK) : 100;
    const int rt = lume_rt_cpu();
    char line[256];
    uint64_t sum = 0;
    unsigned n = 0;
    while (fgets(line, sizeof(line), f)) {
        int cpu;
        unsigned long long u, ni, sy, id, io;
        if (sscanf(line, "cpu%d %llu %llu %llu %llu %llu", &cpu, &u, &ni, &sy, &id, &io) != 6) {
            continue;
        }
        if ((core == CONFIG_SOEM_RT_CORE) == (cpu == rt)) {
            sum += id + io;
            n++;
        }
    }
    fclose(f);
    return n ? sum * 1000000u / (uint64_t)hz / n : 0;
}

/* ---- queues, semaphores and mutexes ---- */

enum { Q_QUEUE, Q_MUTEX };

struct QueueDefinition {
    int kind;
    pthread_mutex_t lock; /* Q_QUEUE: guards the ring; Q_MUTEX: the mutex itself */
    pthread_cond_t not_empty, not_full;
    UBaseType_t length, item_size, count, head;
    uint8_t *items; /* length * item_size bytes (none for semaphores) */
};

static QueueHandle_t queue_new(UBaseType_t length, UBaseType_t item_size)
{
    QueueHandle_t q = calloc(1, sizeof(*q));
    if (q == NULL) {
        return NULL;
    }
    q->kind = Q_QUEUE;
    q->length = length ? length : 1;
    q->item_size = item_size;
    if (item_size) {
        q->items = calloc(q->length, item_size);
        if (q->items == NULL) {
            free(q);
            return NULL;
        }
    }
    pthread_mutex_init(&q->lock, NULL);
    cond_init_monotonic(&q->not_empty);
    cond_init_monotonic(&q->not_full);
    return q;
}

QueueHandle_t xQueueCreate(UBaseType_t length, UBaseType_t item_size)
{
    return queue_new(length, item_size);
}

void vQueueDelete(QueueHandle_t q)
{
    if (q == NULL) {
        return;
    }
    pthread_mutex_destroy(&q->lock);
    if (q->kind == Q_QUEUE) {
        pthread_cond_destroy(&q->not_empty);
        pthread_cond_destroy(&q->not_full);
    }
    free(q->items);
    free(q);
}

static BaseType_t queue_put(QueueHandle_t q, const void *item, TickType_t ticks, bool front, bool overwrite)
{
    const struct timespec dl = deadline_after(ticks);
    pthread_mutex_lock(&q->lock);
    while (q->count == q->length && !overwrite) {
        if (!cond_wait_ticks(&q->not_full, &q->lock, ticks, &dl)) {
            pthread_mutex_unlock(&q->lock);
            return errQUEUE_FULL;
        }
    }
    if (overwrite && q->count == q->length) {
        q->count = 0; /* xQueueOverwrite is for queues of length 1 */
    }
    if (q->item_size) {
        UBaseType_t slot;
        if (front) {
            q->head = (q->head + q->length - 1) % q->length;
            slot = q->head;
        } else {
            slot = (q->head + q->count) % q->length;
        }
        memcpy(q->items + (size_t)slot * q->item_size, item, q->item_size);
    }
    q->count++;
    pthread_cond_signal(&q->not_empty);
    pthread_mutex_unlock(&q->lock);
    return pdPASS;
}

static BaseType_t queue_get(QueueHandle_t q, void *item, TickType_t ticks, bool peek)
{
    const struct timespec dl = deadline_after(ticks);
    pthread_mutex_lock(&q->lock);
    while (q->count == 0) {
        if (!cond_wait_ticks(&q->not_empty, &q->lock, ticks, &dl)) {
            pthread_mutex_unlock(&q->lock);
            return errQUEUE_EMPTY;
        }
    }
    if (q->item_size && item) {
        memcpy(item, q->items + (size_t)q->head * q->item_size, q->item_size);
    }
    if (!peek) {
        q->head = (q->head + 1) % q->length;
        q->count--;
        pthread_cond_signal(&q->not_full);
    }
    pthread_mutex_unlock(&q->lock);
    return pdPASS;
}

BaseType_t xQueueSend(QueueHandle_t q, const void *item, TickType_t ticks)
{
    return queue_put(q, item, ticks, false, false);
}

BaseType_t xQueueSendToFront(QueueHandle_t q, const void *item, TickType_t ticks)
{
    return queue_put(q, item, ticks, true, false);
}

BaseType_t xQueueOverwrite(QueueHandle_t q, const void *item)
{
    return queue_put(q, item, 0, false, true);
}

BaseType_t xQueueReceive(QueueHandle_t q, void *item, TickType_t ticks)
{
    return queue_get(q, item, ticks, false);
}

BaseType_t xQueuePeek(QueueHandle_t q, void *item, TickType_t ticks)
{
    return queue_get(q, item, ticks, true);
}

BaseType_t xQueueReset(QueueHandle_t q)
{
    pthread_mutex_lock(&q->lock);
    q->count = 0;
    q->head = 0;
    pthread_cond_broadcast(&q->not_full);
    pthread_mutex_unlock(&q->lock);
    return pdPASS;
}

UBaseType_t uxQueueMessagesWaiting(QueueHandle_t q)
{
    pthread_mutex_lock(&q->lock);
    UBaseType_t n = q->count;
    pthread_mutex_unlock(&q->lock);
    return n;
}

UBaseType_t uxQueueSpacesAvailable(QueueHandle_t q)
{
    pthread_mutex_lock(&q->lock);
    UBaseType_t n = q->length - q->count;
    pthread_mutex_unlock(&q->lock);
    return n;
}

static SemaphoreHandle_t mutex_new(bool recursive)
{
    SemaphoreHandle_t m = calloc(1, sizeof(*m));
    if (m == NULL) {
        return NULL;
    }
    m->kind = Q_MUTEX;
    lume_mutex_init(&m->lock, recursive);
    return m;
}

SemaphoreHandle_t xSemaphoreCreateMutex(void)
{
    return mutex_new(false);
}

SemaphoreHandle_t xSemaphoreCreateRecursiveMutex(void)
{
    return mutex_new(true);
}

SemaphoreHandle_t xSemaphoreCreateBinary(void)
{
    return queue_new(1, 0); /* starts empty, as in FreeRTOS */
}

SemaphoreHandle_t xSemaphoreCreateCounting(UBaseType_t max, UBaseType_t initial)
{
    SemaphoreHandle_t s = queue_new(max, 0);
    if (s) {
        s->count = initial > max ? max : initial;
    }
    return s;
}

void vSemaphoreDelete(SemaphoreHandle_t s)
{
    vQueueDelete(s);
}

BaseType_t xSemaphoreTake(SemaphoreHandle_t s, TickType_t ticks)
{
    if (s->kind != Q_MUTEX) {
        return queue_get(s, NULL, ticks, false);
    }
    if (ticks == portMAX_DELAY) {
        return pthread_mutex_lock(&s->lock) == 0 ? pdTRUE : pdFALSE;
    }
    if (ticks == 0) {
        return pthread_mutex_trylock(&s->lock) == 0 ? pdTRUE : pdFALSE;
    }
    /* pthread_mutex_timedlock counts in CLOCK_REALTIME; a clock step during the wait only
     * lengthens or shortens this one wait. */
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    uint64_t ns = (uint64_t)ts.tv_nsec + (uint64_t)pdTICKS_TO_MS(ticks) * 1000000u;
    ts.tv_sec += (time_t)(ns / 1000000000u);
    ts.tv_nsec = (long)(ns % 1000000000u);
    return pthread_mutex_timedlock(&s->lock, &ts) == 0 ? pdTRUE : pdFALSE;
}

BaseType_t xSemaphoreGive(SemaphoreHandle_t s)
{
    if (s->kind == Q_MUTEX) {
        return pthread_mutex_unlock(&s->lock) == 0 ? pdTRUE : pdFALSE;
    }
    return queue_put(s, NULL, 0, false, false);
}

UBaseType_t uxSemaphoreGetCount(SemaphoreHandle_t s)
{
    return s->kind == Q_MUTEX ? 0 : uxQueueMessagesWaiting(s);
}
