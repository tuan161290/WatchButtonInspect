/*
 * esp_timer on Linux: one dispatcher thread ("esp_timer", core 0 side) keeps the armed timers in a
 * list sorted by expiry and runs their callbacks one after another, as the esp_timer task does.
 * A periodic timer that fell behind is moved on to its next period from now (no burst of calls).
 */

#define _GNU_SOURCE
#include <errno.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

struct esp_timer {
    esp_timer_cb_t cb;
    void *arg;
    const char *name;
    int64_t expiry;  /* us, esp_timer_get_time() */
    uint64_t period; /* us, 0 = one shot */
    bool armed;
    struct esp_timer *next;
};

static pthread_mutex_t s_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t s_cond;
static struct esp_timer *s_armed; /* sorted by expiry */
static bool s_started;
static int64_t s_t0;

int64_t esp_timer_get_time(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    const int64_t now = (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
    if (s_t0 == 0) {
        s_t0 = now; /* first call is early in main(): time since start-up, as on the boards */
    }
    return now - s_t0;
}

int64_t esp_timer_epoch_us(void)
{
    (void)esp_timer_get_time(); /* sets s_t0 on the first call */
    return s_t0;
}

static void unlink_timer(struct esp_timer *t)
{
    for (struct esp_timer **pp = &s_armed; *pp; pp = &(*pp)->next) {
        if (*pp == t) {
            *pp = t->next;
            break;
        }
    }
    t->armed = false;
}

static void insert_timer(struct esp_timer *t)
{
    struct esp_timer **pp = &s_armed;
    while (*pp && (*pp)->expiry <= t->expiry) {
        pp = &(*pp)->next;
    }
    t->next = *pp;
    *pp = t;
    t->armed = true;
}

static void timer_task(void *arg)
{
    (void)arg;
    pthread_mutex_lock(&s_lock);
    for (;;) {
        if (s_armed == NULL) {
            pthread_cond_wait(&s_cond, &s_lock);
            continue;
        }
        const int64_t now = esp_timer_get_time();
        struct esp_timer *t = s_armed;
        if (t->expiry > now) {
            /* wait until the first expiry (CLOCK_MONOTONIC absolute) or a change of the list */
            struct timespec ts;
            clock_gettime(CLOCK_MONOTONIC, &ts);
            int64_t ns = ts.tv_nsec + (t->expiry - now) * 1000;
            ts.tv_sec += (time_t)(ns / 1000000000);
            ts.tv_nsec = (long)(ns % 1000000000);
            pthread_cond_timedwait(&s_cond, &s_lock, &ts);
            continue;
        }
        unlink_timer(t);
        if (t->period) {
            t->expiry += (int64_t)t->period;
            if (t->expiry <= now) {
                t->expiry = now + (int64_t)t->period;
            }
            insert_timer(t);
        }
        esp_timer_cb_t cb = t->cb;
        void *cb_arg = t->arg;
        pthread_mutex_unlock(&s_lock);
        cb(cb_arg);
        pthread_mutex_lock(&s_lock);
    }
}

static void start_dispatcher(void)
{
    if (s_started) {
        return;
    }
    pthread_condattr_t a;
    pthread_condattr_init(&a);
    pthread_condattr_setclock(&a, CLOCK_MONOTONIC);
    pthread_cond_init(&s_cond, &a);
    pthread_condattr_destroy(&a);
    s_started = true;
    /* Priority as the ESP esp_timer task: above the workers, below the EtherCAT cycle. */
    xTaskCreatePinnedToCore(timer_task, "esp_timer", 8192, NULL, CONFIG_SOEM_WORKER_TASK_PRIO + 1, NULL, 0);
}

esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *out)
{
    if (args == NULL || args->callback == NULL || out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    struct esp_timer *t = calloc(1, sizeof(*t));
    if (t == NULL) {
        return ESP_ERR_NO_MEM;
    }
    t->cb = args->callback;
    t->arg = args->arg;
    t->name = args->name;
    pthread_mutex_lock(&s_lock);
    start_dispatcher();
    pthread_mutex_unlock(&s_lock);
    *out = t;
    return ESP_OK;
}

static esp_err_t arm(esp_timer_handle_t t, uint64_t us, uint64_t period, bool restart)
{
    if (t == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    pthread_mutex_lock(&s_lock);
    if (t->armed && !restart) {
        pthread_mutex_unlock(&s_lock);
        return ESP_ERR_INVALID_STATE;
    }
    if (t->armed) {
        unlink_timer(t);
    }
    t->expiry = esp_timer_get_time() + (int64_t)us;
    t->period = period;
    insert_timer(t);
    pthread_cond_signal(&s_cond);
    pthread_mutex_unlock(&s_lock);
    return ESP_OK;
}

esp_err_t esp_timer_start_once(esp_timer_handle_t t, uint64_t timeout_us)
{
    return arm(t, timeout_us, 0, false);
}

esp_err_t esp_timer_start_periodic(esp_timer_handle_t t, uint64_t period_us)
{
    return arm(t, period_us, period_us, false);
}

esp_err_t esp_timer_restart(esp_timer_handle_t t, uint64_t timeout_us)
{
    if (t == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    pthread_mutex_lock(&s_lock);
    const bool armed = t->armed;
    const uint64_t period = t->period;
    pthread_mutex_unlock(&s_lock);
    if (!armed) {
        return ESP_ERR_INVALID_STATE;
    }
    return arm(t, timeout_us, period ? timeout_us : 0, true);
}

esp_err_t esp_timer_stop(esp_timer_handle_t t)
{
    if (t == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    pthread_mutex_lock(&s_lock);
    esp_err_t err = t->armed ? ESP_OK : ESP_ERR_INVALID_STATE;
    if (t->armed) {
        unlink_timer(t);
        pthread_cond_signal(&s_cond);
    }
    pthread_mutex_unlock(&s_lock);
    return err;
}

esp_err_t esp_timer_delete(esp_timer_handle_t t)
{
    if (t == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    pthread_mutex_lock(&s_lock);
    if (t->armed) {
        pthread_mutex_unlock(&s_lock);
        return ESP_ERR_INVALID_STATE;
    }
    pthread_mutex_unlock(&s_lock);
    free(t);
    return ESP_OK;
}

bool esp_timer_is_active(esp_timer_handle_t t)
{
    pthread_mutex_lock(&s_lock);
    bool a = t && t->armed;
    pthread_mutex_unlock(&s_lock);
    return a;
}
