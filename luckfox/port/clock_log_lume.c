/*
 * The clock over a power-off (lume_clock.h). A cell that is flat shows here as "LOST" after a long power-off and
 * "kept" after a short one, which the board bridges without it.
 */

#include <inttypes.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "esp_log.h"
#include "lume_clock.h"
#include "lume_port.h"
#include "nvs.h"

static const char *TAG = "clock";

#define ALIVE_S    300         /* between two notes of the time */
#define POWER_ON_S 120         /* the program starts within this after a power-on, else it was only restarted */
#define LOG_MAX    (64 * 1024) /* then it becomes clock.log.1 */

static pthread_mutex_t s_lock = PTHREAD_MUTEX_INITIALIZER; /* tasks "result" and LVGL, console */
static time_t s_last;    /* the last time known */
static double s_noted;   /* up_s() of the last note, 0: none yet */
static bool s_lost;      /* the RTC lost its time at this power-on, and it was not set since */

/* Seconds since the board started */
static double up_s(void)
{
    char t[64];
    double s = 0;
    return lume_read_text(lume_env("EHMI_UPTIME", "/proc/uptime"), t, sizeof(t)) && sscanf(t, "%lf", &s) == 1 ? s : 0;
}

static void last_save(time_t t)
{
    const int64_t v = t;
    nvs_handle_t h;
    s_last = t;
    s_noted = up_s();
    if (nvs_open("clock", NVS_READWRITE, &h) == ESP_OK) {
        if (nvs_set_blob(h, "last", &v, sizeof(v)) != ESP_OK || nvs_commit(h) != ESP_OK) {
            ESP_LOGE(TAG, "the time is not stored");
        }
        nvs_close(h);
    }
}

static time_t last_load(void)
{
    int64_t v = 0;
    size_t n = sizeof(v);
    nvs_handle_t h;
    if (nvs_open("clock", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_blob(h, "last", &v, &n) != ESP_OK || n != sizeof(v)) {
            v = 0;
        }
        nvs_close(h);
    }
    return (time_t)v;
}

/* "2026-12-29 09:56:34", local */
static const char *text(time_t t, char *out, size_t len)
{
    struct tm tm;
    localtime_r(&t, &tm);
    strftime(out, len, "%Y-%m-%d %H:%M:%S", &tm);
    return out;
}

/* "2 min", "16 h 40 min" */
static const char *span(int64_t s, char *out, size_t len)
{
    const int64_t m = (s < 0 ? 0 : s) / 60;
    if (m < 60) {
        snprintf(out, len, "%" PRId64 " min", m);
    } else {
        snprintf(out, len, "%" PRId64 " h %" PRId64 " min", m / 60, m % 60);
    }
    return out;
}

static void note(const char *line)
{
    char path[288], old[296];
    snprintf(path, sizeof(path), "%s/clock.log", lume_data_dir());
    struct stat st;
    if (stat(path, &st) == 0 && st.st_size > LOG_MAX) {
        snprintf(old, sizeof(old), "%s.1", path);
        (void)rename(path, old);
    }
    ESP_LOGI(TAG, "%s", line);
    FILE *f = fopen(path, "a");
    if (f == NULL) {
        return;
    }
    fprintf(f, "%s\n", line);
    (void)fflush(f);
    (void)fsync(fileno(f));
    (void)fclose(f);
}

time_t lume_clock_start(time_t rtc)
{
    char line[256], a[32], b[32], c[32];
    pthread_mutex_lock(&s_lock);
    s_last = last_load();
    const time_t last = s_last;
    const double up = up_s();
    s_lost = rtc == 0;
    if (up < POWER_ON_S) {
        if (rtc == 0) {
            snprintf(line, sizeof(line), "Power on: the RTC LOST its time. Last known: %s",
                     last ? text(last, a, sizeof(a)) : "never set");
        } else if (last == 0) {
            snprintf(line, sizeof(line), "Power on: %s from the RTC", text(rtc, a, sizeof(a)));
        } else {
            snprintf(line, sizeof(line), "Power on: %s from the RTC, time kept. Last known: %s (off for %s at most)",
                     text(rtc, a, sizeof(a)), text(last, b, sizeof(b)), span(rtc - last, c, sizeof(c)));
        }
        note(line);
    }
    pthread_mutex_unlock(&s_lock);
    return last;
}

void lume_clock_alive(time_t now)
{
    pthread_mutex_lock(&s_lock);
    if (s_noted == 0 || up_s() - s_noted >= ALIVE_S) {
        last_save(now);
    }
    pthread_mutex_unlock(&s_lock);
}

void lume_clock_set(time_t old, time_t now)
{
    char line[256], a[32], b[32], c[32];
    pthread_mutex_lock(&s_lock);
    if (old == 0 && s_lost && s_last != 0) {
        /* now it is known how long the power was off when the time was lost */
        snprintf(line, sizeof(line), "Set to %s by hand. Last known before: %s (off for %s at most)",
                 text(now, a, sizeof(a)), text(s_last, b, sizeof(b)),
                 span((int64_t)now - (int64_t)up_s() - s_last, c, sizeof(c)));
    } else if (old == 0) {
        snprintf(line, sizeof(line), "Set to %s by hand", text(now, a, sizeof(a)));
    } else {
        snprintf(line, sizeof(line), "Set to %s by hand, it was %s", text(now, a, sizeof(a)), text(old, b, sizeof(b)));
    }
    s_lost = false;
    note(line);
    last_save(now);
    pthread_mutex_unlock(&s_lock);
}
