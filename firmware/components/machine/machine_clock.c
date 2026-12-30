/*
 * Wall clock (machine_clock.h).
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include "board_rtc.h"
#include "esp_log.h"
#include "machine_clock.h"
#include "machine_store.h"
#include "sdkconfig.h"
#if CONFIG_MACHINE_CLOCK_LOG
#include "lume_clock.h"
#endif

static const char *TAG = "clock";

#define CLOCK_VALID_EPOCH 1700000000 /* 2023-11: anything earlier was never set */
#define TZ_VERSION        1
#define TZ_DEFAULT        (7 * 60) /* Vietnam, UTC+07:00 */

typedef struct {
    uint16_t version;
    int16_t minutes;
} tz_blob_t;

static int s_tz = TZ_DEFAULT;
static bool s_rtc;
static time_t s_last; /* the last time known before this start, 0 none */

static void apply_tz(int minutes)
{
    /* POSIX TZ counts west positive: UTC+07:00 is "UTC-07:00". */
    char tz[16];
    const int a = abs(minutes);
    snprintf(tz, sizeof(tz), "UTC%c%02d:%02d", minutes >= 0 ? '-' : '+', a / 60, a % 60);
    setenv("TZ", tz, 1);
    tzset();
}

esp_err_t machine_clock_init(void)
{
    tz_blob_t b;
    if (machine_store_load("tz", &b, sizeof(b)) == ESP_OK && b.version == TZ_VERSION &&
        b.minutes >= MACHINE_TZ_MIN_MINUTES && b.minutes <= MACHINE_TZ_MAX_MINUTES) {
        s_tz = b.minutes;
    }
    apply_tz(s_tz);

    esp_err_t err = board_rtc_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "RTC not found (%s): the clock is not set at start-up", esp_err_to_name(err));
        return err;
    }
    s_rtc = true;
    struct tm utc;
    bool valid = false;
    err = board_rtc_read(&utc, &valid);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "reading the RTC failed: %s", esp_err_to_name(err));
        return err;
    }
    time_t t = 0;
    if (valid) {
        /* The RTC holds UTC: timegm() is not in newlib, so convert with TZ temporarily at UTC. */
        setenv("TZ", "UTC0", 1);
        tzset();
        t = mktime(&utc);
        apply_tz(s_tz);
    }
    valid = t >= CLOCK_VALID_EPOCH;
#if CONFIG_MACHINE_CLOCK_LOG
    s_last = lume_clock_start(valid ? t : 0);
#endif
    if (!valid) {
        ESP_LOGW(TAG, "RTC lost its time (backup cell?): set the clock in Settings > Results and USB or with 'res clock'");
        return ESP_OK;
    }
    const struct timeval tv = {.tv_sec = t};
    settimeofday(&tv, NULL);
    struct tm local;
    localtime_r(&t, &local);
    char text[32];
    strftime(text, sizeof(text), "%Y-%m-%d %H:%M:%S", &local);
    ESP_LOGI(TAG, "clock set from the RTC: %s (local)", text);
    return ESP_OK;
}

bool machine_clock_valid(void)
{
    return time(NULL) >= CLOCK_VALID_EPOCH;
}

esp_err_t machine_clock_set_local(const struct tm *local)
{
    struct tm l = *local;
    l.tm_isdst = 0;
    const time_t t = mktime(&l);
    if (t < CLOCK_VALID_EPOCH) {
        return ESP_ERR_INVALID_ARG;
    }
    const struct timeval tv = {.tv_sec = t};
#if CONFIG_MACHINE_CLOCK_LOG
    const time_t old = machine_clock_valid() ? time(NULL) : 0;
    settimeofday(&tv, NULL);
    lume_clock_set(old, t);
#else
    settimeofday(&tv, NULL);
#endif
    if (!s_rtc) {
        ESP_LOGW(TAG, "clock set; no RTC, so it is lost at the next reset");
        return ESP_ERR_NOT_FOUND;
    }
    struct tm utc;
    gmtime_r(&t, &utc);
    return board_rtc_write(&utc);
}

bool machine_clock_last(struct tm *local)
{
    if (s_last < CLOCK_VALID_EPOCH) {
        return false;
    }
    localtime_r(&s_last, local);
    return true;
}

void machine_clock_tick(void)
{
#if CONFIG_MACHINE_CLOCK_LOG
    if (machine_clock_valid()) {
        lume_clock_alive(time(NULL));
    }
#endif
}
