/*
 * The Lume's real-time clock through Linux (/dev/rtc0: the T153's RTC, kept by the cell on the
 * board's 2-pin RTC header; it kept the time over a short power-off on 2026-12-28). Implements board_rtc.h for
 * machine_clock.c. The RTC holds UTC, as on the ESP boards.
 */

#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <linux/rtc.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include "board_rtc.h"
#include "esp_log.h"
#include "lume_port.h"

static const char *TAG = "rtc";

static const char *dev(void)
{
    return lume_env("EHMI_RTC", "/dev/rtc0");
}

esp_err_t board_rtc_init(void)
{
    int fd = open(dev(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        ESP_LOGW(TAG, "%s: %s", dev(), strerror(errno));
        return ESP_ERR_NOT_FOUND;
    }
    close(fd);
    return ESP_OK;
}

esp_err_t board_rtc_read(struct tm *out, bool *valid)
{
    int fd = open(dev(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        return ESP_ERR_NOT_FOUND;
    }
    struct rtc_time t;
    memset(&t, 0, sizeof(t));
    const int r = ioctl(fd, RTC_RD_TIME, &t);
    const int e = errno;
    close(fd);
    if (r != 0) {
        /* EINVAL: the RTC lost its time (as VLF on the RX8025T) */
        *valid = false;
        memset(out, 0, sizeof(*out));
        return e == EINVAL ? ESP_OK : ESP_FAIL;
    }
    memset(out, 0, sizeof(*out));
    out->tm_sec = t.tm_sec;
    out->tm_min = t.tm_min;
    out->tm_hour = t.tm_hour;
    out->tm_mday = t.tm_mday;
    out->tm_mon = t.tm_mon;
    out->tm_year = t.tm_year;
    out->tm_wday = t.tm_wday;
    out->tm_yday = t.tm_yday;
    /* 1970 is what an RTC without a backup cell starts from */
    *valid = out->tm_year >= 100 && out->tm_year < 200;
    return ESP_OK;
}

esp_err_t board_rtc_write(const struct tm *tm)
{
    int fd = open(dev(), O_WRONLY | O_CLOEXEC);
    if (fd < 0) {
        return ESP_ERR_NOT_FOUND;
    }
    struct rtc_time t;
    memset(&t, 0, sizeof(t));
    t.tm_sec = tm->tm_sec;
    t.tm_min = tm->tm_min;
    t.tm_hour = tm->tm_hour;
    t.tm_mday = tm->tm_mday;
    t.tm_mon = tm->tm_mon;
    t.tm_year = tm->tm_year;
    t.tm_wday = tm->tm_wday;
    t.tm_yday = tm->tm_yday;
    const int r = ioctl(fd, RTC_SET_TIME, &t);
    close(fd);
    return r == 0 ? ESP_OK : ESP_FAIL;
}
