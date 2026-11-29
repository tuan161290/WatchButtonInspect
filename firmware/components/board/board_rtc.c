/*
 * Clock of the ESP32-P4 itself, behind the board_rtc.h API (the DEV-KIT has no RTC chip).
 *
 * The DEV-KIT feeds the chip's VBAT pin from the 3.3 V rail through a diode and from the "RTC BAT"
 * connector H6 (SCH, RTC BAT: D2 B5819WS, ESP_VBAT), meant for a rechargeable cell. With a cell
 * fitted the low-power domain keeps running through a power cut, and ESP-IDF keeps the time in
 * its registers, so the system clock comes back by itself at start-up. Without a cell it starts
 * at 1970 and is reported as not valid.
 *
 * UNVERIFIED on the board. There is no 32 kHz crystal (GPIO0/1 go to the header), so the clock
 * runs from the internal RC oscillator while the power is off and may drift by minutes a day;
 * internet time (Settings > Network) corrects it.
 */

#include <string.h>
#include <sys/time.h>
#include "board_rtc.h"
#include "esp_check.h"
#include "esp_log.h"

static const char *TAG = "board_rtc";

#define VALID_FROM 1735689600 /* 2025-01-01 00:00 UTC: anything earlier was never set */

esp_err_t board_rtc_init(void)
{
    return ESP_OK;
}

esp_err_t board_rtc_read(struct tm *out, bool *valid)
{
    ESP_RETURN_ON_FALSE(out && valid, ESP_ERR_INVALID_ARG, TAG, "no output");
    struct timeval tv;
    gettimeofday(&tv, NULL);
    const time_t t = tv.tv_sec;
    gmtime_r(&t, out);
    *valid = t >= VALID_FROM;
    return ESP_OK;
}

esp_err_t board_rtc_write(const struct tm *tm)
{
    ESP_RETURN_ON_FALSE(tm, ESP_ERR_INVALID_ARG, TAG, "no time");
    /* machine_clock sets the system clock before it calls this, and that is the RTC here. */
    ESP_LOGI(TAG, "clock set to %04d-%02d-%02d %02d:%02d:%02d UTC (kept by the chip while VBAT has power)",
             tm->tm_year + 1900, tm->tm_mon + 1, tm->tm_mday, tm->tm_hour, tm->tm_min, tm->tm_sec);
    return ESP_OK;
}
