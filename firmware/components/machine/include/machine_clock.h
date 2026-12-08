/*
 * Wall clock: the RX8025T RTC (board_rtc.h) keeps UTC, the system clock follows it, and the
 * time zone (UTC offset, stored in machine_store; UTC+07:00 unless one was stored) turns it into
 * local time for the HMI and the results.
 *
 * Core 0 only.
 */

#pragma once

#include <stdbool.h>
#include <time.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MACHINE_TZ_MIN_MINUTES (-12 * 60)
#define MACHINE_TZ_MAX_MINUTES (14 * 60)

/** Apply the stored time zone and set the system clock from the RTC. Call after machine_store_init(). */
esp_err_t machine_clock_init(void);

/** @return true once the clock holds a real date (RTC valid at start-up, or set since) */
bool machine_clock_valid(void);

/** Set the clock from a local date and time: system clock and RTC. */
esp_err_t machine_clock_set_local(const struct tm *local);

#ifdef __cplusplus
}
#endif
