/*
 * Real-time clock API of the board component (machine_clock.c uses it): the RX8025T of the
 * JC1060P470C, else a DS3231 module, else the ESP32-P4's own clock (board_rtc.c).
 *
 * Call from core 0. Not from the cyclic EtherCAT task.
 */

#pragma once

#include <stdbool.h>
#include <time.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Look for the RTC chip on the shared I2C bus (none found: the chip's own clock; still ESP_OK). */
esp_err_t board_rtc_init(void);

/**
 * Read the date and time (UTC is stored; years 2000..2099).
 * `valid` is false when the RTC lost power (VLF flag) or holds an impossible date; the time
 * must then be set before it is trusted.
 */
esp_err_t board_rtc_read(struct tm *out, bool *valid);

/** Write the date and time (UTC, years 2000..2099) and clear the low-voltage flag. */
esp_err_t board_rtc_write(const struct tm *tm);

#ifdef __cplusplus
}
#endif
