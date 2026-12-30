/*
 * What becomes of the clock over a power-off (luckfox/port/clock_log_lume.c), for machine_clock.c: the last time
 * known to be right, kept in the settings folder, and a line in <settings>/clock.log for every power-on and every
 * time the clock is set. The program's own log is in RAM and does not outlive the power (user, 2026-12-29).
 */
#pragma once

#include <stdbool.h>
#include <time.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Start-up. `rtc`: what the RTC holds, 0 if it lost its time. @return the last time known, 0 none */
time_t lume_clock_start(time_t rtc);

/** The clock is right and says `now`: kept every 5 minutes. */
void lume_clock_alive(time_t now);

/** The clock was set from `old` (what it held, 0: it was not set) to `now`. */
void lume_clock_set(time_t old, time_t now);

#ifdef __cplusplus
}
#endif
