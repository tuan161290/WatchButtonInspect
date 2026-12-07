/* PC test of the run log: forced include (GCC attributes, POSIX localtime_r). */
#pragma once
#include <time.h>
#define __attribute__(x)
struct tm *localtime_r(const time_t *t, struct tm *out);
