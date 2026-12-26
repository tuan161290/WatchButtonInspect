/*
 * Forced into every file of the Lume build (-include): what newlib (the ESP C library) has and
 * older glibc does not. strlcpy/strlcat came to glibc only in 2.38; luckfox/port/esp_misc.c
 * defines them weak, so a newer glibc's own are equally fine.
 */
#pragma once
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
size_t strlcpy(char *dst, const char *src, size_t size);
size_t strlcat(char *dst, const char *src, size_t size);
#ifdef __cplusplus
}
#endif
