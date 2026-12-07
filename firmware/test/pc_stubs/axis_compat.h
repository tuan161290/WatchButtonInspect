/* PC test of the axis layer: forced include (newlib has strlcpy, MSVC does not). */
#pragma once
#include <stddef.h>
size_t strlcpy(char *dst, const char *src, size_t size);
/* GCC attributes: the packed PDO layouts of ecat_drive.h only live in memory here. */
#define __attribute__(x)
