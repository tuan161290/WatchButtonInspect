/*
 * Luckfox Lume binding of SOEM (raw socket on a Linux interface): what soem_esp.h's functions need
 * from the patched nicdrv.c.
 *
 * This software is dual-licensed under GPLv3 and a commercial
 * license. See firmware/components/soem/SOEM/LICENSE.md for full license information.
 */
#pragma once

#include <stdbool.h>

/** The interface given to soem_esp_attach(), else `fallback` (the name passed to ecx_init()). */
const char *soem_lume_ifname(const char *fallback);
void soem_lume_count_tx(bool ok);
void soem_lume_count_rx(int bytes);
