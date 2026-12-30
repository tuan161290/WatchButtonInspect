/* The microSD slot of the Lume (luckfox/port/card_lume.c), for result.c. */
#pragma once

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** The memory card in the slot: 0 none, else a number that is another one after every insertion. */
uint32_t lume_card_id(void);

/** Mount it on `dir` (made if missing): FAT32 or exFAT, the first partition that has one, else the whole card. */
esp_err_t lume_card_mount(const char *dir);

void lume_card_unmount(const char *dir);

#ifdef __cplusplus
}
#endif
