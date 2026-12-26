#pragma once
#include "nvs.h"
/** Creates LUME_DATA_DIR/nvs. */
esp_err_t nvs_flash_init(void);
/** Removes every key of every namespace. */
esp_err_t nvs_flash_erase(void);
