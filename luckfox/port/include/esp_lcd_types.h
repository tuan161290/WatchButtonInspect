/* Handle types the shared board and HMI headers name. On the Lume they are never used to draw:
 * luckfox/board/board_display_lume.c and esp_lvgl_port_lume.c own the frame buffer. */
#pragma once
#include "esp_err.h"
typedef struct esp_lcd_panel_t *esp_lcd_panel_handle_t;
typedef struct esp_lcd_panel_io_t *esp_lcd_panel_io_handle_t;
