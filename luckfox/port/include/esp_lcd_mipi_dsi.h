#pragma once
#include <stdint.h>
#include "esp_lcd_types.h"
/* hmi_screenshot.c: the landscape picture (RGB565) as LVGL drew it (luckfox/board/board_display_lume.c). */
esp_err_t esp_lcd_dpi_panel_get_frame_buffer(esp_lcd_panel_handle_t p, uint32_t n, void **fb, ...);
