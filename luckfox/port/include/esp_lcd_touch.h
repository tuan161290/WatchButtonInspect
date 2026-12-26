#pragma once
#include <stdint.h>
#include "esp_lcd_types.h"
#ifdef __cplusplus
extern "C" {
#endif
/* The Lume's touch: an evdev device (luckfox/board/board_display_lume.c), points in HMI coordinates. */
typedef struct esp_lcd_touch_s *esp_lcd_touch_handle_t;
typedef struct {
    uint16_t x, y, strength;
    uint8_t track_id;
} esp_lcd_touch_point_data_t;
esp_err_t esp_lcd_touch_read_data(esp_lcd_touch_handle_t tp);
esp_err_t esp_lcd_touch_get_data(esp_lcd_touch_handle_t tp, esp_lcd_touch_point_data_t *pt, uint8_t *n, uint8_t max);
#ifdef __cplusplus
}
#endif
