/* HMI simulator: board_display.h of the 7" JC1060P470C (1024 x 600, landscape, not turned) without
 * the ESP LCD driver types. Keep the sizes those of components/board/include/board_display.h. */
#pragma once
#include "esp_err.h"
#define BOARD_LCD_NATIVE_H_RES 1024
#define BOARD_LCD_NATIVE_V_RES 600
#define BOARD_LCD_ROTATION_DEG 0
#define BOARD_LCD_H_RES 1024
#define BOARD_LCD_V_RES 600
typedef void *esp_lcd_panel_handle_t;
esp_err_t board_lcd_backlight_set(int percent);
