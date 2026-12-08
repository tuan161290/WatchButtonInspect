/* HMI simulator: board_display.h of the 4.3" display without the ESP LCD driver types. */
#pragma once
#include "esp_err.h"
#define BOARD_LCD_NATIVE_H_RES 480
#define BOARD_LCD_NATIVE_V_RES 800
#define BOARD_LCD_ROTATION_DEG 90
#define BOARD_LCD_H_RES 800
#define BOARD_LCD_V_RES 480
typedef void *esp_lcd_panel_handle_t;
esp_err_t board_lcd_backlight_set(int percent);
