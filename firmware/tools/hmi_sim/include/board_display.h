/* HMI simulator: board_display.h of the 7" JC1060P470C display (1024 x 600, landscape, no rotation)
 * without the ESP LCD driver types. */
#pragma once
#include "esp_err.h"
#ifdef SIM_LUME /* Luckfox Lume, 5-DSI-TOUCH-B (luckfox/board/board_display.h) */
#define BOARD_LCD_NATIVE_H_RES 1280
#define BOARD_LCD_NATIVE_V_RES 720
#else
#define BOARD_LCD_NATIVE_H_RES 1024
#define BOARD_LCD_NATIVE_V_RES 600
#endif
#define BOARD_LCD_ROTATION_DEG 0
#define BOARD_LCD_H_RES BOARD_LCD_NATIVE_H_RES
#define BOARD_LCD_V_RES BOARD_LCD_NATIVE_V_RES
typedef void *esp_lcd_panel_handle_t;
esp_err_t board_lcd_backlight_set(int percent);
