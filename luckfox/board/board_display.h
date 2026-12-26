/*
 * Display of the Luckfox Lume build: the Waveshare 5-DSI-TOUCH-B (5", 720 x 1280 portrait, HX8394) on
 * the Lume's MIPI-DSI connector, with its touch controller and backlight on the panel's own I2C bus.
 * Stands in for firmware/components/board/include/board_display.h (this folder is first in the include path).
 *
 * The HMI draws a landscape picture, 1280 x 720; HMI_S() scales every size by 720/480 = 1.5. Linux shows
 * the panel as wired (portrait): board_display_lume.c turns the finished picture (LUME_PANEL_ROTATION), so
 * for LVGL and the shared code nothing is turned (BOARD_LCD_ROTATION_DEG 0).
 */
#pragma once

#include "esp_err.h"
#include "esp_lcd_touch.h"
#include "esp_lcd_types.h"
#include "sdkconfig.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BOARD_LCD_NATIVE_H_RES LUME_UI_H_RES
#define BOARD_LCD_NATIVE_V_RES LUME_UI_V_RES
#define BOARD_LCD_ROTATION_DEG 0
#define BOARD_LCD_H_RES        BOARD_LCD_NATIVE_H_RES
#define BOARD_LCD_V_RES        BOARD_LCD_NATIVE_V_RES

typedef struct {
    esp_lcd_panel_handle_t panel;
    esp_lcd_panel_io_handle_t io;
} board_lcd_t;

/** @return the panel's name, e.g. "5-DSI-TOUCH-B" */
const char *board_lcd_name(void);
/** Open the frame buffer. The kernel has the panel running already (boot logo). */
esp_err_t board_lcd_init(board_lcd_t *out);
/** Backlight brightness 0..100 %. Requires board_lcd_init(). */
esp_err_t board_lcd_backlight_set(int percent);
/** Open the touch's evdev device. Points come out in HMI coordinates. */
esp_err_t board_touch_init(esp_lcd_touch_handle_t *out);

#ifdef __cplusplus
}
#endif
