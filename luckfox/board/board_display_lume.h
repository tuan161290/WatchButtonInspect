/*
 * Display and touch of the Luckfox Lume (Linux frame buffer + evdev), used by the Lume's
 * esp_lvgl_port (luckfox/port/esp_lvgl_port_lume.c). The shared board API (board_display.h) is
 * implemented on top of it in board_display_lume.c.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "hmi.h"
#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

/** One pixel of LVGL's colour format: RGB565 in this build (hmi_display.c works on it). */
#if LV_COLOR_DEPTH == 32
typedef uint32_t lume_px_t;
#else
typedef uint16_t lume_px_t;
#endif

/** The HMI's landscape picture (BOARD_LCD_H_RES x BOARD_LCD_V_RES, lume_px_t), kept whole: LVGL's
 *  strips are copied in by lume_present_strip(), the screenshot reads it. NULL before board_lcd_init(). */
lume_px_t *lume_present_shadow(void);

/** Copy one rendered strip (`px` holds exactly `area`) into the picture and remember the
 *  area for the next lume_present_frame(). LVGL thread. */
void lume_present_strip(const lv_area_t *area, const uint8_t *px);

/** Show the areas copied since the last call: turn and convert them into the hidden frame buffer
 *  page, then pan to it (single page: written in place). The pan ends in the background. LVGL thread. */
void lume_present_frame(void);

/** Drawing times since the last call (console 'cpu'). Any task. */
bool lume_present_stats(hmi_flip_stats_t *out);

/** Touch in HMI coordinates. False if there is no touch device. LVGL thread. */
bool lume_touch_read(int32_t *x, int32_t *y, bool *pressed);

#ifdef __cplusplus
}
#endif
