/*
 * Waveshare 4-DSI-TOUCH-A (or 4.3-DSI-TOUCH-A, Kconfig BOARD_LCD_GLASS) on the ESP32-P4-Module-DEV-KIT:
 * 480x800 IPS panel with an ST7701S
 * driver IC on 2 MIPI-DSI lanes, GT911 touch, and a panel controller at I2C 0x45 that does the
 * panel power-up and the backlight (sources in board_display.c).
 *
 * The panel is portrait (480 wide, 800 high). The HMI is landscape: LVGL renders 800x480 and the
 * PPA rotates each strip into the frame buffer (hmi.c); touch points are turned the same way here.
 *
 * Same API as the EthercatHMI board component, so app_core and the HMI build unchanged.
 * Call everything from a task on core 0: the DSI/DMA2D and I2C interrupts are installed on the
 * calling core, and core 1 belongs to EtherCAT.
 */

#pragma once

#include "esp_err.h"
#include "esp_lcd_touch.h"
#include "esp_lcd_types.h"
#include "sdkconfig.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Panel as wired (frame buffer, DPI timing). */
#define BOARD_LCD_NATIVE_H_RES 480
#define BOARD_LCD_NATIVE_V_RES 800

/* What the HMI draws on: the panel turned by BOARD_LCD_ROTATION_DEG. */
#define BOARD_LCD_ROTATION_DEG CONFIG_BOARD_LCD_ROTATION_DEG
#if BOARD_LCD_ROTATION_DEG == 90 || BOARD_LCD_ROTATION_DEG == 270
#define BOARD_LCD_H_RES BOARD_LCD_NATIVE_V_RES
#define BOARD_LCD_V_RES BOARD_LCD_NATIVE_H_RES
#else
#define BOARD_LCD_H_RES BOARD_LCD_NATIVE_H_RES
#define BOARD_LCD_V_RES BOARD_LCD_NATIVE_V_RES
#endif

/**
 * Kept for app_core (console 'panel'), which was written for a board with two glass variants.
 * This display has one: both values select it.
 */
typedef enum {
    BOARD_LCD_PANEL_NEW = 1,
    BOARD_LCD_PANEL_OLD = 2,
} board_lcd_panel_t;

typedef struct {
    esp_lcd_panel_handle_t panel;
    esp_lcd_panel_io_handle_t io;
} board_lcd_t;

/** @return BOARD_LCD_PANEL_NEW */
board_lcd_panel_t board_lcd_panel_default(void);

/** @return the glass chosen in Kconfig ("4-DSI-TOUCH-A" or "4.3-DSI-TOUCH-A") for either value, "?" otherwise */
const char *board_lcd_panel_name(board_lcd_panel_t panel);

/**
 * Bring up the display: panel power-up through its controller (backlight stays off), D-PHY power,
 * DSI bus, ST7701S init. The panel then shows its frame buffer; turn the backlight on with
 * board_lcd_backlight_set().
 */
esp_err_t board_lcd_init(board_lcd_panel_t panel, board_lcd_t *out);

/** Backlight brightness 0..100 %. Requires board_lcd_init(). */
esp_err_t board_lcd_backlight_set(int percent);

/**
 * GT911 touch controller on the shared I2C bus (at 0x5D or 0x14: its reset and interrupt lines
 * are not wired, so it is polled). Points come out in HMI coordinates (BOARD_LCD_H_RES x
 * BOARD_LCD_V_RES). Call after board_lcd_init(): the panel controller powers the touch too.
 */
esp_err_t board_touch_init(esp_lcd_touch_handle_t *out);

#ifdef __cplusplus
}
#endif
