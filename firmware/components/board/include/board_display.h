/*
 * Display of the Guition JC1060P470C_I_W_Y: 7" 1024 x 600 IPS panel with a JD9165 driver IC on 2
 * MIPI-DSI lanes, GT911 touch on the shared I2C bus, backlight by LEDC PWM (sources in
 * board_display.c and EthercatHMI docs/BOARD.md 3.2, 3.3).
 *
 * The panel is landscape, the same way up as the HMI: no rotation (the 4" panel of the DEV-KIT was
 * portrait and turned by 90 degrees).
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
#define BOARD_LCD_NATIVE_H_RES 1024
#define BOARD_LCD_NATIVE_V_RES 600

/* What the HMI draws on: the panel as it is. */
#define BOARD_LCD_ROTATION_DEG 0
#define BOARD_LCD_H_RES        BOARD_LCD_NATIVE_H_RES
#define BOARD_LCD_V_RES        BOARD_LCD_NATIVE_V_RES

typedef struct {
    esp_lcd_panel_handle_t panel;
    esp_lcd_panel_io_handle_t io;
} board_lcd_t;

/** @return the display and the panel variant chosen in Kconfig, e.g. "JC1060P470C 7in (New panel)" */
const char *board_lcd_name(void);

/**
 * Bring up the display: backlight PWM (off), D-PHY power, DSI bus, JD9165 init. The panel then shows
 * its frame buffer; turn the backlight on with board_lcd_backlight_set().
 */
esp_err_t board_lcd_init(board_lcd_t *out);

/** Backlight brightness 0..100 %. Requires board_lcd_init(). */
esp_err_t board_lcd_backlight_set(int percent);

/**
 * GT911 touch controller on the shared I2C bus. Its RST and INT lines are driven, so it always comes
 * up at 0x5D. Points come out in HMI coordinates (BOARD_LCD_H_RES x BOARD_LCD_V_RES).
 */
esp_err_t board_touch_init(esp_lcd_touch_handle_t *out);

#ifdef __cplusplus
}
#endif
