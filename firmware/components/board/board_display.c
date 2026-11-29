/*
 * Display, backlight and touch bring-up for the Waveshare 4-DSI-TOUCH-A (the machine's display,
 * default) or 4.3-DSI-TOUCH-A (Kconfig BOARD_LCD_GLASS) on the ESP32-P4-Module-DEV-KIT.
 *
 * Follows the Waveshare BSP (waveshare/esp32_p4_platform 2.0.1, esp32_p4_platform.c, LCD type
 * BSP_LCD_TYPE_480_800_4_3_INCH_A; commit bfeb6e6 of github.com/waveshareteam/Waveshare-ESP32-components):
 *   - panel controller at I2C 0x45: writes 0x95=0x11, 0x95=0x17 before the DSI bus is created,
 *     then 0x96 = brightness 0..255 (esp32_p4_platform.c:734-750 and bsp_display_brightness_set);
 *     the meaning of register 0x95 is not documented (UNVERIFIED: power and reset of panel and touch);
 *   - ST7701S init table, DPI timing and 500 Mbps lane rate (esp32_p4_platform.c:38-87, 753-777;
 *     include/bsp/display.h:55-58);
 *   - no reset GPIO (BSP_LCD_RST = NC): the ST7701 driver resets by command.
 * Differences from the BSP: the backlight stays off until the HMI has drawn its first frame, and the
 * touch points are turned for the landscape HMI.
 */

#include <inttypes.h>
#include "board_display.h"
#include "board_i2c.h"
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_st7701.h"
#include "esp_lcd_touch_gt911.h"
#include "esp_ldo_regulator.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "board_lcd";

#define DSI_LANES          2      /* J3 carries lanes 0 and 1 (SCH DSI) */
#define DSI_PHY_LDO_CHAN   3      /* LDO_VO3 feeds VDD_MIPI_DPHY (BSP display.h:74-75) */
#define DSI_PHY_LDO_MV     2500
#define DPI_CLOCK_MHZ      30     /* BSP:754: (480+96) x (800+70) x 59.9 Hz */
#define CTRL_ADDR          0x45   /* panel controller on the DSI connector's I2C */
#define CTRL_HZ            100000 /* BSP uses 100 kHz for it */
#define CTRL_REG_POWER     0x95
#define CTRL_REG_BRIGHT    0x96
#define CTRL_TIMEOUT_MS    50
#define CTRL_SETTLE_MS     50     /* our margin after the power-up writes (the BSP has none) */
#define TOUCH_I2C_HZ       400000 /* BSP CONFIG_BSP_I2C_CLK_SPEED_HZ */

#if CONFIG_BOARD_LCD_4_INCH_A
#define PANEL_NAME "4-DSI-TOUCH-A"
/* ST7701S init table of the 4" panel, copied from BSP esp32_p4_platform.c:89-130. */
static const st7701_lcd_init_cmd_t s_init[] = {
    {0x11, (uint8_t[]){0x00}, 0, 120}, /* sleep out, 120 ms */
    {0xFF, (uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x13}, 5, 0},
    {0xEF, (uint8_t[]){0x08}, 1, 0},
    {0xFF, (uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x10}, 5, 0},
    {0xC0, (uint8_t[]){0x63, 0x00}, 2, 0},
    {0xC1, (uint8_t[]){0x0C, 0x02}, 2, 0},
    {0xC2, (uint8_t[]){0x01, 0x07}, 2, 0},
    {0xCC, (uint8_t[]){0x10}, 1, 0},
    {0xB0, (uint8_t[]){0xCD, 0x18, 0x1F, 0x0F, 0x13, 0x08, 0x09, 0x08, 0x08, 0x24, 0x03, 0x10, 0x0E, 0x21, 0x24, 0x0B}, 16, 0},
    {0xB1, (uint8_t[]){0xC3, 0x0F, 0x18, 0x0B, 0x0F, 0x05, 0x09, 0x09, 0x08, 0x24, 0x06, 0x13, 0x13, 0x28, 0x2D, 0x15}, 16, 0},
    {0xFF, (uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x11}, 5, 0},
    {0xB0, (uint8_t[]){0x5D}, 1, 0},
    {0xB1, (uint8_t[]){0x3F}, 1, 0},
    {0xB2, (uint8_t[]){0x82}, 1, 0},
    {0xB3, (uint8_t[]){0x80}, 1, 0},
    {0xB5, (uint8_t[]){0x45}, 1, 0},
    {0xB7, (uint8_t[]){0x85}, 1, 0},
    {0xB8, (uint8_t[]){0x21}, 1, 0},
    {0xB9, (uint8_t[]){0x10, 0x1F}, 2, 0},
    {0xBB, (uint8_t[]){0x03}, 1, 0},
    {0xBC, (uint8_t[]){0x3E}, 1, 0},
    {0xC1, (uint8_t[]){0x78}, 1, 0},
    {0xC2, (uint8_t[]){0x78}, 1, 0},
    {0xD0, (uint8_t[]){0x88}, 1, 100},
    {0xE0, (uint8_t[]){0x00, 0x00, 0x02}, 3, 0},
    {0xE1, (uint8_t[]){0x04, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0x20, 0x20}, 11, 0},
    {0xE2, (uint8_t[]){0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, 12, 0},
    {0xE3, (uint8_t[]){0x00, 0x00, 0x33, 0x00}, 4, 0},
    {0xE4, (uint8_t[]){0x22, 0x00}, 2, 0},
    {0xE5, (uint8_t[]){0x04, 0x34, 0x9A, 0xA0, 0x06, 0x34, 0x9A, 0xA0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, 16, 0},
    {0xE6, (uint8_t[]){0x00, 0x00, 0x33, 0x00}, 4, 0},
    {0xE7, (uint8_t[]){0x22, 0x00}, 2, 0},
    {0xE8, (uint8_t[]){0x05, 0x34, 0x9A, 0xA0, 0x07, 0x34, 0x9A, 0xA0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, 16, 0},
    {0xEB, (uint8_t[]){0x02, 0x00, 0x40, 0x40, 0x00, 0x00, 0x00}, 7, 0},
    {0xEC, (uint8_t[]){0x00, 0x00}, 2, 0},
    {0xED, (uint8_t[]){0xFA, 0x45, 0x0B, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xB0, 0x54, 0xAF}, 16, 0},
    {0xFF, (uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x00}, 5, 200},
    {0x29, (uint8_t[]){0x00}, 0, 0}, /* display on */
};
#else
#define PANEL_NAME "4.3-DSI-TOUCH-A"
/* ST7701S init table of the 4.3" panel, copied from BSP esp32_p4_platform.c:39-87. */
static const st7701_lcd_init_cmd_t s_init[] = {
    {0xFF, (uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x13}, 5, 0},
    {0xEF, (uint8_t[]){0x08}, 1, 0},
    {0xFF, (uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x10}, 5, 0},
    {0xC0, (uint8_t[]){0x63, 0x00}, 2, 0},
    {0xC1, (uint8_t[]){0x0D, 0x02}, 2, 0},
    {0xC2, (uint8_t[]){0x17, 0x08}, 2, 0},
    {0xCC, (uint8_t[]){0x10}, 1, 0},
    {0xB0, (uint8_t[]){0x40, 0xC9, 0x94, 0x0E, 0x10, 0x05, 0x0B, 0x09, 0x08, 0x26, 0x04, 0x52, 0x10, 0x69, 0x6B, 0x69}, 16, 0},
    {0xB1, (uint8_t[]){0x40, 0xD2, 0x98, 0x0C, 0x92, 0x07, 0x09, 0x08, 0x07, 0x25, 0x02, 0x0E, 0x0C, 0x6E, 0x78, 0x55}, 16, 0},
    {0xFF, (uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x11}, 5, 0},
    {0xB0, (uint8_t[]){0x5D}, 1, 0},
    {0xB1, (uint8_t[]){0x4E}, 1, 0},
    {0xB2, (uint8_t[]){0x87}, 1, 0},
    {0xB3, (uint8_t[]){0x80}, 1, 0},
    {0xB5, (uint8_t[]){0x4E}, 1, 0},
    {0xB7, (uint8_t[]){0x85}, 1, 0},
    {0xB8, (uint8_t[]){0x21}, 1, 0},
    {0xB9, (uint8_t[]){0x10, 0x1F}, 2, 0},
    {0xBB, (uint8_t[]){0x03}, 1, 0},
    {0xBC, (uint8_t[]){0x00}, 1, 0},
    {0xC1, (uint8_t[]){0x78}, 1, 0},
    {0xC2, (uint8_t[]){0x78}, 1, 0},
    {0xD0, (uint8_t[]){0x88}, 1, 0},
    {0xE0, (uint8_t[]){0x00, 0x3A, 0x02}, 3, 0},
    {0xE1, (uint8_t[]){0x04, 0xA0, 0x00, 0xA0, 0x05, 0xA0, 0x00, 0xA0, 0x00, 0x40, 0x40}, 11, 0},
    {0xE2, (uint8_t[]){0x30, 0x00, 0x40, 0x40, 0x32, 0xA0, 0x00, 0xA0, 0x00, 0xA0, 0x00, 0xA0, 0x00}, 13, 0},
    {0xE3, (uint8_t[]){0x00, 0x00, 0x33, 0x33}, 4, 0},
    {0xE4, (uint8_t[]){0x44, 0x44}, 2, 0},
    {0xE5, (uint8_t[]){0x09, 0x2E, 0xA0, 0xA0, 0x0B, 0x30, 0xA0, 0xA0, 0x05, 0x2A, 0xA0, 0xA0, 0x07, 0x2C, 0xA0, 0xA0}, 16, 0},
    {0xE6, (uint8_t[]){0x00, 0x00, 0x33, 0x33}, 4, 0},
    {0xE7, (uint8_t[]){0x44, 0x44}, 2, 0},
    {0xE8, (uint8_t[]){0x08, 0x2D, 0xA0, 0xA0, 0x0A, 0x2F, 0xA0, 0xA0, 0x04, 0x29, 0xA0, 0xA0, 0x06, 0x2B, 0xA0, 0xA0}, 16, 0},
    {0xEB, (uint8_t[]){0x00, 0x00, 0x4E, 0x4E, 0x00, 0x00, 0x00}, 7, 0},
    {0xEC, (uint8_t[]){0x08, 0x01}, 2, 0},
    {0xED, (uint8_t[]){0xB0, 0x2B, 0x98, 0xA4, 0x56, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xF7, 0x65, 0x4A, 0x89, 0xB2, 0x0B}, 16, 0},
    {0xEF, (uint8_t[]){0x08, 0x08, 0x08, 0x45, 0x3F, 0x54}, 6, 0},
    {0xFF, (uint8_t[]){0x77, 0x01, 0x00, 0x00, 0x00}, 5, 0},
    {0x11, (uint8_t[]){0x00}, 0, 120}, /* sleep out, 120 ms */
    {0x29, (uint8_t[]){0x00}, 0, 0},   /* display on */
};
#endif

static i2c_master_dev_handle_t s_ctrl;

static esp_err_t ctrl_write(uint8_t reg, uint8_t value)
{
    const uint8_t tx[2] = {reg, value};
    return i2c_master_transmit(s_ctrl, tx, sizeof(tx), CTRL_TIMEOUT_MS);
}

static esp_err_t ctrl_init(void)
{
    if (s_ctrl) {
        return ESP_OK;
    }
    i2c_master_bus_handle_t bus;
    ESP_RETURN_ON_ERROR(board_i2c_bus(&bus), TAG, "I2C bus");
    ESP_RETURN_ON_ERROR(i2c_master_probe(bus, CTRL_ADDR, CTRL_TIMEOUT_MS), TAG,
                        "no panel controller at 0x%02x: check the DSI cable and the display's 5 V", CTRL_ADDR);
    const i2c_device_config_t dev = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = CTRL_ADDR,
        .scl_speed_hz = CTRL_HZ,
    };
    return i2c_master_bus_add_device(bus, &dev, &s_ctrl);
}

board_lcd_panel_t board_lcd_panel_default(void)
{
    return BOARD_LCD_PANEL_NEW;
}

const char *board_lcd_panel_name(board_lcd_panel_t panel)
{
    return (panel == BOARD_LCD_PANEL_NEW || panel == BOARD_LCD_PANEL_OLD) ? PANEL_NAME : "?";
}

esp_err_t board_lcd_backlight_set(int percent)
{
    ESP_RETURN_ON_FALSE(s_ctrl, ESP_ERR_INVALID_STATE, TAG, "backlight not initialised");
    percent = percent < 0 ? 0 : (percent > 100 ? 100 : percent);
    return ctrl_write(CTRL_REG_BRIGHT, (uint8_t)(255 * percent / 100));
}

esp_err_t board_lcd_init(board_lcd_panel_t panel, board_lcd_t *out)
{
    (void)panel;
    ESP_RETURN_ON_FALSE(out, ESP_ERR_INVALID_ARG, TAG, "no output");
    esp_err_t ret = ESP_OK;
    esp_lcd_dsi_bus_handle_t dsi = NULL;
    esp_lcd_panel_io_handle_t io = NULL;
    esp_lcd_panel_handle_t lcd = NULL;

    ESP_LOGI(TAG, PANEL_NAME ": ST7701S, %d lanes at %d Mbps, DPI %d MHz, turned %d deg", DSI_LANES,
             CONFIG_BOARD_LCD_DSI_LANE_MBPS, DPI_CLOCK_MHZ, BOARD_LCD_ROTATION_DEG);

    /* Panel controller: power-up as the BSP does, backlight off until the first frame. */
    ESP_RETURN_ON_ERROR(ctrl_init(), TAG, "panel controller");
    ESP_RETURN_ON_ERROR(ctrl_write(CTRL_REG_POWER, 0x11), TAG, "panel power 1");
    ESP_RETURN_ON_ERROR(ctrl_write(CTRL_REG_POWER, 0x17), TAG, "panel power 2");
    ESP_RETURN_ON_ERROR(ctrl_write(CTRL_REG_BRIGHT, 0x00), TAG, "backlight off");
    vTaskDelay(pdMS_TO_TICKS(CTRL_SETTLE_MS));

    /* D-PHY power: from "no power" to "shutdown" state before the DSI bus is created. */
    static esp_ldo_channel_handle_t phy_ldo;
    if (phy_ldo == NULL) {
        const esp_ldo_channel_config_t ldo = {.chan_id = DSI_PHY_LDO_CHAN, .voltage_mv = DSI_PHY_LDO_MV};
        ESP_RETURN_ON_ERROR(esp_ldo_acquire_channel(&ldo, &phy_ldo), TAG, "D-PHY LDO");
    }

    /* phy_clk_src left 0: the driver picks the D-PHY PLL reference for the chip revision (XTAL on
     * P4 v3.x). MIPI_DSI_PHY_CLK_SRC_DEFAULT is the v1.x PLL_F20M, which a v3.x build rejects with
     * abort() in esp_lcd_new_dsi_bus() (seen on the DEV-KIT's P4 v3.2, 2026-11-26). */
    const esp_lcd_dsi_bus_config_t bus = {
        .bus_id = 0,
        .num_data_lanes = DSI_LANES,
        .lane_bit_rate_mbps = CONFIG_BOARD_LCD_DSI_LANE_MBPS,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_dsi_bus(&bus, &dsi), TAG, "DSI bus");

    const esp_lcd_dbi_io_config_t dbi = {.virtual_channel = 0, .lcd_cmd_bits = 8, .lcd_param_bits = 8};
    ESP_GOTO_ON_ERROR(esp_lcd_new_panel_io_dbi(dsi, &dbi, &io), err, TAG, "DBI io");

    const esp_lcd_dpi_panel_config_t dpi = {
        .virtual_channel = 0,
        .dpi_clk_src = MIPI_DSI_DPI_CLK_SRC_DEFAULT,
        .dpi_clock_freq_mhz = DPI_CLOCK_MHZ,
        .in_color_format = LCD_COLOR_FMT_RGB565,  /* frame buffer */
        .out_color_format = LCD_COLOR_FMT_RGB565, /* COLMOD 0x55, sent by the driver for 16 bpp */
        .num_fbs = 1,
        .video_timing = {
            .h_size = BOARD_LCD_NATIVE_H_RES,
            .v_size = BOARD_LCD_NATIVE_V_RES,
            .hsync_back_porch = 42,
            .hsync_pulse_width = 12,
            .hsync_front_porch = 42,
            .vsync_back_porch = 2,
            .vsync_pulse_width = 8,
            .vsync_front_porch = 60,
        },
    };
    const st7701_vendor_config_t vendor = {
        .init_cmds = s_init,
        .init_cmds_size = sizeof(s_init) / sizeof(s_init[0]),
        .mipi_config = {.dsi_bus = dsi, .dpi_config = &dpi},
        .flags = {.use_mipi_interface = 1},
    };
    const esp_lcd_panel_dev_config_t dev = {
        .reset_gpio_num = -1, /* not wired: software reset */
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
        .vendor_config = (void *)&vendor,
    };
    /* No esp_lcd_dpi_panel_enable_dma2d(): the BSP on IDF 6 copies strips into the frame buffer
     * with the CPU, and the DMA2D copy was the first suspect for stripes seen on the DEV-KIT
     * (2026-11-26). */
    ESP_GOTO_ON_ERROR(esp_lcd_new_panel_st7701(io, &dev, &lcd), err, TAG, "ST7701 panel");
    ESP_GOTO_ON_ERROR(esp_lcd_panel_reset(lcd), err, TAG, "panel reset");
    ESP_GOTO_ON_ERROR(esp_lcd_panel_init(lcd), err, TAG, "panel init");
    ESP_GOTO_ON_ERROR(esp_lcd_panel_disp_on_off(lcd, true), err, TAG, "panel on"); /* as the BSP */

    out->panel = lcd;
    out->io = io;
    return ESP_OK;

err:
    if (lcd) {
        esp_lcd_panel_del(lcd);
    }
    if (io) {
        esp_lcd_panel_io_del(io);
    }
    if (dsi) {
        esp_lcd_del_dsi_bus(dsi);
    }
    return ret;
}

esp_err_t board_touch_init(esp_lcd_touch_handle_t *out)
{
    ESP_RETURN_ON_FALSE(out, ESP_ERR_INVALID_ARG, TAG, "no output");
    i2c_master_bus_handle_t i2c;
    ESP_RETURN_ON_ERROR(board_i2c_bus(&i2c), TAG, "I2C bus");

    /* Without RST/INT the GT911 picks its address from the INT level at power-up: try both (BSP). */
    static esp_lcd_touch_io_gt911_config_t gt911;
    if (i2c_master_probe(i2c, ESP_LCD_TOUCH_IO_I2C_GT911_ADDRESS, 50) == ESP_OK) {
        gt911.dev_addr = ESP_LCD_TOUCH_IO_I2C_GT911_ADDRESS;
    } else if (i2c_master_probe(i2c, ESP_LCD_TOUCH_IO_I2C_GT911_ADDRESS_BACKUP, 50) == ESP_OK) {
        gt911.dev_addr = ESP_LCD_TOUCH_IO_I2C_GT911_ADDRESS_BACKUP;
    } else {
        ESP_LOGE(TAG, "GT911 answers neither at 0x%02x nor at 0x%02x", ESP_LCD_TOUCH_IO_I2C_GT911_ADDRESS,
                 ESP_LCD_TOUCH_IO_I2C_GT911_ADDRESS_BACKUP);
        return ESP_ERR_NOT_FOUND;
    }

    esp_lcd_panel_io_handle_t io = NULL;
    esp_lcd_panel_io_i2c_config_t io_cfg = ESP_LCD_TOUCH_IO_I2C_GT911_CONFIG();
    io_cfg.dev_addr = gt911.dev_addr;
    io_cfg.scl_speed_hz = TOUCH_I2C_HZ;
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_i2c(i2c, &io_cfg, &io), TAG, "touch io");

#if CONFIG_BOARD_LCD_4_INCH_A
    /*
     * The 4" glass's GT911 reports landscape 800 x 480 already, the right way up for the 90 deg turn.
     * Measured 2026-11-26 by tapping the corners of the upright landscape picture: top left 31,30;
     * top right 771,27; bottom right 765,465; bottom left 35,448 (raw). 270 deg: both mirrored.
     */
    const esp_lcd_touch_config_t cfg = {
        .x_max = BOARD_LCD_NATIVE_V_RES,
        .y_max = BOARD_LCD_NATIVE_H_RES,
        .rst_gpio_num = GPIO_NUM_NC,
        .int_gpio_num = GPIO_NUM_NC,
        .levels = {.reset = 0, .interrupt = 0},
        .flags = {
            .swap_xy = 0,
            .mirror_x = BOARD_LCD_ROTATION_DEG == 270,
            .mirror_y = BOARD_LCD_ROTATION_DEG == 270,
        },
        .driver_data = &gt911,
    };
#else
    /*
     * The 4.3" GT911 is taken to report panel coordinates (480 x 800; UNVERIFIED on that glass).
     * esp_lcd_touch mirrors, then swaps, in
     * software; this matches the PPA rotation of esp_lvgl_port (lvgl_port_rotate_area):
     *   90 deg:  x = 800 - y_panel, y = x_panel   (mirror Y, swap)
     *   270 deg: x = y_panel, y = 480 - x_panel   (mirror X, swap)
     *   180 deg: x = 480 - x_panel, y = 800 - y_panel
     */
    const esp_lcd_touch_config_t cfg = {
        .x_max = BOARD_LCD_NATIVE_H_RES,
        .y_max = BOARD_LCD_NATIVE_V_RES,
        .rst_gpio_num = GPIO_NUM_NC,
        .int_gpio_num = GPIO_NUM_NC,
        .levels = {.reset = 0, .interrupt = 0},
        .flags = {
            .swap_xy = BOARD_LCD_ROTATION_DEG == 90 || BOARD_LCD_ROTATION_DEG == 270,
            .mirror_x = BOARD_LCD_ROTATION_DEG == 180 || BOARD_LCD_ROTATION_DEG == 270,
            .mirror_y = BOARD_LCD_ROTATION_DEG == 90 || BOARD_LCD_ROTATION_DEG == 180,
        },
        .driver_data = &gt911,
    };
#endif
    esp_err_t ret = esp_lcd_touch_new_i2c_gt911(io, &cfg, out);
    if (ret != ESP_OK) {
        esp_lcd_panel_io_del(io);
    } else {
        ESP_LOGI(TAG, "GT911 at 0x%02x, polled (no INT line)", gt911.dev_addr);
    }
    return ret;
}
