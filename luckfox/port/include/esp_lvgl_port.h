/*
 * esp_lvgl_port's API on the Lume (luckfox/port/esp_lvgl_port_lume.c), so components/hmi/hmi.c runs
 * unchanged: lvgl_port_init() starts the LVGL thread, lvgl_port_add_disp_dsi() makes the display on
 * the Linux frame buffer (board_display_lume.c renders and turns it), lvgl_port_add_touch() the
 * evdev touch. The DSI/DMA fields are accepted and ignored.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_lcd_touch.h"
#include "esp_lcd_types.h"
#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int task_priority;
    int task_stack;
    int task_affinity;
    int task_max_sleep_ms;
    uint32_t task_stack_caps;
    int timer_period_ms;
} lvgl_port_cfg_t;

typedef struct {
    esp_lcd_panel_io_handle_t io_handle;
    esp_lcd_panel_handle_t panel_handle;
    esp_lcd_panel_handle_t control_handle;
    uint32_t buffer_size;
    bool double_buffer;
    uint32_t trans_size;
    uint32_t hres;
    uint32_t vres;
    bool monochrome;
    struct {
        bool swap_xy;
        bool mirror_x;
        bool mirror_y;
    } rotation;
    lv_color_format_t color_format;
    struct {
        unsigned buff_dma : 1;
        unsigned buff_spiram : 1;
        unsigned sw_rotate : 1;
        unsigned swap_bytes : 1;
        unsigned full_refresh : 1;
        unsigned direct_mode : 1;
    } flags;
} lvgl_port_display_cfg_t;

typedef struct {
    struct {
        unsigned avoid_tearing : 1;
    } flags;
} lvgl_port_display_dsi_cfg_t;

typedef struct {
    lv_display_t *disp;
    esp_lcd_touch_handle_t handle;
    struct {
        float x;
        float y;
    } scale;
} lvgl_port_touch_cfg_t;

esp_err_t lvgl_port_init(const lvgl_port_cfg_t *cfg);
lv_display_t *lvgl_port_add_disp_dsi(const lvgl_port_display_cfg_t *disp_cfg,
                                     const lvgl_port_display_dsi_cfg_t *dsi_cfg);
lv_indev_t *lvgl_port_add_touch(const lvgl_port_touch_cfg_t *touch_cfg);
/** Recursive; timeout_ms 0 waits for ever (as in esp_lvgl_port). */
bool lvgl_port_lock(uint32_t timeout_ms);
void lvgl_port_unlock(void);

#ifdef __cplusplus
}
#endif
