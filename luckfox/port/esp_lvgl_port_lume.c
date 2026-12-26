/*
 * esp_lvgl_port on the Luckfox Lume (see include/esp_lvgl_port.h): the LVGL thread, its lock, the
 * display on the Linux frame buffer and the evdev touch, so components/hmi/hmi.c runs unchanged.
 *
 * LVGL renders strips (partial mode, as on the ESP boards) into one draw buffer; each strip goes
 * into the board's picture copy and the frame is shown after the last strip (board_display_lume.c).
 * The colour format is LVGL's default: RGB565, as on the JC1060 (luckfox/tools/gen_sdkconfig.py).
 */

#define _GNU_SOURCE
#include <errno.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "board_display.h"
#include "board_display_lume.h"
#include "esp_log.h"
#include "esp_lvgl_port.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lume_port.h"

static const char *TAG = "lvgl_port";

/* A quarter of the picture per strip: LVGL redraws a full page in 4 strips. */
#define DRAW_BUF_LINES (BOARD_LCD_V_RES / 4)

static pthread_mutex_t s_lock;
static lvgl_port_cfg_t s_cfg;
static void *s_draw_buf;

static uint32_t tick_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u);
}

bool lvgl_port_lock(uint32_t timeout_ms)
{
    if (timeout_ms == 0) {
        return pthread_mutex_lock(&s_lock) == 0;
    }
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    uint64_t ns = (uint64_t)ts.tv_nsec + (uint64_t)timeout_ms * 1000000u;
    ts.tv_sec += (time_t)(ns / 1000000000u);
    ts.tv_nsec = (long)(ns % 1000000000u);
    return pthread_mutex_timedlock(&s_lock, &ts) == 0;
}

void lvgl_port_unlock(void)
{
    pthread_mutex_unlock(&s_lock);
}

static void lvgl_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "LVGL task started");
    for (;;) {
        uint32_t wait = LV_DEF_REFR_PERIOD;
        if (lvgl_port_lock(0)) {
            wait = lv_timer_handler();
            lvgl_port_unlock();
        }
        if (wait > (uint32_t)s_cfg.task_max_sleep_ms) {
            wait = (uint32_t)s_cfg.task_max_sleep_ms;
        }
        if (wait < 1) {
            wait = 1;
        }
        vTaskDelay(pdMS_TO_TICKS(wait));
    }
}

esp_err_t lvgl_port_init(const lvgl_port_cfg_t *cfg)
{
    s_cfg = *cfg;
    if (s_cfg.task_max_sleep_ms <= 0) {
        s_cfg.task_max_sleep_ms = 500;
    }
    lume_mutex_init(&s_lock, true);

    /* LVGL starts its drawing threads here; they inherit the CPUs. The caller, app_main(), only waits later. */
    lume_keep_off_rt_cpu();
    lv_init();
    lv_tick_set_cb(tick_ms);
    /* The ESP task priority stays below the workers, so LVGL is a normal (SCHED_OTHER) thread. */
    if (xTaskCreatePinnedToCore(lvgl_task, "lvgl", (uint32_t)s_cfg.task_stack, NULL, (UBaseType_t)s_cfg.task_priority,
                                NULL, s_cfg.task_affinity) != pdPASS) {
        return ESP_FAIL;
    }
    return ESP_OK;
}

static void flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px)
{
    lume_present_strip(area, px);
    if (lv_display_flush_is_last(disp)) {
        lume_present_frame();
    }
    lv_display_flush_ready(disp);
}

lv_display_t *lvgl_port_add_disp_dsi(const lvgl_port_display_cfg_t *disp_cfg,
                                     const lvgl_port_display_dsi_cfg_t *dsi_cfg)
{
    (void)disp_cfg; /* sizes are the HMI's (BOARD_LCD_*), the frame buffer's are the board's */
    (void)dsi_cfg;
    lvgl_port_lock(0);
    lv_display_t *disp = lv_display_create(BOARD_LCD_H_RES, BOARD_LCD_V_RES);
    if (disp) {
        const uint32_t size = (uint32_t)BOARD_LCD_H_RES * DRAW_BUF_LINES * (LV_COLOR_DEPTH / 8);
        s_draw_buf = aligned_alloc(64, size);
        if (s_draw_buf == NULL) {
            lv_display_delete(disp);
            disp = NULL;
        } else {
            lv_display_set_color_format(disp, LV_COLOR_FORMAT_DEFAULT);
            lv_display_set_buffers(disp, s_draw_buf, NULL, size, LV_DISPLAY_RENDER_MODE_PARTIAL);
            lv_display_set_flush_cb(disp, flush_cb);
        }
    }
    lvgl_port_unlock();
    if (disp == NULL) {
        ESP_LOGE(TAG, "LVGL display not created");
    }
    return disp;
}

static void touch_cb(lv_indev_t *indev, lv_indev_data_t *data)
{
    (void)indev;
    int32_t x, y;
    bool pressed;
    if (lume_touch_read(&x, &y, &pressed)) {
        data->point.x = x;
        data->point.y = y;
        data->state = pressed ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
    } else {
        data->state = LV_INDEV_STATE_RELEASED;
    }
}

lv_indev_t *lvgl_port_add_touch(const lvgl_port_touch_cfg_t *touch_cfg)
{
    lvgl_port_lock(0);
    lv_indev_t *indev = lv_indev_create();
    if (indev) {
        lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
        lv_indev_set_read_cb(indev, touch_cb);
        lv_indev_set_display(indev, touch_cfg->disp);
    }
    lvgl_port_unlock();
    return indev;
}
