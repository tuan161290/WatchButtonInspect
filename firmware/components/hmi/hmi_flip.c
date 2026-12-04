/*
 * Tear-free display: two DPI frame buffers, swapped at the end of a scanned frame
 * (CONFIG_BOARD_LCD_DOUBLE_FB; user report 2026-12-01: dragging a card showed a tear line).
 *
 * Before: the PPA turned each LVGL strip into a buffer that was then copied into the one frame
 * buffer while the DSI DMA was reading it, so the top and the bottom of the screen could show
 * different frames.
 *
 * Now LVGL still renders partial landscape strips into internal RAM, and this flush callback (in
 * place of esp_lvgl_port's):
 *   1. at the first strip of a frame, copies into the hidden buffer the areas the previous frame
 *      changed, so both buffers hold the same picture (the PPA, no rotation). An area that lies
 *      inside one this frame redraws is skipped: LVGL has joined its invalidated areas before it
 *      renders (lv_refr.c, refr_invalid_areas), so the flush can read them. Dragging a card
 *      redraws about the same area every frame, and nearly nothing is copied (user report
 *      2026-12-01: touch felt slower with the first version, which copied every area);
 *   2. turns each strip with the PPA straight into the hidden buffer, at its place;
 *   3. after the last strip, hands the hidden buffer to the DPI driver: esp_lcd_panel_draw_bitmap()
 *      with a pointer inside one of its frame buffers copies nothing and only selects it, and the
 *      DMA takes it at the next frame boundary (esp_lcd_panel_dpi.c, IDF 6.1:
 *      dpi_panel_draw_bitmap_2d, mipi_dsi_dma_trans_done_cb);
 *   4. waits for that frame boundary (on_frame_buf_complete) before writing into the buffer that
 *      was on screen until then; the wait is done at the start of the next frame, so LVGL timers
 *      run meanwhile.
 * The PPA mapping of the strips is the one of esp_lvgl_port 2.9.0 (common/ppa/lcd_ppa.c), which
 * showed the picture the right way up on the 4" and 4.3" glasses.
 */

#include <string.h>
#include "board_display.h"
#include "driver/ppa.h"
#include "esp_check.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_panel_ops.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "hmi_internal.h"
#include "lvgl_private.h" /* lv_display_t: inv_areas, inv_area_joined, inv_p */
#include "sdkconfig.h"

#if CONFIG_BOARD_LCD_DOUBLE_FB

static const char *TAG = "hmi_flip";

#define FB_W        BOARD_LCD_NATIVE_H_RES /* 480: the panel is portrait */
#define FB_H        BOARD_LCD_NATIVE_V_RES /* 800 */
#define FB_BYTES    (FB_W * FB_H * 2)
#define DIRTY_MAX   32
#define SWAP_WAIT_MS 100 /* a frame takes 16.7 ms at 60 Hz */

typedef struct {
    int16_t x, y, w, h; /* frame buffer coordinates */
} rect_t;

static struct {
    esp_lcd_panel_handle_t panel;
    ppa_client_handle_t ppa;
    SemaphoreHandle_t swapped; /* given by every frame boundary */
    uint8_t *front, *back;
    bool frame_open;           /* strips of a frame are going into back */
    bool swap_pending;         /* back was handed over, the boundary not awaited yet */
    rect_t dirty[DIRTY_MAX];   /* areas of the frame being drawn (then of the last one) */
    int n_dirty;
    bool dirty_all;
    uint32_t ppa_errors;
    hmi_flip_stats_t st;       /* under s_st_mux, since the last hmi_flip_stats() */
    uint64_t wait_sum, sync_sum;
} s_f;
static portMUX_TYPE s_st_mux = portMUX_INITIALIZER_UNLOCKED;

static IRAM_ATTR bool frame_done_cb(esp_lcd_panel_handle_t panel, esp_lcd_dpi_panel_event_data_t *edata, void *ctx)
{
    (void)panel;
    (void)edata;
    (void)ctx;
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s_f.swapped, &woken);
    return woken == pdTRUE;
}

static void ppa_run(ppa_srm_oper_config_t *op)
{
    op->in.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
    op->out.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
    op->out.buffer = s_f.back;
    op->out.buffer_size = FB_BYTES;
    op->out.pic_w = FB_W;
    op->out.pic_h = FB_H;
    op->scale_x = 1.0f;
    op->scale_y = 1.0f;
    op->mode = PPA_TRANS_MODE_BLOCKING;
    const esp_err_t err = ppa_do_scale_rotate_mirror(s_f.ppa, op);
    if (err != ESP_OK && s_f.ppa_errors++ < 5) {
        ESP_LOGE(TAG, "PPA: %s", esp_err_to_name(err));
    }
}

/* LVGL area (landscape 800 x 480) to frame buffer coordinates (portrait 480 x 800). */
static rect_t to_fb(lv_display_t *disp, const lv_area_t *a)
{
    const int w = a->x2 - a->x1 + 1;
    const int h = a->y2 - a->y1 + 1;
    if (lv_display_get_rotation(disp) == LV_DISPLAY_ROTATION_270) {
        return (rect_t){(int16_t)(lv_display_get_vertical_resolution(disp) - a->y2 - 1), (int16_t)a->x1, (int16_t)h,
                        (int16_t)w};
    }
    return (rect_t){(int16_t)a->y1, (int16_t)(lv_display_get_horizontal_resolution(disp) - a->x2 - 1), (int16_t)h,
                    (int16_t)w};
}

static bool inside(const rect_t *r, const rect_t *o)
{
    return r->x >= o->x && r->y >= o->y && r->x + r->w <= o->x + o->w && r->y + r->h <= o->y + o->h;
}

static void copy_rect(const rect_t *r)
{
    ppa_srm_oper_config_t op = {
        .in = {.buffer = s_f.front, .pic_w = FB_W, .pic_h = FB_H, .block_w = r->w, .block_h = r->h,
               .block_offset_x = r->x, .block_offset_y = r->y},
        .out = {.block_offset_x = r->x, .block_offset_y = r->y},
        .rotation_angle = PPA_SRM_ROTATION_ANGLE_0,
    };
    ppa_run(&op);
}

/*
 * Start of a frame: front to back, what the last frame changed and this one does not redraw;
 * then remember what this one redraws. Returns the pixels copied.
 */
static uint32_t sync_back(lv_display_t *disp, uint32_t *copied, uint32_t *skipped)
{
    static const rect_t full = {0, 0, FB_W, FB_H};
    rect_t cur[DIRTY_MAX];
    int n_cur = 0;
    bool cur_all = false;
    for (uint32_t i = 0; i < disp->inv_p && !cur_all; i++) {
        if (disp->inv_area_joined[i]) {
            continue;
        }
        const rect_t r = to_fb(disp, &disp->inv_areas[i]);
        if (n_cur == DIRTY_MAX || inside(&full, &r)) {
            cur_all = true;
        } else {
            cur[n_cur++] = r;
        }
    }
    uint32_t px = 0;
    const int n_prev = s_f.dirty_all ? 1 : s_f.n_dirty;
    for (int i = 0; i < n_prev; i++) {
        const rect_t *p = s_f.dirty_all ? &full : &s_f.dirty[i];
        bool redrawn = cur_all;
        for (int k = 0; k < n_cur && !redrawn; k++) {
            redrawn = inside(p, &cur[k]);
        }
        if (redrawn) {
            (*skipped)++;
        } else {
            copy_rect(p);
            (*copied)++;
            px += (uint32_t)p->w * (uint32_t)p->h;
        }
    }
    s_f.dirty_all = cur_all;
    s_f.n_dirty = cur_all ? 0 : n_cur;
    memcpy(s_f.dirty, cur, sizeof(rect_t) * (size_t)s_f.n_dirty);
    return px;
}

static void flip_flush(lv_display_t *disp, const lv_area_t *area, uint8_t *px)
{
    if (!s_f.frame_open) {
        const int64_t t0 = esp_timer_get_time();
        if (s_f.swap_pending) {
            /* The buffer about to be written was on screen until the boundary after the swap. */
            if (xSemaphoreTake(s_f.swapped, pdMS_TO_TICKS(SWAP_WAIT_MS)) != pdTRUE) {
                ESP_LOGW(TAG, "no frame boundary in %d ms", SWAP_WAIT_MS);
            }
            s_f.swap_pending = false;
        }
        const int64_t t1 = esp_timer_get_time();
        uint32_t copied = 0, skipped = 0;
        const uint32_t px_copied = sync_back(disp, &copied, &skipped);
        const uint32_t wait_us = (uint32_t)(t1 - t0), sync_us = (uint32_t)(esp_timer_get_time() - t1);
        s_f.frame_open = true;
        taskENTER_CRITICAL(&s_st_mux);
        s_f.st.frames++;
        s_f.wait_sum += wait_us;
        s_f.sync_sum += sync_us;
        s_f.st.wait_us_max = wait_us > s_f.st.wait_us_max ? wait_us : s_f.st.wait_us_max;
        s_f.st.sync_us_max = sync_us > s_f.st.sync_us_max ? sync_us : s_f.st.sync_us_max;
        s_f.st.copied += copied;
        s_f.st.skipped += skipped;
        s_f.st.copied_kpx += px_copied / 1000;
        taskEXIT_CRITICAL(&s_st_mux);
    }

    /* Landscape strip (LVGL coordinates) to its place in the portrait buffer. */
    const int w = area->x2 - area->x1 + 1;
    const int h = area->y2 - area->y1 + 1;
    const rect_t r = to_fb(disp, area);
    ppa_srm_oper_config_t op = {
        .in = {.buffer = px, .pic_w = w, .pic_h = h, .block_w = w, .block_h = h},
        .out = {.block_offset_x = r.x, .block_offset_y = r.y},
        .rotation_angle = lv_display_get_rotation(disp) == LV_DISPLAY_ROTATION_270 ? PPA_SRM_ROTATION_ANGLE_270
                                                                                   : PPA_SRM_ROTATION_ANGLE_90,
    };
    ppa_run(&op);

    if (lv_display_flush_is_last(disp)) {
        /* Select back for the next scanned frame (no copy: it is one of the driver's buffers).
         * The semaphore is cleared after the call: a boundary between the two would only cost
         * one frame of waiting, never a write into the buffer on screen. */
        esp_lcd_panel_draw_bitmap(s_f.panel, 0, 0, 1, 1, s_f.back);
        xSemaphoreTake(s_f.swapped, 0);
        s_f.swap_pending = true;
        uint8_t *t = s_f.front;
        s_f.front = s_f.back;
        s_f.back = t;
        s_f.frame_open = false;
    }
    lv_display_flush_ready(disp);
}

esp_err_t hmi_flip_start(lv_display_t *disp, esp_lcd_panel_handle_t panel)
{
    void *fb0 = NULL, *fb1 = NULL;
    ESP_RETURN_ON_ERROR(esp_lcd_dpi_panel_get_frame_buffer(panel, 2, &fb0, &fb1), TAG, "frame buffers");
    s_f.panel = panel;
    s_f.front = fb0; /* the DPI driver starts on frame buffer 0 */
    s_f.back = fb1;
    s_f.dirty_all = true; /* the buffers are not known to match */
    s_f.swapped = xSemaphoreCreateBinary();
    ESP_RETURN_ON_FALSE(s_f.swapped, ESP_ERR_NO_MEM, TAG, "semaphore");
    const ppa_client_config_t ppa = {.oper_type = PPA_OPERATION_SRM, .max_pending_trans_num = 1};
    ESP_RETURN_ON_ERROR(ppa_register_client(&ppa, &s_f.ppa), TAG, "PPA client");
    /* Replaces esp_lvgl_port's on_color_trans_done (it called lv_display_flush_ready, which
     * flip_flush does itself). */
    const esp_lcd_dpi_panel_event_callbacks_t cbs = {.on_frame_buf_complete = frame_done_cb};
    ESP_RETURN_ON_ERROR(esp_lcd_dpi_panel_register_event_callbacks(panel, &cbs, NULL), TAG, "DPI callbacks");
    lv_display_set_flush_cb(disp, flip_flush);
    ESP_LOGI(TAG, "two frame buffers, swapped at the frame boundary");
    return ESP_OK;
}

const void *hmi_flip_front(void)
{
    return s_f.front;
}

bool hmi_flip_stats(hmi_flip_stats_t *out)
{
    taskENTER_CRITICAL(&s_st_mux);
    *out = s_f.st;
    out->wait_us_avg = s_f.st.frames ? (uint32_t)(s_f.wait_sum / s_f.st.frames) : 0;
    out->sync_us_avg = s_f.st.frames ? (uint32_t)(s_f.sync_sum / s_f.st.frames) : 0;
    memset(&s_f.st, 0, sizeof(s_f.st));
    s_f.wait_sum = s_f.sync_sum = 0;
    taskEXIT_CRITICAL(&s_st_mux);
    return true;
}

#else

bool hmi_flip_stats(hmi_flip_stats_t *out)
{
    (void)out;
    return false;
}

#endif /* CONFIG_BOARD_LCD_DOUBLE_FB */
