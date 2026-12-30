/*
 * Luckfox Lume display and touch on Linux: board_display.h. From the EthercatHMI project's port, where it runs
 * on the 9-DSI-TOUCH-B; here for the 5-DSI-TOUCH-B, also 720 x 1280 portrait.
 *
 * Frame buffer: sunxi DRM's fbdev emulation (/dev/fb0, 32 bpp), two pages (yres_virtual = 2 x yres).
 * LVGL renders RGB565 strips of the landscape picture (1280 x 720), as on the JC1060, so hmi_display.c's
 * colour balance and hmi_screenshot.c work unchanged. The strips go into a whole copy of the picture (the
 * "shadow"). At the end of a frame the changed areas, and those of the frame before (the hidden page lacks
 * them), are turned by LUME_PANEL_ROTATION and converted into the hidden page; then the display pans to it,
 * so a frame is never shown half drawn.
 *
 * Speed (scrolling redraws most of the screen every frame): the turn works on 8 x 8 pixel blocks with NEON and is
 * shared with a helper thread; an area of the frame before that this frame redraws anyway is not copied again;
 * the pan, which waits for the display, runs in its own thread while LVGL draws the next frame.
 *
 * Touch: the evdev device of the panel's GT911 (gt9xx vendor driver) reports panel coordinates; they are
 * turned back the same way. EHMI_ROTATION changes the turn without a rebuild; EHMI_TOUCH_FLIP=x, y or xy
 * mirrors the touch if the panel's controller counts the other way.
 */

#define _GNU_SOURCE
#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/fb.h>
#include <linux/input.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#ifdef __ARM_NEON
#include <arm_neon.h>
#endif
#include "board_display.h"
#include "board_display_lume.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "lume_port.h"
#include "vnc_lume.h"

static const char *TAG = "lcd";

#define UI_W BOARD_LCD_H_RES
#define UI_H BOARD_LCD_V_RES
#define MAX_AREAS 32

#ifndef FBIO_WAITFORVSYNC
#define FBIO_WAITFORVSYNC _IOW('F', 0x20, uint32_t)
#endif

typedef struct {
    int32_t x1, y1, x2, y2;
} rect_t;

static struct {
    int fd;
    uint8_t *mem;
    size_t mem_len;
    struct fb_var_screeninfo var;
    uint32_t line; /* bytes per line */
    uint32_t bpp;  /* bytes per pixel: 2 or 4 */
    int pages;     /* 1 or 2 */
    int front;     /* page on the screen */
    int rot;       /* 0, 90, 180, 270 (clockwise, picture -> panel) */
    uint32_t *lut;  /* RGB565 -> frame buffer pixel (16-bit LVGL, 4-byte frame buffer) */
    bool fb_xrgb;   /* 4-byte frame buffer laid out as XRGB8888: pixels are copied as they are */
    uint32_t alpha; /* the frame buffer's alpha field, all ones (opaque) */
    lume_px_t *shadow;
    rect_t cur[MAX_AREAS], prev[MAX_AREAS];
    int n_cur, n_prev;
    char backlight[160]; /* /sys/class/backlight/<name> */
    int bl_max;
} s_fb = {.fd = -1};

/* Since the last lume_present_stats() (console 'cpu') */
static struct {
    pthread_mutex_t lock;
    hmi_flip_stats_t st;
    uint64_t wait_us, sync_us, px;
} s_stats = {.lock = PTHREAD_MUTEX_INITIALIZER};

/* ---- board API ---- */

const char *board_lcd_name(void)
{
    return LUME_PANEL_NAME;
}

static uint32_t channel(uint32_t v, uint32_t bits, const struct fb_bitfield *f)
{
    /* v has `bits` (5 or 6) bits: widen to 8 bits (top bits repeated), then fit the field */
    const uint32_t v8 = (v << (8 - bits)) | (v >> (2 * bits - 8));
    const uint32_t x = f->length <= 8 ? v8 >> (8 - f->length) : v8 << (f->length - 8);
    return (x & ((1u << f->length) - 1)) << f->offset;
}

static bool lut_build(void)
{
    if (s_fb.bpp != 4) {
        return true;
    }
    s_fb.alpha = s_fb.var.transp.length ? ((1u << s_fb.var.transp.length) - 1) << s_fb.var.transp.offset : 0;
    s_fb.fb_xrgb = s_fb.var.red.offset == 16 && s_fb.var.red.length == 8 && s_fb.var.green.offset == 8 &&
                   s_fb.var.green.length == 8 && s_fb.var.blue.offset == 0 && s_fb.var.blue.length == 8;
#if LV_COLOR_DEPTH == 32
    return true; /* other 4-byte layouts are converted pixel by pixel (fb_pixel()) */
#else
    s_fb.lut = malloc(65536 * sizeof(uint32_t));
    if (s_fb.lut == NULL) {
        return false;
    }
    for (uint32_t c = 0; c < 65536; c++) {
        s_fb.lut[c] = channel(c >> 11, 5, &s_fb.var.red) | channel((c >> 5) & 0x3F, 6, &s_fb.var.green) |
                      channel(c & 0x1F, 5, &s_fb.var.blue) | s_fb.alpha;
    }
    return true;
#endif
}

/* One picture pixel as the frame buffer wants it (4-byte frame buffer). */
static inline uint32_t fb_pixel(lume_px_t c)
{
#if LV_COLOR_DEPTH == 32
    if (s_fb.fb_xrgb) {
        return (c & 0xFFFFFFu) | s_fb.alpha;
    }
    return channel((c >> 16) & 0xFF, 8, &s_fb.var.red) | channel((c >> 8) & 0xFF, 8, &s_fb.var.green) |
           channel(c & 0xFF, 8, &s_fb.var.blue) | s_fb.alpha;
#else
    return s_fb.lut[c];
#endif
}

/* One picture pixel for a 2-byte (RGB565) frame buffer. */
static inline uint16_t fb_pixel16(lume_px_t c)
{
#if LV_COLOR_DEPTH == 32
    return (uint16_t)(((c >> 8) & 0xF800) | ((c >> 5) & 0x07E0) | ((c >> 3) & 0x001F));
#else
    return c;
#endif
}

static void backlight_find(void)
{
    const char *want = lume_env("EHMI_BACKLIGHT", NULL);
    DIR *d = opendir("/sys/class/backlight");
    if (d == NULL) {
        return;
    }
    struct dirent *e;
    while ((e = readdir(d)) != NULL) {
        if (e->d_name[0] == '.' || (want && strcmp(e->d_name, want) != 0)) {
            continue;
        }
        char p[200], t[32];
        snprintf(p, sizeof(p), "/sys/class/backlight/%s/max_brightness", e->d_name);
        if (lume_read_text(p, t, sizeof(t)) && atoi(t) > 0) {
            snprintf(s_fb.backlight, sizeof(s_fb.backlight), "/sys/class/backlight/%s", e->d_name);
            s_fb.bl_max = atoi(t);
            break;
        }
    }
    closedir(d);
    if (s_fb.backlight[0]) {
        ESP_LOGI(TAG, "backlight %s (max %d)", s_fb.backlight, s_fb.bl_max);
    } else {
        ESP_LOGW(TAG, "no backlight in /sys/class/backlight: brightness is not adjustable");
    }
}

esp_err_t board_lcd_init(board_lcd_t *out)
{
    const char *dev = lume_env("EHMI_FBDEV", LUME_FBDEV);
    s_fb.rot = atoi(lume_env("EHMI_ROTATION", "-1"));
    if (s_fb.rot != 0 && s_fb.rot != 90 && s_fb.rot != 180 && s_fb.rot != 270) {
        s_fb.rot = LUME_PANEL_ROTATION;
    }
    s_fb.fd = open(dev, O_RDWR | O_CLOEXEC);
    if (s_fb.fd < 0) {
        ESP_LOGE(TAG, "%s: %s", dev, strerror(errno));
        return ESP_ERR_NOT_FOUND;
    }
    struct fb_fix_screeninfo fix;
    if (ioctl(s_fb.fd, FBIOGET_VSCREENINFO, &s_fb.var) != 0 || ioctl(s_fb.fd, FBIOGET_FSCREENINFO, &fix) != 0) {
        ESP_LOGE(TAG, "%s: no screen info: %s", dev, strerror(errno));
        return ESP_FAIL;
    }
    if (s_fb.var.bits_per_pixel != 32 && s_fb.var.bits_per_pixel != 16) {
        ESP_LOGE(TAG, "%s: %u bits per pixel not handled", dev, s_fb.var.bits_per_pixel);
        return ESP_ERR_NOT_SUPPORTED;
    }
    s_fb.bpp = s_fb.var.bits_per_pixel / 8;
    const uint32_t pw = s_fb.var.xres, ph = s_fb.var.yres;
    const bool sideways = s_fb.rot == 90 || s_fb.rot == 270;
    if ((sideways ? ph : pw) != UI_W || (sideways ? pw : ph) != UI_H) {
        ESP_LOGW(TAG, "panel %ux%u, turned %d deg, does not match the HMI's %dx%d: the picture is cut or framed",
                 pw, ph, s_fb.rot, UI_W, UI_H);
    }
    /* Two pages if the frame buffer has (or gets) room for them. */
    if (s_fb.var.yres_virtual < 2 * ph) {
        struct fb_var_screeninfo v = s_fb.var;
        v.yres_virtual = 2 * ph;
        if (ioctl(s_fb.fd, FBIOPUT_VSCREENINFO, &v) == 0) {
            ioctl(s_fb.fd, FBIOGET_VSCREENINFO, &s_fb.var);
            ioctl(s_fb.fd, FBIOGET_FSCREENINFO, &fix);
        }
    }
    s_fb.line = fix.line_length;
    s_fb.pages = s_fb.var.yres_virtual >= 2 * ph && fix.smem_len >= (size_t)s_fb.line * ph * 2 ? 2 : 1;
    s_fb.mem_len = (size_t)s_fb.line * ph * (size_t)s_fb.pages;
    s_fb.mem = mmap(NULL, s_fb.mem_len, PROT_READ | PROT_WRITE, MAP_SHARED, s_fb.fd, 0);
    if (s_fb.mem == MAP_FAILED) {
        ESP_LOGE(TAG, "%s: mmap: %s", dev, strerror(errno));
        return ESP_FAIL;
    }
    s_fb.front = s_fb.pages == 2 && s_fb.var.yoffset >= ph ? 1 : 0;
    memset(s_fb.mem, 0, s_fb.mem_len);
    s_fb.shadow = calloc((size_t)UI_W * UI_H, sizeof(lume_px_t));
    if (s_fb.shadow == NULL || !lut_build()) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "%s %ux%u %u bpp (R%u/%u G%u/%u B%u/%u), %d page(s), HMI %dx%d %d bpp turned %d deg", dev, pw,
             ph, s_fb.var.bits_per_pixel, s_fb.var.red.offset, s_fb.var.red.length, s_fb.var.green.offset,
             s_fb.var.green.length, s_fb.var.blue.offset, s_fb.var.blue.length, s_fb.pages, UI_W, UI_H,
             LV_COLOR_DEPTH, s_fb.rot);
    if (s_fb.pages == 1) {
        ESP_LOGW(TAG, "one frame buffer page: the picture may tear while it changes");
    }
    backlight_find();
    /* The handles only need to be non-NULL for hmi.c; nothing draws through them. */
    out->panel = (esp_lcd_panel_handle_t)&s_fb;
    out->io = (esp_lcd_panel_io_handle_t)&s_fb;
    return ESP_OK;
}

esp_err_t board_lcd_backlight_set(int percent)
{
    if (percent < 0) {
        percent = 0;
    }
    if (percent > 100) {
        percent = 100;
    }
    if (s_fb.fd >= 0) {
        /* 0 %: blank the panel too, as the boards switch the backlight off */
        ioctl(s_fb.fd, FBIOBLANK, percent ? FB_BLANK_UNBLANK : FB_BLANK_POWERDOWN);
    }
    if (s_fb.backlight[0] == 0) {
        return ESP_OK;
    }
    char p[200], v[16];
    snprintf(p, sizeof(p), "%s/brightness", s_fb.backlight);
    snprintf(v, sizeof(v), "%d", (percent * s_fb.bl_max + 50) / 100);
    return lume_write_text(p, v) ? ESP_OK : ESP_FAIL;
}

/* The picture for hmi_screenshot.c: whole and upright. */
esp_err_t esp_lcd_dpi_panel_get_frame_buffer(esp_lcd_panel_handle_t p, uint32_t n, void **fb, ...)
{
    (void)p;
    (void)n;
    *fb = s_fb.shadow;
    return s_fb.shadow ? ESP_OK : ESP_ERR_INVALID_STATE;
}

/* ---- present ---- */

lume_px_t *lume_present_shadow(void)
{
    return s_fb.shadow;
}

static void add_area(rect_t *list, int *n, rect_t r)
{
    if (*n > 0) { /* LVGL cuts an area into strips, top to bottom: put them together again */
        rect_t *l = &list[*n - 1];
        if (l->x1 == r.x1 && l->x2 == r.x2 && l->y2 + 1 == r.y1) {
            l->y2 = r.y2;
            return;
        }
    }
    if (*n < MAX_AREAS) {
        list[(*n)++] = r;
    } else { /* too many: one rectangle around everything */
        list[0] = (rect_t){0, 0, UI_W - 1, UI_H - 1};
        *n = 1;
    }
}

void lume_present_strip(const lv_area_t *a, const uint8_t *px)
{
    rect_t r = {a->x1 < 0 ? 0 : a->x1, a->y1 < 0 ? 0 : a->y1, a->x2 >= UI_W ? UI_W - 1 : a->x2,
                a->y2 >= UI_H ? UI_H - 1 : a->y2};
    if (s_fb.shadow == NULL || r.x1 > r.x2 || r.y1 > r.y2) {
        return;
    }
    const int32_t w = lv_area_get_width(a);
    const size_t n = (size_t)(r.x2 - r.x1 + 1) * sizeof(lume_px_t);
    for (int32_t y = r.y1; y <= r.y2; y++) {
        const uint8_t *src = px + ((size_t)(y - a->y1) * w + (r.x1 - a->x1)) * sizeof(lume_px_t);
        memcpy(s_fb.shadow + (size_t)y * UI_W + r.x1, src, n);
    }
    add_area(s_fb.cur, &s_fb.n_cur, r);
}

/* Picture rectangle -> panel rectangle for the turn. */
static rect_t to_panel(rect_t r)
{
    switch (s_fb.rot) {
    case 90: return (rect_t){UI_H - 1 - r.y2, r.x1, UI_H - 1 - r.y1, r.x2};
    case 180: return (rect_t){UI_W - 1 - r.x2, UI_H - 1 - r.y2, UI_W - 1 - r.x1, UI_H - 1 - r.y1};
    case 270: return (rect_t){r.y1, UI_W - 1 - r.x2, r.y2, UI_W - 1 - r.x1};
    default: return r;
    }
}

/* Panel rows y1..y2 of panel rectangle p, pixel by pixel: any turn and any frame buffer format. */
static void draw_rows(const rect_t *p, int32_t y1, int32_t y2, uint8_t *base)
{
    for (int32_t py = y1; py <= y2; py++) {
        uint8_t *row = base + (size_t)py * s_fb.line;
        for (int32_t px = p->x1; px <= p->x2; px++) {
            int32_t x, y; /* picture pixel shown at panel (px, py) */
            switch (s_fb.rot) {
            case 90: x = py; y = UI_H - 1 - px; break;
            case 180: x = UI_W - 1 - px; y = UI_H - 1 - py; break;
            case 270: x = UI_W - 1 - py; y = px; break;
            default: x = px; y = py; break;
            }
            const lume_px_t c = s_fb.shadow[(size_t)y * UI_W + x];
            if (s_fb.bpp == 4) {
                ((uint32_t *)row)[px] = fb_pixel(c);
            } else {
                ((uint16_t *)row)[px] = fb_pixel16(c);
            }
        }
    }
}

#if defined(__ARM_NEON) && LV_COLOR_DEPTH == 16
#define HAVE_BLOCKS 1
/* 8 RGB565 pixels -> XRGB8888, top bits repeated below as channel() does. */
static inline void put8(uint32_t *out, uint16x8_t c, uint8x8_t alpha)
{
    uint8x8x4_t o;
    o.val[0] = vmovn_u16(vshlq_n_u16(c, 3));                            /* B */
    o.val[1] = vand_u8(vshrn_n_u16(c, 3), vdup_n_u8(0xFC));             /* G */
    o.val[2] = vand_u8(vshrn_n_u16(c, 8), vdup_n_u8(0xF8));             /* R */
    o.val[0] = vorr_u8(o.val[0], vshr_n_u8(o.val[0], 5));
    o.val[1] = vorr_u8(o.val[1], vshr_n_u8(o.val[1], 6));
    o.val[2] = vorr_u8(o.val[2], vshr_n_u8(o.val[2], 5));
    o.val[3] = alpha;
    vst4_u8((uint8_t *)out, o);
}

/* The 8 panel rows from py, columns x1..x2 (py and x1 multiples of 8, x2 + 1 too), turned by 90 or 270 degrees.
 * The rows are built in cached memory and then copied: the frame buffer is not cached. */
static void draw_band(int32_t py, int32_t x1, int32_t x2, uint8_t *base)
{
    uint32_t band[8][UI_H] __attribute__((aligned(64)));
    const uint8x8_t alpha = vdup_n_u8((uint8_t)(s_fb.alpha >> 24));
    const bool cw = s_fb.rot == 90;
    const lume_px_t *col = s_fb.shadow + (cw ? py : UI_W - 8 - py);
    for (int32_t px = x1; px <= x2; px += 8) {
        uint16x8_t r[8];
        for (int i = 0; i < 8; i++) {
            const lume_px_t *src = col + (size_t)(cw ? UI_H - 1 - (px + i) : px + i) * UI_W;
            __builtin_prefetch(cw ? src - 8 * UI_W : src + 8 * UI_W);
            r[i] = vld1q_u16(src);
        }
        const uint16x8x2_t a0 = vtrnq_u16(r[0], r[1]), a1 = vtrnq_u16(r[2], r[3]);
        const uint16x8x2_t a2 = vtrnq_u16(r[4], r[5]), a3 = vtrnq_u16(r[6], r[7]);
        uint32x4x2_t b[4] = {
            vtrnq_u32(vreinterpretq_u32_u16(a0.val[0]), vreinterpretq_u32_u16(a1.val[0])), /* columns 0 4, 2 6 */
            vtrnq_u32(vreinterpretq_u32_u16(a0.val[1]), vreinterpretq_u32_u16(a1.val[1])), /* 1 5, 3 7 */
            vtrnq_u32(vreinterpretq_u32_u16(a2.val[0]), vreinterpretq_u32_u16(a3.val[0])),
            vtrnq_u32(vreinterpretq_u32_u16(a2.val[1]), vreinterpretq_u32_u16(a3.val[1])),
        };
        for (int j = 0; j < 8; j++) { /* picture column j of the block -> one panel row */
            const uint32x4_t top = b[j & 1].val[(j >> 1) & 1], bot = b[2 + (j & 1)].val[(j >> 1) & 1];
            const uint32x4_t c = j < 4 ? vcombine_u32(vget_low_u32(top), vget_low_u32(bot))
                                       : vcombine_u32(vget_high_u32(top), vget_high_u32(bot));
            put8(&band[cw ? j : 7 - j][px], vreinterpretq_u16_u32(c), alpha);
        }
    }
    for (int k = 0; k < 8; k++) {
        memcpy(base + (size_t)(py + k) * s_fb.line + (size_t)x1 * 4, &band[k][x1], (size_t)(x2 - x1 + 1) * 4);
    }
}
#else
#define HAVE_BLOCKS 0
static void draw_band(int32_t py, int32_t x1, int32_t x2, uint8_t *base)
{
    (void)py; (void)x1; (void)x2; (void)base;
}
#endif

/* The drawing of one frame, shared by the LVGL thread and the helper: each takes the next 8 panel rows. */
static struct {
    pthread_mutex_t lock;
    pthread_cond_t start, done;
    bool helper;   /* the thread runs */
    bool ready;
    unsigned seq;  /* one more for each job */
    bool busy;     /* the helper works on a job */
    rect_t r[2 * MAX_AREAS]; /* panel rectangles */
    int n;
    uint8_t *base; /* page */
    bool blocks;
    atomic_int next[2 * MAX_AREAS]; /* next panel row of each rectangle */
} s_job = {.lock = PTHREAD_MUTEX_INITIALIZER, .start = PTHREAD_COND_INITIALIZER, .done = PTHREAD_COND_INITIALIZER};

static void job_work(void)
{
    for (int i = 0; i < s_job.n; i++) {
        const rect_t *p = &s_job.r[i];
        int32_t y;
        while ((y = atomic_fetch_add(&s_job.next[i], 8)) <= p->y2) {
            if (s_job.blocks) {
                draw_band(y, p->x1, p->x2, s_job.base);
            } else {
                draw_rows(p, y, y + 7 < p->y2 ? y + 7 : p->y2, s_job.base);
            }
        }
    }
}

static void *helper_thread(void *arg)
{
    (void)arg;
    pthread_setname_np(pthread_self(), "lcd_turn");
    lume_keep_off_rt_cpu();
    unsigned seen = 0;
    pthread_mutex_lock(&s_job.lock);
    for (;;) {
        while (s_job.seq == seen) {
            pthread_cond_wait(&s_job.start, &s_job.lock);
        }
        seen = s_job.seq;
        if (!s_job.ready) {
            continue; /* finished without it */
        }
        s_job.busy = true;
        pthread_mutex_unlock(&s_job.lock);
        job_work();
        pthread_mutex_lock(&s_job.lock);
        s_job.busy = false;
        pthread_cond_signal(&s_job.done);
    }
    return NULL;
}

static void job_add(rect_t r)
{
    rect_t p = to_panel(r);
    if (s_job.blocks) { /* whole blocks: the pixels around r are in the picture copy as well */
        p = (rect_t){p.x1 & ~7, p.y1 & ~7, p.x2 | 7, p.y2 | 7};
    }
    const int32_t pw = (int32_t)s_fb.var.xres, ph = (int32_t)s_fb.var.yres;
    p.x2 = p.x2 >= pw ? pw - 1 : p.x2;
    p.y2 = p.y2 >= ph ? ph - 1 : p.y2;
    if (p.x1 <= p.x2 && p.y1 <= p.y2) {
        atomic_store(&s_job.next[s_job.n], p.y1);
        s_job.r[s_job.n++] = p;
    }
}

static bool inside(const rect_t *a, const rect_t *b)
{
    return a->x1 >= b->x1 && a->x2 <= b->x2 && a->y1 >= b->y1 && a->y2 <= b->y2;
}

/* Draw this frame's areas into page `page`, and those of the frame before that it lacks (`with_prev`). Returns
 * when all is drawn: LVGL writes into the picture copy again after it. */
static void draw_frame(int page, bool with_prev)
{
    s_job.n = 0;
    s_job.base = s_fb.mem + (size_t)page * s_fb.line * s_fb.var.yres;
    s_job.blocks = HAVE_BLOCKS && s_fb.bpp == 4 && s_fb.fb_xrgb && (s_fb.rot == 90 || s_fb.rot == 270) &&
                   s_fb.var.xres == UI_H && s_fb.var.yres == UI_W && (s_fb.alpha & 0xFFFFFF) == 0;
    uint32_t copied = 0, skipped = 0, px = 0;
    for (int i = 0; with_prev && i < s_fb.n_prev; i++) {
        bool again = false;
        for (int k = 0; k < s_fb.n_cur && !again; k++) {
            again = inside(&s_fb.prev[i], &s_fb.cur[k]);
        }
        if (again) {
            skipped++;
        } else {
            const rect_t *r = &s_fb.prev[i];
            copied++;
            px += (uint32_t)((r->x2 - r->x1 + 1) * (r->y2 - r->y1 + 1));
            job_add(*r);
        }
    }
    for (int i = 0; i < s_fb.n_cur; i++) {
        job_add(s_fb.cur[i]);
    }
    const int64_t t0 = esp_timer_get_time();
    if (s_job.helper) {
        pthread_mutex_lock(&s_job.lock);
        s_job.seq++;
        s_job.ready = true;
        pthread_cond_signal(&s_job.start);
        pthread_mutex_unlock(&s_job.lock);
    }
    job_work();
    if (s_job.helper) {
        pthread_mutex_lock(&s_job.lock);
        s_job.ready = false; /* too late for it to begin now */
        while (s_job.busy) {
            pthread_cond_wait(&s_job.done, &s_job.lock);
        }
        pthread_mutex_unlock(&s_job.lock);
    }
    const uint32_t us = (uint32_t)(esp_timer_get_time() - t0);
    pthread_mutex_lock(&s_stats.lock);
    s_stats.st.frames++;
    s_stats.st.copied += copied;
    s_stats.st.skipped += skipped;
    s_stats.px += px;
    s_stats.sync_us += us;
    s_stats.st.sync_us_max = us > s_stats.st.sync_us_max ? us : s_stats.st.sync_us_max;
    pthread_mutex_unlock(&s_stats.lock);
}

/* ---- showing a page ---- */

static struct {
    pthread_mutex_t lock;
    pthread_cond_t cond;
    bool running;
    int page;    /* to show, -1: nothing to do */
    bool failed; /* the driver refused the pan */
} s_pan = {.lock = PTHREAD_MUTEX_INITIALIZER, .cond = PTHREAD_COND_INITIALIZER, .page = -1};

static bool pan_to(int page)
{
    struct fb_var_screeninfo v = s_fb.var;
    v.yoffset = (uint32_t)page * s_fb.var.yres;
    if (ioctl(s_fb.fd, FBIOPAN_DISPLAY, &v) != 0) {
        return false;
    }
    uint32_t zero = 0;
    (void)ioctl(s_fb.fd, FBIO_WAITFORVSYNC, &zero); /* not every driver has it */
    return true;
}

static void *pan_thread(void *arg)
{
    (void)arg;
    pthread_setname_np(pthread_self(), "lcd_pan");
    lume_keep_off_rt_cpu();
    pthread_mutex_lock(&s_pan.lock);
    for (;;) {
        while (s_pan.page < 0) {
            pthread_cond_wait(&s_pan.cond, &s_pan.lock);
        }
        const int page = s_pan.page;
        pthread_mutex_unlock(&s_pan.lock);
        const bool ok = pan_to(page);
        pthread_mutex_lock(&s_pan.lock);
        s_pan.failed |= !ok;
        s_pan.page = -1;
        pthread_cond_broadcast(&s_pan.cond);
    }
    return NULL;
}

/* Wait until the last page is on the screen: the other one is free then. False if the driver refused it. */
static bool pan_wait(void)
{
    const int64_t t0 = esp_timer_get_time();
    pthread_mutex_lock(&s_pan.lock);
    while (s_pan.page >= 0) {
        pthread_cond_wait(&s_pan.cond, &s_pan.lock);
    }
    const bool ok = !s_pan.failed;
    pthread_mutex_unlock(&s_pan.lock);
    const uint32_t us = (uint32_t)(esp_timer_get_time() - t0);
    pthread_mutex_lock(&s_stats.lock);
    s_stats.wait_us += us;
    s_stats.st.wait_us_max = us > s_stats.st.wait_us_max ? us : s_stats.st.wait_us_max;
    pthread_mutex_unlock(&s_stats.lock);
    return ok;
}

bool lume_present_stats(hmi_flip_stats_t *out)
{
    pthread_mutex_lock(&s_stats.lock);
    *out = s_stats.st;
    if (out->frames) {
        out->wait_us_avg = (uint32_t)(s_stats.wait_us / out->frames);
        out->sync_us_avg = (uint32_t)(s_stats.sync_us / out->frames);
    }
    out->copied_kpx = (uint32_t)(s_stats.px / 1000);
    memset(&s_stats.st, 0, sizeof(s_stats.st));
    s_stats.wait_us = s_stats.sync_us = s_stats.px = 0;
    pthread_mutex_unlock(&s_stats.lock);
    return true;
}

/* The two threads, at the first frame. Without one its work is done by the LVGL thread. */
static void threads_start(void)
{
    pthread_t t;
    pthread_attr_t a;
    pthread_attr_init(&a);
    pthread_attr_setstacksize(&a, 128 * 1024); /* draw_band() keeps 23 KB on it; locked in RAM */
    pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
    s_job.helper = pthread_create(&t, &a, helper_thread, NULL) == 0;
    s_pan.running = pthread_create(&t, &a, pan_thread, NULL) == 0;
    pthread_attr_destroy(&a);
    if (!s_job.helper || !s_pan.running) {
        ESP_LOGW(TAG, "display threads not started: slower drawing");
    }
}

void lume_present_frame(void)
{
    static bool started;
    if (s_fb.mem == NULL || s_fb.n_cur == 0) {
        return;
    }
    const bool first = !started;
    if (first) {
        started = true;
        threads_start();
    }
    if (s_fb.pages == 2 && !pan_wait()) {
        ESP_LOGW(TAG, "FBIOPAN_DISPLAY failed: drawing in place from now on");
        s_fb.pages = 1;
        s_fb.front ^= 1; /* the page the refused pan was for is not the one on the screen */
        draw_frame(s_fb.front, true);
        s_fb.n_cur = 0;
        return;
    }
    if (s_fb.pages == 1) {
        draw_frame(s_fb.front, false);
        s_fb.n_cur = 0;
        return;
    }
    /* The hidden page last got the frame before the previous one: it lacks the previous frame's
     * areas as well as this one's. */
    const int back = s_fb.front ^ 1;
    draw_frame(back, true);
    if (first || !s_pan.running) { /* the first one here: a driver without pan is noticed at once */
        if (!pan_to(back)) {
            ESP_LOGW(TAG, "FBIOPAN_DISPLAY failed (%s): drawing in place from now on", strerror(errno));
            s_fb.pages = 1;
            draw_frame(s_fb.front, true);
            s_fb.n_cur = 0;
            return;
        }
    } else {
        pthread_mutex_lock(&s_pan.lock);
        s_pan.page = back;
        pthread_cond_broadcast(&s_pan.cond);
        pthread_mutex_unlock(&s_pan.lock);
    }
    s_fb.front = back;
    memcpy(s_fb.prev, s_fb.cur, sizeof(rect_t) * (size_t)s_fb.n_cur);
    s_fb.n_prev = s_fb.n_cur;
    s_fb.n_cur = 0;
}

/* ---- touch (evdev) ---- */

static struct {
    int fd;
    struct input_absinfo ax, ay; /* ranges of the axes used */
    int code_x, code_y;          /* ABS_MT_POSITION_* or ABS_* */
    int raw_x, raw_y;
    bool down;
    int slot;
    bool flip_x, flip_y;
    esp_lcd_touch_point_data_t pt; /* the last read */
    bool pressed;
} s_touch = {.fd = -1};

static bool has_bit(const unsigned long *bits, int n)
{
    return (bits[n / (8 * sizeof(long))] >> (n % (8 * sizeof(long)))) & 1;
}

static bool stristr(const char *hay, const char *needle)
{
    for (; *hay; hay++) {
        size_t i = 0;
        while (needle[i] && hay[i] && tolower((unsigned char)hay[i]) == tolower((unsigned char)needle[i])) {
            i++;
        }
        if (needle[i] == 0) {
            return true;
        }
    }
    return false;
}

static bool touch_open(const char *path, bool need_name)
{
    int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }
    char name[96] = "";
    unsigned long abs_bits[(ABS_MAX + 1) / (8 * sizeof(long)) + 1] = {0};
    ioctl(fd, EVIOCGNAME(sizeof(name)), name);
    ioctl(fd, EVIOCGBIT(EV_ABS, sizeof(abs_bits)), abs_bits);
    const bool mt = has_bit(abs_bits, ABS_MT_POSITION_X) && has_bit(abs_bits, ABS_MT_POSITION_Y);
    const bool st = has_bit(abs_bits, ABS_X) && has_bit(abs_bits, ABS_Y);
    if ((!mt && !st) || (need_name && !stristr(name, LUME_TOUCH_NAME))) {
        close(fd);
        return false;
    }
    s_touch.code_x = mt ? ABS_MT_POSITION_X : ABS_X;
    s_touch.code_y = mt ? ABS_MT_POSITION_Y : ABS_Y;
    ioctl(fd, EVIOCGABS(s_touch.code_x), &s_touch.ax);
    ioctl(fd, EVIOCGABS(s_touch.code_y), &s_touch.ay);
    s_touch.fd = fd;
    ESP_LOGI(TAG, "touch %s \"%s\": x %d..%d, y %d..%d", path, name, s_touch.ax.minimum, s_touch.ax.maximum,
             s_touch.ay.minimum, s_touch.ay.maximum);
    return true;
}

esp_err_t board_touch_init(esp_lcd_touch_handle_t *out)
{
    const char *dev = lume_env("EHMI_TOUCH_DEV", NULL);
    const char *flip = lume_env("EHMI_TOUCH_FLIP", "");
    s_touch.flip_x = strchr(flip, 'x') != NULL;
    s_touch.flip_y = strchr(flip, 'y') != NULL;
    bool ok = dev && touch_open(dev, false);
    for (int pass = 0; !ok && pass < 2; pass++) { /* by name first, then any touch-like device */
        for (int i = 0; !ok && i < 16; i++) {
            char p[32];
            snprintf(p, sizeof(p), "/dev/input/event%d", i);
            ok = touch_open(p, pass == 0);
        }
    }
    if (!ok) {
        return ESP_ERR_NOT_FOUND;
    }
    *out = (esp_lcd_touch_handle_t)&s_touch;
    return ESP_OK;
}

/* Raw axis value -> panel pixel. */
static int32_t scale(int v, const struct input_absinfo *a, int32_t pixels)
{
    const int span = a->maximum - a->minimum;
    if (span <= 0) {
        return v;
    }
    return (int32_t)(((int64_t)(v - a->minimum) * (pixels - 1) + span / 2) / span);
}

bool lume_touch_read(int32_t *x, int32_t *y, bool *pressed)
{
    if (s_touch.fd < 0) {
        return false;
    }
    struct input_event ev;
    while (read(s_touch.fd, &ev, sizeof(ev)) == (ssize_t)sizeof(ev)) {
        if (ev.type == EV_ABS) {
            if (ev.code == ABS_MT_SLOT) {
                s_touch.slot = ev.value;
            } else if (s_touch.slot == 0 && ev.code == ABS_MT_TRACKING_ID) {
                s_touch.down = ev.value >= 0;
            } else if ((ev.code == s_touch.code_x) && (s_touch.slot == 0 || ev.code == ABS_X)) {
                s_touch.raw_x = ev.value;
            } else if ((ev.code == s_touch.code_y) && (s_touch.slot == 0 || ev.code == ABS_Y)) {
                s_touch.raw_y = ev.value;
            }
        } else if (ev.type == EV_KEY && ev.code == BTN_TOUCH) {
            s_touch.down = ev.value != 0;
        }
    }
    int32_t px = scale(s_touch.raw_x, &s_touch.ax, (int32_t)s_fb.var.xres);
    int32_t py = scale(s_touch.raw_y, &s_touch.ay, (int32_t)s_fb.var.yres);
    px = s_touch.flip_x ? (int32_t)s_fb.var.xres - 1 - px : px;
    py = s_touch.flip_y ? (int32_t)s_fb.var.yres - 1 - py : py;
    int32_t ux, uy;
    switch (s_fb.rot) {
    case 90: ux = py; uy = UI_H - 1 - px; break;
    case 180: ux = UI_W - 1 - px; uy = UI_H - 1 - py; break;
    case 270: ux = UI_W - 1 - py; uy = px; break;
    default: ux = px; uy = py; break;
    }
    *x = ux < 0 ? 0 : ux >= UI_W ? UI_W - 1 : ux;
    *y = uy < 0 ? 0 : uy >= UI_H ? UI_H - 1 : uy;
    *pressed = s_touch.down;
    return true;
}

/* hmi.c reads the touch through ESP-IDF's names. */
esp_err_t esp_lcd_touch_read_data(esp_lcd_touch_handle_t tp)
{
    (void)tp;
    int32_t x, y;
    if (!lume_touch_read(&x, &y, &s_touch.pressed)) {
        return ESP_FAIL;
    }
    lume_vnc_touch(&x, &y, &s_touch.pressed); /* the mouse of the remote screen */
    s_touch.pt = (esp_lcd_touch_point_data_t){.x = (uint16_t)x, .y = (uint16_t)y};
    return ESP_OK;
}

esp_err_t esp_lcd_touch_get_data(esp_lcd_touch_handle_t tp, esp_lcd_touch_point_data_t *pt, uint8_t *n, uint8_t max)
{
    (void)tp;
    *n = s_touch.pressed && max > 0;
    if (*n) {
        pt[0] = s_touch.pt;
    }
    return ESP_OK;
}
